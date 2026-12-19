// SPDX-License-Identifier: AGPL-3.0-only

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::Path;
use std::sync::Arc;

use cerulion_core::graph_replay::{
    Emission, Grant, RecordedOutput, RecordedTake, Recording, Schedule,
};
use cerulion_core::wire::{fnv1a_hash, StepTag, WireHeader};
use serde::Serialize;
use serde_json::{json, Value};

mod inputs;
mod plan;
use inputs::Inputs;

pub(super) enum Step<'a> {
    Grant(&'a Grant),
    Restore(u64),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
enum Phase {
    Clock,
    StaticTf,
    Tf,
    Data,
}

fn phase(topic: &str) -> Phase {
    match topic {
        "/clock" => Phase::Clock,
        "/tf_static" => Phase::StaticTf,
        "/tf" => Phase::Tf,
        _ => Phase::Data,
    }
}

fn frame(frame: &[u8], hash: u64, topic: &str) -> Result<WireHeader, String> {
    WireHeader::read_from_buf(frame)
        .filter(|h| h.schema_hash == hash && h.total_size as usize == frame.len())
        .ok_or_else(|| format!("invalid wire frame or schema on {topic}"))
}

type Source = (usize, usize);
type SlotGroup = (u64, Phase);

struct Slot<'a> {
    node: &'a str,
    take: &'a RecordedTake,
    source: Option<Source>,
    epoch: Option<u64>,
    expected: Vec<&'a RecordedOutput>,
    reordered: bool,
}

struct Plan<'a> {
    slots: Vec<Slot<'a>>,
    order: Vec<usize>,
    readers: BTreeMap<&'a str, Vec<&'a str>>,
    schemas: BTreeMap<&'a str, u64>,
    writers: BTreeMap<&'a str, &'a str>,
    ports: BTreeMap<&'a str, [u8; 16]>,
    targets: BTreeMap<Source, Vec<usize>>,
    first_sequences: BTreeMap<String, u32>,
    inputs: Inputs,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CutPhase {
    Skip,
    Prime,
    Warm,
    Open,
}

impl Plan<'_> {
    fn cut_phases(
        &self,
        recordings: &BTreeMap<String, Recording>,
        at: Option<u64>,
    ) -> Result<Vec<CutPhase>, String> {
        let Some(at) = at else {
            return Ok(vec![CutPhase::Open; self.slots.len()]);
        };
        let mut phases = Vec::with_capacity(self.slots.len());
        for s in &self.slots {
            let t = s.take;
            let suffix = s.epoch.unwrap() >= at;
            let local = recordings[s.node].cut.as_ref();
            if local.is_none() && recordings[s.node].takes.iter().any(|t| t.topic == "/clock") {
                return Err(format!("{} did not plan its Flashback cut", s.node));
            }
            let phase = match local {
                Some(c) if suffix != (t.k >= c.open_k) => {
                    return Err(format!(
                        "inconsistent Flashback frontier for {} {}",
                        s.node, t.topic
                    ))
                }
                _ if suffix => CutPhase::Open,
                Some(c) if t.k < c.pre_k && c.prime_takes.contains(&t.k) => CutPhase::Prime,
                Some(c) if t.k < c.pre_k => CutPhase::Skip,
                _ => CutPhase::Warm,
            };
            if matches!(phase, CutPhase::Prime | CutPhase::Warm)
                && self.inputs.get(&t.topic, t.seq).is_none()
            {
                return Err(format!(
                    "missing historical frame for {} {} before the Flashback cut",
                    s.node, t.topic
                ));
            }
            phases.push(phase);
        }
        for (idx, s) in self.slots.iter().enumerate() {
            if phases[idx] == CutPhase::Open
                && s.source.is_some_and(|(p, _)| phases[p] != CutPhase::Open)
            {
                return Err(format!(
                    "a delivery to {} {} is in flight across the Flashback cut",
                    s.node, s.take.topic
                ));
            }
        }
        if !phases.contains(&CutPhase::Open) {
            return Err("Flashback cut has no graph suffix".into());
        }
        Ok(phases)
    }
}

#[derive(Clone, Copy, Serialize)]
struct Cause {
    grant: u64,
    ordinal: u32,
    position: usize,
}

enum Evidence<'a> {
    Historical(&'a RecordedTake),
    Matched(&'a RecordedTake),
    Extra,
}

struct Pending {
    slot: Option<usize>,
    epoch: u64,
    cause: Cause,
    frame: Arc<Vec<u8>>,
}

struct Runner<'p, 'a, T, C> {
    plan: &'p Plan<'a>,
    turn: T,
    capture: C,
    policy: Schedule,
    next_id: u64,
    sequences: BTreeMap<String, u32>,
    queues: BTreeMap<(&'a str, String), VecDeque<Pending>>,
    missing: BTreeSet<usize>,
    differences: Vec<Value>,
    receipts: Vec<Value>,
    outputs: u64,
    extra_epoch: Option<(u64, usize)>,
}

impl<'a, T, C> Runner<'_, 'a, T, C>
where
    T: FnMut(&str, Step<'_>) -> Result<Vec<Emission>, String>,
    C: FnMut(u64, &Emission) -> Result<(), String>,
{
    fn grant(
        &mut self,
        node: &str,
        topic: &str,
        epoch: u64,
        frame: &[u8],
        cause: Option<Cause>,
        evidence: Evidence<'_>,
    ) -> Result<(u64, Vec<Emission>), String> {
        let h = WireHeader::read_from_buf(frame)
            .ok_or_else(|| format!("invalid grant frame for {node} {topic}"))?;
        let id = self.next_id;
        self.next_id = id.checked_add(1).ok_or("graph grant sequence exhausted")?;
        let (source_ts, received_ts) = match evidence {
            Evidence::Historical(t) | Evidence::Matched(t) => (t.source_ts, t.received_ts),
            Evidence::Extra => {
                let time = i64::try_from(epoch)
                    .map_err(|_| "ROS epoch exceeds the message-info time range")?;
                (time, time)
            }
        };
        let grant = Grant {
            recorded_take: match evidence {
                Evidence::Historical(t) | Evidence::Matched(t) => Some(t.k),
                Evidence::Extra => None,
            },
            source_ts,
            received_ts,
            id,
            epoch,
            writer: self.plan.ports[topic],
            endpoint: topic.to_owned(),
            sequence: h.sequence,
            frame: frame.to_vec(),
        };
        let out = (self.turn)(node, Step::Grant(&grant))?;
        if !matches!(evidence, Evidence::Historical(_)) {
            self.receipts.push(json!({"grant":id,"epoch":epoch,"node":node,"topic":topic,"sequence":h.sequence,"producer":cause,"phase":phase(topic),"writer":self.plan.writers.get(topic)}));
        }
        Ok((id, out))
    }

    fn outputs(
        &mut self,
        node: &str,
        epoch: u64,
        id: u64,
        slot: Option<usize>,
        actual: Vec<Emission>,
    ) -> Result<(), String> {
        let expected = slot.map_or(&[][..], |i| self.plan.slots[i].expected.as_slice());
        let mut emitted = BTreeMap::new();
        let mut furthest_recorded: Option<usize> = None;
        for (position, mut out) in actual.into_iter().enumerate() {
            if self.plan.writers.get(out.topic.as_str()).copied() != Some(node) {
                return Err(format!(
                    "unexpected or unowned publisher {node} {}",
                    out.topic
                ));
            }
            if self.plan.schemas[out.topic.as_str()] != out.schema_hash {
                return Err(format!("live schema changed on {node} {}", out.topic));
            }
            let mut header = frame(&out.frame, out.schema_hash, &out.topic)?;
            if out.frame.len() - WireHeader::SIZE < out.fixed_size as usize {
                return Err(format!("short live payload on {node} {}", out.topic));
            }
            let next = self.sequences.entry(out.topic.clone()).or_default();
            header.sequence = *next;
            *next = next
                .checked_add(1)
                .ok_or("graph output sequence exhausted")?;
            header.timestamp_ns = epoch;
            header.step_tag = StepTag::UNTAGGED;
            header.write_to_buf(&mut out.frame);
            let ordinal = emitted.entry(out.topic.clone()).or_insert(0u32);
            let old = expected
                .iter()
                .enumerate()
                .find(|(_, r)| r.topic == out.topic && r.ordinal == *ordinal);
            let body = &out.frame[WireHeader::SIZE..];
            let hash = fnv1a_hash(body);
            let cause = Cause {
                grant: id,
                ordinal: *ordinal,
                position,
            };
            if let Some((j, _)) = old {
                if let Some(prior) = furthest_recorded.filter(|&prior| prior > j) {
                    let predecessor = expected[prior];
                    self.differences.push(json!({"kind":"output_reordered","node":node,"topic":out.topic,
                        "epoch":epoch,"cause":cause,"recorded_position":j,"after_topic":predecessor.topic,
                        "after_ordinal":predecessor.ordinal,"after_recorded_position":prior}));
                } else {
                    furthest_recorded = Some(j);
                }
            }
            let old_body = old.and_then(|(j, r)| {
                self.plan
                    .inputs
                    .get(&r.topic, r.seq)
                    .map(|f| &f[WireHeader::SIZE..])
                    .or_else(|| {
                        slot.and_then(|i| self.plan.targets.get(&(i, j)))?
                            .first()
                            .map(|&i| self.plan.slots[i].take.body.as_slice())
                    })
            });
            let change = match old {
                Some((_, r))
                    if r.hash != hash
                        || r.len as usize != body.len()
                        || old_body.is_some_and(|b| b != body) =>
                {
                    Some("changed")
                }
                None => Some("extra"),
                _ => None,
            };
            if let Some(kind) = change {
                let first_byte = old_body.filter(|b| *b != body).map(|b| {
                    b.iter()
                        .zip(body)
                        .position(|(a, v)| a != v)
                        .unwrap_or(b.len().min(body.len()))
                });
                self.differences.push(json!({"kind":kind,"node":node,"topic":out.topic,"epoch":epoch,"cause":cause,
                    "recorded_hash":old.map(|(_,r)|r.hash),"actual_hash":hash,
                    "recorded_length":old.map(|(_,r)|r.len),"actual_length":body.len(),"first_differing_byte":first_byte}));
            }
            (self.capture)(epoch, &out)?;
            self.outputs += 1;
            let payload = Arc::new(out.frame);
            if let (Some(i), Some((j, _))) = (slot, old) {
                for &target in self.plan.targets.get(&(i, j)).into_iter().flatten() {
                    let s = &self.plan.slots[target];
                    self.queues
                        .entry((s.node, out.topic.clone()))
                        .or_default()
                        .push_back(Pending {
                            slot: Some(target),
                            epoch: s.epoch.unwrap(),
                            cause,
                            frame: Arc::clone(&payload),
                        });
                }
            } else if self.policy == Schedule::Rederive {
                for &reader in self
                    .plan
                    .readers
                    .get(out.topic.as_str())
                    .into_iter()
                    .flatten()
                {
                    self.queues
                        .entry((reader, out.topic.clone()))
                        .or_default()
                        .push_back(Pending {
                            slot: None,
                            epoch,
                            cause,
                            frame: Arc::clone(&payload),
                        });
                }
            }
            *ordinal += 1;
        }
        for (j, r) in expected.iter().enumerate() {
            if r.ordinal >= emitted.get(&r.topic).copied().unwrap_or(0) {
                self.differences.push(
                    json!({"kind":"missing","node":node,"topic":r.topic,"epoch":epoch,
                    "cause":{"grant":id,"ordinal":r.ordinal},"recorded_position":j,"recorded_hash":r.hash}),
                );
                self.missing.extend(
                    self.plan
                        .targets
                        .get(&(slot.unwrap(), j))
                        .into_iter()
                        .flatten()
                        .copied(),
                );
            }
        }
        Ok(())
    }

    fn drain(&mut self, through: SlotGroup) -> Result<(), String> {
        loop {
            let Some(key) = self
                .queues
                .iter()
                .filter_map(|(key, q)| {
                    let p = q.front()?;
                    let group = (p.epoch, phase(&key.1));
                    (p.slot.is_none() && group <= through).then_some((
                        group,
                        p.cause.grant,
                        p.cause.position,
                        key,
                    ))
                })
                .min()
                .map(|(_, _, _, key)| key.clone())
            else {
                return Ok(());
            };
            let p = self.queues.get_mut(&key).unwrap().pop_front().unwrap();
            if p.epoch < through.0 {
                return Err(format!(
                    "an extra emission on {} was blocked past its clock epoch",
                    key.1
                ));
            }
            let count = self.extra_epoch.get_or_insert((p.epoch, 0));
            if count.0 != p.epoch {
                *count = (p.epoch, 0)
            }
            count.1 += 1;
            if count.1 > 4096 {
                return Err(format!(
                    "extra delivery limit reached for {} {} at epoch {}",
                    key.0, key.1, p.epoch
                ));
            }
            let (id, out) = self.grant(
                key.0,
                &key.1,
                p.epoch,
                &p.frame,
                Some(p.cause),
                Evidence::Extra,
            )?;
            if out.iter().any(|o| {
                phase(&o.topic) < phase(&key.1) && self.plan.readers.contains_key(o.topic.as_str())
            }) {
                return Err(format!(
                    "an extra emission in {} would precede its causal phase",
                    key.0
                ));
            }
            self.outputs(key.0, p.epoch, id, None, out)?;
        }
    }

    fn open(&mut self, i: usize) -> Result<(), String> {
        let s = &self.plan.slots[i];
        let epoch = s.epoch.unwrap();
        let topic = s.take.topic.as_str();
        if s.reordered {
            self.differences.push(json!({"kind":"reordered","node":s.node,"topic":topic,"take":s.take.k,"epoch":epoch}));
        }
        if self.missing.remove(&i) {
            self.differences.push(json!({"kind":"undelivered","node":s.node,"topic":topic,"epoch":epoch,"take":s.take.k}));
            for j in 0..s.expected.len() {
                let r = s.expected[j];
                self.differences.push(
                    json!({"kind":"missing","node":s.node,"topic":r.topic,"epoch":epoch,
                    "take":s.take.k,"ordinal":r.ordinal,"recorded_hash":r.hash}),
                );
                self.missing.extend(
                    self.plan
                        .targets
                        .get(&(i, j))
                        .into_iter()
                        .flatten()
                        .copied(),
                );
            }
            return Ok(());
        }
        let (id, out) = if s.source.is_some() {
            let p = self
                .queues
                .get_mut(&(s.node, topic.to_owned()))
                .and_then(VecDeque::pop_front)
                .filter(|p| p.slot == Some(i))
                .ok_or_else(|| {
                    format!(
                        "producer order disagrees with recorded take for {} {topic}",
                        s.node
                    )
                })?;
            self.grant(
                s.node,
                topic,
                epoch,
                &p.frame,
                Some(p.cause),
                Evidence::Matched(s.take),
            )?
        } else {
            let boundary = self
                .plan
                .inputs
                .get(topic, s.take.seq)
                .expect("validated boundary input");
            self.grant(
                s.node,
                topic,
                epoch,
                boundary,
                None,
                Evidence::Matched(s.take),
            )?
        };
        if out.iter().any(|o| {
            phase(&o.topic) < phase(topic) && self.plan.readers.contains_key(o.topic.as_str())
        }) {
            return Err(format!(
                "an emission by {} would precede its causal phase",
                s.node
            ));
        }
        self.outputs(s.node, epoch, id, Some(i), out)
    }
}

pub(super) fn run(
    recordings: &BTreeMap<String, Recording>,
    bag: &Path,
    policy: Schedule,
    resume_ns: Option<u64>,
    turn: impl FnMut(&str, Step<'_>) -> Result<Vec<Emission>, String>,
    capture: impl FnMut(u64, &Emission) -> Result<(), String>,
) -> Result<Value, String> {
    let plan = Plan::load(recordings, bag, policy)?;
    let phases = plan.cut_phases(recordings, resume_ns)?;
    let mut runner = Runner {
        plan: &plan,
        turn,
        capture,
        policy,
        next_id: 1,
        sequences: plan.first_sequences.clone(),
        queues: BTreeMap::new(),
        missing: BTreeSet::new(),
        differences: Vec::new(),
        receipts: Vec::new(),
        outputs: 0,
        extra_epoch: None,
    };
    let mut warmup = BTreeMap::new();
    if resume_ns.is_some() {
        for part in [CutPhase::Prime, CutPhase::Warm] {
            if part == CutPhase::Warm {
                for (node, r) in recordings {
                    if let Some(k) = r.cut.as_ref().and_then(|c| c.anchor_k) {
                        if !(runner.turn)(node, Step::Restore(k))?.is_empty() {
                            return Err(format!("unscheduled output during restore in {node}"));
                        }
                        warmup.insert(node.as_str(), json!({"kind":"restored","anchor":k}));
                    }
                }
            }
            for &i in &plan.order {
                if phases[i] != part {
                    continue;
                }
                let s = &plan.slots[i];
                let t = s.take;
                let bytes = plan.inputs.get(&t.topic, t.seq).ok_or_else(|| {
                    format!(
                        "missing historical frame for {} {} before the Flashback cut",
                        s.node, t.topic
                    )
                })?;
                let (_, actual) = runner.grant(
                    s.node,
                    &t.topic,
                    s.epoch.unwrap(),
                    bytes,
                    None,
                    Evidence::Historical(t),
                )?;
                let graded = part == CutPhase::Warm
                    && recordings[s.node]
                        .cut
                        .as_ref()
                        .and_then(|c| c.verify_from_k)
                        .is_none_or(|k| t.k >= k);
                if graded {
                    if actual.len() != s.expected.len() {
                        return Err(format!(
                            "pre-roll did not converge in {} on {}",
                            s.node, t.topic
                        ));
                    }
                    for (out, r) in actual.iter().zip(&s.expected) {
                        frame(&out.frame, out.schema_hash, &out.topic)?;
                        let body = &out.frame[WireHeader::SIZE..];
                        if r.topic != out.topic
                            || r.len as usize != body.len()
                            || r.hash != fnv1a_hash(body)
                            || plan
                                .inputs
                                .get(&r.topic, r.seq)
                                .is_some_and(|f| &f[WireHeader::SIZE..] != body)
                        {
                            return Err(format!(
                                "pre-roll did not converge in {} on {}",
                                s.node, out.topic
                            ));
                        }
                    }
                    if !actual.is_empty() {
                        warmup
                            .entry(s.node)
                            .or_insert_with(|| json!({"kind":"observed_convergence"}));
                    }
                } else if part == CutPhase::Prime && !actual.is_empty() {
                    return Err(format!("unexpected publish while priming {}", s.node));
                }
            }
        }
        for node in recordings.keys() {
            if !warmup.contains_key(node.as_str()) {
                return Err(format!("pre-roll convergence was unobserved in {node}"));
            }
        }
        for (i, s) in plan.slots.iter().enumerate() {
            if phases[i] != CutPhase::Open {
                for out in &s.expected {
                    let next = out
                        .seq
                        .checked_add(1)
                        .ok_or("recorded wire sequence exhausted")?;
                    runner
                        .sequences
                        .entry(out.topic.clone())
                        .and_modify(|n| *n = (*n).max(next))
                        .or_insert(next);
                }
            }
        }
    }
    let mut previous_epoch = None;
    for &i in &plan.order {
        if phases[i] != CutPhase::Open {
            continue;
        }
        let slot = &plan.slots[i];
        let epoch = slot.epoch.unwrap();
        if let Some(old) = previous_epoch.replace(epoch).filter(|&old| old != epoch) {
            runner.drain((old, Phase::Data))?;
        }
        runner.drain((epoch, phase(&slot.take.topic)))?;
        runner.open(i)?;
    }
    if let Some(epoch) = previous_epoch {
        runner.drain((epoch, Phase::Data))?
    }
    if !runner.missing.is_empty() || runner.queues.values().any(|q| !q.is_empty()) {
        return Err("the graph ended with unconsumed causal deliveries".into());
    }
    let mut counts = BTreeMap::<&str, usize>::new();
    for change in &runner.differences {
        if let Some(kind) = change["kind"].as_str() {
            *counts.entry(kind).or_default() += 1;
        }
    }
    Ok(
        json!({"version":1,"schedule":policy,"verdict":if runner.differences.is_empty() {"identical"} else {"diverged"},
        "outputs":runner.outputs,"counts":counts,"deliveries":runner.receipts,"first_difference":runner.differences.first(),
        "differences":runner.differences,"warmup":warmup}),
    )
}

#[cfg(test)]
mod tests;
