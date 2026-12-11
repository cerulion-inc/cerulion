// SPDX-License-Identifier: AGPL-3.0-only
//! Project a process-local delivery log into graph inputs and their causal outputs.

use std::collections::{BTreeMap, BTreeSet};

use cerulion_core::graph_replay::{
    RecordedCut, RecordedEndpoint, RecordedOutput, RecordedTake, Recording, RESUME_ENV,
};

use crate::ffi::RMW_RET_OK;
use crate::replay::flashback::{self, ResumeRequest, ResumeTarget};
use crate::replay::log::{EntityKind, LoadedLog, LogEnding, OutputKind, Record, TakeKind};

fn housekeeping(topic: &str) -> bool {
    matches!(topic, "/rosout" | "/parameter_events")
}

pub(super) fn summarize(log: &LoadedLog) -> Result<Recording, String> {
    let at = std::env::var_os(RESUME_ENV)
        .map(|s| {
            s.to_str()
                .and_then(|s| s.parse::<i64>().ok())
                .filter(|&n| n >= 0)
                .ok_or("invalid graph resume time")
        })
        .transpose()?;
    project(log, at)
}

fn project(log: &LoadedLog, at: Option<i64>) -> Result<Recording, String> {
    if let LogEnding::Incomplete(why) = &log.ending {
        return Err(format!("incomplete graph delivery log: {why}"));
    }
    let mut out = Recording::default();
    let mut entities = BTreeMap::new();
    let mut schemas = BTreeMap::new();
    let mut epoch = None;
    let mut cause = BTreeMap::new();
    let mut ordinals = BTreeMap::new();
    let mut endpoint_names = BTreeSet::new();
    let mut emitted = BTreeMap::new();
    let mut previous = None;
    for record in &log.records {
        if previous
            .replace(record.k())
            .is_some_and(|k| k >= record.k())
        {
            return Err(format!(
                "duplicate or unordered delivery index {}",
                record.k()
            ));
        }
        match record {
            Record::Entity(e) => {
                if entities.insert(e.id, e).is_some() {
                    return Err(format!("duplicate entity declaration for {}", e.topic));
                }
            }
            Record::EntityMeta {
                id, schema_hash, ..
            } if *schema_hash != 0 => {
                if schemas
                    .insert(*id, *schema_hash)
                    .is_some_and(|old| old != *schema_hash)
                {
                    return Err(format!("schema changed for recorded entity {id}"));
                }
            }
            Record::NotReplayable { reason, .. } => {
                return Err(format!("recorded executor cannot be replayed: {reason}"));
            }
            Record::Wait(w) => {
                cause.remove(&w.thread);
            }
            Record::Take(t) => {
                cause.remove(&t.thread);
                if !t.taken || t.ret != RMW_RET_OK {
                    continue;
                }
                let endpoint = entities
                    .get(&t.entity)
                    .ok_or_else(|| format!("take {} has no declared endpoint", t.k))?;
                if t.kind != TakeKind::Message || housekeeping(&endpoint.topic) {
                    return Err(format!(
                        "unsupported graph input on {} at {}",
                        endpoint.topic, t.k
                    ));
                }
                let seq = u32::try_from(t.seq)
                    .map_err(|_| format!("invalid sequence on {}", endpoint.topic))?;
                if endpoint.topic == "/clock" {
                    let ns = flashback::clock_ns(&t.body)
                        .map_err(|e| format!("invalid /clock payload at {}: {e}", t.k))?;
                    let ns = u64::try_from(ns).map_err(|_| "graph clock precedes zero")?;
                    if epoch.is_some_and(|old| old >= ns) {
                        return Err(format!(
                            "graph /clock is repeated or moves backwards at {}",
                            t.k
                        ));
                    }
                    epoch = Some(ns);
                }
                out.takes.push(RecordedTake {
                    k: t.k,
                    topic: endpoint.topic.clone(),
                    seq,
                    body: t.body.clone(),
                    epoch: epoch.unwrap_or(0),
                    writer: t.guid,
                    writer_token: None,
                    source_ts: t.source_ts,
                    received_ts: t.received_ts,
                });
                cause.insert(t.thread, t.k);
            }
            Record::Output(o) => {
                let topic = &entities
                    .get(&o.entity)
                    .ok_or_else(|| format!("output {} has no declared publisher", o.k))?
                    .topic;
                if housekeeping(topic) {
                    continue;
                }
                if o.kind != OutputKind::Publish || !o.has_payload || o.ret != RMW_RET_OK {
                    return Err(format!(
                        "unsuccessful or unsupported recorded output on {topic} at {}",
                        o.k
                    ));
                }
                let k = *cause.get(&o.thread).ok_or_else(|| {
                    format!(
                        "output on {topic} at {} has no identifiable callback or timer grant",
                        o.k
                    )
                })?;
                let ordinal = ordinals.entry((k, o.entity)).or_insert(0u32);
                // Legacy RMW publishers mint their first sequence at zero under the send lock.
                // The supervisor must independently check the entire legacy stream against the bag.
                let next = emitted.entry(o.entity).or_insert(0u32);
                let (writer, seq) = o.origin.unwrap_or(([0; 16], *next));
                out.outputs.push(RecordedOutput {
                    topic: topic.clone(),
                    cause: k,
                    ordinal: *ordinal,
                    seq,
                    writer,
                    hash: o.hash,
                    len: o.len,
                });
                *next = seq
                    .checked_add(1)
                    .ok_or_else(|| format!("wire sequence wraps on {topic}"))?;
                *ordinal = ordinal
                    .checked_add(1)
                    .ok_or_else(|| format!("turn ordinal wraps on {topic}"))?;
            }
            _ => {}
        }
    }
    for e in entities.values() {
        if !matches!(e.kind, EntityKind::Subscription | EntityKind::Publisher)
            || housekeeping(&e.topic)
        {
            continue;
        }
        if !endpoint_names.insert((&e.topic, e.kind as u8)) {
            return Err(format!("ambiguous {} on {}", e.kind.prefix(), e.topic));
        }
        out.endpoints.push(RecordedEndpoint {
            topic: e.topic.clone(),
            publisher: e.kind == EntityKind::Publisher,
            schema_hash: *schemas
                .get(&e.id)
                .ok_or_else(|| format!("missing schema for {}", e.topic))?,
        });
    }
    if let Some(ns) = at {
        let request = ResumeRequest {
            target: ResumeTarget::RosTime(ns),
            preroll_ns: i64::MAX,
        };
        let plan = flashback::plan(log, request)
            .map_err(|e| format!("graph Flashback cut refused: {e}"))?;
        out.cut = Some(RecordedCut {
            anchor_k: plan.anchor.as_ref().map(|a| a.k),
            pre_k: plan.pre_k,
            open_k: plan.open_k,
            verify_from_k: plan.verify_from_k,
            prime_takes: plan
                .takes
                .iter()
                .filter(|t| t.taken && t.ret == RMW_RET_OK && t.k < plan.pre_k)
                .map(|t| t.k)
                .collect(),
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::replay::log::{EntityRec, OutputRec, ProcessHeader, TakeRec, WaitRec};

    fn log() -> LoadedLog {
        let mut recs = Vec::new();
        for (id, topic, kind) in [
            (1, "/clock", EntityKind::Subscription),
            (2, "/in", EntityKind::Subscription),
            (3, "/out", EntityKind::Publisher),
        ] {
            recs.push(Record::Entity(EntityRec {
                k: 0,
                id,
                kind,
                topic: topic.into(),
                name: topic.into(),
                node: "node".into(),
            }));
            recs.push(Record::EntityMeta {
                k: 0,
                id,
                thread: 0,
                durability: 0,
                depth: 1,
                schema_hash: u64::from(id),
                aux_schema_hash: 0,
            });
        }
        let wait = |thread| {
            Record::Wait(WaitRec {
                k: 0,
                thread,
                ret: 0,
                timeout_ns: -1,
                attached: vec![],
                ready: vec![],
            })
        };
        recs.push(wait(1));
        recs.push(Record::Take(TakeRec {
            k: 0,
            thread: 1,
            entity: 1,
            kind: TakeKind::Message,
            ret: 0,
            taken: true,
            seq: 2,
            source_ts: 3,
            received_ts: 9,
            guid: [7; 16],
            body: vec![42, 0, 0, 0, 0, 0, 0, 0],
        }));
        recs.push(wait(2));
        recs.push(Record::Take(TakeRec {
            k: 0,
            thread: 2,
            entity: 2,
            kind: TakeKind::Message,
            ret: 0,
            taken: true,
            seq: 88,
            source_ts: 123,
            received_ts: 128,
            guid: [8; 16],
            body: vec![1, 2, 3, 4],
        }));
        recs.push(wait(1));
        recs.push(Record::Output(OutputRec {
            k: 0,
            thread: 2,
            entity: 3,
            kind: OutputKind::Publish,
            ret: 0,
            has_payload: true,
            len: 4,
            hash: 25,
            origin: Some(([9; 16], 73)),
        }));
        for (i, r) in recs.iter_mut().enumerate() {
            r.set_k(i as u64 + 1);
        }
        LoadedLog {
            header: ProcessHeader {
                format: 2,
                cmdline: vec!["node".into()],
                ros_distro: "".into(),
                built_for: "".into(),
                library_digest: "".into(),
                executable_digest: "".into(),
                era: "".into(),
                codec: "".into(),
                pid: 0,
            },
            records: recs,
            ending: LogEnding::Complete,
        }
    }

    #[test]
    fn a_publish_keeps_its_actual_writer_and_sequence_and_only_its_own_executors_cause() {
        let projected = project(&log(), None).unwrap();
        let o = &projected.outputs[0];
        assert_eq!((o.cause, o.writer, o.seq, o.ordinal), (10, [9; 16], 73, 0));
        let t = &projected.takes[1];
        assert_eq!((t.epoch, t.seq, t.writer), (42_000_000_000, 88, [8; 16]));
    }

    #[test]
    fn output_on_another_thread_or_after_a_new_wait_has_no_subscription_parent() {
        let mut l = log();
        let Record::Output(o) = l.records.last_mut().unwrap() else {
            unreachable!()
        };
        o.thread = 1;
        assert!(project(&l, None)
            .unwrap_err()
            .contains("no identifiable callback or timer"));
        let Record::Output(o) = l.records.last_mut().unwrap() else {
            unreachable!()
        };
        o.thread = 9;
        assert!(project(&l, None)
            .unwrap_err()
            .contains("no identifiable callback or timer"));
    }

    #[test]
    fn incomplete_logs_and_unresolved_endpoint_metadata_are_refused() {
        let mut l = log();
        l.ending = LogEnding::Incomplete("no trailer".into());
        assert!(project(&l, None).unwrap_err().contains("no trailer"));
        let mut l = log();
        l.records
            .retain(|r| !matches!(r, Record::EntityMeta { id: 3, .. }));
        assert!(project(&l, None)
            .unwrap_err()
            .contains("missing schema for /out"));
    }
}
