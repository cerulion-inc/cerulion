// SPDX-License-Identifier: AGPL-3.0-only
use super::{phase, Inputs, Phase, Plan, Slot, SlotGroup, Source};
use cerulion_core::graph_replay::{Recording, Schedule};
use cerulion_core::wire::{fnv1a_hash, WireHeader};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::Path;

impl<'a> Plan<'a> {
    pub(super) fn load(
        recordings: &'a BTreeMap<String, Recording>,
        path: &Path,
        policy: Schedule,
    ) -> Result<Self, String> {
        let mut writers = BTreeMap::new();
        let mut readers: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
        let mut schemas = BTreeMap::new();
        let mut slots = Vec::new();
        let mut ids = BTreeMap::new();
        let mut origins = BTreeMap::new();
        let mut first_sequences = BTreeMap::new();
        let mut reads = BTreeSet::new();
        let mut clocks: BTreeMap<&str, Vec<u64>> = BTreeMap::new();
        for (node, log) in recordings {
            let node = node.as_str();
            let mut declared = BTreeSet::new();
            for endpoint in &log.endpoints {
                let topic = endpoint.topic.as_str();
                if !topic.starts_with('/')
                    || endpoint.schema_hash == 0
                    || !declared.insert((topic, endpoint.publisher))
                {
                    return Err(format!("invalid or ambiguous endpoint {node} {topic}"));
                }
                if schemas
                    .insert(topic, endpoint.schema_hash)
                    .is_some_and(|old| old != endpoint.schema_hash)
                {
                    return Err(format!("incompatible graph schemas on {topic}"));
                }
                if endpoint.publisher {
                    if let Some(other) = writers.insert(topic, node) {
                        return Err(format!("ambiguous writers {other} and {node} on {topic}"));
                    }
                } else {
                    readers.entry(topic).or_default().push(node);
                }
            }
            let observed_clock = log.takes.iter().any(|t| t.topic == "/clock");
            let mut previous_k = None;
            let mut current_clock = None;
            for take in &log.takes {
                let topic = take.topic.as_str();
                if !declared.contains(&(topic, false)) || !reads.insert((node, topic, take.seq)) {
                    return Err(format!(
                        "undeclared or duplicate recorded take {node} {topic} sequence {}",
                        take.seq
                    ));
                }
                if previous_k.replace(take.k).is_some_and(|k| k >= take.k) {
                    return Err(format!("unordered recorded takes in {node}"));
                }
                if topic == "/clock" {
                    let bytes: [u8; 8] = take
                        .body
                        .as_slice()
                        .try_into()
                        .map_err(|_| format!("invalid /clock payload in {node}"))?;
                    let sec = i32::from_le_bytes(bytes[..4].try_into().unwrap());
                    let ns = u32::from_le_bytes(bytes[4..].try_into().unwrap());
                    if sec < 0
                        || ns >= 1_000_000_000
                        || take.epoch != sec as u64 * 1_000_000_000 + u64::from(ns)
                        || current_clock.is_some_and(|old| take.epoch <= old)
                    {
                        return Err(format!("invalid or non-increasing /clock epoch in {node}"));
                    }
                    current_clock = Some(take.epoch);
                    clocks.entry(node).or_default().push(take.epoch);
                }
                if observed_clock && current_clock != Some(take.epoch) {
                    return Err(format!(
                        "no observed /clock for {node} {topic} at {}",
                        take.k
                    ));
                }
                ids.insert((node, take.k), slots.len());
                slots.push(Slot {
                    node,
                    take,
                    source: None,
                    epoch: current_clock,
                    expected: Vec::new(),
                    reordered: false,
                });
            }
            let mut last_sequence = BTreeMap::new();
            for out in &log.outputs {
                let idx = *ids
                    .get(&(node, out.cause))
                    .ok_or_else(|| format!("unknown cause for {node} {}", out.topic))?;
                if !declared.contains(&(out.topic.as_str(), true)) {
                    return Err(format!("unknown recorded publisher {node} {}", out.topic));
                }
                if let Some(last) = last_sequence.insert(out.topic.as_str(), out.seq) {
                    if last.checked_add(1) != Some(out.seq) {
                        return Err(format!(
                            "non-contiguous recorded sequence on {} in {node}",
                            out.topic
                        ));
                    }
                } else {
                    first_sequences.insert(out.topic.clone(), out.seq);
                }
                let slot = &mut slots[idx];
                if slot
                    .expected
                    .iter()
                    .filter(|o| o.topic == out.topic)
                    .count()
                    != out.ordinal as usize
                {
                    return Err(format!(
                        "non-consecutive ordinal for {node} {} at {}",
                        out.topic, out.cause
                    ));
                }
                if origins
                    .insert((out.topic.as_str(), out.seq), (idx, slot.expected.len()))
                    .is_some()
                {
                    return Err(format!(
                        "ambiguous recorded emission {} sequence {}",
                        out.topic, out.seq
                    ));
                }
                slot.expected.push(out);
            }
        }
        let clock = clocks
            .values()
            .next()
            .ok_or("graph recording has no /clock deliveries")?;
        for &node in readers.get("/clock").into_iter().flatten() {
            if clocks.get(node) != Some(clock) {
                return Err(format!("{node} did not observe the common /clock epochs"));
            }
        }
        let inputs = Inputs::open(path, &schemas)?;
        if writers.contains_key("/clock") {
            return Err("the canonical /clock must enter at the graph boundary".into());
        }
        // A clock/transform grant needs a witnessed epoch for each listener. No arrival
        // timestamp can place a dropped boundary frame on the other side of a clock.
        for ((topic, seq), _) in inputs
            .frames
            .iter()
            .filter(|((topic, _), _)| phase(topic) != Phase::Data)
        {
            for &node in readers.get(topic.as_str()).into_iter().flatten() {
                if !reads.contains(&(node, topic.as_str(), *seq)) {
                    return Err(format!(
                        "no witnessed epoch for {node} {topic} sequence {seq}"
                    ));
                }
            }
        }
        let mut transform_epoch = BTreeMap::new();
        for s in &slots {
            if matches!(phase(&s.take.topic), Phase::Tf | Phase::StaticTf)
                && transform_epoch
                    .insert((&s.take.topic, s.take.seq), s.epoch)
                    .is_some_and(|old| old != s.epoch)
            {
                return Err(format!(
                    "listeners consumed {} sequence {} in different clock epochs",
                    s.take.topic, s.take.seq
                ));
            }
        }
        let mut legacy_bodies = BTreeSet::new();
        let mut legacy_topics = BTreeSet::new();
        let mut ports = BTreeMap::new();
        for (&(topic, seq), &(i, j)) in &origins {
            let out = slots[i].expected[j];
            let bag_frame = inputs.get(topic, seq);
            if bag_frame.is_some_and(|f| {
                let body = &f[WireHeader::SIZE..];
                body.len() != out.len as usize || fnv1a_hash(body) != out.hash
            }) {
                return Err(format!(
                    "recorded output disagrees with bag on {topic} sequence {seq}"
                ));
            }
            if ports
                .insert(topic, out.writer)
                .is_some_and(|old| old != out.writer)
            {
                return Err(format!("recorded publisher changed identity on {topic}"));
            }
            if out.writer != [0; 16] {
                if inputs
                    .labels
                    .get(topic)
                    .is_some_and(|(w, _)| *w != out.writer)
                {
                    return Err(format!(
                        "bag writer disagrees with recorded publisher on {topic}"
                    ));
                }
                continue;
            }
            legacy_topics.insert(topic);
            bag_frame.ok_or_else(|| {
                format!(
                    "legacy publisher {} {topic} lacks its recorded wire frame {seq}",
                    slots[i].node
                )
            })?;
            if !legacy_bodies.insert((topic, out.hash, out.len)) {
                return Err(format!(
                    "ambiguous legacy output on {topic}, sequence {seq}"
                ));
            }
        }
        for topic in legacy_topics {
            let Some(&(writer, true)) = inputs.labels.get(topic) else {
                return Err(format!(
                    "legacy output on {topic} lacks a complete single-writer bag attribution"
                ));
            };
            for ((name, seq), _) in inputs
                .frames
                .range((topic.to_owned(), 0)..=(topic.to_owned(), u32::MAX))
            {
                if !origins.contains_key(&(name.as_str(), *seq)) {
                    return Err(format!("unmatched legacy frame {topic} sequence {seq}"));
                }
            }
            ports.insert(topic, writer);
        }
        let mut targets: BTreeMap<Source, Vec<usize>> = BTreeMap::new();
        let mut boundary_writers = BTreeMap::new();
        for idx in 0..slots.len() {
            let t = slots[idx].take;
            let node = slots[idx].node;
            let bag_frame = inputs.get(&t.topic, t.seq);
            if bag_frame.is_some_and(|f| f[WireHeader::SIZE..] != t.body) {
                return Err(format!(
                    "bag payload disagrees with {node} {} sequence {}",
                    t.topic, t.seq
                ));
            }
            if !writers.contains_key(t.topic.as_str()) {
                if bag_frame.is_none() {
                    return Err(format!(
                        "missing boundary frame for {node} {} sequence {}",
                        t.topic, t.seq
                    ));
                }
                let label = inputs.labels.get(&t.topic);
                let writer = if t.writer == [0; 16] {
                    label
                        .filter(|(_, complete)| *complete)
                        .map(|(id, _)| *id)
                        .ok_or_else(|| {
                            format!(
                                "no recorded boundary writer for {node} {} sequence {}",
                                t.topic, t.seq
                            )
                        })?
                } else {
                    t.writer
                };
                if boundary_writers
                    .insert(t.topic.as_str(), writer)
                    .is_some_and(|w| w != writer)
                    || label.is_some_and(|(w, _)| writer != *w)
                    || t.writer_token
                        .is_some_and(|token| fnv1a_hash(&writer) != token)
                {
                    return Err(format!("ambiguous boundary writer on {}", t.topic));
                }
                continue;
            }
            let &(parent, output) = origins.get(&(t.topic.as_str(), t.seq)).ok_or_else(|| {
                format!(
                    "no producing emission for {node} {} sequence {}",
                    t.topic, t.seq
                )
            })?;
            let recorded = slots[parent].expected[output];
            let writer = ports[t.topic.as_str()];
            let identity = if let Some(token) = t.writer_token {
                (t.writer == [0; 16] || t.writer == writer) && fnv1a_hash(&writer) == token
            } else if t.writer != [0; 16] {
                writer == t.writer
            } else {
                inputs.labels.get(&t.topic) == Some(&(writer, true)) && bag_frame.is_some()
            };
            if !identity
                || t.body.len() != recorded.len as usize
                || fnv1a_hash(&t.body) != recorded.hash
            {
                return Err(format!(
                    "writer or payload disagrees for {node} {} sequence {}",
                    t.topic, t.seq
                ));
            }
            let consumers = targets.entry((parent, output)).or_default();
            if consumers
                .first()
                .is_some_and(|&i| slots[i].take.body != t.body)
            {
                return Err(format!(
                    "consumer payloads disagree on {} sequence {}",
                    t.topic, t.seq
                ));
            }
            slots[idx].source = Some((parent, output));
            consumers.push(idx);
        }
        ports.extend(boundary_writers);
        // An edited writer without an original publish has a stable graph identity.
        let mut assigned: BTreeSet<_> = ports.values().copied().filter(|p| *p != [0; 16]).collect();
        for (&topic, &node) in &writers {
            if ports.contains_key(topic) {
                continue;
            }
            let mut id = [0; 16];
            id[..8].copy_from_slice(&fnv1a_hash(node.as_bytes()).to_le_bytes());
            id[8..].copy_from_slice(&fnv1a_hash(topic.as_bytes()).to_le_bytes());
            if !assigned.insert(id) {
                return Err(format!(
                    "ambiguous graph publisher identity for {node} {topic}"
                ));
            }
            ports.insert(topic, id);
        }
        // Native callbacks inherit virtual time from their actual producing turn.
        let mut anchored: VecDeque<_> = slots
            .iter()
            .enumerate()
            .filter(|(_, s)| s.epoch.is_some())
            .map(|(i, _)| i)
            .collect();
        while let Some(parent) = anchored.pop_front() {
            let epoch = slots[parent].epoch;
            for j in 0..slots[parent].expected.len() {
                for &i in targets.get(&(parent, j)).into_iter().flatten() {
                    if slots[i].epoch.is_none() {
                        slots[i].epoch = epoch;
                        anchored.push_back(i);
                    }
                }
            }
        }
        if let Some(s) = slots.iter().find(|s| s.epoch.is_none()) {
            return Err(format!(
                "no canonical clock or causal time source for {} {}",
                s.node, s.take.topic
            ));
        }
        let mut groups: BTreeMap<SlotGroup, Vec<usize>> = BTreeMap::new();
        let mut frontier = BTreeMap::new();
        for idx in 0..slots.len() {
            let s = &slots[idx];
            let group = (s.epoch.unwrap(), phase(&s.take.topic));
            let reordered = frontier.get(s.node).is_some_and(|&old| group < old);
            if reordered && policy == Schedule::Pinned {
                return Err(format!(
                    "recorded order conflicts with canonical clock/TF order at {} {}",
                    s.node, s.take.topic
                ));
            }
            frontier
                .entry(s.node)
                .and_modify(|old| *old = group.max(*old))
                .or_insert(group);
            if let Some((p, _)) = s.source {
                let parent = &slots[p];
                if (parent.epoch.unwrap(), phase(&parent.take.topic)) > group {
                    return Err(format!(
                        "canonical order would deliver {} {} before its cause in {}",
                        s.node, s.take.topic, parent.node
                    ));
                }
            }
            groups.entry(group).or_default().push(idx);
            slots[idx].reordered = reordered;
        }
        let mut order = Vec::with_capacity(slots.len());
        for (group, items) in groups {
            let mut edges: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
            let mut indegree = BTreeMap::new();
            let mut last = BTreeMap::new();
            let mut ready = BTreeSet::new();
            for &i in &items {
                let slot = &slots[i];
                let mut prior = BTreeSet::new();
                if let Some(j) = last.insert(slot.node, i) {
                    prior.insert(j);
                }
                if let Some((p, _)) = slot.source {
                    if (slots[p].epoch.unwrap(), phase(&slots[p].take.topic)) == group {
                        prior.insert(p);
                    }
                }
                indegree.insert(i, prior.len());
                if prior.is_empty() {
                    ready.insert(i);
                }
                for p in prior {
                    edges.entry(p).or_default().insert(i);
                }
            }
            let start = order.len();
            while let Some(i) = ready.pop_first() {
                order.push(i);
                for &j in edges.get(&i).into_iter().flatten() {
                    let degree = indegree.get_mut(&j).unwrap();
                    *degree -= 1;
                    if *degree == 0 {
                        ready.insert(j);
                    }
                }
            }
            if order.len() - start != items.len() {
                return Err(format!(
                    "cyclic recorded delivery dependencies at epoch {}",
                    group.0
                ));
            }
        }
        Ok(Self {
            slots,
            order,
            readers,
            schemas,
            writers,
            ports,
            targets,
            first_sequences,
            inputs,
        })
    }
}
