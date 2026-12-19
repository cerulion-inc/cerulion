// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::{BTreeMap, BTreeSet};

use cerulion_bag::BagReader;
use cerulion_core::graph::{
    parse_recorded_graph, resolve_output_topic, resolve_source, GraphConfig,
};
use cerulion_core::graph_replay::{RecordedEndpoint, RecordedOutput, RecordedTake, Recording};
use cerulion_core::read_outcome::{ReadOutcomeKind, ReadSiteRole};
use cerulion_core::trace_ring::{
    step_boundary_flags, unpack_read_outcome_meta_full, unpack_read_outcome_popped,
    unpack_read_outcome_run, RECORD_TYPE_DEPARTURE, RECORD_TYPE_FIRE, RECORD_TYPE_NODE_STOP,
    RECORD_TYPE_READ_OUTCOME, RECORD_TYPE_STEP_BOUNDARY,
};
use cerulion_core::wire::{fnv1a_hash, StepTag, WireHeader};

use super::{detail, fixed_frame, Ports};
use crate::replay_cmd::{
    TraceManifest, GRAPH_ATTACHMENT, TRACE_MANIFEST_PREFIX, TRACE_MANIFEST_SUFFIX,
};

struct NativeOutput {
    seq: u32,
    tag: StepTag,
    hash: u64,
    len: u32,
}

fn output_causes(
    frames: &[NativeOutput],
    rank: u32,
    fires: &BTreeSet<u64>,
    ranges: &BTreeMap<u64, (u32, u32)>,
) -> Option<Vec<u64>> {
    if ranges.keys().ne(fires.iter()) {
        return None;
    }
    let mut causes = Vec::with_capacity(frames.len());
    for (&step, &(before, after)) in ranges {
        if usize::try_from(before).ok()? != causes.len() {
            return None;
        }
        let end = usize::try_from(after).ok()?;
        for f in frames.get(causes.len()..end)? {
            if usize::try_from(f.seq).ok()? != causes.len()
                || (!f.tag.is_untagged()
                    && (u32::from(f.tag.rank()) != rank || f.tag.step() != Some(step)))
            {
                return None;
            }
            causes.push(step);
        }
    }
    (causes.len() == frames.len()).then_some(causes)
}

fn follows_boundary(previous: Option<(u64, u64)>, step: u64, target: u64) -> bool {
    match previous {
        None => step == 0,
        Some((last, t)) => last.checked_add(1) == Some(step) && t <= target,
    }
}

pub(super) fn check_wiring(
    config: &GraphConfig,
    node: &str,
    reader: &BagReader,
) -> Result<(), String> {
    let graph = reader
        .attachment(GRAPH_ATTACHMENT)
        .map_err(detail)?
        .ok_or("missing native recording graph.yaml")?;
    let recorded = parse_recorded_graph(
        std::str::from_utf8(&graph.data).map_err(detail)?,
        GRAPH_ATTACHMENT,
    )
    .map_err(detail)?;
    let ports = |graph: &GraphConfig| -> Result<_, String> {
        let n = graph
            .native_nodes()
            .find(|n| n.id == node)
            .ok_or_else(|| format!("graph does not declare native node '{node}'"))?;
        Ok((
            n.node_type.clone(),
            n.inputs
                .iter()
                .map(|p| (p.name.clone(), resolve_source(&graph.prefix, &p.source)))
                .collect::<Vec<_>>(),
            n.outputs
                .iter()
                .map(|p| (p.name.clone(), resolve_output_topic(&graph.prefix, node, p)))
                .collect::<Vec<_>>(),
        ))
    };
    if ports(&recorded)? != ports(config)? {
        return Err(format!(
            "native recording graph does not match wiring of '{node}'"
        ));
    }
    Ok(())
}

pub(super) fn project(reader: &BagReader, node: &str, ports: &Ports) -> Result<Recording, String> {
    let health = reader
        .attachment(cerulion_bagd::RECORD_HEALTH_ATTACHMENT)
        .map_err(detail)?
        .ok_or("native recording has no recorder health stamp")?;
    let health: cerulion_bagd::RecordHealth =
        serde_json::from_slice(&health.data).map_err(detail)?;
    if health.dropped_unwritten != 0 {
        return Err("native recording lost frames before they reached the bag".into());
    }
    let coverage = reader
        .attachment(cerulion_bagd::RECORD_COVERAGE_ATTACHMENT)
        .map_err(detail)?
        .ok_or("native recording has no recorder coverage stamp")?;
    let coverage: cerulion_bagd::RecordCoverage =
        serde_json::from_slice(&coverage.data).map_err(detail)?;
    if !coverage.armed_before_producers
        || coverage.window_capture
        || coverage.rings_declared == 0
        || !coverage.rings_unavailable.is_empty()
        || coverage.pre_close_drain_incomplete == Some(true)
    {
        return Err("native recording does not cover this graph from startup".into());
    }
    let mut table = None;
    let mut ranks = BTreeSet::new();
    for attachment in reader.attachments().map_err(detail)? {
        let Some(name) = attachment
            .name
            .strip_prefix(TRACE_MANIFEST_PREFIX)
            .and_then(|s| s.strip_suffix(TRACE_MANIFEST_SUFFIX))
        else {
            continue;
        };
        let rank: u32 = name.parse().map_err(detail)?;
        if !ranks.insert(rank) {
            return Err(format!("duplicate native trace manifest for rank {rank}"));
        }
        let manifest: TraceManifest = serde_json::from_slice(&attachment.data).map_err(detail)?;
        let members: Vec<_> = manifest
            .node_ids
            .iter()
            .enumerate()
            .filter_map(|(i, n)| (n == node).then_some(i))
            .collect();
        match members.as_slice() {
            [] => (),
            [idx] if table.is_none() => {
                table = Some((rank, *idx as u32, manifest));
            }
            _ => {
                return Err(format!(
                    "native node '{node}' belongs to multiple recording slots"
                ))
            }
        }
    }
    let (rank, idx, manifest) =
        table.ok_or_else(|| format!("no native trace manifest claims '{node}'"))?;
    if !matches!(manifest.inputs.as_ref().and_then(|t|t.get(node)).map(Vec::as_slice), Some([input]) if input == &ports.input.name)
    {
        return Err(format!(
            "rank {rank} does not identify the native input of '{node}'"
        ));
    }
    let mut output_ports = BTreeMap::new();
    let mut identities = BTreeSet::new();
    for (port_idx, p) in ports.outputs.iter().enumerate() {
        let mut writers = manifest
            .publishers
            .iter()
            .flatten()
            .filter_map(|(id, port)| {
                matches!(port.as_slice(), [n,o] if n == node && o == &p.name).then_some(id)
            });
        let gid = writers
            .next()
            .and_then(|id| u128::from_str_radix(id, 16).ok())
            .filter(|&id| id != 0);
        let gid = gid
            .filter(|_| writers.next().is_none())
            .ok_or_else(|| format!("no unique recorded publisher for '{}'", p.schema.topic))?;
        if !identities.insert(gid) {
            return Err(format!(
                "ambiguous native publisher on '{}'",
                p.schema.topic
            ));
        }
        let observed = health.topics.get(&p.schema.topic);
        let only_writer = observed
            .and_then(|stats| stats.single_observed_writer.as_deref())
            .and_then(|id| u128::from_str_radix(id, 16).ok());
        if only_writer != Some(gid)
            || crate::bag_cmd::classify_loss(observed) != crate::bag_cmd::LossReading::Clean
        {
            return Err(format!(
                "recorder cannot attribute every frame on '{}' to its graph publisher",
                p.schema.topic
            ));
        }
        output_ports.insert(
            p.schema.topic.as_str(),
            (&p.schema, gid.to_le_bytes(), port_idx),
        );
    }
    let mut writer = None;
    let mut reads = BTreeMap::new();
    let mut fires = BTreeSet::new();
    let mut boundary = None;
    for record in reader.trace_records().map_err(detail)? {
        let rec = record.map_err(detail)?;
        if rec.record_type == RECORD_TYPE_DEPARTURE {
            return Err("recorded graph lost a participant".into());
        }
        if rec.rank() != rank {
            continue;
        }
        if rec.record_type == RECORD_TYPE_STEP_BOUNDARY {
            if !follows_boundary(boundary, rec.step, rec.fire_time_ns) {
                return Err(format!(
                    "native rank {rank} has an incomplete or out-of-order boundary at step {}",
                    rec.step
                ));
            }
            let flags = step_boundary_flags(rec.global_level).map_err(|bits| {
                format!("native rank {rank} has unknown boundary flags {bits:#x}")
            })?;
            if flags.runs_reopened() {
                writer = None;
            }
            boundary = Some((rec.step, rec.fire_time_ns));
            continue;
        }
        if rec.node_idx != idx {
            continue;
        }
        if boundary.map(|(step, _)| step) != Some(rec.step) {
            return Err(format!(
                "native rank {rank} has a record outside its boundary at step {}",
                rec.step
            ));
        }
        match rec.record_type {
            RECORD_TYPE_FIRE if !rec.is_discarded() && fires.insert(rec.step) => (),
            RECORD_TYPE_FIRE | RECORD_TYPE_NODE_STOP => {
                return Err(format!(
                    "native fire or stop is ambiguous at step {}",
                    rec.step
                ))
            }
            RECORD_TYPE_READ_OUTCOME => {
                let (port, kind, site) = unpack_read_outcome_meta_full(rec.global_level);
                if port != 0 {
                    return Err("unidentified native read port".into());
                }
                if kind == ReadOutcomeKind::Producer.wire() {
                    if site == ReadSiteRole::Drain {
                        writer = Some(rec.duration_ns);
                    }
                } else if kind == ReadOutcomeKind::DrainedBatch.wire()
                    && site == ReadSiteRole::Drain
                {
                    let token = writer.ok_or("native trigger read has no recorded writer")?;
                    if unpack_read_outcome_popped(rec.duration_ns) != 1
                        || unpack_read_outcome_run(rec.duration_ns) != 1
                        || reads
                            .insert(
                                rec.step,
                                (u32::try_from(rec.fire_time_ns).map_err(detail)?, token),
                            )
                            .is_some()
                    {
                        return Err(format!(
                            "cannot attribute native input at step {}",
                            rec.step
                        ));
                    }
                } else if ![
                    ReadOutcomeKind::Held.wire(),
                    ReadOutcomeKind::NoFrame.wire(),
                    ReadOutcomeKind::Served.wire(),
                ]
                .contains(&kind)
                    || unpack_read_outcome_popped(rec.duration_ns) != 0
                {
                    return Err(format!("unrepresented native read at step {}", rec.step));
                }
            }
            _ => (),
        }
    }
    if reads.is_empty() || reads.keys().copied().ne(fires.iter().copied()) {
        return Err(format!(
            "native node '{node}' has no one-to-one trace of input reads and fires"
        ));
    }
    let mut receipts = vec![BTreeMap::new(); ports.outputs.len()];
    for item in reader
        .recover_messages_on_topic(cerulion_bag::OUTPUT_COMMITS_TOPIC)
        .map_err(detail)?
    {
        let item = item.map_err(detail)?;
        let bytes = item
            .data
            .as_slice()
            .try_into()
            .map_err(|_| "invalid native output receipt size")?;
        let receipt = cerulion_core::trace_ring::TraceRingRecord::from_bytes(bytes);
        if receipt.record_type != cerulion_core::trace_ring::OUTPUT_COMMIT_RECEIPT_KIND
            || receipt.is_discarded()
        {
            return Err("invalid native output commit receipt".into());
        }
        if receipt.rank() != rank || receipt.node_idx != idx {
            continue;
        }
        let port = receipts
            .get_mut(receipt.global_level as usize)
            .ok_or("native output receipt names no recorded port")?;
        if port
            .insert(
                receipt.step,
                (
                    receipt.duration_ns as u32,
                    (receipt.duration_ns >> 32) as u32,
                ),
            )
            .is_some()
        {
            return Err(format!(
                "duplicate native output receipt for '{node}' at step {}",
                receipt.step
            ));
        }
    }
    let mut recording = Recording::default();
    recording.endpoints.push(RecordedEndpoint {
        topic: ports.input.schema.topic.clone(),
        publisher: false,
        schema_hash: ports.input.schema.schema_hash,
    });
    recording
        .endpoints
        .extend(ports.outputs.iter().map(|port| RecordedEndpoint {
            topic: port.schema.topic.clone(),
            publisher: true,
            schema_hash: port.schema.schema_hash,
        }));
    let mut pending = BTreeMap::new();
    for (step, (seq, token)) in &reads {
        if pending.insert(*seq, (*step, *token)).is_some() {
            return Err("native input has duplicate wire sequences".into());
        }
    }
    let mut consumed = BTreeSet::new();
    let mut seqs = BTreeSet::new();
    let mut stamps = BTreeMap::<String, Vec<NativeOutput>>::new();
    for frame in reader.messages().map_err(detail)? {
        let msg = frame.map_err(detail)?;
        if msg.topic == ports.input.schema.topic {
            let h = fixed_frame(&msg.data, &ports.input.schema)?;
            if let Some(&(k, token)) = pending.get(&h.sequence) {
                if !consumed.insert(h.sequence) {
                    return Err(format!(
                        "ambiguous native input sequence {} on '{}'",
                        h.sequence, msg.topic
                    ));
                }
                recording.takes.push(RecordedTake {
                    source_ts: i64::try_from(h.timestamp_ns).map_err(detail)?,
                    // A native trigger records the wire stamp, not an RMW receive timestamp.
                    received_ts: 0,
                    k,
                    topic: msg.topic,
                    seq: h.sequence,
                    body: msg.data[WireHeader::SIZE..].to_vec(),
                    epoch: 0,
                    writer: [0; 16],
                    writer_token: Some(token),
                });
            }
        } else if let Some(&(schema, _, _)) = output_ports.get(msg.topic.as_str()) {
            let h = fixed_frame(&msg.data, schema)?;
            let body = &msg.data[WireHeader::SIZE..];
            if !seqs.insert((msg.topic.clone(), h.sequence)) {
                return Err(format!(
                    "duplicate native output sequence {} on '{}'",
                    h.sequence, msg.topic
                ));
            }
            stamps.entry(msg.topic).or_default().push(NativeOutput {
                seq: h.sequence,
                tag: h.step_tag,
                hash: fnv1a_hash(body),
                len: u32::try_from(body.len()).map_err(detail)?,
            });
        }
    }
    for (topic, (_, writer, port_idx)) in output_ports {
        let mut frames = stamps.remove(topic).unwrap_or_default();
        if u64::try_from(frames.len()).ok() != health.topics.get(topic).map(|h| h.frames_recorded) {
            return Err(format!(
                "native frame count does not match the recorder on '{topic}'"
            ));
        }
        frames.sort_by_key(|f| f.seq);
        let causes =
            output_causes(&frames, rank, &fires, &receipts[port_idx]).ok_or_else(|| {
                format!(
                    "native output '{topic}' has no complete commit receipt for its firing steps"
                )
            })?;
        let mut ordinals = BTreeMap::<u64, u32>::new();
        for (f, cause) in frames.into_iter().zip(causes) {
            let ordinal = ordinals.entry(cause).or_default();
            recording.outputs.push(RecordedOutput {
                topic: topic.to_owned(),
                cause,
                ordinal: *ordinal,
                seq: f.seq,
                writer,
                hash: f.hash,
                len: f.len,
            });
            *ordinal = ordinal
                .checked_add(1)
                .ok_or("native publisher ordinal overflow")?;
        }
    }
    if consumed.len() != pending.len() {
        return Err(format!(
            "recorded frame missing for a native read of '{}'",
            ports.input.schema.topic
        ));
    }
    recording.takes.sort_by_key(|t| t.k);
    recording
        .outputs
        .sort_by(|a, b| (a.cause, &a.topic, a.ordinal).cmp(&(b.cause, &b.topic, b.ordinal)));
    for fire in recording.outputs.chunk_by(|a, b| a.cause == b.cause) {
        super::check_output_order(node, fire.iter().map(|out| out.topic.as_str()))?;
    }
    Ok(recording)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_output_needs_its_actual_callback_commit_range() {
        let fires = BTreeSet::from([3, 9]);
        let frame = |seq, tag| NativeOutput {
            seq,
            tag,
            hash: 3,
            len: 4,
        };
        let frames = [frame(0, StepTag::UNTAGGED), frame(1, StepTag::UNTAGGED)];
        let check = |ranges| output_causes(&frames, 4, &fires, &ranges);
        // Equal totals alone do not distinguish these three executions.
        assert_eq!(
            check(BTreeMap::from([(3, (0, 1)), (9, (1, 2))])),
            Some(vec![3, 9])
        );
        assert_eq!(
            check(BTreeMap::from([(3, (0, 2)), (9, (2, 2))])),
            Some(vec![3, 3])
        );
        assert_eq!(
            check(BTreeMap::from([(3, (0, 0)), (9, (0, 2))])),
            Some(vec![9, 9])
        );
        assert!(check(BTreeMap::new()).is_none());
        assert!(check(BTreeMap::from([(3, (0, 2))])).is_none());
        assert!(check(BTreeMap::from([(3, (0, 1)), (9, (0, 2))])).is_none());
        assert!(check(BTreeMap::from([(3, (0, 1)), (9, (1, 3))])).is_none());
        let ranges = BTreeMap::from([(3, (0, 1)), (9, (1, 2))]);
        for invalid in [
            frame(1, StepTag::new(7, 9).unwrap()),
            frame(1, StepTag::new(4, 3).unwrap()),
            frame(2, StepTag::UNTAGGED),
        ] {
            assert!(
                output_causes(&[frame(0, StepTag::UNTAGGED), invalid], 4, &fires, &ranges)
                    .is_none()
            );
        }
    }

    #[test]
    fn a_native_trace_covers_each_step_from_boot_in_order() {
        assert!(follows_boundary(None, 0, 41));
        assert!(follows_boundary(Some((0, 41)), 1, 41));
        assert!(follows_boundary(Some((1, 41)), 2, 42));
        assert!(!follows_boundary(None, 1, 41));
        assert!(!follows_boundary(Some((1, 41)), 1, 42));
        assert!(!follows_boundary(Some((1, 41)), 3, 42));
        assert!(!follows_boundary(Some((1, 41)), 2, 40));
    }
}
