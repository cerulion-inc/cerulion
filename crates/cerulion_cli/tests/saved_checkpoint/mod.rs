// SPDX-License-Identifier: AGPL-3.0-only

use std::collections::BTreeMap;

use cerulion_bag::{BagReader, STATE_TOPIC};
use cerulion_bagd::{StateCoverage, STATE_COVERAGE_ATTACHMENT};
use cerulion_core::state_ring::{
    StateRecordHeader, RECORD_KIND_FINAL_V2, STATE_RECORD_FORMAT_VERSION, STATE_RECORD_HEADER_SIZE,
    STATE_RECORD_SIZE,
};
use serde::Deserialize;
use serde_json::Value;

#[derive(Debug, Deserialize, PartialEq, Eq)]
pub struct Checkpoint {
    pub run_id: u64,
    #[serde(rename = "anchor_step")]
    pub step: u64,
    #[serde(rename = "restored_nodes")]
    pub nodes: Vec<String>,
}

#[derive(Deserialize)]
struct SavedRank {
    capture_seq: u64,
    step: u64,
    complete: usize,
    records: usize,
}

pub fn read(reader: &BagReader, manifest: &Value) -> BTreeMap<u32, Checkpoint> {
    let capture_seq = manifest["seq"].as_u64().expect("saved capture sequence");
    let anchor = &manifest["anchor"];
    assert_eq!(anchor["embedded"], true, "the capture embeds a checkpoint");
    let run_id = anchor["run_id"].as_u64().expect("saved checkpoint run ID");
    let ranks: BTreeMap<u32, SavedRank> =
        serde_json::from_value(anchor["per_rank"].clone()).expect("saved rank entries");
    assert!(!ranks.is_empty(), "the capture names its saved ranks");

    let coverage: StateCoverage = serde_json::from_slice(
        &reader
            .attachment(STATE_COVERAGE_ATTACHMENT)
            .expect("read state coverage")
            .expect("a checkpoint has a state coverage attachment")
            .data,
    )
    .expect("parse state coverage");
    assert_eq!(
        coverage.state_record_format_version,
        Some(STATE_RECORD_FORMAT_VERSION)
    );
    let mut node_names = BTreeMap::new();
    for (name, node) in &coverage.nodes {
        let rank = coverage.ring_ranks[&node.ring];
        let idx = node.node_idx.expect("saved node index");
        assert!(
            node_names.insert((rank, idx), name).is_none(),
            "duplicate state coverage entry for rank {rank}, node index {idx}"
        );
    }

    let mut records = BTreeMap::new();
    let mut saved_nodes = BTreeMap::<u32, Vec<String>>::new();
    for message in reader.messages().expect("read the finalized capture") {
        let message = message.expect("read a capture message");
        if message.topic != STATE_TOPIC {
            continue;
        }
        let raw = &message.data;
        assert_eq!(raw.len(), STATE_RECORD_SIZE as usize);
        let header =
            StateRecordHeader::from_bytes(raw[..STATE_RECORD_HEADER_SIZE].try_into().unwrap());
        header.validate().expect("valid saved state record");
        let rank = header.rank;
        let entry = ranks.get(&rank).expect("state record names a saved rank");
        assert_eq!(header.run_id, run_id, "rank {rank} saved run ID");
        assert_eq!(header.step, entry.step, "rank {rank} saved step");
        *records.entry(rank).or_insert(0) += 1;
        if header.kind == RECORD_KIND_FINAL_V2 {
            let name = node_names[&(rank, header.node_idx)];
            saved_nodes.entry(rank).or_default().push(name.clone());
        }
    }

    ranks
        .into_iter()
        .map(|(rank, entry)| {
            assert_eq!(
                entry.capture_seq, capture_seq,
                "rank {rank} capture sequence"
            );
            assert_eq!(
                records.get(&rank),
                Some(&entry.records),
                "rank {rank} record count"
            );
            let nodes = saved_nodes.remove(&rank);
            let mut nodes = nodes.expect("rank has saved node state");
            assert_eq!(
                nodes.len(),
                entry.complete,
                "rank {rank} complete node count"
            );
            nodes.sort_unstable();
            (
                rank,
                Checkpoint {
                    run_id,
                    step: entry.step,
                    nodes,
                },
            )
        })
        .collect()
}
