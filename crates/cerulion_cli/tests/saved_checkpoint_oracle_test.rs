// SPDX-License-Identifier: AGPL-3.0-only

#![cfg(unix)]

use std::collections::BTreeMap;

use cerulion_bag::{BagReader, BagWriter, BagWriterConfig, STATE_TOPIC};
use cerulion_bagd::STATE_COVERAGE_ATTACHMENT;
use serde_json::json;

mod saved_checkpoint;
use saved_checkpoint::Checkpoint;

#[test]
fn equal_time_worker_checkpoints_cannot_exchange_node_identities() {
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("workers.mcap");
    let mut writer = BagWriter::create(&path, BagWriterConfig::default(), &[]).unwrap();
    let manifest = json!({
        "seq": 4,
        "anchor": {
            "embedded": true, "run_id": 17, "step": 12,
            "per_rank": {
                "0": {"capture_seq": 4, "step": 12, "taken_at_ns": 80, "complete": 1, "records": 1},
                "1": {"capture_seq": 4, "step": 29, "taken_at_ns": 80, "complete": 1, "records": 1}
            }
        }
    });
    let coverage = json!({
        "version": 2, "rings_declared": 2, "state_record_format_version": 1, "records": 2,
        "ring_ranks": {"ring_a": 0, "ring_b": 1},
        "nodes": {
            "source": {"ring": "ring_a", "node_idx": 0, "anchors_complete": 1},
            "sink": {"ring": "ring_b", "node_idx": 0, "anchors_complete": 1}
        }
    });
    for (name, attachment) in [
        ("__cerulion/flashback.json", manifest),
        (STATE_COVERAGE_ATTACHMENT, coverage),
    ] {
        writer
            .write_attachment(
                name,
                "application/json",
                0,
                0,
                &serde_json::to_vec(&attachment).unwrap(),
            )
            .unwrap();
    }

    // Format 1: run 17, local node index 0, part 0, final, one payload byte.
    // Write rank 1 first so file order cannot stand in for rank.
    for (seq, rank, step, payload) in [(0, 1, 29, 0x22), (1, 0, 12, 0x11)] {
        let mut state = [0u8; 512];
        state[0] = 17;
        state[8] = step;
        state[24] = 5;
        state[28] = 1;
        state[32] = rank;
        state[36] = 1;
        state[40] = payload;
        writer
            .write_message(writer.state_channel_id(), seq, 80, 80, &[&state])
            .unwrap();
    }
    writer.finalize().unwrap();

    let reader = BagReader::open(&path).unwrap();
    let manifest = serde_json::from_slice(
        &reader
            .attachment("__cerulion/flashback.json")
            .unwrap()
            .unwrap()
            .data,
    )
    .unwrap();
    let state_positions: Vec<_> = reader
        .messages()
        .unwrap()
        .map(Result::unwrap)
        .filter(|m| m.topic == STATE_TOPIC)
        .map(|m| (m.log_time, m.data[16]))
        .collect();
    assert_eq!(state_positions, [(80, 0), (80, 0)]);

    let saved = saved_checkpoint::read(&reader, &manifest);
    let checkpoint = |step, node: &str| -> Checkpoint {
        serde_json::from_value(json!({
            "run_id": 17, "anchor_step": step, "restored_nodes": [node]
        }))
        .unwrap()
    };
    let reported = BTreeMap::from([(0, checkpoint(12, "source")), (1, checkpoint(29, "sink"))]);
    let swapped = BTreeMap::from([(0, checkpoint(12, "sink")), (1, checkpoint(29, "source"))]);
    assert_eq!(reported, saved);
    for rank in [0, 1] {
        assert_ne!(
            swapped[&rank], saved[&rank],
            "rank {rank} got another worker's checkpoint"
        );
    }
}
