//! Compile-level check that code outside `cerulion_cli_engine` can build
//! `TopicPlayback` and `PlaySummary` with struct literals, and that the
//! all-rejected wording follows the public rejection causes.

#![cfg(unix)]

use cerulion_cli_engine::bag_cmd::{PlaySummary, RejectedByCause, TopicPlayback};

fn topic(
    name: &str,
    rejected: u64,
    recorded_hash: u64,
    schema_mismatch: u64,
    decode_error: u64,
) -> TopicPlayback {
    TopicPlayback {
        topic: name.to_string(),
        injected: 0,
        rejected,
        failed: 0,
        recorded_hash: Some(recorded_hash),
        rejected_by_cause: RejectedByCause {
            schema_mismatch,
            decode_error,
        },
    }
}

fn summary(topics: Vec<TopicPlayback>) -> PlaySummary {
    PlaySummary {
        topics,
        passes: 1,
        refused: Vec::new(),
        elapsed: std::time::Duration::ZERO,
        max_slip_ns: 0,
        slipped_frames: 0,
        timeline_restarts: 0,
        catchup_channels: 0,
        scheduled_span_ns: 0,
        scheduled_advance_ns: 0,
    }
}

const DECODE: &str = "frames could not be decoded as Cerulion wire frames: too short for the header, an unparseable header, or total_size different from the frame length";

#[test]
fn topic_playback_can_be_built_with_a_struct_literal_outside_the_engine_crate() {
    let played = TopicPlayback {
        topic: "/literal".to_string(),
        injected: 2,
        rejected: 1,
        failed: 0,
        recorded_hash: Some(0),
        rejected_by_cause: RejectedByCause {
            schema_mismatch: 1,
            decode_error: 0,
        },
    };
    assert_eq!(played.topic, "/literal");
    assert_eq!((played.injected, played.rejected, played.failed), (2, 1, 0));
    assert_eq!(played.recorded_hash, Some(0));
    assert_eq!(played.rejected_by_cause.schema_mismatch, 1);
}

#[test]
fn all_rejected_wording_from_literals_names_each_cause() {
    // Hand oracle: each literal states its own cause counts.
    let hash_zero = summary(vec![topic("/quiet", 3, 0, 3, 0)]);
    assert_eq!(
        hash_zero.all_rejected_error().expect("all rejected"),
        "bag play published 0 frames and rejected 3 frame(s):\n  /quiet: 3 frame(s) rejected (the channel records schema hash 0, so no type was recorded for it, and the frames failed wire validation against hash 0)"
    );

    let mismatch = summary(vec![topic("/mismatch", 4, 0x1234_5678, 4, 0)]);
    assert_eq!(
        mismatch.all_rejected_error().expect("all rejected"),
        "bag play published 0 frames and rejected 4 frame(s):\n  /mismatch: 4 frame(s) rejected (frames failed wire validation against the channel's recorded schema hash)"
    );

    let decode = summary(vec![topic("/malformed", 2, 0, 0, 2)]);
    assert_eq!(
        decode.all_rejected_error().expect("all rejected"),
        format!(
            "bag play published 0 frames and rejected 2 frame(s):\n  /malformed: 2 frame(s) rejected ({DECODE})"
        )
    );

    let mixed = summary(vec![topic("/mixed", 3, 0, 1, 2)]);
    assert_eq!(
        mixed.all_rejected_error().expect("all rejected"),
        "bag play published 0 frames and rejected 3 frame(s):\n  /mixed: 3 frame(s) rejected (1 schema hash mismatch(es): the channel records schema hash 0, so no type was recorded for it, and they failed wire validation against hash 0; 2 could not be decoded as Cerulion wire frames: too short for the header, an unparseable header, or total_size different from the frame length)"
    );
}
