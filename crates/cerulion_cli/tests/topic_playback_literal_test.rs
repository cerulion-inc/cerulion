//! Compile-level check that code outside `cerulion_cli_engine` can build
//! `TopicPlayback` with a struct literal listing its four public fields.

use cerulion_cli_engine::bag_cmd::{PlaySummary, TopicPlayback};

#[test]
fn topic_playback_can_be_built_with_a_struct_literal_outside_the_engine_crate() {
    let topic = TopicPlayback {
        topic: "/literal".to_string(),
        injected: 2,
        rejected: 1,
        failed: 0,
    };
    assert_eq!(topic.topic, "/literal");
    assert_eq!((topic.injected, topic.rejected, topic.failed), (2, 1, 0));
}

#[test]
fn play_summary_built_outside_the_engine_crate_keeps_the_recorded_hash_wording() {
    let summary = PlaySummary {
        topics: vec![TopicPlayback {
            topic: "/literal".to_string(),
            injected: 0,
            rejected: 1,
            failed: 0,
        }],
        passes: 1,
        refused: Vec::new(),
        elapsed: std::time::Duration::ZERO,
        max_slip_ns: 0,
        slipped_frames: 0,
        timeline_restarts: 0,
        catchup_channels: 0,
        scheduled_span_ns: 0,
        scheduled_advance_ns: 0,
    };
    let err = summary
        .all_rejected_error()
        .expect("0 published, 1 rejected");
    assert_eq!(
        err,
        "bag play published 0 frames and rejected 1 frame(s):\n  /literal: 1 frame(s) rejected (frames failed wire validation against the channel's recorded schema hash)"
    );
}
