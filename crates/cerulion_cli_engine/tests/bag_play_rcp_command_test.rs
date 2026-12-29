// SPDX-License-Identifier: AGPL-3.0-only
//! Regression tests for refusing recorded RCP command channels during plain
//! `cerulion bag play`.
//!
//! Parallel-safe: per-test SHM roots and per-test topic names.

#![cfg(unix)]

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;

use cerulion_bag::legacy_fixture::{downgrade_bag_to_v1, restamp_bag_with_earlier_hash};
use cerulion_bag::{BagReader, BagWriter, BagWriterConfig, TopicSchema};
use cerulion_cli_engine::bag_cmd::{self, PlayOptions};
use cerulion_cli_engine::topic_cmd::STD_MSGS_STRING_SCHEMA_HASH;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::{MaxSliceLen, WireHeader};

const EARLIER_STRING_HASH: u64 = 0x1111_2222_3333_4444;

fn unique() -> u64 {
    static N: AtomicU64 = AtomicU64::new(0);
    (std::process::id() as u64) << 20 | N.fetch_add(1, Ordering::Relaxed)
}

fn manager(tag: &str) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("rcp_guard_{tag}_{}", unique()),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("init_for_test")
}

/// Build a `std_msgs/String` wire frame with optional padding before the string
/// offset and optional trailing bytes after the string.
fn string_frame_padded(
    hash: u64,
    seq: u32,
    ts_ns: u64,
    s: &str,
    pad_before: usize,
    pad_after: usize,
) -> Vec<u8> {
    let sbytes = s.as_bytes();
    let offset = 8 + pad_before;
    let payload_len = offset + sbytes.len() + pad_after;
    let total = WireHeader::SIZE + payload_len;
    let mut frame = vec![0u8; total];

    let mut header = WireHeader::new(hash, seq, ts_ns);
    header.total_size = total as u32;
    header.write_to_buf(&mut frame[..WireHeader::SIZE]);

    let payload = &mut frame[WireHeader::SIZE..];
    payload[0..4].copy_from_slice(&(offset as u32).to_le_bytes());
    payload[4..8].copy_from_slice(&(sbytes.len() as u32).to_le_bytes());
    payload[offset..offset + sbytes.len()].copy_from_slice(sbytes);
    frame
}

fn string_frame(seq: u32, ts_ns: u64, s: &str) -> Vec<u8> {
    string_frame_padded(STD_MSGS_STRING_SCHEMA_HASH, seq, ts_ns, s, 0, 0)
}

struct ChannelSpec<'a> {
    topic: &'a str,
    schema_name: &'a str,
    schema_hash: u64,
    frames: Vec<(u32, u64, Vec<u8>)>,
}

fn write_bag(dir: &Path, name: &str, channels: &[ChannelSpec<'_>]) -> PathBuf {
    let path = dir.join(name);
    let schemas: Vec<TopicSchema> = channels
        .iter()
        .map(|c| TopicSchema {
            topic: c.topic.to_string(),
            schema_name: c.schema_name.to_string(),
            schema_hash: c.schema_hash,
            wire_fixed_size: 0,
        })
        .collect();
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &schemas).expect("create");
    w.write_chunk(|scope| {
        for c in channels {
            for (seq, ts, bytes) in &c.frames {
                scope.write_message(c.topic, *seq, *ts, *ts, &[&bytes[..]])?;
            }
        }
        Ok(())
    })
    .expect("chunk");
    w.finalize().expect("finalize");
    path
}

fn collect_frames(
    sub: &cerulion_core::transport::subscriber::CerulionSubscriber,
    want: usize,
) -> Vec<Vec<u8>> {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
    let mut out = Vec::new();
    while out.len() < want && std::time::Instant::now() < deadline {
        if !sub
            .try_receive_one(|msg| out.push(msg.payload().to_vec()))
            .unwrap_or(false)
        {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }
    out
}

fn assert_rcp_refusal_text(text: &str) {
    assert!(
        text.contains("--resim all"),
        "refusal message must point to --resim all, got:\n{text}"
    );
    assert!(
        text.contains("RCP command"),
        "refusal message must explain it is an RCP command channel, got:\n{text}"
    );
    assert!(
        !text.contains("Stop the live producer"),
        "RCP command refusal must not tell the user to stop a live producer, got:\n{text}"
    );
}

#[test]
fn plain_play_refuses_every_rcp2_command_and_rcp1_call_envelope() {
    let cases: [(&str, &str); 11] = [
        (
            "rcp2_move_joints",
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"shoulder_pan":{"position":0.5,"speed":1.0}},"stop_generation":0}}"#,
        ),
        (
            "rcp2_hold",
            r#"{"call_id":2,"tool":"hold","args":{"stop_generation":1}}"#,
        ),
        (
            "rcp2_estop",
            r#"{"call_id":3,"tool":"estop","args":{"reason":"operator","stop_generation":1}}"#,
        ),
        (
            "rcp2_estop_clear",
            r#"{"call_id":4,"tool":"estop_clear","args":{"reason":"resume","stop_generation":1}}"#,
        ),
        (
            "unknown_future_tool",
            r#"{"call_id":5,"tool":"gripper.open","args":{"width":0.04}}"#,
        ),
        (
            "rcp1_arm_step",
            r#"{"call_id":6,"tool":"arm.step","args":{"q_target":[0.1,0.0,0.0,0.0,0.0,0.0],"gripper":0.5}}"#,
        ),
        (
            "rcp1_arm_reset",
            r#"{"call_id":7,"tool":"arm.reset","args":{"seed":42}}"#,
        ),
        (
            "rcp1_estop",
            r#"{"call_id":8,"tool":"estop","args":{"reason":"halt"}}"#,
        ),
        (
            "rcp1_estop_clear",
            r#"{"call_id":9,"tool":"estop_clear","args":{"reason":"resume"}}"#,
        ),
        (
            "rcp1_with_caller",
            r#"{"call_id":10,"tool":"arm.step","args":{"q_target":[0,0,0,0,0,0],"gripper":0},"caller":{"device":"desk-1"}}"#,
        ),
        (
            "rcp1_missing_call_id",
            r#"{"tool":"arm.reset","args":{"seed":7}}"#,
        ),
    ];

    let tmp = tempfile::tempdir().expect("tempdir");
    let mgr = manager("envelopes");

    for (label, json) in cases {
        let topic = format!("/custom/{label}/cmd_{}", unique());
        let sub = mgr.create_subscriber(&topic).expect("subscriber");
        let bag = write_bag(
            tmp.path(),
            &format!("{label}.mcap"),
            &[ChannelSpec {
                topic: &topic,
                schema_name: "std_msgs/String",
                schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
                frames: vec![(1, 1_000_000, string_frame(1, 1_000_000, json))],
            }],
        );
        let mut banner = Vec::new();
        let err = bag_cmd::bag_play_with_manager(
            &mgr,
            &bag,
            PlayOptions::default(),
            Arc::new(AtomicBool::new(true)),
            &mut banner,
        )
        .expect_err(&format!("{label}: plain bag play must refuse RCP command"));
        assert_rcp_refusal_text(&err.to_string());
        let mut got = Vec::new();
        while sub
            .try_receive_one(|msg| got.push(msg.payload().to_vec()))
            .unwrap_or(false)
        {}
        assert!(
            got.is_empty(),
            "{label}: no frame may be published on a refused command channel"
        );
    }
}

#[test]
fn plain_play_refuses_without_subscriber_and_ahead_of_occupancy_check() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let mgr = manager("no_sub_and_occupied");
    let cmd_json =
        r#"{"call_id":1,"tool":"estop_clear","args":{"reason":"resume","stop_generation":1}}"#;

    // Case 1: no subscriber attached at all.
    let topic_a = format!("/custom/no_sub_{}", unique());
    let bag_a = write_bag(
        tmp.path(),
        "no_sub.mcap",
        &[ChannelSpec {
            topic: &topic_a,
            schema_name: "std_msgs/String",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames: vec![(1, 1_000_000, string_frame(1, 1_000_000, cmd_json))],
        }],
    );
    let mut banner = Vec::new();
    let err = bag_cmd::bag_play_with_manager(
        &mgr,
        &bag_a,
        PlayOptions::default(),
        Arc::new(AtomicBool::new(true)),
        &mut banner,
    )
    .expect_err("must refuse even with no subscriber");
    assert_rcp_refusal_text(&err.to_string());

    // Case 2: a live publisher already holds the topic. Refusal must name the
    // RCP command guard, not the occupancy check.
    let topic_b = format!("/custom/occupied_{}", unique());
    let _live_pub = mgr
        .create_ingress_injector(
            &topic_b,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(512),
        )
        .expect("live publisher");
    let bag_b = write_bag(
        tmp.path(),
        "occupied.mcap",
        &[ChannelSpec {
            topic: &topic_b,
            schema_name: "std_msgs/String",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames: vec![(1, 1_000_000, string_frame(1, 1_000_000, cmd_json))],
        }],
    );
    let mut banner_b = Vec::new();
    let err_b = bag_cmd::bag_play_with_manager(
        &mgr,
        &bag_b,
        PlayOptions::default(),
        Arc::new(AtomicBool::new(true)),
        &mut banner_b,
    )
    .expect_err("must refuse occupied command channel");
    assert_rcp_refusal_text(&err_b.to_string());
}

#[test]
fn two_command_channels_and_mixed_channel_refused_while_other_channels_play() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let mgr = manager("multi");
    let u = unique();
    let cmd1 = format!("/arm_a/cmd_{u}");
    let cmd2 = format!("/arm_b/cmd_{u}");
    let other = format!("/arm_a/obs_{u}");

    let sub1 = mgr.create_subscriber(&cmd1).expect("sub1");
    let sub2 = mgr.create_subscriber(&cmd2).expect("sub2");
    let sub_other = mgr.create_subscriber(&other).expect("sub_other");

    // cmd1 has harmless frames before and after a single command frame in the middle.
    let bag = write_bag(
        tmp.path(),
        "mixed.mcap",
        &[
            ChannelSpec {
                topic: &cmd1,
                schema_name: "std_msgs/String",
                schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
                frames: vec![
                    (1, 1_000_000, string_frame(1, 1_000_000, "harmless before")),
                    (
                        2,
                        2_000_000,
                        string_frame(
                            2,
                            2_000_000,
                            r#"{"call_id":2,"tool":"hold","args":{"stop_generation":0}}"#,
                        ),
                    ),
                    (3, 3_000_000, string_frame(3, 3_000_000, "harmless after")),
                ],
            },
            ChannelSpec {
                topic: &cmd2,
                schema_name: "std_msgs/String",
                schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
                frames: vec![(
                    1,
                    1_000_000,
                    string_frame(1, 1_000_000, r#"{"tool":"arm.reset","args":{"seed":1}}"#),
                )],
            },
            ChannelSpec {
                topic: &other,
                schema_name: "std_msgs/String",
                schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
                frames: vec![
                    (
                        1,
                        1_000_000,
                        string_frame(1, 1_000_000, r#"{"seq":1,"motion":"holding"}"#),
                    ),
                    (
                        2,
                        2_000_000,
                        string_frame(2, 2_000_000, r#"{"seq":2,"motion":"holding"}"#),
                    ),
                ],
            },
        ],
    );

    let running = Arc::new(AtomicBool::new(true));
    let mgr_play = Arc::clone(&mgr);
    let bag_play_path = bag.clone();
    let flag = Arc::clone(&running);
    let handle = std::thread::spawn(move || {
        let mut banner = Vec::new();
        let res = bag_cmd::bag_play_with_manager(
            &mgr_play,
            &bag_play_path,
            PlayOptions {
                repeat: true,
                ..PlayOptions::default()
            },
            flag,
            &mut banner,
        );
        (res, banner)
    });
    let received_other = collect_frames(&sub_other, 2);
    running.store(false, Ordering::Relaxed);
    let (res, banner) = handle.join().expect("player thread");
    let summary = res.expect("other channel should still play");
    let banner_text = String::from_utf8(banner).expect("utf8");

    assert!(
        banner_text.contains("REFUSED (not played):"),
        "{banner_text}"
    );
    assert!(banner_text.contains(&cmd1), "{banner_text}");
    assert!(banner_text.contains(&cmd2), "{banner_text}");
    assert_rcp_refusal_text(&banner_text);

    let mut got1 = Vec::new();
    while sub1
        .try_receive_one(|msg| got1.push(msg.payload().to_vec()))
        .unwrap_or(false)
    {}
    let mut got2 = Vec::new();
    while sub2
        .try_receive_one(|msg| got2.push(msg.payload().to_vec()))
        .unwrap_or(false)
    {}
    assert!(got1.is_empty(), "cmd1 must deliver 0 frames");
    assert!(got2.is_empty(), "cmd2 must deliver 0 frames");
    assert!(
        received_other.len() >= 2,
        "other channel must still deliver"
    );
    assert_eq!(summary.topics.len(), 1);
    assert_eq!(summary.topics[0].topic, other);
    assert!(summary.topics[0].injected >= 2);

    // Selecting only a command channel via --topics must error with nothing to play.
    let mut banner_topics = Vec::new();
    let err = bag_cmd::bag_play_with_manager(
        &mgr,
        &bag,
        PlayOptions {
            topics: vec![cmd1.clone()],
            ..PlayOptions::default()
        },
        Arc::new(AtomicBool::new(true)),
        &mut banner_topics,
    )
    .expect_err("--topics on command channel must fail");
    assert_rcp_refusal_text(&err.to_string());
    assert!(!sub1.try_receive_one(|_| {}).unwrap_or(false));

    // A --start-offset that excludes the command frame (frame 2 at 2ms, offset 2.5ms)
    // must still refuse the whole channel.
    let mut banner_offset = Vec::new();
    let err_offset = bag_cmd::bag_play_with_manager(
        &mgr,
        &bag,
        PlayOptions {
            topics: vec![cmd1.clone()],
            start_offset_ns: Some(2_500_000),
            ..PlayOptions::default()
        },
        Arc::new(AtomicBool::new(true)),
        &mut banner_offset,
    )
    .expect_err("--start-offset past the command frame must still refuse");
    assert_rcp_refusal_text(&err_offset.to_string());
    assert!(!sub1.try_receive_one(|_| {}).unwrap_or(false));
}

#[test]
fn evasion_cases_attach_earlier_hash_and_legacy_v1_are_refused() {
    let deep_open = "[".repeat(160);
    let deep_close = "]".repeat(160);
    let deep_json = format!(r#"{{"tool":"move_joints","args":{deep_open}1{deep_close}}}"#);

    let evasion_cases: Vec<(&str, String)> = vec![
        (
            "reordered_keys",
            r#"{"args":{"stop_generation":0},"tool":"hold","call_id":1}"#.to_string(),
        ),
        (
            "whitespace_and_newlines",
            " \n\t { \r\n \"tool\" \t : \n \"move_joints\" , \"args\" : { } } \n ".to_string(),
        ),
        (
            "unknown_extra_keys",
            r#"{"extra":true,"caller":{"id":1},"tool":"estop_clear","args":{"reason":"ok"}}"#
                .to_string(),
        ),
        (
            "duplicate_keys",
            r#"{"tool":"a","tool":"estop_clear","args":{},"args":{"reason":"ok"}}"#.to_string(),
        ),
        (
            "escaped_tool_and_args_keys",
            r#"{"\u0074ool":"move_joints","\u0061rgs":{"stop_generation":0}}"#.to_string(),
        ),
        (
            "fully_escaped_keys",
            r#"{"\u0074\u006f\u006f\u006c":"estop","\u0061\u0072\u0067\u0073":{}}"#.to_string(),
        ),
        (
            "null_and_numeric_values",
            r#"{"tool":null,"args":42}"#.to_string(),
        ),
        (
            "out_of_range_number",
            r#"{"tool":"move_joints","args":{"big":1e999999}}"#.to_string(),
        ),
        (
            "lone_surrogate_in_value",
            r#"{"tool":"move_joints","args":{"s":"\uD800"}}"#.to_string(),
        ),
        ("deep_nesting", deep_json),
    ];

    let tmp = tempfile::tempdir().expect("tempdir");
    let mgr = manager("evasion");

    for (label, json) in &evasion_cases {
        let topic = format!("/evade/{label}_{}", unique());
        let bag = write_bag(
            tmp.path(),
            &format!("evade_{label}.mcap"),
            &[ChannelSpec {
                topic: &topic,
                schema_name: "std_msgs/String",
                schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
                frames: vec![(1, 1_000_000, string_frame(1, 1_000_000, json))],
            }],
        );
        let mut banner = Vec::new();
        let err = bag_cmd::bag_play_with_manager(
            &mgr,
            &bag,
            PlayOptions::default(),
            Arc::new(AtomicBool::new(true)),
            &mut banner,
        )
        .expect_err(&format!("{label}: must be refused"));
        assert_rcp_refusal_text(&err.to_string());
    }

    // Padded std_msgs/String payload (padding before offset and trailing bytes).
    let padded_topic = format!("/evade/padded_{}", unique());
    let padded_bag = write_bag(
        tmp.path(),
        "padded.mcap",
        &[ChannelSpec {
            topic: &padded_topic,
            schema_name: "std_msgs/String",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames: vec![(
                1,
                1_000_000,
                string_frame_padded(
                    STD_MSGS_STRING_SCHEMA_HASH,
                    1,
                    1_000_000,
                    r#"{"tool":"estop_clear","args":{"reason":"ok","stop_generation":1}}"#,
                    16,
                    24,
                ),
            )],
        }],
    );
    let mut banner = Vec::new();
    let err = bag_cmd::bag_play_with_manager(
        &mgr,
        &padded_bag,
        PlayOptions::default(),
        Arc::new(AtomicBool::new(true)),
        &mut banner,
    )
    .expect_err("padded std_msgs/String command frame must be refused");
    assert_rcp_refusal_text(&err.to_string());

    // Attach-mode ("unknown") schema name.
    let attach_topic = format!("/evade/attach_{}", unique());
    let attach_bag = write_bag(
        tmp.path(),
        "attach.mcap",
        &[ChannelSpec {
            topic: &attach_topic,
            schema_name: "unknown",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames: vec![(
                1,
                1_000_000,
                string_frame(
                    1,
                    1_000_000,
                    r#"{"call_id":1,"tool":"move_joints","args":{"stop_generation":0}}"#,
                ),
            )],
        }],
    );
    let mut banner = Vec::new();
    let err = bag_cmd::bag_play_with_manager(
        &mgr,
        &attach_bag,
        PlayOptions::default(),
        Arc::new(AtomicBool::new(true)),
        &mut banner,
    )
    .expect_err("attach-mode unknown schema channel must be refused");
    assert_rcp_refusal_text(&err.to_string());

    // Earlier hash recipe channel.
    let earlier_topic = format!("/evade/earlier_{}", unique());
    let earlier_src = write_bag(
        tmp.path(),
        "earlier_src.mcap",
        &[ChannelSpec {
            topic: &earlier_topic,
            schema_name: "std_msgs/String",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames: vec![(
                1,
                1_000_000,
                string_frame(
                    1,
                    1_000_000,
                    r#"{"call_id":1,"tool":"hold","args":{"stop_generation":0}}"#,
                ),
            )],
        }],
    );
    let earlier_bag = tmp.path().join("earlier.mcap");
    let mut remap = BTreeMap::new();
    remap.insert(earlier_topic.clone(), EARLIER_STRING_HASH);
    let earlier_bytes =
        restamp_bag_with_earlier_hash(&std::fs::read(&earlier_src).expect("read"), &remap);
    std::fs::write(&earlier_bag, earlier_bytes).expect("write earlier");
    let mut banner = Vec::new();
    let err = bag_cmd::bag_play_with_manager(
        &mgr,
        &earlier_bag,
        PlayOptions::default(),
        Arc::new(AtomicBool::new(true)),
        &mut banner,
    )
    .expect_err("earlier-hash command channel must be refused");
    assert_rcp_refusal_text(&err.to_string());

    // Legacy 32-byte-header (v1) channel.
    let v1_topic = format!("/evade/v1_{}", unique());
    let v1_src = write_bag(
        tmp.path(),
        "v1_src.mcap",
        &[ChannelSpec {
            topic: &v1_topic,
            schema_name: "std_msgs/String",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames: vec![(
                1,
                1_000_000,
                string_frame(
                    1,
                    1_000_000,
                    r#"{"call_id":1,"tool":"estop_clear","args":{"reason":"ok","stop_generation":1}}"#,
                ),
            )],
        }],
    );
    let v1_bag = tmp.path().join("v1.mcap");
    let v1_bytes = downgrade_bag_to_v1(&std::fs::read(&v1_src).expect("read"));
    std::fs::write(&v1_bag, v1_bytes).expect("write v1");
    let mut banner = Vec::new();
    let err = bag_cmd::bag_play_with_manager(
        &mgr,
        &v1_bag,
        PlayOptions::default(),
        Arc::new(AtomicBool::new(true)),
        &mut banner,
    )
    .expect_err("legacy v1 command channel must be refused");
    assert_rcp_refusal_text(&err.to_string());
}

#[test]
fn negative_cases_keep_delivering() {
    let payloads: [&str; 10] = [
        "hello plain text",
        r#"{"status":"ok","count":3}"#,
        r#"[1,2,3]"#,
        r#""just a json string""#,
        r#"{"tool":"move_joints","args":{"#,
        r#"{"tool":"move_joints","args":{},"#,
        r#"{"tool":"move_joints","args":{}} trailing"#,
        r#"{"call_id":1,"tool":"arm.step","ok":true,"error":null,"state":{"estopped":false}}"#,
        r#"{"call_id":3,"outcome":"completed","observation_seq":214,"stop":{"latched":false,"generation":1,"motion":"stopped"}}"#,
        r#"{"nested":{"tool":"move_joints","args":{"stop_generation":0}},"seq":5,"stamp_ns":1000,"motion":"holding","stop":{"latched":false,"generation":0},"joints":{}}"#,
    ];

    let tmp = tempfile::tempdir().expect("tempdir");
    let mgr = manager("negatives");
    let topic = format!("/safe/strings_{}", unique());
    let sub = mgr.create_subscriber(&topic).expect("sub");

    let frames: Vec<(u32, u64, Vec<u8>)> = payloads
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let seq = (i + 1) as u32;
            let ts = (i as u64 + 1) * 1_000_000;
            (seq, ts, string_frame(seq, ts, s))
        })
        .collect();
    let bag = write_bag(
        tmp.path(),
        "negatives.mcap",
        &[ChannelSpec {
            topic: &topic,
            schema_name: "std_msgs/String",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames,
        }],
    );

    let running = Arc::new(AtomicBool::new(true));
    let mgr_play = Arc::clone(&mgr);
    let bag_play_path = bag.clone();
    let flag = Arc::clone(&running);
    let handle = std::thread::spawn(move || {
        let mut banner = Vec::new();
        bag_cmd::bag_play_with_manager(
            &mgr_play,
            &bag_play_path,
            PlayOptions {
                repeat: true,
                ..PlayOptions::default()
            },
            flag,
            &mut banner,
        )
    });

    let received = collect_frames(&sub, payloads.len());
    running.store(false, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("player thread")
        .expect("negative cases must play");

    assert!(
        received.len() >= payloads.len(),
        "every non-command frame must be delivered, got {}",
        received.len()
    );
    assert_eq!(summary.topics.len(), 1);
    assert!(summary.topics[0].injected >= payloads.len() as u64);
}

#[test]
fn bag_info_on_command_bag_succeeds_unchanged() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let topic = "/so101/rcp/command";
    let bag = write_bag(
        tmp.path(),
        "cmd_info.mcap",
        &[ChannelSpec {
            topic,
            schema_name: "std_msgs/String",
            schema_hash: STD_MSGS_STRING_SCHEMA_HASH,
            frames: vec![(
                1,
                1_000_000,
                string_frame(
                    1,
                    1_000_000,
                    r#"{"call_id":1,"tool":"move_joints","args":{"stop_generation":0}}"#,
                ),
            )],
        }],
    );
    let reader = BagReader::open(&bag).expect("open");
    let scan = bag_cmd::scan_bag(&reader, &bag).expect("scan_bag must succeed on command bag");
    assert_eq!(scan.channels.len(), 1);
    assert_eq!(scan.channels[0].topic, topic);
    assert_eq!(scan.channels[0].frames, 1);

    let walker = cerulion_cli_engine::topic_cmd::local_walker_from_workspace(None);
    let rendered = bag_cmd::render_scan(&scan, &bag, &walker, None);
    assert!(rendered.contains(topic), "{rendered}");
    assert!(
        !rendered.contains("REFUSED"),
        "bag info output must not change for command bags:\n{rendered}"
    );
}
