// SPDX-License-Identifier: AGPL-3.0-only
//! A bag recorded with the earlier schema hash (hash recipe 3) reads back with
//! the current hash in every frame of a channel the installed `HashRemap`
//! names, through the frame walk and through the message streams, and only
//! there. The bag is written by the upstream `mcap` crate's writer with
//! hand-written descriptor and frame bytes. Every hash below is a wire
//! capture: the recipe 3 values were read off a stock ROS 2 publisher before
//! recipe 4 and the recipe 4 values off one after it (the table in
//! `crates/native_ros2_messages/tests/schema_hash_pin_test.rs`), and every
//! expectation is a hand-written byte vector.

use cerulion_bag::legacy_fixture::{downgrade_bag_to_v1, restamp_bag_with_earlier_hash};
use cerulion_bag::{
    BagError, BagReader, BagWriter, BagWriterConfig, HashRemap, TopicSchema, DESCRIPTOR_LEN,
};
use std::collections::BTreeMap;

/// `geometry_msgs/PoseStamped` on the wire, recipe 3 then recipe 4.
const POSE_STAMPED_R3: u64 = 0x7bae_8da2_598b_0993;
const POSE_STAMPED_R4: u64 = 0x3fc2_d60f_d831_0b34;
/// `sensor_msgs/Imu` on the wire, recipe 3 then recipe 4.
const IMU_R3: u64 = 0xa993_49e4_f040_ba93;
const IMU_R4: u64 = 0x9601_8018_53cd_9e4a;
/// `geometry_msgs/Pose` on the wire: fixed only, the same under both recipes.
const POSE: u64 = 0x8db0_61f3_f9ba_ff7d;

/// A version 2 descriptor (20 bytes), written by hand.
fn descriptor(recipe: u32, hash: u64, fixed_size: u32) -> Vec<u8> {
    let mut d = vec![0x02, 0x00];
    d.extend_from_slice(&recipe.to_le_bytes());
    d.extend_from_slice(&hash.to_le_bytes());
    d.extend_from_slice(&fixed_size.to_le_bytes());
    d.extend_from_slice(&[0x02, 0x00]);
    assert_eq!(d.len(), DESCRIPTOR_LEN);
    d
}

/// A 64-byte frame in the 40-byte layout carrying `hash`: an 8-byte body of
/// `seq` repeated, then 16 bytes of `seq + 1`.
fn frame(hash: u64, seq: u8) -> Vec<u8> {
    let mut f = Vec::new();
    f.extend_from_slice(&hash.to_le_bytes());
    f.extend_from_slice(&[64, 0, 0, 0]); // total_size
    f.extend_from_slice(&[64, 0, 0, 0]); // offset_table_offset
    f.extend_from_slice(&[0, 0, 0, 0]); // offset_table_count
    f.extend_from_slice(&[seq, 0, 0, 0]); // sequence
    f.extend_from_slice(&[0xE8, 0x03, 0, 0, 0, 0, 0, 0]); // timestamp_ns = 1000
    f.extend_from_slice(&[0; 8]); // step_tag: untagged
    f.extend_from_slice(&[seq; 8]);
    f.extend_from_slice(&[seq + 1; 16]);
    assert_eq!(f.len(), 64);
    f
}

/// What the recorded frame `frame(recorded, seq)` reads back as once its hash
/// is `current`: the same bytes, the first 8 replaced.
fn remapped(current: u64, seq: u8) -> Vec<u8> {
    frame(current, seq)
}

/// A 40-byte reserved payload that is NOT a wire frame and starts with the
/// bytes of `POSE_STAMPED_R3`, so a remap that touched it would show.
fn trace_payload() -> Vec<u8> {
    let mut p = POSE_STAMPED_R3.to_le_bytes().to_vec();
    p.extend_from_slice(&[0xEE; 32]);
    p
}

struct Spec {
    topic: &'static str,
    schema: &'static str,
    recipe: u32,
    hash: u64,
    frames: Vec<Vec<u8>>,
}

fn bag(specs: &[Spec]) -> Vec<u8> {
    let mut buf = std::io::Cursor::new(Vec::new());
    {
        let mut w = mcap::WriteOptions::new()
            .compression(None)
            .create(&mut buf)
            .unwrap();
        let mut ids = Vec::new();
        for s in specs {
            let schema = w
                .add_schema(s.schema, "cerulion", &descriptor(s.recipe, s.hash, 24))
                .unwrap();
            ids.push(
                w.add_channel(schema, s.topic, "cerulion", &Default::default())
                    .unwrap(),
            );
        }
        let trace_schema = w
            .add_schema("cerulion.SchedulerTrace", "cerulion", &descriptor(4, 0, 40))
            .unwrap();
        let trace = w
            .add_channel(
                trace_schema,
                "__cerulion/scheduler_trace",
                "cerulion",
                &Default::default(),
            )
            .unwrap();
        let mut log = 10u64;
        let longest = specs.iter().map(|s| s.frames.len()).max().unwrap_or(0);
        for i in 0..longest {
            for (s, id) in specs.iter().zip(&ids) {
                if let Some(f) = s.frames.get(i) {
                    w.write_to_known_channel(
                        &mcap::records::MessageHeader {
                            channel_id: *id,
                            sequence: i as u32,
                            log_time: log,
                            publish_time: log,
                        },
                        f,
                    )
                    .unwrap();
                    log += 1;
                }
            }
            if i == 0 {
                w.write_to_known_channel(
                    &mcap::records::MessageHeader {
                        channel_id: trace,
                        sequence: 0,
                        log_time: 10,
                        publish_time: 10,
                    },
                    &trace_payload(),
                )
                .unwrap();
            }
        }
        w.finish().unwrap();
    }
    buf.into_inner()
}

fn pose_stamped_spec(recipe: u32, hash: u64, frames: Vec<Vec<u8>>) -> Spec {
    Spec {
        topic: "/pose",
        schema: "geometry_msgs/PoseStamped",
        recipe,
        hash,
        frames,
    }
}

fn table() -> HashRemap {
    let mut t = HashRemap::new();
    t.insert(POSE_STAMPED_R3, POSE_STAMPED_R4);
    t.insert(IMU_R3, IMU_R4);
    t.insert(POSE, POSE);
    t
}

/// Every user frame of the walk, as `(topic, bytes)`, in file order.
fn walked(r: &BagReader) -> Vec<(String, Vec<u8>)> {
    let mut walk = r.user_frames().unwrap();
    let mut out = Vec::new();
    while let Some((id, span)) = walk.next_user_frame().unwrap() {
        out.push((walk.topic(id).to_string(), r.frame(&span).to_vec()));
    }
    out
}

fn streamed(r: &BagReader) -> Vec<(String, Vec<u8>)> {
    r.messages()
        .unwrap()
        .map(|m| m.unwrap())
        .filter(|m| !m.topic.starts_with("__cerulion/"))
        .map(|m| (m.topic, m.data))
        .collect()
}

fn three() -> Vec<Vec<u8>> {
    vec![
        frame(POSE_STAMPED_R3, 1),
        frame(POSE_STAMPED_R3, 2),
        frame(POSE_STAMPED_R3, 3),
    ]
}

#[test]
fn the_walk_and_the_stream_serve_the_current_hash_for_an_earlier_hash_channel() {
    let want: Vec<(String, Vec<u8>)> = (1..=3)
        .map(|s| ("/pose".to_string(), remapped(POSE_STAMPED_R4, s)))
        .collect();
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]));
    r.install_hash_remap(table()).unwrap();
    assert_eq!(walked(&r), want);
    assert_eq!(streamed(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 0);
}

#[test]
fn without_a_remap_the_frames_are_served_as_recorded_from_the_map() {
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]));
    let want: Vec<(String, Vec<u8>)> = three().into_iter().map(|f| ("/pose".into(), f)).collect();
    assert_eq!(walked(&r), want);
    assert_eq!(streamed(&r), want);
    let mut walk = r.user_frames().unwrap();
    let (_, span) = walk.next_user_frame().unwrap().unwrap();
    assert!(span.offset < r.bytes().len(), "served from the map");
}

#[test]
fn only_an_earlier_hash_channel_that_the_table_changes_is_rewritten() {
    let r = BagReader::from_bytes(bag(&[
        // Recorded with the current recipe under a hash the table names: untouched.
        Spec {
            topic: "/current",
            schema: "geometry_msgs/PoseStamped",
            recipe: 4,
            hash: POSE_STAMPED_R3,
            frames: vec![frame(POSE_STAMPED_R3, 4)],
        },
        // Earlier hash, the table maps it to itself: untouched.
        Spec {
            topic: "/pose_fixed",
            schema: "geometry_msgs/Pose",
            recipe: 3,
            hash: POSE,
            frames: vec![frame(POSE, 5)],
        },
        // Earlier hash the table does not hold: untouched.
        Spec {
            topic: "/unknown",
            schema: "acme/Thing",
            recipe: 3,
            hash: 0x1111_2222_3333_4444,
            frames: vec![frame(0x1111_2222_3333_4444, 6)],
        },
        // Earlier hash the table changes: rewritten.
        pose_stamped_spec(3, POSE_STAMPED_R3, vec![frame(POSE_STAMPED_R3, 7)]),
        Spec {
            topic: "/imu",
            schema: "sensor_msgs/Imu",
            recipe: 3,
            hash: IMU_R3,
            frames: vec![frame(IMU_R3, 8)],
        },
    ]));
    r.install_hash_remap(table()).unwrap();
    let want: BTreeMap<&str, Vec<u8>> = BTreeMap::from([
        ("/current", frame(POSE_STAMPED_R3, 4)),
        ("/pose_fixed", frame(POSE, 5)),
        ("/unknown", frame(0x1111_2222_3333_4444, 6)),
        ("/pose", frame(POSE_STAMPED_R4, 7)),
        ("/imu", frame(IMU_R4, 8)),
    ]);
    for served in [walked(&r), streamed(&r)] {
        assert_eq!(served.len(), want.len());
        for (topic, bytes) in served {
            assert_eq!(&bytes, &want[topic.as_str()], "{topic}");
        }
    }
    assert_eq!(r.hash_remap_miss_count(), 0);
}

#[test]
fn a_reserved_channel_is_never_rewritten() {
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]));
    r.install_hash_remap(table()).unwrap();
    let trace: Vec<Vec<u8>> = r
        .messages()
        .unwrap()
        .map(|m| m.unwrap())
        .filter(|m| m.topic == "__cerulion/scheduler_trace")
        .map(|m| m.data)
        .collect();
    assert_eq!(trace, vec![trace_payload()]);
}

#[test]
fn a_frame_that_does_not_carry_the_recorded_hash_passes_through_and_is_counted() {
    let mut frames = three();
    frames[1] = frame(0x0BAD_0BAD_0BAD_0BAD, 2);
    frames.push(vec![1, 2, 3, 4, 5]); // shorter than a hash
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, frames)]));
    r.install_hash_remap(table()).unwrap();
    let want = vec![
        ("/pose".to_string(), remapped(POSE_STAMPED_R4, 1)),
        ("/pose".to_string(), frame(0x0BAD_0BAD_0BAD_0BAD, 2)),
        ("/pose".to_string(), remapped(POSE_STAMPED_R4, 3)),
        ("/pose".to_string(), vec![1, 2, 3, 4, 5]),
    ];
    assert_eq!(walked(&r), want);
    // The arena counted the two once; each message stream counts them again.
    assert_eq!(r.hash_remap_miss_count(), 2);
    assert_eq!(streamed(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 4);
}

/// A channel whose hash the table keeps is served as recorded, and a frame on
/// it that carries another hash is counted like any other miss.
#[test]
fn a_stray_frame_on_a_kept_hash_channel_is_counted_and_the_others_are_served_as_recorded() {
    let stray = frame(0x0BAD_0BAD_0BAD_0BAD, 2);
    let spec = || Spec {
        topic: "/pose_fixed",
        schema: "geometry_msgs/Pose",
        recipe: 3,
        hash: POSE,
        frames: vec![frame(POSE, 1), stray.clone(), frame(POSE, 3)],
    };
    let want: Vec<(String, Vec<u8>)> = [frame(POSE, 1), stray.clone(), frame(POSE, 3)]
        .into_iter()
        .map(|f| ("/pose_fixed".to_string(), f))
        .collect();

    let r = BagReader::from_bytes(bag(&[spec()]));
    r.install_hash_remap(table()).unwrap();
    assert_eq!(walked(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 1, "the arena counts it once");
    assert_eq!(streamed(&r), want);
    assert_eq!(
        r.hash_remap_miss_count(),
        2,
        "and each stream counts it again"
    );

    // Without the table nothing is checked.
    let plain = BagReader::from_bytes(bag(&[spec()]));
    assert_eq!(walked(&plain), want);
    assert_eq!(plain.hash_remap_miss_count(), 0);
}

#[test]
fn a_run_of_misses_closes_when_a_frame_is_rewritten_and_every_miss_is_counted() {
    let bad = |seq| frame(0x0BAD_0BAD_0BAD_0BAD, seq);
    let frames = vec![
        frame(POSE_STAMPED_R3, 1),
        bad(2),
        bad(3),
        frame(POSE_STAMPED_R3, 4),
        bad(5),
    ];
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, frames)]));
    r.install_hash_remap(table()).unwrap();
    let want = vec![
        ("/pose".to_string(), remapped(POSE_STAMPED_R4, 1)),
        ("/pose".to_string(), bad(2)),
        ("/pose".to_string(), bad(3)),
        ("/pose".to_string(), remapped(POSE_STAMPED_R4, 4)),
        ("/pose".to_string(), bad(5)),
    ];
    assert_eq!(walked(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 3);
}

#[test]
fn a_32_byte_header_recording_with_the_earlier_hash_is_upgraded_and_remapped_in_one_copy() {
    let r = BagReader::from_bytes(downgrade_bag_to_v1(&restamp_bag_with_earlier_hash(
        &current_bag_of_pose_frames(),
        &BTreeMap::from([("/pose".to_string(), POSE_STAMPED_R3)]),
    )));
    assert_eq!(r.legacy_wire_header_topics().unwrap(), vec!["/pose"]);
    r.install_hash_remap(table()).unwrap();
    let want: Vec<(String, Vec<u8>)> = (1..=3)
        .map(|s| ("/pose".to_string(), remapped(POSE_STAMPED_R4, s)))
        .collect();
    assert_eq!(walked(&r), want);
    assert_eq!(streamed(&r), want);
}

/// A current bag (hash recipe 4) of three untagged `/pose` frames, written by
/// the bag writer with its own hash, for the fixtures that restamp it.
fn current_bag_of_pose_frames() -> Vec<u8> {
    let dir = std::env::temp_dir().join(format!(
        "bag_hash_remap_test_{}_{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("current.mcap");
    let schemas = [TopicSchema {
        topic: "/pose".to_string(),
        schema_name: "geometry_msgs/PoseStamped".to_string(),
        schema_hash: POSE_STAMPED_R4,
        wire_fixed_size: 24,
    }];
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &schemas).unwrap();
    w.write_chunk(|scope| {
        for s in 1..=3u8 {
            scope.write_message(
                "/pose",
                u32::from(s),
                1_000,
                1_000,
                &[&frame(POSE_STAMPED_R4, s)[..]],
            )?;
        }
        Ok(())
    })
    .unwrap();
    w.finalize().unwrap();
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
    bytes
}

#[test]
fn the_restamp_fixture_writes_the_earlier_recipe_and_the_stated_hash() {
    let bytes = restamp_bag_with_earlier_hash(
        &current_bag_of_pose_frames(),
        &BTreeMap::from([("/pose".to_string(), POSE_STAMPED_R3)]),
    );
    let r = BagReader::from_bytes(bytes);
    let c = r.channels().unwrap().into_iter().next().unwrap();
    let d = c.descriptor.unwrap();
    assert_eq!((d.hash_recipe, d.schema_hash), (3, POSE_STAMPED_R3));
    let want: Vec<(String, Vec<u8>)> = three().into_iter().map(|f| ("/pose".into(), f)).collect();
    // The fixture changed bytes 0 to 8 only: the rest is the writer's frame.
    let got = walked(&r);
    for ((_, g), (_, w)) in got.iter().zip(&want) {
        assert_eq!(g[..8], w[..8]);
    }
    assert_eq!(
        got.iter().map(|(_, g)| g[8..].to_vec()).collect::<Vec<_>>(),
        want.iter()
            .map(|(_, w)| w[8..].to_vec())
            .collect::<Vec<_>>()
    );
}

#[test]
fn two_readers_over_one_bag_serve_identical_bytes() {
    let bytes = bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]);
    let serve = || {
        let r = BagReader::from_bytes(bytes.clone());
        r.install_hash_remap(table()).unwrap();
        (walked(&r), streamed(&r))
    };
    assert_eq!(serve(), serve());
}

#[test]
fn the_remap_is_refused_once_the_copy_is_built_and_when_installed_twice() {
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]));
    r.install_hash_remap(table()).unwrap();
    assert!(matches!(
        r.install_hash_remap(table()),
        Err(BagError::HashRemap { .. })
    ));
    let late = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]));
    let _ = walked(&late);
    match late.install_hash_remap(table()) {
        Err(BagError::HashRemap { reason }) => {
            assert!(reason.contains("already built"), "{reason}")
        }
        other => panic!("expected the late install refusal, got {other:?}"),
    }
    // The refused remap changed nothing: the frames are as recorded.
    assert_eq!(walked(&late)[0].1, frame(POSE_STAMPED_R3, 1));
}

#[test]
fn an_earlier_hash_bag_past_the_copy_limit_is_refused_without_naming_migrate() {
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]));
    r.install_hash_remap(table()).unwrap();
    // Three 64-byte frames are 192 bytes; allow 191.
    r.set_legacy_upgrade_cap_for_test(191);
    match r.user_frames() {
        Err(BagError::LegacyUpgrade { reason }) => {
            assert!(reason.contains("192 bytes"), "{reason}");
            assert!(reason.contains("earlier schema hash"), "{reason}");
            assert!(reason.contains("without `--resim`"), "{reason}");
            assert!(!reason.contains("migrate"), "{reason}");
        }
        Err(other) => panic!("expected the copy limit refusal, got {other}"),
        Ok(_) => panic!("expected the copy limit refusal, got a walk"),
    }
    // The streams hold no copy and have no limit.
    assert_eq!(streamed(&r).len(), 3);
    // At exactly the limit the walk is served.
    let r = BagReader::from_bytes(bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, three())]));
    r.install_hash_remap(table()).unwrap();
    r.set_legacy_upgrade_cap_for_test(192);
    assert!(r.user_frames().is_ok());
}

#[test]
fn a_32_byte_header_bag_past_the_copy_limit_names_migrate_only_when_migrate_takes_it() {
    let earlier = BagReader::from_bytes(downgrade_bag_to_v1(&restamp_bag_with_earlier_hash(
        &current_bag_of_pose_frames(),
        &BTreeMap::from([("/pose".to_string(), POSE_STAMPED_R3)]),
    )));
    earlier.set_legacy_upgrade_cap_for_test(1);
    match earlier.user_frames() {
        Err(BagError::LegacyUpgrade { reason }) => {
            assert!(!reason.contains("migrate"), "{reason}");
            assert!(reason.contains("release that recorded it"), "{reason}");
        }
        other => panic!("expected the copy limit refusal, got {:?}", other.err()),
    }
    let current = BagReader::from_bytes(downgrade_bag_to_v1(&current_bag_of_pose_frames()));
    current.set_legacy_upgrade_cap_for_test(1);
    match current.user_frames() {
        Err(BagError::LegacyUpgrade { reason }) => {
            assert!(reason.contains("cerulion bag migrate"), "{reason}")
        }
        other => panic!("expected the copy limit refusal, got {:?}", other.err()),
    }
}

/// A recipe 3 channel whose hash the table keeps is served from the map and
/// checked in place: it takes no copy, so a limit below the bag's size does
/// not refuse its walk, and its stray frame is still counted once.
#[test]
fn a_kept_hash_channel_is_checked_in_place_and_costs_no_copy() {
    let stray = frame(0x0BAD_0BAD_0BAD_0BAD, 2);
    let frames = || vec![frame(POSE, 1), stray.clone(), frame(POSE, 3)];
    let spec = || Spec {
        topic: "/pose_fixed",
        schema: "geometry_msgs/Pose",
        recipe: 3,
        hash: POSE,
        frames: frames(),
    };
    let want: Vec<(String, Vec<u8>)> = frames()
        .into_iter()
        .map(|f| ("/pose_fixed".to_string(), f))
        .collect();

    // Three 64-byte frames; a limit of 0 leaves room for no copy at all.
    let r = BagReader::from_bytes(bag(&[spec()]));
    r.install_hash_remap(table()).unwrap();
    r.set_legacy_upgrade_cap_for_test(0);
    assert_eq!(walked(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 1, "checked once, in place");
    assert_eq!(walked(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 1, "a second walk checks nothing");

    // Next to a channel the table changes, only the changed one is copied
    // and counted against the limit: 192 bytes, not 384.
    let mixed = || {
        BagReader::from_bytes(bag(&[
            spec(),
            pose_stamped_spec(3, POSE_STAMPED_R3, three()),
        ]))
    };
    let r = mixed();
    r.install_hash_remap(table()).unwrap();
    r.set_legacy_upgrade_cap_for_test(192);
    let got = walked(&r);
    assert_eq!(got.len(), 6);
    assert_eq!(r.hash_remap_miss_count(), 1);
    let r = mixed();
    r.install_hash_remap(table()).unwrap();
    r.set_legacy_upgrade_cap_for_test(191);
    match r.user_frames() {
        Err(BagError::LegacyUpgrade { reason }) => {
            assert!(reason.contains("192 bytes"), "{reason}");
            assert!(reason.contains("without `--resim`"), "{reason}");
        }
        other => panic!("expected the copy limit refusal, got {:?}", other.err()),
    }
    assert_eq!(
        r.hash_remap_miss_count(),
        0,
        "a refused build checks nothing, so a retry counts nothing twice"
    );
}

/// A version 1 (32-byte header) channel whose hash the table keeps is checked
/// during its header upgrade.
#[test]
fn a_32_byte_header_kept_hash_channel_is_still_checked_during_its_upgrade() {
    let cur = BagReader::from_bytes(downgrade_bag_to_v1(&restamp_bag_with_earlier_hash(
        &current_bag_of_pose_frames(),
        &BTreeMap::from([("/pose".to_string(), POSE_STAMPED_R3)]),
    )));
    let mut t = HashRemap::new();
    t.insert(POSE_STAMPED_R3, POSE_STAMPED_R3);
    cur.install_hash_remap(t).unwrap();
    let got = walked(&cur);
    assert_eq!(got.len(), 3);
    for (_, f) in &got {
        assert_eq!(f[..8], POSE_STAMPED_R3.to_le_bytes(), "the hash is kept");
        assert_eq!(f.len(), 64, "and the header is the current 40 bytes");
    }
    assert_eq!(cur.hash_remap_miss_count(), 0);
}

/// Build a finalized two-chunk uncompressed bag where the first chunk holds a
/// kept-hash channel with one stray frame and the second chunk holds an inner
/// record whose declared length runs past the chunk body (a torn chunk inside
/// a finalized file).
fn bag_with_torn_second_chunk_after_stray_frame() -> Vec<u8> {
    let stray = frame(0x0BAD_0BAD_0BAD_0BAD, 2);
    let mut buf = std::io::Cursor::new(Vec::new());
    {
        let mut w = mcap::WriteOptions::new()
            .compression(None)
            .use_chunks(true)
            .create(&mut buf)
            .unwrap();
        let schema = w
            .add_schema("geometry_msgs/Pose", "cerulion", &descriptor(3, POSE, 24))
            .unwrap();
        let cid = w
            .add_channel(schema, "/pose_fixed", "cerulion", &Default::default())
            .unwrap();
        // First chunk: good frame + stray frame.
        w.write_to_known_channel(
            &mcap::records::MessageHeader {
                channel_id: cid,
                sequence: 1,
                log_time: 10,
                publish_time: 10,
            },
            &frame(POSE, 1),
        )
        .unwrap();
        w.write_to_known_channel(
            &mcap::records::MessageHeader {
                channel_id: cid,
                sequence: 2,
                log_time: 20,
                publish_time: 20,
            },
            &stray,
        )
        .unwrap();
        w.flush().unwrap();

        // Second chunk: one frame whose inner record length we tear below.
        w.write_to_known_channel(
            &mcap::records::MessageHeader {
                channel_id: cid,
                sequence: 3,
                log_time: 30,
                publish_time: 30,
            },
            &frame(POSE, 3),
        )
        .unwrap();
        w.flush().unwrap();
        w.finish().unwrap();
    }
    let mut bytes = buf.into_inner();
    let summary = mcap::Summary::read(&bytes)
        .unwrap()
        .expect("finalized summary");
    assert_eq!(summary.chunk_indexes.len(), 2, "PRECONDITION: two chunks");
    let second = &summary.chunk_indexes[1];
    let chunk_start = second.chunk_start_offset as usize;
    // Top-level Chunk record: 1-byte opcode (0x06) + 8-byte record len +
    // Chunk header (8+8+8+4 + 4-byte compression_len + 0-byte compression + 8-byte records_len = 40 bytes).
    let records_start = chunk_start + 1 + 8 + 40;
    assert_eq!(
        bytes[records_start], 0x05,
        "PRECONDITION: the second chunk starts with a Message record"
    );
    // Inflate the inner Message record's length past the end of the second
    // chunk's body so FrameWalker fails with BagError::Malformed after reading
    // the first chunk.
    let torn_len = second.uncompressed_size + 64;
    bytes[records_start + 1..records_start + 9].copy_from_slice(&torn_len.to_le_bytes());
    bytes
}

/// A frame walk that fails on a torn chunk after seeing a stray frame must not
/// publish or double-count that miss across retries.
#[test]
fn a_torn_chunk_after_a_stray_frame_does_not_double_count_across_walks() {
    let r = BagReader::from_bytes(bag_with_torn_second_chunk_after_stray_frame());
    r.install_hash_remap(table()).unwrap();
    assert!(
        matches!(r.user_frames(), Err(BagError::Malformed { .. })),
        "first walk fails on the torn second chunk"
    );
    assert_eq!(
        r.hash_remap_miss_count(),
        0,
        "failed build publishes nothing"
    );
    assert!(
        matches!(r.user_frames(), Err(BagError::Malformed { .. })),
        "second walk fails on the same torn second chunk"
    );
    assert_eq!(
        r.hash_remap_miss_count(),
        0,
        "repeated failed walks never count misses"
    );
}

/// Two threads starting the first frame walk at the same moment must build and
/// count the miss only once, both for a kept-hash channel and for a
/// changed-hash channel.
#[test]
fn two_threads_starting_the_first_walk_together_count_a_miss_once() {
    use std::sync::{Arc, Barrier};

    let kept_frames: Vec<Vec<u8>> = std::iter::once(frame(0x0BAD_0BAD_0BAD_0BAD, 1))
        .chain((0..2000u32).map(|i| frame(POSE, (i % 250) as u8)))
        .collect();
    let changed_frames: Vec<Vec<u8>> = std::iter::once(frame(0x0BAD_0BAD_0BAD_0BAD, 1))
        .chain((0..2000u32).map(|i| frame(POSE_STAMPED_R3, (i % 250) as u8)))
        .collect();
    let cases = [
        (
            "kept-hash",
            bag(&[Spec {
                topic: "/pose_fixed",
                schema: "geometry_msgs/Pose",
                recipe: 3,
                hash: POSE,
                frames: kept_frames,
            }]),
        ),
        (
            "changed-hash",
            bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, changed_frames)]),
        ),
    ];

    for (label, bytes) in cases {
        for round in 0..10 {
            let r = Arc::new(BagReader::from_bytes(bytes.clone()));
            r.install_hash_remap(table()).unwrap();
            let barrier = Arc::new(Barrier::new(2));
            let handles: Vec<_> = (0..2)
                .map(|_| {
                    let r = Arc::clone(&r);
                    let barrier = Arc::clone(&barrier);
                    std::thread::spawn(move || {
                        barrier.wait();
                        let mut walk = r.user_frames().unwrap();
                        let mut count = 0usize;
                        while walk.next_user_frame().unwrap().is_some() {
                            count += 1;
                        }
                        assert_eq!(count, 2001);
                        assert_eq!(r.hash_remap_miss_count(), 1);
                    })
                })
                .collect();
            for h in handles {
                h.join().unwrap();
            }
            assert_eq!(
                r.hash_remap_miss_count(),
                1,
                "{label} round {round}: concurrent first walks must count the miss once"
            );
        }
    }
}

/// A hand-built 32-byte header frame carrying `hash`: 32-byte v1 header
/// (no step_tag) + 24-byte body = 56 bytes total.
fn v1_frame(hash: u64, seq: u8) -> Vec<u8> {
    let mut f = Vec::new();
    f.extend_from_slice(&hash.to_le_bytes()); // schema_hash
    f.extend_from_slice(&56u32.to_le_bytes()); // total_size
    f.extend_from_slice(&56u32.to_le_bytes()); // offset_table_offset
    f.extend_from_slice(&0u32.to_le_bytes()); // offset_table_count
    f.extend_from_slice(&[seq, 0, 0, 0]); // sequence
    f.extend_from_slice(&1000u64.to_le_bytes()); // timestamp_ns
    f.extend_from_slice(&[seq; 8]);
    f.extend_from_slice(&[seq + 1; 16]);
    assert_eq!(f.len(), 56);
    f
}

/// A version 1 descriptor (18 bytes, no wire header version), written by hand.
fn v1_descriptor(recipe: u32, hash: u64, fixed_size: u32) -> Vec<u8> {
    let mut d = vec![0x01, 0x00];
    d.extend_from_slice(&recipe.to_le_bytes());
    d.extend_from_slice(&hash.to_le_bytes());
    d.extend_from_slice(&fixed_size.to_le_bytes());
    assert_eq!(d.len(), 18);
    d
}

/// A hand-built 32-byte header bag with one stray frame on a kept-hash channel:
/// good frames upgrade with the kept hash, the stray frame upgrades with its
/// own hash and is counted once on the walk and once on the stream.
#[test]
fn a_32_byte_header_kept_hash_channel_counts_a_stray_frame_during_its_upgrade() {
    let stray_hash = 0x0BAD_0BAD_0BAD_0BAD;
    let mut buf = std::io::Cursor::new(Vec::new());
    {
        let mut w = mcap::WriteOptions::new()
            .compression(None)
            .create(&mut buf)
            .unwrap();
        let schema = w
            .add_schema(
                "geometry_msgs/Pose",
                "cerulion",
                &v1_descriptor(3, POSE, 24),
            )
            .unwrap();
        let cid = w
            .add_channel(schema, "/pose_fixed", "cerulion", &Default::default())
            .unwrap();
        for (i, f) in [
            v1_frame(POSE, 1),
            v1_frame(stray_hash, 2),
            v1_frame(POSE, 3),
        ]
        .into_iter()
        .enumerate()
        {
            w.write_to_known_channel(
                &mcap::records::MessageHeader {
                    channel_id: cid,
                    sequence: i as u32,
                    log_time: 10 + i as u64,
                    publish_time: 10 + i as u64,
                },
                &f,
            )
            .unwrap();
        }
        w.finish().unwrap();
    }
    let r = BagReader::from_bytes(buf.into_inner());
    assert_eq!(r.legacy_wire_header_topics().unwrap(), vec!["/pose_fixed"]);
    r.install_hash_remap(table()).unwrap();
    let want = vec![
        ("/pose_fixed".to_string(), frame(POSE, 1)),
        ("/pose_fixed".to_string(), frame(stray_hash, 2)),
        ("/pose_fixed".to_string(), frame(POSE, 3)),
    ];
    assert_eq!(walked(&r), want);
    assert_eq!(
        r.hash_remap_miss_count(),
        1,
        "walk counts the stray frame once"
    );
    assert_eq!(walked(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 1, "second walk counts nothing");
    assert_eq!(streamed(&r), want);
    assert_eq!(r.hash_remap_miss_count(), 2, "stream counts it again");
}

static ORDERED_LOGS: std::sync::Mutex<Option<Vec<(std::thread::ThreadId, String)>>> =
    std::sync::Mutex::new(None);

/// Serializes tests that install the process-wide ordered log.
static ORDERED_LOG_TEST: std::sync::Mutex<()> = std::sync::Mutex::new(());

thread_local! {
    static CAPTURED_LOGS: std::cell::RefCell<Option<Vec<String>>> =
        const { std::cell::RefCell::new(None) };
}

/// Process-wide `tracing` subscriber that routes events to the calling thread's
/// capture buffer when one is active. Installing it as the global default once
/// keeps `tracing`'s callsite interest cache enabled even when other parallel
/// tests hit the same callsites first.
struct ThreadLocalSink;

impl tracing::Subscriber for ThreadLocalSink {
    fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
        true
    }
    fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::Id {
        tracing::Id::from_u64(1)
    }
    fn record(&self, _: &tracing::Id, _: &tracing::span::Record<'_>) {}
    fn record_follows_from(&self, _: &tracing::Id, _: &tracing::Id) {}
    fn event(&self, event: &tracing::Event<'_>) {
        let thread_local = CAPTURED_LOGS.with(|slot| slot.borrow().is_some());
        let global = ORDERED_LOGS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .is_some();
        if !thread_local && !global {
            return;
        }
        CAPTURED_LOGS.with(|slot| {
            let mut slot = slot.borrow_mut();
            let lines = slot.as_mut();
            #[derive(Default)]
            struct Msg {
                message: String,
                fields: Vec<String>,
            }
            impl Msg {
                fn push(&mut self, f: &tracing::field::Field, v: String) {
                    if f.name() == "message" {
                        self.message = v;
                    } else {
                        self.fields.push(format!("{}={v}", f.name()));
                    }
                }
            }
            impl tracing::field::Visit for Msg {
                fn record_debug(&mut self, f: &tracing::field::Field, v: &dyn std::fmt::Debug) {
                    self.push(f, format!("{v:?}"));
                }
                fn record_str(&mut self, f: &tracing::field::Field, v: &str) {
                    self.push(f, v.to_string());
                }
                fn record_u64(&mut self, f: &tracing::field::Field, v: u64) {
                    self.push(f, v.to_string());
                }
            }
            let mut msg = Msg::default();
            event.record(&mut msg);
            let line = format!(
                "{} {} | {}",
                event.metadata().level(),
                msg.message,
                msg.fields.join(" ")
            );
            if let Some(lines) = lines {
                lines.push(line.clone());
            }
            if global {
                if let Some(lines) = ORDERED_LOGS
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .as_mut()
                {
                    lines.push((std::thread::current().id(), line));
                }
            }
        });
    }
    fn enter(&self, _: &tracing::Id) {}
    fn exit(&self, _: &tracing::Id) {}
}

fn captured_warnings(f: impl FnOnce()) -> Vec<String> {
    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = tracing::subscriber::set_global_default(ThreadLocalSink);
    });
    tracing::callsite::rebuild_interest_cache();
    CAPTURED_LOGS.with(|slot| *slot.borrow_mut() = Some(Vec::new()));
    f();
    let lines = CAPTURED_LOGS.with(|slot| slot.borrow_mut().take().unwrap_or_default());
    lines
        .into_iter()
        .filter(|l| l.starts_with("WARN "))
        .collect()
}

/// The first frame walk must carry its hash-remap repeat-limiter state into
/// the reader so a later message stream does not re-warn as if the miss were
/// new.
#[test]
fn a_walk_carries_its_repeat_limiter_state_into_a_later_stream() {
    let stray = frame(0x0BAD_0BAD_0BAD_0BAD, 1);
    for (topic, schema, hash) in [
        ("/pose", "geometry_msgs/PoseStamped", POSE_STAMPED_R3),
        ("/pose_fixed", "geometry_msgs/Pose", POSE),
    ] {
        let r = BagReader::from_bytes(bag(&[Spec {
            topic,
            schema,
            recipe: 3,
            hash,
            frames: vec![stray.clone()],
        }]));
        r.install_hash_remap(table()).unwrap();

        let walk_warns = captured_warnings(|| {
            assert_eq!(walked(&r).len(), 1);
        });
        assert_eq!(
            walk_warns.len(),
            1,
            "{topic}: first walk logs one loud warning"
        );
        assert_eq!(r.hash_remap_miss_count(), 1);

        let stream_warns = captured_warnings(|| {
            assert_eq!(streamed(&r).len(), 1);
        });
        assert!(
            stream_warns.is_empty(),
            "{topic}: later stream must not repeat the warning; got {stream_warns:?}"
        );
        assert_eq!(r.hash_remap_miss_count(), 2);
    }
}

/// Every tracing event emitted by `f` on this thread, at any level.
fn captured_events(f: impl FnOnce()) -> Vec<String> {
    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = tracing::subscriber::set_global_default(ThreadLocalSink);
    });
    tracing::callsite::rebuild_interest_cache();
    CAPTURED_LOGS.with(|slot| *slot.borrow_mut() = Some(Vec::new()));
    f();
    CAPTURED_LOGS.with(|slot| slot.borrow_mut().take().unwrap_or_default())
}

/// The hash-check lines of `events`: the loud first miss of a regime, the
/// decade re-announcements, the suppressed repeats, and the recovery lines.
fn hash_check_events(events: Vec<String>) -> Vec<String> {
    events
        .into_iter()
        .filter(|l| {
            l.contains("carry the schema hash")
                || l.contains("carry the schema hash their channel recorded again")
        })
        .collect()
}

const STRAY_A: u64 = 0x0BAD_0BAD_0BAD_0BAD;
const STRAY_B: u64 = 0x0BAD_0BAD_0BAD_0BEE;

fn kept_spec(frames: Vec<Vec<u8>>) -> Spec {
    Spec {
        topic: "/pose_fixed",
        schema: "geometry_msgs/Pose",
        recipe: 3,
        hash: POSE,
        frames,
    }
}

/// Frames repeating (miss, miss, hit): every regime has two misses, so each
/// one opens with a loud warning, suppresses its second miss, and closes with
/// a recovery line. Nothing is deferred per frame, and the regimes stay separate.
#[test]
fn repeated_miss_miss_hit_cycles_keep_every_recovery_and_loud_warning() {
    const CYCLES: usize = 20_000;
    let mut frames = Vec::with_capacity(CYCLES * 3);
    for i in 0..CYCLES {
        let seq = (i % 200) as u8;
        frames.push(frame(STRAY_A, seq));
        frames.push(frame(STRAY_A, seq));
        frames.push(frame(POSE, seq));
    }
    let r = BagReader::from_bytes(bag(&[kept_spec(frames)]));
    r.install_hash_remap(table()).unwrap();
    let events = hash_check_events(captured_events(|| {
        assert_eq!(walked(&r).len(), CYCLES * 3);
    }));
    assert_eq!(r.hash_remap_miss_count(), (CYCLES * 2) as u64);
    let loud = events
        .iter()
        .filter(|l| l.starts_with("WARN") && !l.contains("still do not carry"))
        .count();
    let recovered = events.iter().filter(|l| l.starts_with("INFO")).count();
    assert_eq!(loud, CYCLES, "one loud warning per regime; got {events:#?}");
    // A regime whose second miss lands on a decade (10, 100, 1000, 10000) is
    // re-announced there instead of suppressed, so it closes without a
    // recovery line.
    let silent_regimes = [10u64, 100, 1000, 10000]
        .iter()
        .filter(|&&d| d <= (CYCLES * 2) as u64)
        .count();
    assert_eq!(
        recovered,
        CYCLES - silent_regimes,
        "one recovery line per regime, except regimes closed on a decade"
    );
}

/// Frames alternating two different unexpected hashes never recover, so the
/// regime stays open: one loud warning naming the first stray hash, then
/// decade re-announcements that each name the hash of the frame at that
/// decade. Nothing per frame is kept, however long the alternation.
#[test]
fn alternating_distinct_unexpected_hashes_log_the_hash_at_each_decade() {
    const N: usize = 100_000;
    let frames: Vec<Vec<u8>> = (0..N)
        .map(|i| frame(if i % 2 == 0 { STRAY_A } else { STRAY_B }, (i % 200) as u8))
        .collect();
    let r = BagReader::from_bytes(bag(&[kept_spec(frames)]));
    r.install_hash_remap(table()).unwrap();
    let events = hash_check_events(captured_events(|| {
        assert_eq!(walked(&r).len(), N);
    }));
    assert_eq!(r.hash_remap_miss_count(), N as u64);
    assert!(events[0].starts_with("WARN"), "{events:#?}");
    assert!(
        events[0].contains(&format!("0x{:016x}", STRAY_A)),
        "the loud warning names the first stray hash: {}",
        events[0]
    );
    let decades: Vec<&String> = events
        .iter()
        .filter(|l| l.contains("still do not carry"))
        .collect();
    assert_eq!(decades.len(), 5, "decades 10, 100, 1000, 10000, 100000");
    for (k, line) in decades.iter().enumerate() {
        let total = 10u64.pow(k as u32 + 1);
        // Frame index total - 1: even indices carry STRAY_A.
        let want = if (total - 1).is_multiple_of(2) {
            STRAY_A
        } else {
            STRAY_B
        };
        assert!(
            line.contains(&format!("total_failures={total}")),
            "decade {total}: {line}"
        );
        assert!(
            line.contains(&format!("0x{:016x}", want)),
            "decade {total} names the hash of its own frame: {line}"
        );
    }
    assert!(
        events.iter().all(|l| !l.starts_with("INFO")),
        "no recovery without a hit"
    );
}

/// Run `f` and fail if it does not finish within `limit`.
fn within(limit: std::time::Duration, f: impl FnOnce() + Send + 'static) {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        f();
        let _ = tx.send(());
    });
    rx.recv_timeout(limit)
        .expect("the concurrent first walks and the retry finished without deadlock");
}

/// Concurrent first walks whose build is forced to fail publish nothing, and
/// a later retry that succeeds counts each miss once. The failure is forced
/// by lowering the upgraded-copy limit below the copy size, then restored.
#[test]
fn concurrent_first_walks_failing_the_build_then_a_retry_count_each_miss_once() {
    let stray = frame(STRAY_A, 1);
    let changed_frames: Vec<Vec<u8>> = std::iter::once(stray.clone())
        .chain((0..500u32).map(|i| frame(POSE_STAMPED_R3, (i % 250) as u8)))
        .collect();
    let bytes = bag(&[pose_stamped_spec(3, POSE_STAMPED_R3, changed_frames)]);
    within(std::time::Duration::from_secs(60), move || {
        use std::sync::{Arc, Barrier};
        let r = Arc::new(BagReader::from_bytes(bytes));
        r.install_hash_remap(table()).unwrap();
        r.set_legacy_upgrade_cap_for_test(0);
        for round in 0..5 {
            let barrier = Arc::new(Barrier::new(4));
            let handles: Vec<_> = (0..4)
                .map(|_| {
                    let r = Arc::clone(&r);
                    let barrier = Arc::clone(&barrier);
                    std::thread::spawn(move || {
                        barrier.wait();
                        assert!(
                            matches!(r.user_frames(), Err(BagError::LegacyUpgrade { .. })),
                            "round {round}: the lowered copy limit refuses the build"
                        );
                    })
                })
                .collect();
            for h in handles {
                h.join().unwrap();
            }
            assert_eq!(
                r.hash_remap_miss_count(),
                0,
                "round {round}: a failed build publishes nothing"
            );
        }
        r.set_legacy_upgrade_cap_for_test(usize::MAX);
        let barrier = Arc::new(Barrier::new(4));
        let handles: Vec<_> = (0..4)
            .map(|_| {
                let r = Arc::clone(&r);
                let barrier = Arc::clone(&barrier);
                std::thread::spawn(move || {
                    barrier.wait();
                    let mut walk = r.user_frames().unwrap();
                    let mut count = 0usize;
                    while walk.next_user_frame().unwrap().is_some() {
                        count += 1;
                    }
                    assert_eq!(count, 501);
                })
            })
            .collect();
        for h in handles {
            h.join().unwrap();
        }
        assert_eq!(
            r.hash_remap_miss_count(),
            1,
            "the successful retry counts the stray frame once"
        );
        assert_eq!(walked(&r).len(), 501);
        assert_eq!(r.hash_remap_miss_count(), 1, "later walks do not recount");
    });
}

/// The loud first warning of a failure regime on `topic`, naming the hash
/// the frame carries and the hash its channel recorded.
fn loud_line(topic: &str, found: u64, recorded: u64) -> String {
    format!(
        "WARN a frame does not carry the schema hash its channel recorded, so it is served \
         as recorded; later ones on this topic are counted only | topic={topic} error=the frame \
         carries schema hash 0x{found:016x}, not the recorded 0x{recorded:016x}"
    )
}

/// A suppressed repeat inside an open regime.
fn suppressed_line(topic: &str, found: u64, recorded: u64, suppressed: u64) -> String {
    format!(
        "DEBUG a frame does not carry the schema hash its channel recorded | topic={topic} \
         error=the frame carries schema hash 0x{found:016x}, not the recorded \
         0x{recorded:016x} suppressed={suppressed}"
    )
}

/// A decade re-announcement (running miss total 10, 100, ...).
fn decade_line(topic: &str, found: u64, recorded: u64, total: u64, suppressed: u64) -> String {
    format!(
        "WARN frames on this topic still do not carry the schema hash their channel recorded, \
         so they are served as recorded | topic={topic} error=the frame carries schema hash \
         0x{found:016x}, not the recorded 0x{recorded:016x} total_failures={total} \
         suppressed={suppressed}"
    )
}

/// The recovery line that closes a regime which hid `suppressed` repeats.
fn recovery_line(topic: &str, suppressed: u64) -> String {
    format!(
        "INFO frames on this topic carry the schema hash their channel recorded again | \
         topic={topic} suppressed={suppressed}"
    )
}

/// Drop `DEBUG` lines when the build compiles them out (`release_max_level_info`).
fn visible(lines: Vec<String>) -> Vec<String> {
    if tracing::level_filters::STATIC_MAX_LEVEL >= tracing::Level::DEBUG {
        lines
    } else {
        lines
            .into_iter()
            .filter(|l| !l.starts_with("DEBUG"))
            .collect()
    }
}

/// In-cap (<= 64 notes) and overflow fallback (> 64 notes) paths must produce
/// identical counter increments, log event sequences, and repeat-limiter state
/// carried into a later message stream.
#[test]
fn in_cap_and_overflow_fallback_produce_identical_counters_and_events() {
    // 20 (miss, miss, hit) cycles = 60 notes (in-cap, <= 64).
    // 22 (miss, miss, hit) cycles = 66 notes (overflows 64, triggers replay fallback).
    for (label, cycles) in [("in-cap", 20usize), ("overflow", 22usize)] {
        let mut changed_frames = Vec::with_capacity(cycles * 3);
        let mut kept_frames = Vec::with_capacity(cycles * 3);
        for i in 0..cycles {
            let seq = (i % 200) as u8;
            changed_frames.push(frame(STRAY_A, seq));
            changed_frames.push(frame(STRAY_B, seq));
            changed_frames.push(frame(POSE_STAMPED_R3, seq));
            kept_frames.push(frame(STRAY_A, seq));
            kept_frames.push(frame(STRAY_B, seq));
            kept_frames.push(frame(POSE, seq));
        }

        // Single-channel changed-hash bag.
        let r_changed = BagReader::from_bytes(bag(&[pose_stamped_spec(
            3,
            POSE_STAMPED_R3,
            changed_frames,
        )]));
        r_changed.install_hash_remap(table()).unwrap();
        let changed_events = hash_check_events(captured_events(|| {
            assert_eq!(walked(&r_changed).len(), cycles * 3);
        }));
        assert_eq!(
            r_changed.hash_remap_miss_count(),
            (cycles * 2) as u64,
            "{label} changed-hash miss count"
        );
        // Hand-computed oracle: each (miss A, miss B, hit) cycle opens a
        // regime with a loud warning naming A, suppresses the B miss, and
        // closes with a recovery line. The 10th miss (cycle 4, the B miss)
        // is the decade re-announcement, so that regime hid nothing and
        // closes without a recovery line.
        let oracle = |topic: &str, recorded: u64| {
            let mut want = Vec::new();
            for c in 0..cycles {
                let second = 2 * c as u64 + 2;
                want.push(loud_line(topic, STRAY_A, recorded));
                if second == 10 {
                    want.push(decade_line(topic, STRAY_B, recorded, second, 0));
                } else {
                    want.push(suppressed_line(topic, STRAY_B, recorded, 1));
                    want.push(recovery_line(topic, 1));
                }
            }
            visible(want)
        };
        assert_eq!(
            changed_events,
            oracle("/pose", POSE_STAMPED_R3),
            "{label} changed-hash event sequence"
        );

        // Single-channel kept-hash bag must emit the same sequence, with its
        // own topic and recorded hash.
        let r_kept = BagReader::from_bytes(bag(&[kept_spec(kept_frames)]));
        r_kept.install_hash_remap(table()).unwrap();
        let kept_events = hash_check_events(captured_events(|| {
            assert_eq!(walked(&r_kept).len(), cycles * 3);
        }));
        assert_eq!(
            r_kept.hash_remap_miss_count(),
            r_changed.hash_remap_miss_count(),
            "{label} kept-hash miss count matches changed-hash"
        );
        assert_eq!(
            kept_events,
            oracle("/pose_fixed", POSE),
            "{label} kept-hash event sequence"
        );
    }
}

/// An exact-cap bag (64 misses) stays on the in-cap path; 65 misses crosses
/// into the overflow fallback. Both emit the exact same prefix of events and
/// leave the reader's repeat limiter in the matching state for a later stream.
#[test]
fn cap_boundary_64_and_65_misses_match_events_and_carry_limiter_state() {
    let build_and_walk = |n: usize| {
        let frames: Vec<Vec<u8>> = (0..n)
            .map(|i| frame(if i % 2 == 0 { STRAY_A } else { STRAY_B }, (i % 200) as u8))
            .collect();
        let r = BagReader::from_bytes(bag(&[kept_spec(frames)]));
        r.install_hash_remap(table()).unwrap();
        let walk_events = hash_check_events(captured_events(|| {
            assert_eq!(walked(&r).len(), n);
        }));
        assert_eq!(r.hash_remap_miss_count(), n as u64);
        // A later stream must not re-emit the loud head warning.
        let stream_warns = captured_warnings(|| {
            assert_eq!(streamed(&r).len(), n);
        });
        assert!(
            stream_warns
                .iter()
                .all(|l| l.contains("still do not carry")),
            "n={n}: later stream must not re-open a loud warning; got {stream_warns:?}"
        );
        assert!(
            stream_warns
                .iter()
                .any(|l| l.contains("still do not carry") && l.contains("total_failures=100")),
            "n={n}: later stream must emit its decade warning; got {stream_warns:?}"
        );
        walk_events
    };

    let events_64 = build_and_walk(64);
    let events_65 = build_and_walk(65);
    // Hand-computed oracle: one loud warning naming the first stray hash A,
    // then suppressed repeats whose count grows by one per miss, except the
    // 10th miss (hash B, since index 9 is odd), which is the decade
    // re-announcement and reports the 8 repeats suppressed before it.
    let oracle = |n: u64| {
        let mut want = vec![loud_line("/pose_fixed", STRAY_A, POSE)];
        let mut suppressed = 0;
        for k in 2..=n {
            let hash = if (k - 1).is_multiple_of(2) {
                STRAY_A
            } else {
                STRAY_B
            };
            if k == 10 {
                want.push(decade_line("/pose_fixed", hash, POSE, k, suppressed));
            } else {
                suppressed += 1;
                want.push(suppressed_line("/pose_fixed", hash, POSE, suppressed));
            }
        }
        visible(want)
    };
    assert_eq!(events_64, oracle(64), "64 misses (in-cap) event sequence");
    assert_eq!(events_65, oracle(65), "65 misses (overflow) event sequence");
    assert_eq!(
        &events_65[..events_64.len()],
        &events_64[..],
        "visible events must be identical across in-cap (64) and overflow (65) paths"
    );
}

/// When an earlier message stream opened a failure regime on a topic, a later
/// first frame walk on the in-cap path whose frame carries the recorded hash
/// must still close that regime and emit the recovery line.
#[test]
fn prior_stream_miss_recovered_by_in_cap_first_walk_emits_recovery() {
    let r = BagReader::from_bytes(bag(&[kept_spec(vec![
        frame(STRAY_A, 1),
        frame(STRAY_A, 2),
    ])]));
    r.install_hash_remap(table()).unwrap();
    // Stream first: opens regime (1 loud + 1 suppressed), without building legacy_frames.
    let stream_events = hash_check_events(captured_events(|| {
        assert_eq!(streamed(&r).len(), 2);
    }));
    let expected_stream_events =
        if tracing::level_filters::STATIC_MAX_LEVEL >= tracing::Level::DEBUG {
            2
        } else {
            1
        };
    assert_eq!(stream_events.len(), expected_stream_events);
    assert_eq!(r.hash_remap_miss_count(), 2);

    // Now test a bag with 2 stray frames + 1 valid frame: stream opens and closes,
    // or a reader with 2 misses then a walk seeing a hit recovers.
    let r2 = BagReader::from_bytes(bag(&[kept_spec(vec![
        frame(POSE, 1),
        frame(STRAY_A, 2),
        frame(STRAY_A, 3),
    ])]));
    r2.install_hash_remap(table()).unwrap();
    // Stream leaves regime open at end of stream (frame 2 loud, frame 3 suppressed).
    let _ = captured_events(|| {
        assert_eq!(streamed(&r2).len(), 3);
    });
    assert_eq!(r2.hash_remap_miss_count(), 2);
    // First walk sees frame 1 (valid POSE) first -> must recover the open regime from the stream!
    let walk_events = hash_check_events(captured_events(|| {
        assert_eq!(walked(&r2).len(), 3);
    }));
    assert!(
        walk_events[0].starts_with("INFO") && walk_events[0].contains("suppressed=1"),
        "in-cap first walk must close the regime opened by the prior stream: {walk_events:#?}"
    );
    assert_eq!(r2.hash_remap_miss_count(), 4);
}

fn kept_probe_reader() -> BagReader {
    let r = BagReader::from_bytes(bag(&[kept_spec(vec![
        frame(POSE, 1),
        frame(STRAY_A, 2),
        frame(STRAY_A, 3),
        frame(STRAY_B, 4),
    ])]));
    r.install_hash_remap(table()).unwrap();
    r
}

/// A message stream that runs to completion before the first frame walk, and
/// the same stream whose miss is recorded after the build has re-read the
/// miss count and before it publishes its buffered notes, must log the same
/// hash-check events. The leading frame carries the recorded hash, so the
/// build records no hit for it unless a regime was already open when the
/// build started.
#[test]
fn a_stream_inside_the_legacy_publish_window_logs_like_a_stream_before_the_walk() {
    let _ordered_log_test = ORDERED_LOG_TEST
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let topic = "/pose_fixed";
    let want = visible(vec![
        loud_line(topic, STRAY_A, POSE),
        suppressed_line(topic, STRAY_A, POSE, 1),
        suppressed_line(topic, STRAY_B, POSE, 2),
        recovery_line(topic, 2),
        loud_line(topic, STRAY_A, POSE),
        suppressed_line(topic, STRAY_A, POSE, 1),
        suppressed_line(topic, STRAY_B, POSE, 2),
    ]);

    let ordered = kept_probe_reader();
    let ordered_events = hash_check_events(captured_events(|| {
        assert_eq!(streamed(&ordered).len(), 4);
        assert_eq!(walked(&ordered).len(), 4);
    }));
    assert_eq!(ordered_events, want, "stream first, then the first walk");

    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = tracing::subscriber::set_global_default(ThreadLocalSink);
    });
    tracing::callsite::rebuild_interest_cache();

    let raced = std::sync::Arc::new(kept_probe_reader());
    let gate = std::sync::Arc::new(cerulion_bag::reader::LegacyPublishGate::default());
    raced.set_legacy_publish_gate_for_test(std::sync::Arc::clone(&gate));
    let walker = {
        let raced = std::sync::Arc::clone(&raced);
        std::thread::spawn(move || {
            assert_eq!(walked(&raced).len(), 4);
        })
    };
    gate.wait_until_reached();
    *ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Vec::new());
    let streamer = {
        let raced = std::sync::Arc::clone(&raced);
        std::thread::spawn(move || {
            assert_eq!(streamed(&raced).len(), 4);
        })
    };
    let walk_id = walker.thread().id();
    let stream_id = streamer.thread().id();
    // The stream has counted a miss and is about to take the latch lock.
    // If the paused build holds that lock, the stream waits here.
    gate.wait_until_stream_miss();
    gate.release();
    walker.join().expect("the paused first walk finished");
    streamer.join().expect("the message stream finished");
    let lines = ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .take()
        .unwrap_or_default();
    let raced_events = hash_check_events(
        lines
            .into_iter()
            .filter(|(id, _)| *id == walk_id || *id == stream_id)
            .map(|(_, line)| line)
            .collect(),
    );
    assert_eq!(
        raced_events, want,
        "stream miss recorded after the locked re-read, then the walk publishes"
    );
}

/// A leading recorded-hash frame followed by 65 misses overflows the note
/// buffer, so the build replays its checks. That replay must not leave its
/// own leading hit queued for a later message stream. The later stream sees
/// the leading hit, which closes the build's open regime, and then repeats
/// the misses as one failure run.
#[test]
fn a_leading_hit_overflow_build_does_not_reset_warnings_in_a_later_stream() {
    let mut frames = vec![frame(POSE, 1)];
    for i in 0..65u8 {
        frames.push(frame(STRAY_A, i));
    }
    let r = BagReader::from_bytes(bag(&[kept_spec(frames)]));
    r.install_hash_remap(table()).unwrap();
    let topic = "/pose_fixed";
    let events = hash_check_events(captured_events(|| {
        assert_eq!(walked(&r).len(), 66);
        assert_eq!(streamed(&r).len(), 66);
    }));
    let mut want = vec![loud_line(topic, STRAY_A, POSE)];
    for suppressed in 1..64 {
        want.push(suppressed_line(topic, STRAY_A, POSE, suppressed));
        if suppressed == 8 {
            want.push(decade_line(topic, STRAY_A, POSE, 10, suppressed));
        }
    }
    want.push(recovery_line(topic, 63));
    want.push(loud_line(topic, STRAY_A, POSE));
    for suppressed in 1..64 {
        want.push(suppressed_line(topic, STRAY_A, POSE, suppressed));
        if suppressed == 33 {
            want.push(decade_line(topic, STRAY_A, POSE, 100, suppressed));
        }
    }
    assert_eq!(events, visible(want), "overflow build, then a later stream");
}

/// A message stream that finishes after the legacy build has marked its
/// checks pending, and before that build re-reads the miss count, saves its
/// leading hit and records its misses. Those misses make the build replay
/// its checks in file order. The replay applies the leading hit, which
/// closes the stream's regime, and then the misses. The saved stream hit
/// must not be applied again after those misses.
#[test]
fn a_stream_finished_before_the_fallback_replay_does_not_recover_after_misses() {
    let _ordered_log_test = ORDERED_LOG_TEST
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let r = std::sync::Arc::new(BagReader::from_bytes(bag(&[kept_spec(vec![
        frame(POSE, 1),
        frame(STRAY_A, 2),
        frame(STRAY_A, 3),
    ])])));
    r.install_hash_remap(table()).unwrap();
    let topic = "/pose_fixed";
    let want = visible(vec![
        loud_line(topic, STRAY_A, POSE),
        suppressed_line(topic, STRAY_A, POSE, 1),
        recovery_line(topic, 1),
        loud_line(topic, STRAY_A, POSE),
        suppressed_line(topic, STRAY_A, POSE, 1),
    ]);

    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = tracing::subscriber::set_global_default(ThreadLocalSink);
    });
    tracing::callsite::rebuild_interest_cache();

    let gate = std::sync::Arc::new(cerulion_bag::reader::LegacyPublishGate::default());
    r.set_legacy_scan_gate_for_test(std::sync::Arc::clone(&gate));
    let walker = {
        let r = std::sync::Arc::clone(&r);
        std::thread::spawn(move || {
            assert_eq!(walked(&r).len(), 3);
        })
    };
    gate.wait_until_reached();
    *ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Vec::new());
    let stream_id = std::thread::current().id();
    assert_eq!(streamed(&r).len(), 3);
    let walk_id = walker.thread().id();
    gate.release();
    walker.join().expect("the paused first walk finished");
    let lines = ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .take()
        .unwrap_or_default();
    let events = hash_check_events(
        lines
            .into_iter()
            .filter(|(id, _)| *id == walk_id || *id == stream_id)
            .map(|(_, line)| line)
            .collect(),
    );
    assert_eq!(
        events, want,
        "stream finished while the build was pending, then the fallback replay"
    );
}

/// A stream reads its leading valid frame while the legacy build is pending,
/// then the build fails at the copy limit before the stream reads two bad
/// frames. The failed build must drop the saved hit, so the two misses stay
/// one failure run.
#[test]
fn a_failed_legacy_build_drops_a_stream_hit_saved_while_it_was_pending() {
    let _ordered_log_test = ORDERED_LOG_TEST
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let r = std::sync::Arc::new(BagReader::from_bytes(bag(&[pose_stamped_spec(
        3,
        POSE_STAMPED_R3,
        vec![
            frame(POSE_STAMPED_R3, 1),
            frame(STRAY_A, 2),
            frame(STRAY_A, 3),
        ],
    )])));
    r.install_hash_remap(table()).unwrap();
    r.set_legacy_upgrade_cap_for_test(1);
    let topic = "/pose";
    let want = visible(vec![
        loud_line(topic, STRAY_A, POSE_STAMPED_R3),
        suppressed_line(topic, STRAY_A, POSE_STAMPED_R3, 1),
    ]);

    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = tracing::subscriber::set_global_default(ThreadLocalSink);
    });
    tracing::callsite::rebuild_interest_cache();

    let gate = std::sync::Arc::new(cerulion_bag::reader::LegacyPublishGate::default());
    r.set_legacy_scan_gate_for_test(std::sync::Arc::clone(&gate));
    let walker = {
        let r = std::sync::Arc::clone(&r);
        std::thread::spawn(move || r.user_frames().err())
    };
    gate.wait_until_reached();
    *ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Vec::new());
    let stream_id = std::thread::current().id();
    let mut stream = r.messages().unwrap();
    let first = stream.next().unwrap().unwrap();
    assert_eq!(first.topic, topic);
    let walk_id = walker.thread().id();
    gate.release();
    let err = walker.join().expect("the paused first walk finished");
    assert!(
        matches!(err, Some(BagError::LegacyUpgrade { .. })),
        "expected the copy limit refusal, got {err:?}"
    );
    let rest = stream
        .filter_map(|m| m.ok())
        .filter(|m| !m.topic.starts_with("__cerulion/"))
        .count();
    assert_eq!(rest, 2);
    let lines = ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .take()
        .unwrap_or_default();
    let events = hash_check_events(
        lines
            .into_iter()
            .filter(|(id, _)| *id == walk_id || *id == stream_id)
            .map(|(_, line)| line)
            .collect(),
    );
    assert_eq!(
        events, want,
        "leading hit saved while the build was pending, then the build failed"
    );
}

/// A stream leading hit checks that the build is pending, then pauses before
/// it inserts. The build publishes and clears saved hits during that pause.
/// The resumed insert must not queue the hit after cleanup.
#[test]
fn a_stream_hit_paused_before_insert_is_not_queued_after_publication() {
    let _ordered_log_test = ORDERED_LOG_TEST
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let r = std::sync::Arc::new(BagReader::from_bytes(bag(&[kept_spec(vec![
        frame(POSE, 1),
        frame(STRAY_A, 2),
        frame(STRAY_A, 3),
    ])])));
    r.install_hash_remap(table()).unwrap();
    let topic = "/pose_fixed";
    let want = visible(vec![
        loud_line(topic, STRAY_A, POSE),
        suppressed_line(topic, STRAY_A, POSE, 1),
        suppressed_line(topic, STRAY_A, POSE, 2),
        suppressed_line(topic, STRAY_A, POSE, 3),
    ]);

    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = tracing::subscriber::set_global_default(ThreadLocalSink);
    });
    tracing::callsite::rebuild_interest_cache();

    let publish = std::sync::Arc::new(cerulion_bag::reader::LegacyPublishGate::default());
    let hit = std::sync::Arc::new(cerulion_bag::reader::LegacyPublishGate::default());
    r.set_legacy_publish_gate_for_test(std::sync::Arc::clone(&publish));
    r.set_legacy_hit_gate_for_test(std::sync::Arc::clone(&hit));
    let walker = {
        let r = std::sync::Arc::clone(&r);
        std::thread::spawn(move || {
            assert_eq!(walked(&r).len(), 3);
        })
    };
    publish.wait_until_reached();
    *ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Vec::new());
    let streamer = {
        let r = std::sync::Arc::clone(&r);
        std::thread::spawn(move || {
            assert_eq!(streamed(&r).len(), 3);
        })
    };
    hit.wait_until_reached();
    let walk_id = walker.thread().id();
    let stream_id = streamer.thread().id();
    publish.release();
    walker.join().expect("the paused first walk finished");
    hit.release();
    streamer.join().expect("the message stream finished");
    let lines = ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .take()
        .unwrap_or_default();
    let events = hash_check_events(
        lines
            .into_iter()
            .filter(|(id, _)| *id == walk_id || *id == stream_id)
            .map(|(_, line)| line)
            .collect(),
    );
    assert_eq!(
        events, want,
        "stream hit paused before insert, then the build published"
    );
}

#[test]
fn a_stream_leading_hit_only_then_buffered_publish_does_not_recover_after_misses() {
    let _ordered_log_test = ORDERED_LOG_TEST
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let r = std::sync::Arc::new(BagReader::from_bytes(bag(&[kept_spec(vec![
        frame(POSE, 1),
        frame(STRAY_A, 2),
        frame(STRAY_A, 3),
    ])])));
    r.install_hash_remap(table()).unwrap();
    let topic = "/pose_fixed";
    // The build publishes its two misses. The stream then reads the same two
    // misses. Its leading hit was read before any miss, so it must not close
    // the build's run after those misses.
    let want = visible(vec![
        loud_line(topic, STRAY_A, POSE),
        suppressed_line(topic, STRAY_A, POSE, 1),
        suppressed_line(topic, STRAY_A, POSE, 2),
        suppressed_line(topic, STRAY_A, POSE, 3),
    ]);
    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = tracing::subscriber::set_global_default(ThreadLocalSink);
    });
    tracing::callsite::rebuild_interest_cache();
    let gate = std::sync::Arc::new(cerulion_bag::reader::LegacyPublishGate::default());
    // Pause after the scan and the locked miss-count re-read, immediately
    // before the buffered notes are published. The stream then reads only
    // its leading valid frame while publication cannot proceed, so that hit
    // is saved before the publish decision on every run.
    r.set_legacy_publish_gate_for_test(std::sync::Arc::clone(&gate));
    let walker = {
        let r = std::sync::Arc::clone(&r);
        std::thread::spawn(move || {
            assert_eq!(walked(&r).len(), 3);
        })
    };
    gate.wait_until_reached();
    *ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Vec::new());
    let stream_id = std::thread::current().id();
    let mut stream = r.messages().unwrap();
    let first = stream.next().unwrap().unwrap();
    assert_eq!(first.topic, topic);
    let walk_id = walker.thread().id();
    gate.release();
    walker.join().expect("the paused first walk finished");
    let rest = stream
        .filter_map(|m| m.ok())
        .filter(|m| !m.topic.starts_with("__cerulion/"))
        .count();
    assert_eq!(rest, 2);
    let lines = ORDERED_LOGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .take()
        .unwrap_or_default();
    let events = hash_check_events(
        lines
            .into_iter()
            .filter(|(id, _)| *id == walk_id || *id == stream_id)
            .map(|(_, line)| line)
            .collect(),
    );
    assert_eq!(
        events, want,
        "stream read only its leading hit before the buffered publish"
    );
}
