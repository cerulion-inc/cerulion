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
