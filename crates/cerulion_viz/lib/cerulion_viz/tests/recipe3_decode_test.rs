// SPDX-License-Identifier: AGPL-3.0-only
//! Recipe-3 and recipe-4 decoding tests for `cerulion_viz`.
//!
//! Verifies every built-in message type required by the cross-version viewer
//! contract plus a user-defined type with a nested `std_msgs/Header`, comparing
//! decoded field values on both recipes, plus unknown-hash refusal, ambiguous
//! recipe-3 refusal, nested-definition mismatch refusal, and core strictness.

use std::sync::Arc;

use cerulion_core::codegen::layout::LayoutResolver;
use cerulion_core::codegen::{parse_rosmsg, FrameValue, FrameValueKind, MessageSchema, WalkError};
use cerulion_core::message::ShmMessage;
use cerulion_core::shm_runtime::write_offset_entry;
use cerulion_core::wire::{MaxPayloadCapacity, StepTag, WireHeader};
use cerulion_core::{SchemaDoc, SchemaEncoding};
use cerulion_viz::schema_registry::{Recipe3Table, VizWalker};
use cerulion_viz::sink::{dispatch_frame_with_viz_walker, SinkState};
use cerulion_viz::tf::transforms_from_frame_with_viz_walker;
use native_ros2_messages::builtin_interfaces::TimeSnapshot;
use native_ros2_messages::geometry_msgs::{
    PointSnapshot, Pose, PoseSnapshot, PoseWithCovarianceSnapshot, QuaternionSnapshot,
    Vector3Snapshot,
};
use native_ros2_messages::nav_msgs::{Odometry, OdometrySnapshot};
use native_ros2_messages::sensor_msgs::{
    Image, ImageSnapshot, Imu, ImuSnapshot, LaserScan, LaserScanSnapshot, PointCloud2,
    PointCloud2Snapshot,
};
use native_ros2_messages::std_msgs::{
    Header, HeaderSnapshot, Int32, Int32Snapshot, String as RosString, StringSnapshot,
};
use native_ros2_messages::tf2_msgs::{TFMessage, TFMessageSnapshot};

fn frame_with_hash<M: ShmMessage>(hash: u64, fill: impl FnOnce(&mut M::Writer<'_>)) -> Vec<u8> {
    let cap = MaxPayloadCapacity::try_new(64 * 1024).expect("cap");
    let mut payload = vec![0u8; 64 * 1024];
    let payload_len = {
        let mut writer = M::build_writer(&mut payload, cap, Arc::from("test"));
        fill(&mut writer);
        M::payload_wire_size(&writer)
    };
    payload.truncate(payload_len);
    let mut frame = vec![0u8; WireHeader::SIZE];
    WireHeader {
        schema_hash: hash,
        total_size: (WireHeader::SIZE + payload.len()) as u32,
        offset_table_offset: (WireHeader::SIZE + M::WIRE_FIXED_SIZE) as u32,
        offset_table_count: M::VARIABLE_FIELD_COUNT as u32,
        sequence: 1,
        timestamp_ns: 1_000,
        step_tag: StepTag::UNTAGGED,
    }
    .write_to_buf(&mut frame);
    frame.extend_from_slice(&payload);
    frame
}

fn header_bytes(sec: i32, frame_id: &str) -> Vec<u8> {
    let snap = HeaderSnapshot {
        stamp: TimeSnapshot {
            sec,
            nanosec: 500_000,
        },
        frame_id: frame_id.to_string(),
    };
    let full = frame_with_hash::<Header>(<Header as ShmMessage>::SCHEMA_HASH, |w| {
        w.write_from_snapshot(&snap).expect("write Header");
    });
    full[WireHeader::SIZE..].to_vec()
}

fn field<'a>(fv: &'a FrameValue<'a>, name: &str) -> &'a FrameValueKind<'a> {
    fv.field(name)
        .unwrap_or_else(|| panic!("missing field '{name}'"))
}

fn as_nested<'a>(k: &'a FrameValueKind<'a>) -> &'a FrameValue<'a> {
    match k {
        FrameValueKind::Nested(inner) => inner,
        other => panic!("expected Nested, got {other:?}"),
    }
}

fn as_str<'a>(k: &'a FrameValueKind<'a>) -> &'a str {
    match k {
        FrameValueKind::Str(s) => s,
        other => panic!("expected Str, got {other:?}"),
    }
}

fn as_f64(k: &FrameValueKind<'_>) -> f64 {
    match *k {
        FrameValueKind::F64(v) => v,
        ref other => panic!("expected F64, got {other:?}"),
    }
}

fn as_f32(k: &FrameValueKind<'_>) -> f32 {
    match *k {
        FrameValueKind::F32(v) => v,
        ref other => panic!("expected F32, got {other:?}"),
    }
}

fn as_i32(k: &FrameValueKind<'_>) -> i32 {
    match *k {
        FrameValueKind::I32(v) => v,
        ref other => panic!("expected I32, got {other:?}"),
    }
}

fn as_u32(k: &FrameValueKind<'_>) -> u32 {
    match *k {
        FrameValueKind::U32(v) => v,
        ref other => panic!("expected U32, got {other:?}"),
    }
}

fn as_bytes<'a>(k: &'a FrameValueKind<'a>) -> &'a [u8] {
    match k {
        FrameValueKind::Bytes(bytes) => bytes,
        other => panic!("expected Bytes, got {other:?}"),
    }
}

fn as_f32_vec(k: &FrameValueKind<'_>) -> Vec<f32> {
    match k {
        FrameValueKind::PrimArray(arr) => arr.iter_f32().collect(),
        other => panic!("expected PrimArray(F32), got {other:?}"),
    }
}

#[test]
fn decodes_all_nine_builtin_types_from_both_recipe3_and_recipe4_with_exact_field_values() {
    let walker = VizWalker::builtin();

    // 1. sensor_msgs/Imu (recipe 3 != recipe 4)
    {
        let r4 = walker.schema_hash_for("sensor_msgs/Imu").unwrap();
        let r3 = walker.recipe3_hash_for("sensor_msgs/Imu").unwrap();
        assert_ne!(r3, r4, "Imu must differ between recipe 3 and recipe 4");
        let snap = ImuSnapshot {
            header: header_bytes(12, "imu_link"),
            orientation: QuaternionSnapshot {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            },
            linear_acceleration: Vector3Snapshot {
                x: 0.1,
                y: -0.2,
                z: 9.81,
            },
            ..Default::default()
        };
        let f3 = frame_with_hash::<Imu>(r3, |w| w.write_from_snapshot(&snap).unwrap());
        let f4 = frame_with_hash::<Imu>(r4, |w| w.write_from_snapshot(&snap).unwrap());
        assert!(
            matches!(
                walker.frame_walker().walk_by_hash(&f3),
                Err(WalkError::UnknownSchemaHash(h)) if h == r3
            ),
            "cerulion_core FrameWalker must remain strict and refuse recipe 3"
        );
        for frame in [&f3, &f4] {
            let fv = walker.walk_by_hash(frame).expect("decode Imu");
            let hdr = as_nested(field(&fv, "header"));
            assert_eq!(as_str(field(hdr, "frame_id")), "imu_link");
            assert_eq!(as_i32(field(as_nested(field(hdr, "stamp")), "sec")), 12);
            let lin = as_nested(field(&fv, "linear_acceleration"));
            assert!((as_f64(field(lin, "z")) - 9.81).abs() < 1e-9);
            let ori = as_nested(field(&fv, "orientation"));
            assert!((as_f64(field(ori, "w")) - 1.0).abs() < 1e-9);
        }
    }

    // 2. sensor_msgs/PointCloud2 (recipe 3 != recipe 4)
    {
        let r4 = walker.schema_hash_for("sensor_msgs/PointCloud2").unwrap();
        let r3 = walker.recipe3_hash_for("sensor_msgs/PointCloud2").unwrap();
        assert_ne!(r3, r4);
        let snap = PointCloud2Snapshot {
            header: header_bytes(3, "lidar"),
            height: 1,
            width: 1,
            fields: Vec::new(),
            is_bigendian: false,
            point_step: 12,
            row_step: 12,
            data: vec![0, 0, 128, 63, 0, 0, 0, 0, 0, 0, 0, 0],
            is_dense: true,
        };
        for hash in [r3, r4] {
            let frame =
                frame_with_hash::<PointCloud2>(hash, |w| w.write_from_snapshot(&snap).unwrap());
            let fv = walker.walk_by_hash(&frame).expect("decode PointCloud2");
            let hdr = as_nested(field(&fv, "header"));
            assert_eq!(as_str(field(hdr, "frame_id")), "lidar");
            assert_eq!(as_u32(field(&fv, "width")), 1);
            assert_eq!(as_u32(field(&fv, "point_step")), 12);
            assert_eq!(as_bytes(field(&fv, "data")).len(), 12);
        }
    }

    // 3. sensor_msgs/Image (recipe 3 != recipe 4)
    {
        let r4 = walker.schema_hash_for("sensor_msgs/Image").unwrap();
        let r3 = walker.recipe3_hash_for("sensor_msgs/Image").unwrap();
        assert_ne!(r3, r4);
        let snap = ImageSnapshot {
            header: header_bytes(7, "cam0"),
            height: 2,
            width: 2,
            encoding: "rgb8".to_string(),
            is_bigendian: 0,
            step: 6,
            data: vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12],
        };
        for hash in [r3, r4] {
            let frame = frame_with_hash::<Image>(hash, |w| w.write_from_snapshot(&snap).unwrap());
            let fv = walker.walk_by_hash(&frame).expect("decode Image");
            let hdr = as_nested(field(&fv, "header"));
            assert_eq!(as_str(field(hdr, "frame_id")), "cam0");
            assert_eq!(as_u32(field(&fv, "height")), 2);
            assert_eq!(as_u32(field(&fv, "width")), 2);
            assert_eq!(as_str(field(&fv, "encoding")), "rgb8");
            assert_eq!(
                as_bytes(field(&fv, "data")),
                &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
            );
        }
    }

    // 4. sensor_msgs/LaserScan (recipe 3 != recipe 4)
    {
        let r4 = walker.schema_hash_for("sensor_msgs/LaserScan").unwrap();
        let r3 = walker.recipe3_hash_for("sensor_msgs/LaserScan").unwrap();
        assert_ne!(r3, r4);
        let snap = LaserScanSnapshot {
            header: header_bytes(9, "laser"),
            angle_min: -1.5,
            angle_max: 1.5,
            angle_increment: 0.5,
            range_min: 0.1,
            range_max: 30.0,
            ranges: vec![1.0, 2.0, 3.0],
            ..Default::default()
        };
        for hash in [r3, r4] {
            let frame =
                frame_with_hash::<LaserScan>(hash, |w| w.write_from_snapshot(&snap).unwrap());
            let fv = walker.walk_by_hash(&frame).expect("decode LaserScan");
            let hdr = as_nested(field(&fv, "header"));
            assert_eq!(as_str(field(hdr, "frame_id")), "laser");
            assert!((as_f32(field(&fv, "angle_min")) - (-1.5)).abs() < 1e-6);
            assert_eq!(as_f32_vec(field(&fv, "ranges")), vec![1.0, 2.0, 3.0]);
        }
    }

    // 5. nav_msgs/Odometry (recipe 3 != recipe 4)
    {
        let r4 = walker.schema_hash_for("nav_msgs/Odometry").unwrap();
        let r3 = walker.recipe3_hash_for("nav_msgs/Odometry").unwrap();
        assert_ne!(r3, r4);
        let snap = OdometrySnapshot {
            header: header_bytes(15, "odom"),
            child_frame_id: "base_link".to_string(),
            pose: PoseWithCovarianceSnapshot {
                pose: PoseSnapshot {
                    position: PointSnapshot {
                        x: 1.25,
                        y: -0.5,
                        z: 0.0,
                    },
                    orientation: QuaternionSnapshot {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
                covariance: [0.0; 36],
            },
            ..Default::default()
        };
        for hash in [r3, r4] {
            let frame =
                frame_with_hash::<Odometry>(hash, |w| w.write_from_snapshot(&snap).unwrap());
            let fv = walker.walk_by_hash(&frame).expect("decode Odometry");
            assert_eq!(as_str(field(&fv, "child_frame_id")), "base_link");
            let pos = as_nested(field(
                as_nested(field(as_nested(field(&fv, "pose")), "pose")),
                "position",
            ));
            assert!((as_f64(field(pos, "x")) - 1.25).abs() < 1e-9);
        }
    }

    // 6. tf2_msgs/TFMessage (recipe 3 != recipe 4) — both walker and TF extractor
    {
        let r4 = walker.schema_hash_for("tf2_msgs/TFMessage").unwrap();
        let r3 = walker.recipe3_hash_for("tf2_msgs/TFMessage").unwrap();
        assert_ne!(r3, r4);
        let tf_blob = go2_tf::encode_tf_transforms(&[go2_tf::TfTransform {
            stamp_sec: 20,
            stamp_nanosec: 0,
            frame_id: "odom".to_string(),
            child_frame_id: "base_link".to_string(),
            translation: [2.5, 1.0, 0.25],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }]);
        let snap = TFMessageSnapshot {
            transforms: tf_blob,
        };
        for hash in [r3, r4] {
            let frame =
                frame_with_hash::<TFMessage>(hash, |w| w.write_from_snapshot(&snap).unwrap());
            let _fv = walker.walk_by_hash(&frame).expect("decode TFMessage");
            let (_, parsed) = transforms_from_frame_with_viz_walker(&walker, &frame)
                .expect("extract TF transforms");
            assert_eq!(parsed.len(), 1);
            assert_eq!(parsed[0].frame_id, "odom");
            assert_eq!(parsed[0].child_frame_id, "base_link");
            assert!((parsed[0].translation[0] - 2.5).abs() < 1e-6);
        }
    }

    // 7. std_msgs/Int32 (recipe 3 == recipe 4)
    {
        let r4 = walker.schema_hash_for("std_msgs/Int32").unwrap();
        let r3 = walker.recipe3_hash_for("std_msgs/Int32").unwrap();
        assert_eq!(r3, r4);
        let snap = Int32Snapshot { data: 42 };
        let frame = frame_with_hash::<Int32>(r4, |w| w.write_from_snapshot(&snap));
        let fv = walker.walk_by_hash(&frame).expect("decode Int32");
        assert_eq!(as_i32(field(&fv, "data")), 42);
    }

    // 8. std_msgs/String (recipe 3 == recipe 4)
    {
        let r4 = walker.schema_hash_for("std_msgs/String").unwrap();
        let r3 = walker.recipe3_hash_for("std_msgs/String").unwrap();
        assert_eq!(r3, r4);
        let snap = StringSnapshot {
            data: "hello".to_string(),
        };
        let frame = frame_with_hash::<RosString>(r4, |w| w.write_from_snapshot(&snap).unwrap());
        let fv = walker.walk_by_hash(&frame).expect("decode String");
        assert_eq!(as_str(field(&fv, "data")), "hello");
    }

    // 9. geometry_msgs/Pose (recipe 3 == recipe 4)
    {
        let r4 = walker.schema_hash_for("geometry_msgs/Pose").unwrap();
        let r3 = walker.recipe3_hash_for("geometry_msgs/Pose").unwrap();
        assert_eq!(r3, r4);
        let snap = PoseSnapshot {
            position: PointSnapshot {
                x: 3.5,
                y: 0.0,
                z: 0.0,
            },
            orientation: QuaternionSnapshot {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            },
        };
        let frame = frame_with_hash::<Pose>(r4, |w| w.write_from_snapshot(&snap));
        let fv = walker.walk_by_hash(&frame).expect("decode Pose");
        let pos = as_nested(field(&fv, "position"));
        let ori = as_nested(field(&fv, "orientation"));
        assert!((as_f64(field(pos, "x")) - 3.5).abs() < 1e-9);
        assert!((as_f64(field(ori, "w")) - 1.0).abs() < 1e-9);
    }
}

#[test]
fn decodes_user_defined_type_with_nested_header_from_recipe3_and_recipe4() {
    let custom_doc = SchemaDoc {
        qualified: "custom_msgs/StampedReading".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "std_msgs/Header header\nfloat64 value\nstring label\n".to_string(),
        deps: vec!["std_msgs/Header".to_string()],
    };
    let walker = VizWalker::with_store_and_docs(&[], &[custom_doc]);
    let r4 = walker
        .schema_hash_for("custom_msgs/StampedReading")
        .expect("recipe 4 hash");
    let r3 = walker
        .recipe3_hash_for("custom_msgs/StampedReading")
        .expect("recipe 3 hash");
    assert_ne!(r3, r4, "nested Header makes recipe 3 and recipe 4 differ");

    let mut schemas: Vec<MessageSchema> = native_ros2_messages::BUILTIN_MSGS
        .iter()
        .filter_map(|(pkg, name, text)| parse_rosmsg(text, name, Some(pkg)).ok())
        .collect();
    schemas.push(
        parse_rosmsg(
            "std_msgs/Header header\nfloat64 value\nstring label\n",
            "StampedReading",
            Some("custom_msgs"),
        )
        .unwrap(),
    );
    let (mut resolver, _) = LayoutResolver::new(schemas);
    let msg_layout = resolver.layout_of("custom_msgs/StampedReading").unwrap();

    let hdr_bytes = header_bytes(99, "sensor_a");
    let label = b"ok";
    let fixed = msg_layout.fixed_size;
    let table = msg_layout.offset_table_bytes();
    let mut payload = vec![0u8; fixed + table];
    payload[0..8].copy_from_slice(&7.25f64.to_le_bytes());
    let header_off = (fixed + table) as u32;
    let label_off = header_off + hdr_bytes.len() as u32;
    write_offset_entry(&mut payload, fixed, 0, header_off, hdr_bytes.len() as u32);
    write_offset_entry(&mut payload, fixed, 1, label_off, label.len() as u32);
    payload.extend_from_slice(&hdr_bytes);
    payload.extend_from_slice(label);

    for hash in [r3, r4] {
        let mut frame = vec![0u8; WireHeader::SIZE];
        WireHeader {
            schema_hash: hash,
            total_size: (WireHeader::SIZE + payload.len()) as u32,
            offset_table_offset: (WireHeader::SIZE + fixed) as u32,
            offset_table_count: 2,
            sequence: 1,
            timestamp_ns: 1_000,
            step_tag: StepTag::UNTAGGED,
        }
        .write_to_buf(&mut frame);
        frame.extend_from_slice(&payload);

        let fv = walker.walk_by_hash(&frame).expect("decode custom type");
        let hdr = as_nested(field(&fv, "header"));
        assert_eq!(as_str(field(hdr, "frame_id")), "sensor_a");
        assert_eq!(as_i32(field(as_nested(field(hdr, "stamp")), "sec")), 99);
        assert!((as_f64(field(&fv, "value")) - 7.25).abs() < 1e-9);
        assert_eq!(as_str(field(&fv, "label")), "ok");
    }
}

#[test]
fn sink_renders_recipe3_frames_without_unknown_hash_drops() {
    let walker = VizWalker::builtin();
    let r3 = walker.recipe3_hash_for("sensor_msgs/Imu").unwrap();
    let snap = ImuSnapshot {
        header: header_bytes(1, "imu"),
        linear_acceleration: Vector3Snapshot {
            x: 0.0,
            y: 0.0,
            z: 9.81,
        },
        ..Default::default()
    };
    let frame = frame_with_hash::<Imu>(r3, |w| w.write_from_snapshot(&snap).unwrap());
    let (rec, storage) = rerun::RecordingStreamBuilder::new("recipe3-sink-test")
        .memory()
        .unwrap();
    let mut state = SinkState::new();
    dispatch_frame_with_viz_walker(&rec, &walker, "/e2e/imu", &frame, &mut state);
    rec.flush_blocking().unwrap();
    assert!(
        storage.num_msgs() > 0,
        "recipe-3 Imu frame must render into Rerun storage"
    );
}

#[test]
fn refuses_unknown_hash_and_ambiguous_recipe3_collision() {
    let walker = VizWalker::builtin();
    let snap = Int32Snapshot { data: 1 };
    let bad_hash = 0xDEAD_BEEF_CAFE_BABEu64;
    let frame = frame_with_hash::<Int32>(bad_hash, |w| w.write_from_snapshot(&snap));
    assert!(matches!(
        walker.walk_by_hash(&frame),
        Err(WalkError::UnknownSchemaHash(h)) if h == bad_hash
    ));

    // Explicit collision: two distinct types claiming the exact same recipe-3 hash.
    let colliding = 0x1234_5678_9ABC_DEF0u64;
    let table = Recipe3Table::from_entries([
        (colliding, "pkg_a/Alpha".to_string()),
        (colliding, "pkg_b/Beta".to_string()),
        (0x5555, "std_msgs/Int32".to_string()),
    ]);
    assert!(table.is_ambiguous(colliding));
    assert_eq!(table.name_for_hash(colliding), None);
    assert_eq!(table.hash_for_name("pkg_a/Alpha"), None);
    assert_eq!(table.hash_for_name("pkg_b/Beta"), None);
    assert_eq!(table.name_for_hash(0x5555), Some("std_msgs/Int32"));

    let colliding_walker = VizWalker::with_recipe3_table(walker.frame_walker().clone(), table);
    let colliding_frame = frame_with_hash::<Int32>(colliding, |w| w.write_from_snapshot(&snap));
    assert!(matches!(
        colliding_walker.walk_by_hash(&colliding_frame),
        Err(WalkError::UnknownSchemaHash(h)) if h == colliding
    ));
}

#[test]
fn remote_recipe3_verification_refuses_differing_nested_definitions() {
    let local_docs = vec![
        SchemaDoc {
            qualified: "custom_msgs/Inner".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "string tag\nfloat64 x\n".to_string(),
            deps: Vec::new(),
        },
        SchemaDoc {
            qualified: "custom_msgs/Outer".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "custom_msgs/Inner inner\ncustom_msgs/Inner[] items\n".to_string(),
            deps: vec!["custom_msgs/Inner".to_string()],
        },
    ];
    let walker = VizWalker::with_store_and_docs(&[], &local_docs);
    assert!(
        walker.verify_remote_recipe3_docs("custom_msgs/Outer", &local_docs),
        "identical nested closure must verify"
    );

    let mismatched_docs = vec![
        SchemaDoc {
            qualified: "custom_msgs/Inner".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "string tag\nfloat64 x\nfloat64 extra\n".to_string(),
            deps: Vec::new(),
        },
        SchemaDoc {
            qualified: "custom_msgs/Outer".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "custom_msgs/Inner inner\ncustom_msgs/Inner[] items\n".to_string(),
            deps: vec!["custom_msgs/Inner".to_string()],
        },
    ];
    assert!(
        !walker.verify_remote_recipe3_docs("custom_msgs/Outer", &mismatched_docs),
        "differing nested definition must be refused"
    );
}
