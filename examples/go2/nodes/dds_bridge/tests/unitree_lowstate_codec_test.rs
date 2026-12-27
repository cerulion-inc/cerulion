// SPDX-License-Identifier: AGPL-3.0-only
//! Pure-Rust unit and CDR oracle tests for Unitree Go2 (`unitree_go/*`) and
//! G1 (`unitree_hg/*`) schemas and bridge configs (`go2.mujoco.bridge.yaml`,
//! `g1.bridge.yaml`).
//!
//! No DDS stack, no MuJoCo, no iceoryx2 shared memory: exercises config
//! loading, workspace `.msg` store resolution, `CdrCodec` CDR_LE -> Cerulion
//! wire transcoding, `CdrCodec::encode` round-trip, and `FrameWalker` field
//! inspection against hand-built CDR oracle buffers.

use std::path::PathBuf;

use cerulion_core::codegen::{
    parse_rosmsg, CdrCodecError, CdrEndianness, FrameValueKind, FrameWalker, MessageSchema,
};
use cerulion_core::wire::WireHeader;

use dds_bridge::config::BridgeConfig;
use dds_bridge::generic::{bridge_codec_with_store, schema_supported};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn schemas_dir() -> PathBuf {
    workspace_root().join("schemas")
}

/// Minimal hand-written CDR_LE writer for building independent oracle payloads
/// without reusing `CdrCodec::encode`.
struct CdrLeOracle {
    buf: Vec<u8>,
}

impl CdrLeOracle {
    fn new() -> Self {
        Self { buf: Vec::new() }
    }

    fn align(&mut self, n: usize) {
        let rem = self.buf.len() % n;
        if rem != 0 {
            self.buf.resize(self.buf.len() + (n - rem), 0);
        }
    }

    fn push_u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    fn push_i8(&mut self, v: i8) {
        self.buf.push(v as u8);
    }

    fn push_u16(&mut self, v: u16) {
        self.align(2);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn push_i16(&mut self, v: i16) {
        self.align(2);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn push_u32(&mut self, v: u32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn push_i32(&mut self, v: i32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn push_f32(&mut self, v: f32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn finish(self) -> Vec<u8> {
        self.buf
    }
}

fn load_unitree_schemas_for_walker() -> Vec<MessageSchema> {
    let dir = schemas_dir();
    let mut out = Vec::new();
    for (pkg, names) in [
        (
            "unitree_go",
            &[
                "IMUState",
                "MotorState",
                "MotorCmd",
                "BmsState",
                "BmsCmd",
                "LowState",
                "LowCmd",
            ][..],
        ),
        (
            "unitree_hg",
            &["IMUState", "MotorState", "MotorCmd", "LowState", "LowCmd"][..],
        ),
    ] {
        for &name in names {
            let p = dir.join(pkg).join("msg").join(format!("{name}.msg"));
            let text = std::fs::read_to_string(&p)
                .unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()));
            out.push(
                parse_rosmsg(&text, name, Some(pkg))
                    .unwrap_or_else(|e| panic!("failed to parse {pkg}/{name}: {e:?}")),
            );
        }
    }
    out
}

fn build_go2_lowstate_cdr_oracle() -> Vec<u8> {
    let mut w = CdrLeOracle::new();
    // uint8[2] head
    w.push_u8(0xFE);
    w.push_u8(0xEF);
    // uint8 level_flag, uint8 frame_reserve
    w.push_u8(0xFF);
    w.push_u8(0x01);
    // uint32[2] sn, uint32[2] version
    w.push_u32(0x1122_3344);
    w.push_u32(0x5566_7788);
    w.push_u32(1);
    w.push_u32(2);
    // uint16 bandwidth
    w.push_u16(0x3AC0);

    // IMUState imu_state (unitree_go: int8 temperature)
    for v in [1.0f32, 0.0, 0.0, 0.0] {
        w.push_f32(v);
    }
    for v in [0.125f32, -0.25, 0.5] {
        w.push_f32(v);
    }
    for v in [0.0f32, 0.0, 9.75] {
        w.push_f32(v);
    }
    for v in [0.0625f32, -0.125, 0.25] {
        w.push_f32(v);
    }
    w.push_i8(32);

    // MotorState[20] motor_state
    for i in 0..20usize {
        let active = i < 12;
        w.push_u8(if active { 1 } else { 0 }); // mode
        w.push_f32(if active { (i as f32) * 0.125 } else { 0.0 }); // q
        w.push_f32(if active { -0.25 } else { 0.0 }); // dq
        w.push_f32(0.0); // ddq
        w.push_f32(if active { 1.5 } else { 0.0 }); // tau_est
        w.push_f32(0.0); // q_raw
        w.push_f32(0.0); // dq_raw
        w.push_f32(0.0); // ddq_raw
        w.push_i8(if active { 30 + (i as i8) } else { 0 }); // temperature
        w.push_u32(0); // lost
        w.push_u32(0); // reserve[0]
        w.push_u32(0); // reserve[1]
    }

    // BmsState bms_state
    w.push_u8(1); // version_high
    w.push_u8(5); // version_low
    w.push_u8(2); // status
    w.push_u8(88); // soc
    w.push_i32(-1200); // current
    w.push_u16(42); // cycle
    w.push_i8(27); // bq_ntc[0]
    w.push_i8(28); // bq_ntc[1]
    w.push_i8(29); // mcu_ntc[0]
    w.push_i8(30); // mcu_ntc[1]
    for c in 0..15u16 {
        w.push_u16(3800 + c); // cell_vol[15]
    }

    // int16[4] foot_force, int16[4] foot_force_est
    for f in [31i16, 32, 33, 34] {
        w.push_i16(f);
    }
    for f in [30i16, 31, 32, 33] {
        w.push_i16(f);
    }
    // uint32 tick
    w.push_u32(123_456);
    // uint8[40] wireless_remote
    for b in 0..40u8 {
        w.push_u8(b);
    }
    // uint8 bit_flag
    w.push_u8(0x03);
    // float32 adc_reel
    w.push_f32(1.25);
    // int8 temperature_ntc1, int8 temperature_ntc2
    w.push_i8(35);
    w.push_i8(36);
    // float32 power_v, float32 power_a
    w.push_f32(29.5);
    w.push_f32(4.25);
    // uint16[4] fan_frequency
    for fan in [1000u16, 1100, 1200, 1300] {
        w.push_u16(fan);
    }
    // uint32 reserve, uint32 crc
    w.push_u32(0);
    w.push_u32(0xDEAD_BEEF);
    w.finish()
}

fn build_g1_lowstate_cdr_oracle() -> Vec<u8> {
    let mut w = CdrLeOracle::new();
    // uint32[2] version
    w.push_u32(2);
    w.push_u32(7);
    // uint8 mode_pr, uint8 mode_machine
    w.push_u8(0);
    w.push_u8(5);
    // uint32 tick
    w.push_u32(987_654);

    // IMUState imu_state (unitree_hg: int16 temperature)
    for v in [1.0f32, 0.0, 0.0, 0.0] {
        w.push_f32(v);
    }
    for v in [-0.125f32, 0.25, -0.5] {
        w.push_f32(v);
    }
    for v in [0.0f32, 0.0, 9.8125] {
        w.push_f32(v);
    }
    for v in [0.0f32, 0.125, -0.25] {
        w.push_f32(v);
    }
    w.push_i16(310);

    // MotorState[35] motor_state
    for i in 0..35usize {
        let active = i < 29;
        w.push_u8(if active { 1 } else { 0 }); // mode
        w.push_f32(if active { (i as f32) * 0.0625 } else { 0.0 }); // q
        w.push_f32(if active { 0.5 } else { 0.0 }); // dq
        w.push_f32(0.0); // ddq
        w.push_f32(if active { 2.25 } else { 0.0 }); // tau_est
        w.push_i16(if active { 30 + (i as i16) } else { 0 }); // temperature[0]
        w.push_i16(if active { 31 + (i as i16) } else { 0 }); // temperature[1]
        w.push_f32(if active { 48.0 } else { 0.0 }); // vol
        w.push_u32(0); // sensor[0]
        w.push_u32(0); // sensor[1]
        w.push_u32(0); // motorstate
        for _ in 0..4 {
            w.push_u32(0); // reserve[4]
        }
    }

    // uint8[40] wireless_remote
    for b in 0..40u8 {
        w.push_u8(40 - b);
    }
    // uint32[4] reserve
    for r in 0..4u32 {
        w.push_u32(r);
    }
    // uint32 crc
    w.push_u32(0xCAFE_BABE);
    w.finish()
}

fn build_go2_lowcmd_cdr_oracle() -> Vec<u8> {
    let mut w = CdrLeOracle::new();
    w.push_u8(0xFE);
    w.push_u8(0xEF);
    w.push_u8(0xFF);
    w.push_u8(0);
    w.push_u32(1);
    w.push_u32(2);
    w.push_u32(3);
    w.push_u32(4);
    w.push_u16(0);
    for i in 0..20usize {
        w.push_u8(if i < 12 { 1 } else { 0 });
        w.push_f32(0.5);
        w.push_f32(0.0);
        w.push_f32(0.25);
        w.push_f32(20.0);
        w.push_f32(0.5);
        for _ in 0..3 {
            w.push_u32(0);
        }
    }
    // BmsCmd
    w.push_u8(0);
    w.push_u8(0);
    w.push_u8(0);
    w.push_u8(0);
    for _ in 0..40 {
        w.push_u8(0);
    }
    for _ in 0..12 {
        w.push_u8(0);
    }
    w.push_u8(0);
    w.push_u8(0);
    w.push_u8(0); // gpio
    w.push_u32(0); // reserve
    w.push_u32(0x1234_5678); // crc
    w.finish()
}

fn build_g1_lowcmd_cdr_oracle() -> Vec<u8> {
    let mut w = CdrLeOracle::new();
    w.push_u8(0); // mode_pr
    w.push_u8(5); // mode_machine
    for i in 0..35usize {
        w.push_u8(if i < 29 { 1 } else { 0 });
        w.push_f32(0.25);
        w.push_f32(0.0);
        w.push_f32(1.0);
        w.push_f32(40.0);
        w.push_f32(1.5);
        w.push_u32(0); // reserve
    }
    for _ in 0..4 {
        w.push_u32(0);
    }
    w.push_u32(0x8765_4321);
    w.finish()
}

#[test]
fn go2_mujoco_and_g1_bridge_configs_parse_and_partition_routes() {
    let go2_path = workspace_root().join("graphs/go2.mujoco.bridge.yaml");
    let go2_cfg = BridgeConfig::from_file(&go2_path).expect("go2.mujoco.bridge.yaml validates");
    assert_eq!(go2_cfg.domain_id, 0);
    assert_eq!(go2_cfg.typed_mappings().len(), 1);
    assert_eq!(go2_cfg.typed_mappings()[0].1.dds_topic, "/sportmodestate");
    assert_eq!(go2_cfg.typed_mappings()[0].1.cerulion_topic, "/go2/odom");
    assert_eq!(go2_cfg.raw_mappings().len(), 1);
    assert_eq!(go2_cfg.raw_mappings()[0].dds_topic, "/lowstate");
    assert_eq!(go2_cfg.raw_mappings()[0].ros_type, "unitree_go/LowState");
    assert_eq!(go2_cfg.raw_mappings()[0].cerulion_topic, "/go2/lowstate");

    let g1_path = workspace_root().join("graphs/g1.bridge.yaml");
    let g1_cfg = BridgeConfig::from_file(&g1_path).expect("g1.bridge.yaml validates");
    assert_eq!(g1_cfg.domain_id, 0);
    assert_eq!(g1_cfg.typed_mappings().len(), 1);
    assert_eq!(g1_cfg.typed_mappings()[0].1.dds_topic, "/sportmodestate");
    assert_eq!(g1_cfg.typed_mappings()[0].1.cerulion_topic, "/g1/odom");
    assert_eq!(g1_cfg.raw_mappings().len(), 1);
    assert_eq!(g1_cfg.raw_mappings()[0].dds_topic, "/lowstate");
    assert_eq!(g1_cfg.raw_mappings()[0].ros_type, "unitree_hg/LowState");
    assert_eq!(g1_cfg.raw_mappings()[0].cerulion_topic, "/g1/lowstate");

    // Verify shipped g1_bridge.yaml declares all 4 required dds_bridge ports
    // and keeps its odom topic in sync with g1.bridge.yaml.
    let g1_graph_path = workspace_root().join("graphs/g1_bridge.yaml");
    let g1_graph_yaml =
        std::fs::read_to_string(&g1_graph_path).expect("read graphs/g1_bridge.yaml");
    let g1_graph: cerulion_core::graph::config::GraphConfig =
        serde_yaml::from_str(&g1_graph_yaml).expect("graphs/g1_bridge.yaml parses as GraphConfig");
    let bridge_node = g1_graph
        .nodes
        .iter()
        .find(|n| n.node_type == "dds_bridge")
        .expect("g1_bridge.yaml contains a dds_bridge node");
    let port_names: Vec<&str> = bridge_node
        .outputs
        .iter()
        .map(|o| o.name.as_str())
        .collect();
    assert_eq!(
        port_names,
        vec!["cloud", "odom", "twist", "request_json"],
        "g1_bridge.yaml must declare all four fixed dds_bridge output ports"
    );
    let odom_out = bridge_node
        .outputs
        .iter()
        .find(|o| o.name == "odom")
        .expect("odom output");
    assert_eq!(
        odom_out.topic.as_deref(),
        Some(g1_cfg.typed_mappings()[0].1.cerulion_topic.as_str()),
        "g1_bridge.yaml odom topic must match g1.bridge.yaml"
    );
}

#[test]
fn store_codec_resolves_all_go2_and_g1_unitree_types() {
    let codec = bridge_codec_with_store(&[schemas_dir()]);
    for ty in [
        "unitree_go/IMUState",
        "unitree_go/MotorState",
        "unitree_go/MotorCmd",
        "unitree_go/BmsState",
        "unitree_go/BmsCmd",
        "unitree_go/LowState",
        "unitree_go/LowCmd",
        "unitree_go/Go2FrontVideoData",
        "unitree_hg/IMUState",
        "unitree_hg/MotorState",
        "unitree_hg/MotorCmd",
        "unitree_hg/LowState",
        "unitree_hg/LowCmd",
    ] {
        assert!(schema_supported(&codec, ty), "{ty} must be resolved");
        assert!(codec.schema_hash(ty).is_some(), "{ty} must have hash");
    }
    assert_ne!(
        codec.schema_hash("unitree_go/LowState"),
        codec.schema_hash("unitree_hg/LowState"),
        "Go2 and G1 LowState schemas must have distinct hashes"
    );
    assert_ne!(
        codec.schema_hash("unitree_go/IMUState"),
        codec.schema_hash("unitree_hg/IMUState"),
        "unitree_go (int8) and unitree_hg (int16) IMUState must have distinct hashes"
    );
}

fn nested_elem_field<'a>(v: &'a FrameValueKind<'a>, name: &str) -> Option<&'a FrameValueKind<'a>> {
    match v {
        FrameValueKind::Nested(n) => n.field(name),
        other => panic!("expected Nested array element, got {other:?}"),
    }
}

#[test]
fn unitree_go_lowstate_cdr_transcodes_byte_exact_and_roundtrips() {
    let codec = bridge_codec_with_store(&[schemas_dir()]);
    let cdr = build_go2_lowstate_cdr_oracle();

    let frame = codec
        .decode("unitree_go/LowState", CdrEndianness::Little, &cdr, 7, 1000)
        .expect("unitree_go/LowState decodes");
    let frame2 = codec
        .decode("unitree_go/LowState", CdrEndianness::Little, &cdr, 7, 1000)
        .expect("second decode");
    assert_eq!(frame, frame2, "decode must be bit-deterministic");

    let hdr = WireHeader::read_from_buf(&frame).expect("header parses");
    assert_eq!(
        hdr.schema_hash,
        codec.schema_hash("unitree_go/LowState").unwrap()
    );
    assert_eq!(hdr.sequence, 7);
    assert_eq!(hdr.timestamp_ns, 1000);
    assert_eq!(
        hdr.offset_table_count, 0,
        "unitree_go/LowState is fully fixed-size"
    );

    let reencoded = codec
        .encode("unitree_go/LowState", CdrEndianness::Little, &frame)
        .expect("round-trip encode");
    assert_eq!(
        reencoded, cdr,
        "encode(decode(cdr)) must be byte-identical to hand oracle"
    );

    let (walker, warnings) = FrameWalker::new(load_unitree_schemas_for_walker());
    assert!(warnings.is_empty(), "walker warnings: {warnings:?}");
    let fv = walker
        .walk_by_hash(&frame)
        .expect("walker decodes unitree_go/LowState");

    assert_eq!(fv.field("tick"), Some(&FrameValueKind::U32(123_456)));
    assert_eq!(fv.field("crc"), Some(&FrameValueKind::U32(0xDEAD_BEEF)));
    assert_eq!(fv.field("power_v"), Some(&FrameValueKind::F32(29.5)));
    assert_eq!(fv.field("temperature_ntc1"), Some(&FrameValueKind::I8(35)));

    match fv.field("imu_state") {
        Some(FrameValueKind::Nested(imu)) => {
            assert_eq!(imu.field("temperature"), Some(&FrameValueKind::I8(32)));
            match imu.field("accelerometer") {
                Some(FrameValueKind::PrimArray(a)) => {
                    assert_eq!(a.iter_f32().collect::<Vec<_>>(), vec![0.0, 0.0, 9.75]);
                }
                other => panic!("imu_state.accelerometer: {other:?}"),
            }
        }
        other => panic!("imu_state: {other:?}"),
    }

    match fv.field("motor_state") {
        Some(FrameValueKind::Array(motors)) => {
            assert_eq!(motors.len(), 20);
            assert_eq!(
                nested_elem_field(&motors[0], "mode"),
                Some(&FrameValueKind::U8(1))
            );
            assert_eq!(
                nested_elem_field(&motors[5], "q"),
                Some(&FrameValueKind::F32(5.0 * 0.125))
            );
            assert_eq!(
                nested_elem_field(&motors[11], "temperature"),
                Some(&FrameValueKind::I8(41))
            );
            assert_eq!(
                nested_elem_field(&motors[12], "mode"),
                Some(&FrameValueKind::U8(0))
            );
        }
        other => panic!("motor_state: {other:?}"),
    }

    match fv.field("bms_state") {
        Some(FrameValueKind::Nested(bms)) => {
            assert_eq!(bms.field("soc"), Some(&FrameValueKind::U8(88)));
            assert_eq!(bms.field("current"), Some(&FrameValueKind::I32(-1200)));
        }
        other => panic!("bms_state: {other:?}"),
    }
}

#[test]
fn unitree_hg_lowstate_cdr_transcodes_byte_exact_and_roundtrips() {
    let codec = bridge_codec_with_store(&[schemas_dir()]);
    let cdr = build_g1_lowstate_cdr_oracle();

    let frame = codec
        .decode("unitree_hg/LowState", CdrEndianness::Little, &cdr, 11, 2000)
        .expect("unitree_hg/LowState decodes");
    let frame2 = codec
        .decode("unitree_hg/LowState", CdrEndianness::Little, &cdr, 11, 2000)
        .expect("second decode");
    assert_eq!(frame, frame2, "decode must be bit-deterministic");

    let hdr = WireHeader::read_from_buf(&frame).expect("header parses");
    assert_eq!(
        hdr.schema_hash,
        codec.schema_hash("unitree_hg/LowState").unwrap()
    );
    assert_eq!(
        hdr.offset_table_count, 0,
        "unitree_hg/LowState is fully fixed-size"
    );

    let reencoded = codec
        .encode("unitree_hg/LowState", CdrEndianness::Little, &frame)
        .expect("round-trip encode");
    assert_eq!(
        reencoded, cdr,
        "encode(decode(cdr)) must be byte-identical to hand oracle"
    );

    let (walker, warnings) = FrameWalker::new(load_unitree_schemas_for_walker());
    assert!(warnings.is_empty(), "walker warnings: {warnings:?}");
    let fv = walker
        .walk_by_hash(&frame)
        .expect("walker decodes unitree_hg/LowState");

    assert_eq!(fv.field("mode_machine"), Some(&FrameValueKind::U8(5)));
    assert_eq!(fv.field("tick"), Some(&FrameValueKind::U32(987_654)));
    assert_eq!(fv.field("crc"), Some(&FrameValueKind::U32(0xCAFE_BABE)));

    match fv.field("imu_state") {
        Some(FrameValueKind::Nested(imu)) => {
            assert_eq!(imu.field("temperature"), Some(&FrameValueKind::I16(310)));
            match imu.field("accelerometer") {
                Some(FrameValueKind::PrimArray(a)) => {
                    assert_eq!(a.iter_f32().collect::<Vec<_>>(), vec![0.0, 0.0, 9.8125]);
                }
                other => panic!("imu_state.accelerometer: {other:?}"),
            }
        }
        other => panic!("imu_state: {other:?}"),
    }

    match fv.field("motor_state") {
        Some(FrameValueKind::Array(motors)) => {
            assert_eq!(motors.len(), 35);
            assert_eq!(
                nested_elem_field(&motors[0], "mode"),
                Some(&FrameValueKind::U8(1))
            );
            assert_eq!(
                nested_elem_field(&motors[28], "q"),
                Some(&FrameValueKind::F32(28.0 * 0.0625))
            );
            assert_eq!(
                nested_elem_field(&motors[28], "vol"),
                Some(&FrameValueKind::F32(48.0))
            );
            assert_eq!(
                nested_elem_field(&motors[29], "mode"),
                Some(&FrameValueKind::U8(0))
            );
        }
        other => panic!("motor_state: {other:?}"),
    }
}

#[test]
fn unitree_go_and_hg_lowcmd_roundtrip_and_truncated_errors_loudly() {
    let codec = bridge_codec_with_store(&[schemas_dir()]);

    let go2_cmd = build_go2_lowcmd_cdr_oracle();
    let go2_frame = codec
        .decode("unitree_go/LowCmd", CdrEndianness::Little, &go2_cmd, 0, 10)
        .expect("unitree_go/LowCmd decodes");
    assert_eq!(
        codec
            .encode("unitree_go/LowCmd", CdrEndianness::Little, &go2_frame)
            .expect("unitree_go/LowCmd encodes"),
        go2_cmd
    );

    let g1_cmd = build_g1_lowcmd_cdr_oracle();
    let g1_frame = codec
        .decode("unitree_hg/LowCmd", CdrEndianness::Little, &g1_cmd, 0, 10)
        .expect("unitree_hg/LowCmd decodes");
    assert_eq!(
        codec
            .encode("unitree_hg/LowCmd", CdrEndianness::Little, &g1_frame)
            .expect("unitree_hg/LowCmd encodes"),
        g1_cmd
    );

    // Truncated CDR payload must fail loudly with Truncated.
    let err = codec
        .decode(
            "unitree_hg/LowState",
            CdrEndianness::Little,
            &g1_cmd[..16],
            0,
            0,
        )
        .unwrap_err();
    assert!(
        matches!(err, CdrCodecError::Truncated { .. }),
        "expected Truncated, got {err:?}"
    );
}
