// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion bag migrate` of a recording made with the schema hash before hash
//! recipe 4.
//!
//! Every hash here is a literal. The recorded ones are wire captures taken under
//! the earlier recipe (the 2026-07-27 Jazzy capture of
//! `geometry_msgs/PoseStamped` and `sensor_msgs/Imu`), the current ones are the
//! values a stock ROS 2 publisher under `rmw_cerulion` puts on the wire now
//! (`LIVE_RMW_MEASURED_HASHES` in `native_ros2_messages`), and the custom type's
//! two hashes are streams assembled from literals. No hash is computed by the
//! code under test and pasted back. The bags are hand-built frames.
//!
//! No transport: parallel-safe, a unique tempdir per test.

#![cfg(unix)]

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use cerulion_bag::legacy_fixture::{downgrade_bag_to_v1, restamp_bag_with_earlier_hash_editing};
use cerulion_bag::{BagReader, BagSchemaCatalog, BagWriter, BagWriterConfig, TopicSchema};
use cerulion_cli_engine::bag_hash_remap::EarlierHashes;
use cerulion_cli_engine::bag_migrate::{
    bag_migrate, MigrateOptions, MigrateOutcome, MigrationStamp, GRAPH_ATTACHMENT,
    MIGRATION_ATTACHMENT,
};
use cerulion_cli_engine::error::CliResult;
use cerulion_core::wire::{fnv1a_hash, WireHeader};
use cerulion_core::{SchemaDoc, SchemaEncoding, SchemaHashName};

/// `geometry_msgs/PoseStamped`: carries `std_msgs/Header`, so its hash moved.
const POSE_STAMPED_EARLIER: u64 = 0x7bae_8da2_598b_0993;
const POSE_STAMPED_CURRENT: u64 = 0x3fc2_d60f_d831_0b34;
/// `sensor_msgs/Imu`: carries `std_msgs/Header`, so its hash moved.
const IMU_EARLIER: u64 = 0xa993_49e4_f040_ba93;
const IMU_CURRENT: u64 = 0x9601_8018_53cd_9e4a;
/// `geometry_msgs/Pose`: fixed only, the same hash under both recipes.
const POSE_BOTH: u64 = 0x8db0_61f3_f9ba_ff7d;
/// A hash no definition reproduces.
const NOBODY: u64 = 0x0123_4567_89ab_cdef;

const FIXED_STAMP_NS: u64 = 1_753_000_000_000_000_000;

fn frame(hash: u64, seq: u32, stamp_ns: u64, payload: &[u8]) -> Vec<u8> {
    let total = WireHeader::SIZE + payload.len();
    let header = WireHeader {
        schema_hash: hash,
        total_size: total as u32,
        offset_table_offset: 0,
        offset_table_count: 0,
        sequence: seq,
        timestamp_ns: stamp_ns,
        step_tag: cerulion_core::wire::StepTag::UNTAGGED,
    };
    let mut buf = vec![0u8; total];
    header.write_to_buf(&mut buf[..WireHeader::SIZE]);
    buf[WireHeader::SIZE..].copy_from_slice(payload);
    buf
}

/// `(sequence, stamp, payload)`.
type Spec = (u32, u64, &'static [u8]);

const SPEC: [Spec; 3] = [
    (7, 1_000_000_000, &[0xDE, 0xAD]),
    (8, 1_010_000_000, &[0xBE, 0xEF, 0x01]),
    (9, 1_020_000_000, &[0x42]),
];

/// One channel of a fixture: topic, schema name, the hash a current build
/// records and the hash the earlier release recorded.
struct Chan {
    topic: &'static str,
    name: &'static str,
    current: u64,
    recorded: u64,
}

const POSE_STAMPED: Chan = Chan {
    topic: "/pose",
    name: "geometry_msgs/PoseStamped",
    current: POSE_STAMPED_CURRENT,
    recorded: POSE_STAMPED_EARLIER,
};
const IMU: Chan = Chan {
    topic: "/imu",
    name: "sensor_msgs/Imu",
    current: IMU_CURRENT,
    recorded: IMU_EARLIER,
};
const KEPT: Chan = Chan {
    topic: "/kept",
    name: "geometry_msgs/Pose",
    current: POSE_BOTH,
    recorded: POSE_BOTH,
};

/// A bag as the release before hash recipe 4 wrote it: every channel stamped
/// with its recorded hash in the descriptor and in every frame, the catalog
/// and the `extra` attachments as given.
fn earlier_bag(
    dir: &Path,
    chans: &[&Chan],
    catalog: Option<&BagSchemaCatalog>,
    extra: &[(&str, &[u8])],
    v1: bool,
) -> PathBuf {
    earlier_bag_editing(dir, chans, catalog, extra, v1, |_, _| {})
}

fn earlier_bag_editing(
    dir: &Path,
    chans: &[&Chan],
    catalog: Option<&BagSchemaCatalog>,
    extra: &[(&str, &[u8])],
    v1: bool,
    edit: impl FnMut(&str, &mut Vec<u8>),
) -> PathBuf {
    let path = dir.join("current.mcap");
    let schemas: Vec<TopicSchema> = chans
        .iter()
        .map(|c| TopicSchema {
            topic: c.topic.to_string(),
            schema_name: c.name.to_string(),
            schema_hash: c.current,
            wire_fixed_size: 0,
        })
        .collect();
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &schemas).expect("create");
    if let Some(c) = catalog {
        w.write_schema_catalog(c).expect("catalog");
    }
    for (name, data) in extra {
        w.write_attachment(name, "application/json", 3, 4, data)
            .expect("attachment");
    }
    w.write_chunk(|scope| {
        for c in chans {
            for s in SPEC {
                let f = frame(c.current, s.0, s.1, s.2);
                scope.write_message(c.topic, s.0, s.1, s.1 + 5, &[&f[..]])?;
            }
        }
        Ok(())
    })
    .expect("chunk");
    w.finalize().expect("finalize");
    let hashes: BTreeMap<String, u64> = chans
        .iter()
        .map(|c| (c.topic.to_string(), c.recorded))
        .collect();
    let mut bytes =
        restamp_bag_with_earlier_hash_editing(&std::fs::read(&path).unwrap(), &hashes, edit);
    if v1 {
        bytes = downgrade_bag_to_v1(&bytes);
    }
    let out = dir.join("earlier.mcap");
    std::fs::write(&out, bytes).unwrap();
    out
}

fn migrate_with(input: &Path, out: &Path, dry_run: bool) -> CliResult<MigrateOutcome> {
    let mut confirm = |_: &str| -> CliResult<bool> { unreachable!("--yes or --dry-run") };
    bag_migrate(
        input,
        &MigrateOptions {
            out: Some(out.to_path_buf()),
            dry_run,
            assume_yes: !dry_run,
            ..Default::default()
        },
        MigrationStamp::at_epoch_ns(FIXED_STAMP_NS),
        false,
        &mut confirm,
    )
    .map(|r| r.outcome)
}

fn migrate(input: &Path, out: &Path) -> CliResult<MigrateOutcome> {
    migrate_with(input, out, false)
}

/// The refusal text of a migration that must not write, and proof that it wrote
/// nothing: no output and no scratch file.
fn refusal(input: &Path, dir: &Path) -> String {
    let out = dir.join("out.mcap");
    let err = migrate(input, &out).unwrap_err().to_string();
    assert!(!out.exists(), "a refused migration writes no output");
    let scratch: Vec<_> = std::fs::read_dir(dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.starts_with(".migrating."))
        .collect();
    assert!(scratch.is_empty(), "no scratch left behind: {scratch:?}");
    err
}

/// The user frames of a bag as `(topic, sequence, log, publish, bytes)`.
fn frames_of(path: &Path) -> Vec<(String, u32, u64, u64, Vec<u8>)> {
    let r = BagReader::open(path).unwrap();
    r.messages()
        .unwrap()
        .map(|m| m.unwrap())
        .filter(|m| !m.topic.starts_with("__cerulion/"))
        .map(|m| (m.topic, m.sequence, m.log_time, m.publish_time, m.data))
        .collect()
}

/// What a migrated bag must hold for `chans`: each channel's frames, in file
/// order, stamped with its CURRENT hash (hand-built).
fn oracle(chans: &[&Chan]) -> Vec<(String, u32, u64, u64, Vec<u8>)> {
    chans
        .iter()
        .flat_map(|c| {
            SPEC.iter().map(|s| {
                (
                    c.topic.to_string(),
                    s.0,
                    s.1,
                    s.1 + 5,
                    frame(c.current, s.0, s.1, s.2),
                )
            })
        })
        .collect()
}

fn descriptors(path: &Path) -> BTreeMap<String, (u32, u64)> {
    BagReader::open(path)
        .unwrap()
        .channels()
        .unwrap()
        .into_iter()
        .filter(|c| !c.topic.starts_with("__cerulion/"))
        .map(|c| {
            let d = c.descriptor.expect("a Cerulion descriptor");
            (c.topic, (d.hash_recipe, d.schema_hash))
        })
        .collect()
}

fn record_of(path: &Path) -> serde_json::Value {
    let r = BagReader::open(path).unwrap();
    let a = r
        .attachments()
        .unwrap()
        .into_iter()
        .find(|a| a.name == MIGRATION_ATTACHMENT)
        .expect("a migration record");
    serde_json::from_slice(&a.data).unwrap()
}

fn json_topics(v: &serde_json::Value) -> Vec<String> {
    v.as_array()
        .map(|a| a.iter().map(|t| t.as_str().unwrap().to_string()).collect())
        .unwrap_or_default()
}

/// A recording of types whose hash moved, and of one that kept it, is written
/// with the current hash on every channel, descriptor and frame. This is the
/// case `bag migrate` refused before this release.
#[test]
fn a_recipe_3_recording_is_migrated_to_the_current_hash() {
    let dir = tempfile::tempdir().unwrap();
    let chans = [&POSE_STAMPED, &IMU, &KEPT];
    let input = earlier_bag(dir.path(), &chans, None, &[], false);
    let before = std::fs::read(&input).unwrap();
    assert_eq!(
        descriptors(&input),
        BTreeMap::from([
            ("/pose".to_string(), (3, POSE_STAMPED_EARLIER)),
            ("/imu".to_string(), (3, IMU_EARLIER)),
            ("/kept".to_string(), (3, POSE_BOTH)),
        ]),
        "PRECONDITION: the fixture is a recipe 3 recording"
    );

    let out = dir.path().join("migrated.mcap");
    assert_eq!(migrate(&input, &out).unwrap(), MigrateOutcome::Written);

    assert_eq!(
        descriptors(&out),
        BTreeMap::from([
            ("/pose".to_string(), (4, POSE_STAMPED_CURRENT)),
            ("/imu".to_string(), (4, IMU_CURRENT)),
            ("/kept".to_string(), (4, POSE_BOTH)),
        ])
    );
    assert_eq!(frames_of(&out), oracle(&chans));
    assert!(
        matches!(
            BagReader::open(&out).unwrap().completeness().unwrap(),
            cerulion_bag::BagCompleteness::Finalized
        ),
        "the migrated bag is a finalized bag"
    );
    assert_eq!(
        std::fs::read(&input).unwrap(),
        before,
        "the input is never modified"
    );

    let record = record_of(&out);
    assert_eq!(
        json_topics(&record["hash_recipe_upgraded_topics"]),
        ["/imu", "/kept", "/pose"],
        "sorted, and a type that kept its hash is listed: its descriptor changed recipe"
    );
    assert!(
        record.get("wire_header_upgraded_topics").is_none(),
        "no 32-byte header here: the key is absent"
    );
}

/// A recording with the 32-byte header AND the earlier hash is upgraded in one
/// pass: the 40-byte layout and the current hash.
#[test]
fn a_32_byte_header_recipe_3_recording_is_migrated_in_one_pass() {
    let dir = tempfile::tempdir().unwrap();
    let chans = [&IMU, &POSE_STAMPED];
    let input = earlier_bag(dir.path(), &chans, None, &[], true);
    let r = BagReader::open(&input).unwrap();
    assert_eq!(
        r.legacy_wire_header_topics().unwrap(),
        vec!["/imu".to_string(), "/pose".to_string()],
        "PRECONDITION: 32-byte headers"
    );
    drop(r);

    let out = dir.path().join("migrated.mcap");
    assert_eq!(migrate(&input, &out).unwrap(), MigrateOutcome::Written);

    assert_eq!(frames_of(&out), oracle(&chans));
    assert_eq!(
        descriptors(&out),
        BTreeMap::from([
            ("/imu".to_string(), (4, IMU_CURRENT)),
            ("/pose".to_string(), (4, POSE_STAMPED_CURRENT)),
        ])
    );
    assert!(BagReader::open(&out)
        .unwrap()
        .legacy_wire_header_topics()
        .unwrap()
        .is_empty());
    let record = record_of(&out);
    assert_eq!(
        json_topics(&record["wire_header_upgraded_topics"]),
        ["/imu", "/pose"]
    );
    assert_eq!(
        json_topics(&record["hash_recipe_upgraded_topics"]),
        ["/imu", "/pose"]
    );
}

fn prefixed(bytes: &mut Vec<u8>, text: &str) {
    bytes.extend_from_slice(&(text.len() as u64).to_le_bytes());
    bytes.extend_from_slice(text.as_bytes());
}

/// `acme/Inner { string label }`, assembled from literals: name, fixed size,
/// field name, field type.
fn inner_hash() -> u64 {
    let mut b = Vec::new();
    prefixed(&mut b, "acme/Inner");
    b.extend_from_slice(&0u64.to_le_bytes());
    prefixed(&mut b, "label");
    prefixed(&mut b, "string");
    fnv1a_hash(&b)
}

/// `acme/Outer { acme/Inner inner }` (a variable reference): the earlier recipe
/// names the target only, the current one folds its hash.
fn outer_hash(current: bool) -> u64 {
    let mut b = Vec::new();
    prefixed(&mut b, "acme/Outer");
    b.extend_from_slice(&0u64.to_le_bytes());
    prefixed(&mut b, "inner");
    prefixed(&mut b, "acme/Inner");
    if current {
        b.extend_from_slice(&inner_hash().to_le_bytes());
    }
    fnv1a_hash(&b)
}

fn doc(qualified: &str, text: &str, deps: &[&str]) -> SchemaDoc {
    SchemaDoc {
        qualified: qualified.to_string(),
        encoding: SchemaEncoding::Msg,
        text: text.to_string(),
        deps: deps.iter().map(|d| (*d).to_string()).collect(),
    }
}

fn outer_catalog(binding: u64) -> BagSchemaCatalog {
    BagSchemaCatalog::new(
        vec![
            doc("acme/Inner", "string label\n", &[]),
            doc("acme/Outer", "acme/Inner inner\n", &["acme/Inner"]),
        ],
        vec![SchemaHashName {
            schema_hash: binding,
            qualified: "acme/Outer".to_string(),
        }],
    )
}

/// A custom type the recording defines in its own `__cerulion/schemas.json` is
/// migrated, and the catalog's hash binding of an attach-mode channel names the
/// current hash, so the migrated bag still names the channel's type.
#[test]
fn a_custom_type_and_its_schema_binding_are_written_with_the_current_hash() {
    let dir = tempfile::tempdir().unwrap();
    assert_ne!(outer_hash(false), outer_hash(true), "PRECONDITION");
    let outer = Chan {
        topic: "/outer",
        name: "unknown",
        current: outer_hash(true),
        recorded: outer_hash(false),
    };
    let catalog = outer_catalog(outer_hash(false));
    let input = earlier_bag(
        dir.path(),
        &[&outer, &POSE_STAMPED],
        Some(&catalog),
        &[],
        false,
    );

    let out = dir.path().join("migrated.mcap");
    assert_eq!(migrate(&input, &out).unwrap(), MigrateOutcome::Written);

    assert_eq!(
        descriptors(&out),
        BTreeMap::from([
            ("/outer".to_string(), (4, outer_hash(true))),
            ("/pose".to_string(), (4, POSE_STAMPED_CURRENT)),
        ])
    );
    let served = BagReader::open(&out)
        .unwrap()
        .schema_catalog()
        .expect("the catalog is carried");
    assert_eq!(
        served,
        outer_catalog(outer_hash(true)),
        "the definitions are unchanged and the binding names the current hash"
    );
    assert_eq!(served.name_for_hash(outer_hash(true)), Some("acme/Outer"));
    assert_eq!(served.name_for_hash(outer_hash(false)), None);
}

/// A catalog with no binding to change is copied byte for byte.
#[test]
fn a_catalog_with_no_binding_to_change_is_copied_unchanged() {
    let dir = tempfile::tempdir().unwrap();
    let outer = Chan {
        topic: "/outer",
        name: "acme/Outer",
        current: outer_hash(true),
        recorded: outer_hash(false),
    };
    let catalog = BagSchemaCatalog::new(
        vec![
            doc("acme/Inner", "string label\n", &[]),
            doc("acme/Outer", "acme/Inner inner\n", &["acme/Inner"]),
        ],
        vec![],
    );
    let input = earlier_bag(dir.path(), &[&outer], Some(&catalog), &[], false);
    let out = dir.path().join("migrated.mcap");
    migrate(&input, &out).unwrap();
    let bytes = |p: &Path| {
        BagReader::open(p)
            .unwrap()
            .attachments()
            .unwrap()
            .into_iter()
            .find(|a| a.name == "__cerulion/schemas.json")
            .unwrap()
            .data
    };
    assert_eq!(bytes(&out), bytes(&input));
}

/// A hash no definition reproduces is refused with its topic and hash, writing
/// nothing, and the topics it names are exactly the ones the mapping `bag play`
/// uses leaves as recorded. A channel that maps is not named.
#[test]
fn a_hash_no_definition_reproduces_is_refused_and_agrees_with_bag_play() {
    let dir = tempfile::tempdir().unwrap();
    let mystery = Chan {
        topic: "/mystery",
        name: "acme/NotAType",
        current: POSE_STAMPED_CURRENT,
        recorded: NOBODY,
    };
    let input = earlier_bag(dir.path(), &[&POSE_STAMPED, &mystery], None, &[], false);

    let reader = BagReader::open(&input).unwrap();
    let play = EarlierHashes::for_channels(
        &reader.channels().unwrap(),
        reader.schema_catalog().as_ref(),
        None,
    );
    let served_as_recorded: Vec<&str> = play.unmatched().iter().map(|u| u.topic.as_str()).collect();
    assert_eq!(served_as_recorded, ["/mystery"], "PRECONDITION");
    drop(reader);

    let err = refusal(&input, dir.path());
    assert!(
        err.contains("'/mystery' (0x0123456789abcdef)") && err.contains("1 channel(s)"),
        "names the channel and its hash: {err}"
    );
    assert!(
        !err.contains("'/pose'"),
        "a channel that maps is not named: {err}"
    );
    assert!(
        err.contains("`cerulion bag play` publishes such a channel as recorded"),
        "{err}"
    );
}

/// A recipe 3 channel with no hash at all (hash 0) is served as recorded by
/// `bag play`, so it is refused here rather than given a hash.
#[test]
fn a_recipe_3_channel_with_no_hash_is_refused() {
    let dir = tempfile::tempdir().unwrap();
    let attach = Chan {
        topic: "/attach",
        name: "unknown",
        current: POSE_STAMPED_CURRENT,
        recorded: 0,
    };
    let input = earlier_bag(dir.path(), &[&attach], None, &[], false);
    let err = refusal(&input, dir.path());
    assert!(err.contains("'/attach' (0x0000000000000000)"), "{err}");
}

/// A frame that does not carry the hash its channel recorded is never copied
/// under the current hash: the migration refuses and writes nothing.
#[test]
fn a_frame_that_does_not_carry_the_recorded_hash_refuses_the_migration() {
    let dir = tempfile::tempdir().unwrap();
    let stray: u64 = 0xfeed_face_cafe_beef;
    let input = earlier_bag_editing(dir.path(), &[&POSE_STAMPED], None, &[], false, |_, f| {
        if WireHeader::read_from_buf(f).map(|h| h.sequence) == Some(8) {
            f[..8].copy_from_slice(&stray.to_le_bytes());
        }
    });
    let err = refusal(&input, dir.path());
    assert!(
        err.contains("1 frame(s) on a channel recorded with hash recipe 3")
            && err.contains("do not carry the hash their channel recorded"),
        "{err}"
    );
}

/// The same refusal on a channel whose hash did NOT change (`Pose` is the same
/// hash under both recipes): its frames are checked too, so a stray frame is
/// never copied into the migrated bag.
#[test]
fn a_stray_frame_on_a_channel_that_kept_its_hash_refuses_the_migration() {
    let dir = tempfile::tempdir().unwrap();
    let stray: u64 = 0xfeed_face_cafe_beef;
    let input = earlier_bag_editing(
        dir.path(),
        &[&KEPT, &POSE_STAMPED],
        None,
        &[],
        false,
        |topic, f| {
            if topic == KEPT.topic && WireHeader::read_from_buf(f).map(|h| h.sequence) == Some(8) {
                f[..8].copy_from_slice(&stray.to_le_bytes());
            }
        },
    );
    let err = refusal(&input, dir.path());
    assert!(
        err.contains("1 frame(s) on a channel recorded with hash recipe 3")
            && err.contains("do not carry the hash their channel recorded"),
        "{err}"
    );
}

/// A 32-byte header recording with a stray frame on a channel that kept its
/// hash is refused by `cerulion bag migrate`, writing nothing.
#[test]
fn a_32_byte_header_stray_frame_on_a_channel_that_kept_its_hash_refuses_the_migration() {
    let dir = tempfile::tempdir().unwrap();
    let stray: u64 = 0xfeed_face_cafe_beef;
    let input = earlier_bag_editing(dir.path(), &[&KEPT], None, &[], true, |topic, f| {
        if topic == KEPT.topic && WireHeader::read_from_buf(f).map(|h| h.sequence) == Some(8) {
            f[..8].copy_from_slice(&stray.to_le_bytes());
        }
    });
    let r = BagReader::open(&input).unwrap();
    assert_eq!(
        r.legacy_wire_header_topics().unwrap(),
        vec!["/kept".to_string()],
        "PRECONDITION: 32-byte header on the kept-hash channel"
    );
    drop(r);

    let err = refusal(&input, dir.path());
    assert!(
        err.contains("1 frame(s) on a channel recorded with hash recipe 3")
            && err.contains("do not carry the hash their channel recorded"),
        "{err}"
    );
}

/// `acme/Goal { geometry_msgs/PoseStamped target }` as the workspace defines
/// it, hashed from literals: the earlier recipe names the nested type only, the
/// current one folds its hash (a wire capture). Every nested type is a built-in,
/// so the mapping is exact without any text in the recording.
fn goal_hash(nested: Option<u64>) -> u64 {
    let mut b = Vec::new();
    prefixed(&mut b, "acme/Goal");
    b.extend_from_slice(&0u64.to_le_bytes());
    prefixed(&mut b, "target");
    prefixed(&mut b, "geometry_msgs/PoseStamped");
    if let Some(h) = nested {
        b.extend_from_slice(&h.to_le_bytes());
    }
    fnv1a_hash(&b)
}

/// A custom type that only the workspace `schemas/` folder defines is migrated
/// when the options carry that folder, and refused as unmatched when they do
/// not: the lookup is what finds its current hash.
#[test]
fn a_custom_type_only_the_workspace_defines_needs_the_schemas_dir() {
    let dir = tempfile::tempdir().unwrap();
    let ws = tempfile::tempdir().unwrap();
    std::fs::write(
        ws.path().join("goal.yaml"),
        "schemas:\n  acme/Goal:\n    fields:\n      geometry_msgs/PoseStamped target:\n",
    )
    .unwrap();
    assert_ne!(goal_hash(None), goal_hash(Some(POSE_STAMPED_CURRENT)));
    let goal = Chan {
        topic: "/goal",
        name: "acme/Goal",
        current: goal_hash(Some(POSE_STAMPED_CURRENT)),
        recorded: goal_hash(None),
    };
    let input = earlier_bag(dir.path(), &[&goal], None, &[], false);
    let migrate_in = |schemas_dir: Option<PathBuf>, out: &Path| {
        let mut confirm = |_: &str| -> CliResult<bool> { unreachable!("--yes") };
        bag_migrate(
            &input,
            &MigrateOptions {
                out: Some(out.to_path_buf()),
                assume_yes: true,
                schemas_dir,
                ..Default::default()
            },
            MigrationStamp::at_epoch_ns(FIXED_STAMP_NS),
            false,
            &mut confirm,
        )
        .map(|r| r.outcome)
    };

    let refused = dir.path().join("refused.mcap");
    let err = migrate_in(None, &refused).unwrap_err().to_string();
    assert!(err.contains("'/goal'"), "{err}");
    assert!(!refused.exists(), "a refused migration writes no output");

    let out = dir.path().join("migrated.mcap");
    assert_eq!(
        migrate_in(Some(ws.path().to_path_buf()), &out).unwrap(),
        MigrateOutcome::Written
    );
    assert_eq!(
        descriptors(&out),
        BTreeMap::from([(
            "/goal".to_string(),
            (4, goal_hash(Some(POSE_STAMPED_CURRENT)))
        )])
    );
    assert_eq!(frames_of(&out), oracle(&[&goal]));
}

const MIGRATION_RECORD_STUB: &[u8] = br#"{"version":1,"tool":"cerulion bag migrate","migrated_at_ns":1700000000000000000,"source_bag_file_name":"original.mcap","source_bag_size_bytes":4096,"source_bag_sha256":"aa","stripped":[]}"#;

fn clean_graph_yaml() -> &'static [u8] {
    concat!(
        "name: legacy\n",
        "prefix: replaytest\n",
        "nodes:\n",
        "  - id: pub1\n",
        "    type: test_pub\n",
        "    outputs:\n",
        "      - name: data\n",
        "        schema: test/Data\n",
    )
    .as_bytes()
}

/// A recipe 3 recording that already holds a migration record keeps the
/// one-record refusal, and the text names the real cause (the hash recipe, not
/// the graph) and says `bag play` still plays it. Both code paths: with a graph
/// that parses, and with no graph.
#[test]
fn a_recipe_3_recording_with_a_migration_record_is_refused_naming_the_recipe() {
    for with_graph in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let mut extra: Vec<(&str, &[u8])> = vec![(MIGRATION_ATTACHMENT, MIGRATION_RECORD_STUB)];
        if with_graph {
            extra.push((GRAPH_ATTACHMENT, clean_graph_yaml()));
        }
        let input = earlier_bag(dir.path(), &[&POSE_STAMPED], None, &extra, false);
        let err = refusal(&input, dir.path());
        assert!(
            err.contains("already carries a `__cerulion/migration.json` attachment")
                && err.contains("original.mcap"),
            "with_graph={with_graph}: {err}"
        );
        assert!(
            err.contains("schema hash of an earlier hash recipe"),
            "with_graph={with_graph}: names the real cause: {err}"
        );
        assert!(
            err.contains("`cerulion bag play` still plays this bag"),
            "with_graph={with_graph}: {err}"
        );
        assert!(
            !err.contains("graph does not parse") && !err.contains("graph still"),
            "with_graph={with_graph}: the graph is not the cause: {err}"
        );
    }
}

/// A current bag that holds nothing to upgrade says so and names the recipe.
#[test]
fn a_current_bag_has_nothing_to_migrate_and_the_texts_name_the_recipe() {
    for with_graph in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("current.mcap");
        let schema = TopicSchema {
            topic: "/pose".to_string(),
            schema_name: "geometry_msgs/PoseStamped".to_string(),
            schema_hash: POSE_STAMPED_CURRENT,
            wire_fixed_size: 0,
        };
        let mut w = BagWriter::create(&path, BagWriterConfig::default(), &[schema]).unwrap();
        if with_graph {
            w.write_attachment(
                GRAPH_ATTACHMENT,
                "application/yaml",
                0,
                0,
                clean_graph_yaml(),
            )
            .unwrap();
        }
        w.finalize().unwrap();
        let err = refusal(&path, dir.path());
        assert!(
            err.contains("nothing to migrate") && err.contains("hash recipe 3"),
            "with_graph={with_graph}: {err}"
        );
    }
}

/// `--dry-run` previews the recipe 3 topics and writes nothing.
#[test]
fn a_dry_run_names_the_recipe_3_topics_and_writes_nothing() {
    let dir = tempfile::tempdir().unwrap();
    let input = earlier_bag(dir.path(), &[&POSE_STAMPED, &KEPT], None, &[], false);
    let out = dir.path().join("migrated.mcap");
    let mut confirm = |_: &str| -> CliResult<bool> { unreachable!("dry run") };
    let report = bag_migrate(
        &input,
        &MigrateOptions {
            out: Some(out.clone()),
            dry_run: true,
            ..Default::default()
        },
        MigrationStamp::at_epoch_ns(FIXED_STAMP_NS),
        false,
        &mut confirm,
    )
    .unwrap();
    assert_eq!(report.outcome, MigrateOutcome::DryRun);
    assert!(!out.exists());
    assert!(
        report
            .preview
            .contains("2 topic(s) were recorded with the schema hash of hash recipe 3")
            && report.preview.contains("  /kept\n  /pose\n"),
        "{}",
        report.preview
    );
}

/// Two migrations of one recording with one stamp are byte-identical, and the
/// migrated bag is a fixed point: migrating it again has nothing to do.
#[test]
fn two_migrations_are_byte_identical_and_the_output_is_a_fixed_point() {
    let dir = tempfile::tempdir().unwrap();
    let outer = Chan {
        topic: "/outer",
        name: "unknown",
        current: outer_hash(true),
        recorded: outer_hash(false),
    };
    let catalog = outer_catalog(outer_hash(false));
    let input = earlier_bag(
        dir.path(),
        &[&outer, &IMU, &KEPT],
        Some(&catalog),
        &[],
        true,
    );
    let (a, b) = (dir.path().join("a.mcap"), dir.path().join("b.mcap"));
    migrate(&input, &a).unwrap();
    migrate(&input, &b).unwrap();
    assert_eq!(std::fs::read(&a).unwrap(), std::fs::read(&b).unwrap());

    let again = refusal(&a, dir.path());
    assert!(again.contains("nothing to migrate"), "{again}");
}

/// When an input bag carries multiple `__cerulion/schemas.json` copies (early
/// copy + fuller late copy), `bag migrate` preserves and remaps every
/// definition across both copies.
#[test]
fn migrate_preserves_and_remaps_early_and_late_schema_catalog_copies() {
    let dir = tempfile::tempdir().unwrap();
    let outer = Chan {
        topic: "/outer",
        name: "unknown",
        current: outer_hash(true),
        recorded: outer_hash(false),
    };
    let chans: &[&Chan] = &[&IMU, &outer];
    let path = dir.path().join("multi_cat_current.mcap");
    let schemas: Vec<TopicSchema> = chans
        .iter()
        .map(|c| TopicSchema {
            topic: c.topic.into(),
            schema_name: c.name.into(),
            schema_hash: c.current,
            wire_fixed_size: 0,
        })
        .collect();
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &schemas).unwrap();
    // Early copy: only /imu binding.
    let early = BagSchemaCatalog::new(
        vec![],
        vec![SchemaHashName {
            schema_hash: IMU.recorded,
            qualified: IMU.name.into(),
        }],
    );
    w.write_schema_catalog(&early).unwrap();
    let f0 = frame(IMU.current, 1, 100, &[1, 2]);
    w.write_message(IMU.topic, 1, 100, 100, &[&f0]).unwrap();
    // Late copy: custom outer type doc + its earlier hash binding.
    let late = outer_catalog(outer.recorded);
    w.write_schema_catalog(&late).unwrap();
    let f1 = frame(outer.current, 1, 200, &[3, 4]);
    w.write_message(outer.topic, 1, 200, 200, &[&f1]).unwrap();
    w.finalize().unwrap();

    let mut remap = BTreeMap::new();
    for c in chans {
        if c.current != c.recorded {
            remap.insert(c.topic.to_string(), c.recorded);
        }
    }
    let bytes = std::fs::read(&path).unwrap();
    let recorded_bytes = restamp_bag_with_earlier_hash_editing(&bytes, &remap, |_, _| {});
    let input = dir.path().join("multi_cat_earlier.mcap");
    std::fs::write(&input, recorded_bytes).unwrap();

    let out = dir.path().join("multi_cat_migrated.mcap");
    migrate(&input, &out).expect("migrate succeeds on multi-copy catalog");

    let reader = BagReader::open(&out).unwrap();
    let cat = reader
        .schema_catalog()
        .expect("migrated bag must preserve merged schema catalog");
    assert_eq!(cat.name_for_hash(IMU.current), Some(IMU.name));
    assert_eq!(cat.name_for_hash(outer.current), Some("acme/Outer"));
    assert_eq!(cat.name_for_hash(IMU.recorded), None);
    assert_eq!(cat.name_for_hash(outer.recorded), None);
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/Outer"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/Inner"));
}

/// The later catalog copy binds the outer type's recorded hash to "acme/Outer"
/// and the earlier copy binds the same hash to "acme/Old". Reversing the summary
/// AttachmentIndex order must not let migration write the copies in reverse
/// file order.
#[test]
fn migrate_keeps_later_catalog_binding_when_attachment_index_order_is_reversed() {
    let dir = tempfile::tempdir().unwrap();
    let outer = Chan {
        topic: "/outer",
        name: "unknown",
        current: outer_hash(true),
        recorded: outer_hash(false),
    };
    let path = dir.path().join("reversed_idx_current.mcap");
    let schemas = vec![TopicSchema {
        topic: outer.topic.into(),
        schema_name: outer.name.into(),
        schema_hash: outer.current,
        wire_fixed_size: 0,
    }];
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &schemas).unwrap();
    let early = BagSchemaCatalog::new(
        vec![
            doc("acme/Inner", "string label\n", &[]),
            doc("acme/Outer", "acme/Inner inner\n", &["acme/Inner"]),
        ],
        vec![SchemaHashName {
            schema_hash: outer.recorded,
            qualified: "acme/Old".into(),
        }],
    );
    w.write_schema_catalog(&early).unwrap();
    let f0 = frame(outer.current, 1, 100, &[1, 2]);
    w.write_message(outer.topic, 1, 100, 100, &[&f0]).unwrap();
    let late = outer_catalog(outer.recorded);
    w.write_schema_catalog(&late).unwrap();
    let f1 = frame(outer.current, 2, 200, &[3, 4]);
    w.write_message(outer.topic, 2, 200, 200, &[&f1]).unwrap();
    w.finalize().unwrap();

    let mut remap = BTreeMap::new();
    remap.insert(outer.topic.to_string(), outer.recorded);
    let bytes = std::fs::read(&path).unwrap();
    let mut bytes = restamp_bag_with_earlier_hash_editing(&bytes, &remap, |_, _| {});

    let tail_len = 9 + 20 + 8;
    let footer_body = bytes.len() - tail_len + 9;
    let summary_start =
        u64::from_le_bytes(bytes[footer_body..footer_body + 8].try_into().unwrap()) as usize;
    let summary_offset_start =
        u64::from_le_bytes(bytes[footer_body + 8..footer_body + 16].try_into().unwrap()) as usize;
    let mut pos = summary_start;
    let mut spans: Vec<(usize, usize)> = Vec::new();
    while pos < summary_offset_start {
        let op = bytes[pos];
        let len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
        let end = pos + 9 + len;
        if op == 0x0A {
            spans.push((pos, end));
        }
        pos = end;
    }
    assert_eq!(spans.len(), 2, "precondition: two AttachmentIndex records");
    assert_eq!(
        spans[0].1, spans[1].0,
        "precondition: contiguous index records"
    );
    let first = bytes[spans[0].0..spans[0].1].to_vec();
    let second = bytes[spans[1].0..spans[1].1].to_vec();
    let s = spans[0].0;
    bytes[s..s + second.len()].copy_from_slice(&second);
    bytes[s + second.len()..s + second.len() + first.len()].copy_from_slice(&first);
    let crc_pos = footer_body + 16;
    let crc = test_crc32(&bytes[summary_start..crc_pos]);
    bytes[crc_pos..crc_pos + 4].copy_from_slice(&crc.to_le_bytes());

    let input = dir.path().join("reversed_idx_earlier.mcap");
    std::fs::write(&input, &bytes).unwrap();
    let listed = catalog_bindings_in_summary_order(&input, outer.recorded);
    assert_eq!(
        listed,
        vec![Some("acme/Outer".to_string()), Some("acme/Old".to_string())],
        "precondition: attachments() lists the later copy first"
    );
    let in_cat = BagReader::open(&input).unwrap().schema_catalog().unwrap();
    assert_eq!(
        in_cat.name_for_hash(outer.recorded),
        Some("acme/Outer"),
        "precondition: the input reads the later binding"
    );

    let out = dir.path().join("reversed_idx_migrated.mcap");
    migrate(&input, &out).expect("migrate succeeds");
    let reader = BagReader::open(&out).unwrap();
    let (atts, _) = reader.data_section_attachments_and_metadata().unwrap();
    let copies: Vec<_> = atts
        .iter()
        .filter(|a| a.name == cerulion_bag::SCHEMA_DOCS_ATTACHMENT)
        .map(|a| BagSchemaCatalog::decode(&a.data).unwrap())
        .collect();
    let names: Vec<Option<&str>> = copies
        .iter()
        .map(|c| c.name_for_hash(outer.current))
        .collect();
    let merged = reader.schema_catalog().unwrap();
    eprintln!(
        "MIGRATE_REVERSED output_copy_bindings={names:?} merged={:?}",
        merged.name_for_hash(outer.current)
    );
    assert_eq!(
        merged.name_for_hash(outer.current),
        Some("acme/Outer"),
        "migrated bag must keep the later catalog binding"
    );
}

fn catalog_bindings_in_summary_order(path: &Path, hash: u64) -> Vec<Option<String>> {
    BagReader::open(path)
        .unwrap()
        .attachments()
        .unwrap()
        .iter()
        .filter(|a| a.name == cerulion_bag::SCHEMA_DOCS_ATTACHMENT)
        .map(|a| {
            BagSchemaCatalog::decode(&a.data)
                .unwrap()
                .name_for_hash(hash)
                .map(str::to_string)
        })
        .collect()
}

fn test_crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}
