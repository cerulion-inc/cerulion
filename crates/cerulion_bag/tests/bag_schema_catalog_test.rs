// SPDX-License-Identifier: AGPL-3.0-only
//! The bag's schema-provenance attachment, through a REAL bag.
//!
//! `catalog.rs`'s in-module tests pin the pure encode/prune/normalize algebra
//! against hand oracles. This file pins the FILE-level contract the writer and
//! reader make to each other, which those cannot see:
//!
//! - a written catalog reads back EQUAL to the hand-built one, and its docs
//!   really are the verbatim text (a byte compare, not a name compare);
//! - a bag with NO catalog — every earlier recording, and every all-built-in
//!   one — reads `None` SILENTLY and is otherwise byte-identical, so the feature
//!   cannot have changed what an existing bag looks like;
//! - a bag whose attachment is CORRUPT still opens, still reports its channels,
//!   and answers `None` rather than failing the open (the warn-never-refuse
//!   contract that keeps a playable bag playable);
//! - the attachment is byte-DETERMINISTIC — two runs of the same input produce
//!   identical files, extending the writer's existing determinism gate over the
//!   new bytes.
//!
//! Parallel-safe: each test writes its own uniquely-named file, no transport.

use std::path::PathBuf;

use cerulion_bag::{
    BagReader, BagSchemaCatalog, BagWriter, BagWriterConfig, TopicSchema, SCHEMA_DOCS_ATTACHMENT,
};
use cerulion_core::{SchemaDoc, SchemaEncoding, SchemaHashName};

fn tempdir() -> PathBuf {
    static C: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let n = C.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let p = std::env::temp_dir().join(format!(
        "cerulion_bag_cat_{}_{}_{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos(),
        n
    ));
    std::fs::create_dir_all(&p).unwrap();
    p
}

const LOWSTATE_TEXT: &str = "# a vendor type nobody's desk compiled\nuint8 head\ngo/Bms bms\n";
const BMS_TEXT: &str = "uint8 soc\nuint16 volt\n";

/// A SECOND hash binding, deliberately ordered so it is not already first.
///
/// R1: `oracle()` carried exactly ONE `SchemaHashName`, which made
/// `two_runs_carrying_the_same_catalog_are_byte_identical`'s
/// `shuffled.hashes.reverse()` a NO-OP — so `encode()`'s normalization of the
/// HASH list was pinned by nothing, and a variant normalizing only `docs`
/// produced byte-identical files and passed. This one sorts BELOW
/// `LOWSTATE_HASH`, so the normalized order and the constructed order differ and
/// a reversal is a real permutation.
const BMS_HASH: u64 = 0x0123_4567_89AB_CDEF;
const LOWSTATE_HASH: u64 = 0xABCD_1234_5678_9F00;

/// The hand oracle: one vendor root + its one nested custom, plus the hash→name
/// bindings for the attach-mode channels recorded as `"unknown"`.
fn oracle() -> BagSchemaCatalog {
    BagSchemaCatalog::new(
        vec![
            SchemaDoc {
                qualified: "go/LowState".into(),
                encoding: SchemaEncoding::Msg,
                text: LOWSTATE_TEXT.into(),
                deps: vec!["go/Bms".into()],
            },
            SchemaDoc {
                qualified: "go/Bms".into(),
                encoding: SchemaEncoding::Msg,
                text: BMS_TEXT.into(),
                deps: vec![],
            },
        ],
        vec![
            SchemaHashName {
                schema_hash: LOWSTATE_HASH,
                qualified: "go/LowState".into(),
            },
            SchemaHashName {
                schema_hash: BMS_HASH,
                qualified: "go/Bms".into(),
            },
        ],
    )
}

fn topics() -> Vec<TopicSchema> {
    vec![TopicSchema {
        topic: "/lowstate".into(),
        schema_name: "go/LowState".into(),
        schema_hash: LOWSTATE_HASH,
        wire_fixed_size: 0,
    }]
}

/// Write a bag carrying `catalog` (when `Some`) plus one frame.
fn write_bag(path: &std::path::Path, catalog: Option<&BagSchemaCatalog>) {
    let payload: Vec<u8> = vec![0x7Eu8; 16];
    let mut w = BagWriter::create(path, BagWriterConfig::default(), &topics()).unwrap();
    if let Some(c) = catalog {
        w.write_schema_catalog(c).unwrap();
    }
    w.write_chunk(|c| c.write_message("/lowstate", 0, 100, 100, &[&payload[..]]))
        .unwrap();
    w.finalize().unwrap();
}

#[test]
fn a_written_catalog_reads_back_equal_and_carries_verbatim_text() {
    let dir = tempdir();
    let path = dir.join("with.mcap");
    let expected = oracle();
    write_bag(&path, Some(&expected));

    let reader = BagReader::open(&path).unwrap();
    let got = reader
        .schema_catalog()
        .expect("the bag must carry its schema provenance");
    assert_eq!(got, expected, "the catalog round-trips through a real bag");

    // The TEXT is what a desk decodes from — assert the bytes, not just the name.
    let low = got
        .docs
        .iter()
        .find(|d| d.qualified == "go/LowState")
        .expect("root doc");
    assert_eq!(low.text, LOWSTATE_TEXT);
    assert_eq!(low.deps, vec!["go/Bms".to_string()]);
    let bms = got
        .docs
        .iter()
        .find(|d| d.qualified == "go/Bms")
        .expect("closure member");
    assert_eq!(bms.text, BMS_TEXT);

    // The hash binding is what NAMES an attach-mode channel recorded "unknown".
    assert_eq!(
        got.name_for_hash(0xABCD_1234_5678_9F00),
        Some("go/LowState")
    );

    // The frames are untouched by any of this.
    let msgs: Vec<_> = reader
        .messages()
        .unwrap()
        .collect::<Result<Vec<_>, _>>()
        .unwrap();
    assert_eq!(msgs.len(), 1);
    assert_eq!(msgs[0].data, vec![0x7Eu8; 16]);
}

#[test]
fn a_bag_without_a_catalog_reads_none_and_is_byte_identical_to_an_empty_one() {
    let dir = tempdir();
    let absent = dir.join("absent.mcap");
    let empty = dir.join("empty.mcap");
    write_bag(&absent, None);
    // An EMPTY catalog must write nothing at all — the all-built-in recording.
    write_bag(&empty, Some(&BagSchemaCatalog::empty()));

    assert!(
        BagReader::open(&absent).unwrap().schema_catalog().is_none(),
        "a pre-catalog bag carries no provenance and says so quietly"
    );
    assert!(BagReader::open(&empty).unwrap().schema_catalog().is_none());
    assert_eq!(
        std::fs::read(&absent).unwrap(),
        std::fs::read(&empty).unwrap(),
        "an empty catalog must leave the bag BYTE-identical — a recording of \
         built-in types only cannot grow an attachment"
    );
    // ...and the attachment genuinely is not there (not merely undecodable).
    assert!(BagReader::open(&absent)
        .unwrap()
        .attachment(SCHEMA_DOCS_ATTACHMENT)
        .unwrap()
        .is_none());
}

/// A catalog payload this build cannot read leaves the bag fully playable.
///
/// The corruption is written as a WELL-FORMED MCAP attachment carrying a bad
/// payload — NOT by overwriting bytes in the finished file. Byte-patching a
/// finalized bag also breaks the attachment CRC and the DataEnd CRC, so the
/// `mcap` crate rejects the whole file and the test would prove nothing about
/// this crate's decode path. A well-formed attachment with an unreadable body is
/// also the shape the real cases take: a bag written by a NEWER cerulion (a
/// catalog version this build does not read) and a hand-edited one.
#[test]
fn an_unreadable_catalog_payload_leaves_the_bag_playable_and_answers_none() {
    let dir = tempdir();
    let payload: Vec<u8> = vec![0x7Eu8; 16];

    for (tag, body) in [
        ("garbage", b"not json at all".to_vec()),
        ("future", {
            // A catalog from a FUTURE cerulion: valid JSON, version bumped.
            let mut v: serde_json::Value =
                serde_json::from_slice(&oracle().encode().unwrap()).unwrap();
            v["version"] = serde_json::json!(cerulion_bag::SCHEMA_CATALOG_WITHDRAWAL_VERSION + 1);
            serde_json::to_vec(&v).unwrap()
        }),
    ] {
        let path = dir.join(format!("{tag}.mcap"));
        let mut w = BagWriter::create(&path, BagWriterConfig::default(), &topics()).unwrap();
        w.write_attachment(SCHEMA_DOCS_ATTACHMENT, "application/json", 0, 0, &body)
            .unwrap();
        w.write_chunk(|c| c.write_message("/lowstate", 0, 100, 100, &[&payload[..]]))
            .unwrap();
        w.finalize().unwrap();

        let reader = BagReader::open(&path).unwrap();
        assert!(
            reader.schema_catalog().is_none(),
            "[{tag}] an unreadable catalog is None — never a panic, never a half-read set"
        );
        // The attachment IS there — so `None` really came from the decode, not
        // from the reader failing to find it (which would make this vacuous).
        assert!(reader.attachment(SCHEMA_DOCS_ATTACHMENT).unwrap().is_some());
        // The bag is still a bag: channels and frames unaffected.
        let chans = reader.channels().unwrap();
        assert!(chans.iter().any(|c| c.topic == "/lowstate"), "[{tag}]");
        let msgs: Vec<_> = reader
            .messages()
            .unwrap()
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        assert_eq!(
            msgs.len(),
            1,
            "[{tag}] an unreadable catalog costs no frame"
        );
        assert_eq!(msgs[0].data, payload, "[{tag}]");
    }
}

#[test]
fn two_runs_carrying_the_same_catalog_are_byte_identical() {
    let dir = tempdir();
    let a = dir.join("a.mcap");
    let b = dir.join("b.mcap");
    write_bag(&a, Some(&oracle()));

    // Build the SAME content in a different order, mutating the PUBLIC fields
    // AFTER construction so the normalising constructor is bypassed — the writer
    // must not leak the caller's accumulation order into the file. (This is a
    // real regression pin: encoding `self` verbatim fails
    // here.)
    //
    // BOTH lists must be permuted, and BOTH must really move — R1 found the
    // `hashes` half unpinned because `oracle()` carried one binding, making its
    // reversal a no-op and leaving `encode()`'s hash normalization free to be
    // deleted. The precondition below is what keeps that from silently
    // recurring if a future edit trims the fixture.
    let mut shuffled = oracle();
    assert!(
        shuffled.docs.len() >= 2 && shuffled.hashes.len() >= 2,
        "PRECONDITION: both lists need >= 2 entries or `reverse()` is a no-op and \
         this test pins nothing: docs={} hashes={}",
        shuffled.docs.len(),
        shuffled.hashes.len()
    );
    shuffled.docs.reverse();
    shuffled.hashes.reverse();
    assert_ne!(
        shuffled.hashes,
        oracle().hashes,
        "PRECONDITION: the reversal must actually PERMUTE the hash list"
    );
    assert_ne!(
        shuffled.docs,
        oracle().docs,
        "PRECONDITION: the reversal must actually PERMUTE the doc list"
    );
    write_bag(&b, Some(&shuffled));

    assert_eq!(
        std::fs::read(&a).unwrap(),
        std::fs::read(&b).unwrap(),
        "the schema attachment must be byte-deterministic like the rest of the bag"
    );
}

#[test]
fn schema_catalog_merges_multiple_copies_in_file_order_including_unfinalized() {
    let dir = tempdir();
    let path = dir.join("multi.mcap");
    let payload: Vec<u8> = vec![0x5Au8; 16];

    let early = BagSchemaCatalog::new(
        vec![SchemaDoc {
            qualified: "go/Bms".into(),
            encoding: SchemaEncoding::Msg,
            text: BMS_TEXT.into(),
            deps: vec![],
        }],
        vec![SchemaHashName {
            schema_hash: BMS_HASH,
            qualified: "go/Bms".into(),
        }],
    );
    let late = BagSchemaCatalog::new(
        vec![SchemaDoc {
            qualified: "go/LowState".into(),
            encoding: SchemaEncoding::Msg,
            text: LOWSTATE_TEXT.into(),
            deps: vec!["go/Bms".into()],
        }],
        vec![SchemaHashName {
            schema_hash: LOWSTATE_HASH,
            qualified: "go/LowState".into(),
        }],
    );

    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &topics()).unwrap();
    w.write_schema_catalog(&early).unwrap();
    w.write_chunk(|c| c.write_message("/lowstate", 0, 100, 100, &[&payload[..]]))
        .unwrap();
    w.write_schema_catalog(&late).unwrap();
    w.write_chunk(|c| c.write_message("/lowstate", 1, 200, 200, &[&payload[..]]))
        .unwrap();

    // Snapshot BEFORE finalize (simulating SIGKILL / unfinalized file):
    // BagReader::schema_catalog() must still merge both copies via the
    // data-section scan fallback.
    let unfinalized_path = dir.join("multi_unfinalized.mcap");
    std::fs::copy(&path, &unfinalized_path).unwrap();
    let unfinalized_reader = BagReader::open(&unfinalized_path).unwrap();
    let got_unfinalized = unfinalized_reader
        .schema_catalog()
        .expect("unfinalized bag must merge both schema catalog copies");
    assert_eq!(got_unfinalized, oracle());

    // Finalized bag: BagReader::schema_catalog() merges every copy from the
    // summary attachment index.
    w.finalize().unwrap();
    let reader = BagReader::open(&path).unwrap();
    let copies: Vec<_> = reader
        .attachments()
        .unwrap()
        .into_iter()
        .filter(|a| a.name == SCHEMA_DOCS_ATTACHMENT)
        .collect();
    assert_eq!(copies.len(), 2, "precondition: two catalog copies on disk");
    let got = reader
        .schema_catalog()
        .expect("finalized bag must merge both schema catalog copies");
    assert_eq!(got, oracle());
}

fn plain_doc(name: &str) -> SchemaDoc {
    SchemaDoc {
        qualified: name.into(),
        encoding: SchemaEncoding::Msg,
        text: "uint32 a\n".into(),
        deps: vec![],
    }
}

fn plain_binding(name: &str, schema_hash: u64) -> SchemaHashName {
    SchemaHashName {
        qualified: name.into(),
        schema_hash,
    }
}

/// Version 1 copies only add. A later partial closure can carry a nested type's
/// text without the binding an earlier copy gave it, and that binding stays.
#[test]
fn a_later_version_1_copy_never_removes_an_earlier_binding() {
    let early = BagSchemaCatalog::new(
        vec![plain_doc("acme/Leaf")],
        vec![plain_binding("acme/Leaf", 1)],
    );
    let late = BagSchemaCatalog::new(
        vec![plain_doc("acme/Leaf"), plain_doc("acme/Root")],
        vec![plain_binding("acme/Root", 2)],
    );
    let path = tempdir().join("additive.mcap");
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &topics()).unwrap();
    w.write_schema_catalog(&early).unwrap();
    w.write_schema_catalog(&late).unwrap();
    w.finalize().unwrap();

    let got = BagReader::open(&path).unwrap().schema_catalog().unwrap();
    assert_eq!(got.name_for_hash(1), Some("acme/Leaf"));
    assert_eq!(got.name_for_hash(2), Some("acme/Root"));
}

/// A withdrawal is a copy of its own at version 2. A reader that knows only
/// version 1 refuses that copy alone and still reads every definition.
#[test]
fn an_explicit_withdrawal_removes_only_its_own_bindings_and_costs_older_readers_nothing() {
    let early = BagSchemaCatalog::new(
        vec![plain_doc("acme/Root"), plain_doc("acme/Other")],
        vec![
            plain_binding("acme/Root", 1),
            plain_binding("acme/Other", 2),
        ],
    );
    let late = BagSchemaCatalog::new(
        vec![plain_doc("acme/Root"), plain_doc("acme/Leaf")],
        vec![plain_binding("acme/Leaf", 3)],
    );
    let path = tempdir().join("withdrawn.mcap");
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &topics()).unwrap();
    w.write_schema_catalog(&early).unwrap();
    w.write_schema_catalog(&late).unwrap();
    w.write_schema_catalog(&BagSchemaCatalog::withdrawal(vec![
        plain_binding("acme/Root", 1),
        // Names another type than the file bound to this hash.
        plain_binding("acme/Stale", 2),
    ]))
    .unwrap();
    w.write_schema_catalog(&BagSchemaCatalog::withdrawal(vec![]))
        .unwrap();
    w.finalize().unwrap();

    let reader = BagReader::open(&path).unwrap();
    let got = reader.schema_catalog().unwrap();
    assert_eq!(got.name_for_hash(1), None);
    assert_eq!(got.name_for_hash(2), Some("acme/Other"));
    assert_eq!(got.name_for_hash(3), Some("acme/Leaf"));
    assert_eq!(got.docs.len(), 3);

    let copies: Vec<serde_json::Value> = reader
        .attachments()
        .unwrap()
        .iter()
        .filter(|a| a.name == SCHEMA_DOCS_ATTACHMENT)
        .map(|a| serde_json::from_slice(&a.data).unwrap())
        .collect();
    let versions: Vec<_> = copies.iter().map(|c| c["version"].as_u64()).collect();
    assert_eq!(versions, [Some(1), Some(1), Some(2)]);
    for v1 in &copies[..2] {
        let mut keys: Vec<_> = v1.as_object().unwrap().keys().cloned().collect();
        keys.sort();
        assert_eq!(keys, ["docs", "hashes", "version"]);
    }
    assert_eq!(copies[2]["docs"], serde_json::json!([]));
}

/// The field has a meaning only from version 2 on.
#[test]
fn a_version_1_copy_cannot_withdraw() {
    let bytes = br#"{"version":1,"docs":[],"hashes":[],
        "withdrawn":[{"schema_hash":1,"qualified":"acme/Root"}]}"#;
    assert!(BagSchemaCatalog::decode(bytes).unwrap().is_empty());
}

#[test]
fn schema_catalog_skips_corrupt_or_future_copies_without_losing_valid_ones() {
    let dir = tempdir();
    let payload: Vec<u8> = vec![0x3Cu8; 16];
    let valid = oracle();
    let future_bytes = {
        let mut v: serde_json::Value = serde_json::from_slice(&valid.encode().unwrap()).unwrap();
        v["version"] = serde_json::json!(cerulion_bag::SCHEMA_CATALOG_WITHDRAWAL_VERSION + 1);
        serde_json::to_vec(&v).unwrap()
    };

    // 1. Corrupt first + valid second -> preserves valid second.
    let p1 = dir.join("corrupt_first.mcap");
    let mut w1 = BagWriter::create(&p1, BagWriterConfig::default(), &topics()).unwrap();
    w1.write_attachment(
        SCHEMA_DOCS_ATTACHMENT,
        "application/json",
        0,
        0,
        b"not json",
    )
    .unwrap();
    w1.write_schema_catalog(&valid).unwrap();
    w1.write_chunk(|c| c.write_message("/lowstate", 0, 100, 100, &[&payload[..]]))
        .unwrap();
    w1.finalize().unwrap();
    assert_eq!(
        BagReader::open(&p1).unwrap().schema_catalog(),
        Some(valid.clone()),
        "a corrupt first copy must not shadow a valid second copy"
    );

    // 2. Valid first + future-version second -> preserves valid first.
    let p2 = dir.join("corrupt_second.mcap");
    let mut w2 = BagWriter::create(&p2, BagWriterConfig::default(), &topics()).unwrap();
    w2.write_schema_catalog(&valid).unwrap();
    w2.write_attachment(
        SCHEMA_DOCS_ATTACHMENT,
        "application/json",
        0,
        0,
        &future_bytes,
    )
    .unwrap();
    w2.write_chunk(|c| c.write_message("/lowstate", 0, 100, 100, &[&payload[..]]))
        .unwrap();
    w2.finalize().unwrap();
    assert_eq!(
        BagReader::open(&p2).unwrap().schema_catalog(),
        Some(valid),
        "a future-version second copy must not lose definitions from a valid first copy"
    );

    // 3. All copies corrupt/future -> None.
    let p3 = dir.join("all_corrupt.mcap");
    let mut w3 = BagWriter::create(&p3, BagWriterConfig::default(), &topics()).unwrap();
    w3.write_attachment(SCHEMA_DOCS_ATTACHMENT, "application/json", 0, 0, b"bad")
        .unwrap();
    w3.write_attachment(
        SCHEMA_DOCS_ATTACHMENT,
        "application/json",
        0,
        0,
        &future_bytes,
    )
    .unwrap();
    w3.write_chunk(|c| c.write_message("/lowstate", 0, 100, 100, &[&payload[..]]))
        .unwrap();
    w3.finalize().unwrap();
    assert!(
        BagReader::open(&p3).unwrap().schema_catalog().is_none(),
        "when every catalog copy is unreadable, schema_catalog() answers None"
    );
}

#[test]
fn schema_catalog_merges_reordered_attachment_indexes_in_offset_order() {
    let dir = tempdir();
    let path = dir.join("reordered_idx.mcap");
    let payload: Vec<u8> = vec![0x5Au8; 16];
    const COLLIDING_HASH: u64 = 0xCAFE_BABE_0000_1234;

    let early = BagSchemaCatalog::new(
        vec![SchemaDoc {
            qualified: "acme/Old".into(),
            encoding: SchemaEncoding::Msg,
            text: "uint32 a\n".into(),
            deps: vec![],
        }],
        vec![SchemaHashName {
            schema_hash: COLLIDING_HASH,
            qualified: "acme/Old".into(),
        }],
    );
    let late = BagSchemaCatalog::new(
        vec![SchemaDoc {
            qualified: "acme/New".into(),
            encoding: SchemaEncoding::Msg,
            text: "uint32 a\n".into(),
            deps: vec![],
        }],
        vec![SchemaHashName {
            schema_hash: COLLIDING_HASH,
            qualified: "acme/New".into(),
        }],
    );

    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &topics()).unwrap();
    w.write_schema_catalog(&early).unwrap();
    w.write_chunk(|c| c.write_message("/lowstate", 0, 100, 100, &[&payload[..]]))
        .unwrap();
    w.write_schema_catalog(&late).unwrap();
    w.write_chunk(|c| c.write_message("/lowstate", 1, 200, 200, &[&payload[..]]))
        .unwrap();
    w.finalize().unwrap();

    // Rewrite the summary section to swap the two AttachmentIndex records while
    // keeping their data-section offsets intact, then recompute summary_crc.
    let mut bytes = std::fs::read(&path).unwrap();
    let tail_len = 9 + 20 + 8;
    let footer_body = bytes.len() - tail_len + 9;
    let summary_start =
        u64::from_le_bytes(bytes[footer_body..footer_body + 8].try_into().unwrap()) as usize;
    let summary_offset_start =
        u64::from_le_bytes(bytes[footer_body + 8..footer_body + 16].try_into().unwrap()) as usize;

    let mut pos = summary_start;
    let mut att_spans: Vec<(usize, usize)> = Vec::new();
    while pos < summary_offset_start {
        let op = bytes[pos];
        let len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
        let end = pos + 9 + len;
        if op == 0x0A {
            att_spans.push((pos, end));
        }
        pos = end;
    }
    assert_eq!(
        att_spans.len(),
        2,
        "precondition: two AttachmentIndex records"
    );
    assert_eq!(
        att_spans[0].1, att_spans[1].0,
        "precondition: contiguous AttachmentIndex records"
    );
    let first = bytes[att_spans[0].0..att_spans[0].1].to_vec();
    let second = bytes[att_spans[1].0..att_spans[1].1].to_vec();
    let start = att_spans[0].0;
    bytes[start..start + second.len()].copy_from_slice(&second);
    bytes[start + second.len()..start + second.len() + first.len()].copy_from_slice(&first);

    let crc_pos = footer_body + 16;
    let new_crc = crc32fast::hash(&bytes[summary_start..crc_pos]);
    bytes[crc_pos..crc_pos + 4].copy_from_slice(&new_crc.to_le_bytes());

    let reordered_path = dir.join("reordered_idx_swapped.mcap");
    std::fs::write(&reordered_path, &bytes).unwrap();

    // Verify precondition: summary.attachment_indexes is now in reverse offset order.
    let summary = mcap::Summary::read(&bytes).unwrap().unwrap();
    assert_eq!(summary.attachment_indexes.len(), 2);
    assert!(
        summary.attachment_indexes[0].offset > summary.attachment_indexes[1].offset,
        "precondition: later attachment index must appear first in summary"
    );

    let reader = BagReader::open(&reordered_path).unwrap();
    let cat = reader
        .schema_catalog()
        .expect("reordered summary must still yield merged catalog");
    assert_eq!(
        cat.name_for_hash(COLLIDING_HASH),
        Some("acme/New"),
        "later data-section copy must win even when AttachmentIndex records are reversed"
    );
}
