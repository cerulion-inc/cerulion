// SPDX-License-Identifier: AGPL-3.0-only
//! Integration tests for `cerulion.provenance` MCAP Metadata records:
//! round-trip via both `BagReader` and the independent upstream `mcap` crate,
//! byte determinism, unindexed finalized bags, and absence on plain bags.

use std::collections::BTreeMap;
use std::path::PathBuf;

use cerulion_bag::legacy_fixture::{write_upstream_bag_with_options, UpstreamBagOptions};
use cerulion_bag::{
    BagProvenance, BagReader, BagWriter, BagWriterConfig, TopicSchema, KEY_BINARY_SHA256,
    KEY_CERULION_VERSION, KEY_GIT_COMMIT, KEY_GIT_DIRTY, KEY_TARGET_ARCH, KEY_TARGET_OS,
    PROVENANCE_METADATA_NAME,
};

fn tmp(tag: &str) -> PathBuf {
    static C: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let n = C.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let p = std::env::temp_dir().join(format!(
        "cerulion_bag_prov_{}_{}_{tag}.mcap",
        std::process::id(),
        n
    ));
    let _ = std::fs::remove_file(&p);
    p
}

fn sample_topics() -> Vec<TopicSchema> {
    vec![TopicSchema {
        topic: "/sensor".into(),
        schema_name: "std_msgs/Float64".into(),
        schema_hash: 0x1234,
        wire_fixed_size: 8,
    }]
}

#[test]
fn provenance_metadata_round_trips_through_reader_and_upstream_mcap() {
    let path = tmp("roundtrip");
    let prov = BagProvenance::current();
    let entries = prov.to_metadata();

    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &sample_topics()).unwrap();
    w.write_metadata(PROVENANCE_METADATA_NAME, &entries)
        .unwrap();
    w.write_chunk(|c| c.write_message("/sensor", 0, 100, 100, &[&[0u8; 8]]))
        .unwrap();
    w.finalize().unwrap();

    // Read via BagReader APIs.
    let reader = BagReader::open(&path).unwrap();
    let by_name = reader
        .metadata_by_name(PROVENANCE_METADATA_NAME)
        .unwrap()
        .expect("cerulion.provenance record present");
    assert_eq!(by_name.name, PROVENANCE_METADATA_NAME);
    assert_eq!(by_name.metadata, entries);
    assert_eq!(
        by_name.metadata.get(KEY_TARGET_ARCH).map(String::as_str),
        Some(std::env::consts::ARCH)
    );
    assert_eq!(
        by_name.metadata.get(KEY_TARGET_OS).map(String::as_str),
        Some(std::env::consts::OS)
    );
    assert_eq!(
        by_name
            .metadata
            .get(KEY_CERULION_VERSION)
            .map(String::as_str),
        Some(env!("CARGO_PKG_VERSION"))
    );
    assert!(by_name.metadata.contains_key(KEY_GIT_COMMIT));
    assert!(by_name.metadata.contains_key(KEY_GIT_DIRTY));
    assert!(by_name.metadata.contains_key(KEY_BINARY_SHA256));

    let parsed = reader.provenance().unwrap().expect("parsed provenance");
    assert_eq!(parsed, prov);
    assert!(reader
        .metadata_by_name("nonexistent.meta")
        .unwrap()
        .is_none());

    // Independent upstream mcap crate oracle.
    let raw = std::fs::read(&path).unwrap();
    let summary = mcap::Summary::read(&raw)
        .unwrap()
        .expect("finalized summary");
    assert_eq!(summary.metadata_indexes.len(), 1);
    assert_eq!(summary.metadata_indexes[0].name, PROVENANCE_METADATA_NAME);
    let mcap_meta = mcap::read::metadata(&raw, &summary.metadata_indexes[0]).unwrap();
    assert_eq!(mcap_meta.name, PROVENANCE_METADATA_NAME);
    assert_eq!(mcap_meta.metadata, entries);

    std::fs::remove_file(&path).ok();
}

#[test]
fn provenance_metadata_is_readable_when_summary_metadata_index_is_omitted() {
    let base = tmp("base_unindexed");
    let mut w = BagWriter::create(&base, BagWriterConfig::default(), &sample_topics()).unwrap();
    w.write_chunk(|c| c.write_message("/sensor", 0, 100, 100, &[&[1u8; 8]]))
        .unwrap();
    w.finalize().unwrap();

    let mut kv = BTreeMap::new();
    kv.insert(KEY_GIT_COMMIT.to_string(), "abcdef123456".to_string());
    kv.insert(KEY_GIT_DIRTY.to_string(), "false".to_string());
    kv.insert(KEY_TARGET_ARCH.to_string(), "aarch64".to_string());
    kv.insert(KEY_TARGET_OS.to_string(), "linux".to_string());
    kv.insert(KEY_BINARY_SHA256.to_string(), "00".repeat(32));
    kv.insert(KEY_CERULION_VERSION.to_string(), "2.1.0".to_string());

    let unindexed = tmp("unindexed");
    let raw_base = std::fs::read(&base).unwrap();
    let rewritten = write_upstream_bag_with_options(
        &raw_base,
        &UpstreamBagOptions {
            repeat_channels: true,
            use_attachment_index: true,
            use_metadata_index: false,
            use_chunk_index: true,
            use_statistics: true,
            zstd: false,
        },
        &[],
        &[(PROVENANCE_METADATA_NAME, kv.clone())],
    );
    std::fs::write(&unindexed, &rewritten).unwrap();

    // Confirm upstream summary really omitted metadata_indexes.
    let summary = mcap::Summary::read(&rewritten).unwrap().expect("summary");
    assert!(summary.metadata_indexes.is_empty());

    // BagReader still finds the data-section metadata record.
    let reader = BagReader::open(&unindexed).unwrap();
    let found = reader
        .metadata_by_name(PROVENANCE_METADATA_NAME)
        .unwrap()
        .expect("unindexed provenance found");
    assert_eq!(found.metadata, kv);
    let prov = reader.provenance().unwrap().expect("parsed provenance");
    assert_eq!(prov.target_arch, "aarch64");
    assert_eq!(prov.target_os, "linux");
    assert_eq!(reader.metadata().unwrap().len(), 1);

    std::fs::remove_file(&base).ok();
    std::fs::remove_file(&unindexed).ok();
}

#[test]
fn plain_bag_without_provenance_returns_none() {
    let path = tmp("plain");
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &sample_topics()).unwrap();
    w.write_chunk(|c| c.write_message("/sensor", 0, 100, 100, &[&[0u8; 8]]))
        .unwrap();
    w.finalize().unwrap();

    let reader = BagReader::open(&path).unwrap();
    assert!(reader.provenance().unwrap().is_none());
    assert!(reader
        .metadata_by_name(PROVENANCE_METADATA_NAME)
        .unwrap()
        .is_none());
    assert!(reader.metadata().unwrap().is_empty());

    std::fs::remove_file(&path).ok();
}

#[test]
fn identical_provenance_writes_are_byte_identical() {
    let a = tmp("det_a");
    let b = tmp("det_b");
    let prov = BagProvenance {
        git_commit: "112233445566".to_string(),
        git_dirty: "false".to_string(),
        target_arch: "x86_64".to_string(),
        target_os: "linux".to_string(),
        binary_sha256: "ab".repeat(32),
        cerulion_version: "2.1.0".to_string(),
        extra: BTreeMap::new(),
    };
    let entries = prov.to_metadata();
    for path in [&a, &b] {
        let mut w = BagWriter::create(path, BagWriterConfig::default(), &sample_topics()).unwrap();
        w.write_metadata(PROVENANCE_METADATA_NAME, &entries)
            .unwrap();
        w.write_chunk(|c| c.write_message("/sensor", 0, 100, 100, &[&[0u8; 8]]))
            .unwrap();
        w.finalize().unwrap();
    }
    assert_eq!(std::fs::read(&a).unwrap(), std::fs::read(&b).unwrap());
    std::fs::remove_file(&a).ok();
    std::fs::remove_file(&b).ok();
}
