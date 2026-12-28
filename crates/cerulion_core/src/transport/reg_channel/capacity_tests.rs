// SPDX-License-Identifier: AGPL-3.0-only

use std::io::Read as _;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

use iceoryx2::config::Config;
use iceoryx2::prelude::NodeBuilder;

use super::*;
use crate::testing::{
    child_iceoryx_config, IsolatedRoot, CHILD_IOX2_PREFIX_ENV, CHILD_IOX2_ROOT_ENV,
};

const WRITER_SLOT_ENV: &str = "CER_TEST_REG_WRITER_SLOT";
const DEADLINE: Duration = Duration::from_secs(10);

fn node(config: &Config) -> Node<CerService> {
    NodeBuilder::new().config(config).create().unwrap()
}

fn advertised_record(slot: usize) -> RegRecord {
    RegRecord {
        topic: format!("/capacity/writer{slot}"),
        schema_hash: 0x1234_0000 + slot as u64,
    }
}

#[test]
#[ignore = "subprocess for the registration capacity test"]
fn raw_writer_process() {
    let Some(config) = child_iceoryx_config() else {
        return;
    };
    let slot = std::env::var(WRITER_SLOT_ENV).unwrap().parse().unwrap();
    let node = node(&config);
    let writer = RegistrationChannel::open(&node).unwrap();
    let record = advertised_record(slot);
    assert!(writer.register(&record.topic, record.schema_hash));
    assert_eq!(std::io::stdin().read(&mut [0]).unwrap(), 0);
}

struct WriterProcess(Child);

impl WriterProcess {
    fn start(root: &IsolatedRoot, slot: usize) -> Self {
        Self(
            Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "transport::reg_channel::capacity_tests::raw_writer_process",
                    "--ignored",
                    "--nocapture",
                ])
                .env(CHILD_IOX2_ROOT_ENV, &root.root)
                .env(CHILD_IOX2_PREFIX_ENV, &root.prefix)
                .env(WRITER_SLOT_ENV, slot.to_string())
                .stdin(Stdio::piped())
                .stdout(Stdio::null())
                .spawn()
                .unwrap(),
        )
    }

    fn stop(mut self) {
        drop(self.0.stdin.take());
        let start = Instant::now();
        loop {
            if let Some(status) = self.0.try_wait().unwrap() {
                assert!(status.success(), "writer exited with {status}");
                return;
            }
            assert!(start.elapsed() < DEADLINE, "writer did not exit on EOF");
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

impl Drop for WriterProcess {
    fn drop(&mut self) {
        if !matches!(self.0.try_wait(), Ok(Some(_))) {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
}

fn receive(
    reader: &mut RegistrationReader,
    expected: &[RegRecord],
    mut writer: Option<&mut WriterProcess>,
) -> bool {
    let start = Instant::now();
    let mut records = Vec::new();
    let mut seen = BTreeMap::new();
    while start.elapsed() < DEADLINE {
        reader.drain(&mut records);
        for record in records.drain(..) {
            seen.insert(record.topic, record.schema_hash);
        }
        if expected
            .iter()
            .all(|r| seen.get(&r.topic) == Some(&r.schema_hash))
        {
            return true;
        }
        if let Some(child) = &mut writer {
            if let Some(status) = child.0.try_wait().unwrap() {
                assert!(!status.success(), "writer exited before seeing EOF");
                return false;
            }
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    panic!("timed out waiting for registrations; received: {seen:?}");
}

#[test]
fn fresh_service_delivers_records_from_distinct_processes_and_reuses_slots() {
    let mut observed = Vec::new();
    for (tag, count) in [("rg20", 20), ("rg21", 21), ("rg32", 32), ("rg64", 64)] {
        let root = IsolatedRoot::mint(tag);
        let node = node(&root.config());
        let mut reader = RegistrationReader::open(&node).unwrap();
        let factory = open_control_service(&node).unwrap();
        let caps = factory.static_config();
        assert_eq!(factory.dynamic_config().number_of_subscribers(), 1);
        let mut writers = Vec::new();
        let mut expected = Vec::new();
        for slot in 1..=count {
            let mut writer = WriterProcess::start(&root, slot);
            let record = advertised_record(slot);
            if receive(
                &mut reader,
                std::slice::from_ref(&record),
                Some(&mut writer),
            ) {
                writers.push(writer);
                expected.push(record);
            }
        }
        eprintln!(
            "attempted={count} received={} max_nodes={} max_publishers={} max_subscribers={}",
            writers.len(),
            caps.max_nodes(),
            caps.max_publishers(),
            caps.max_subscribers(),
        );
        assert_eq!(
            factory.dynamic_config().number_of_publishers(),
            writers.len()
        );

        if writers.len() == count && count == 64 {
            let err = RegistrationChannel::open(&node)
                .err()
                .expect("writer limit");
            assert!(err.to_string().contains("ExceedsMaxSupportedPublishers"));
            assert_eq!(factory.dynamic_config().number_of_publishers(), 64);
        }

        drop(reader);
        assert_eq!(factory.dynamic_config().number_of_subscribers(), 0);
        let mut reader = RegistrationReader::open(&node).unwrap();
        assert!(receive(&mut reader, &expected, None));
        let live = writers.len();
        writers.pop().unwrap().stop();
        assert_eq!(factory.dynamic_config().number_of_publishers(), live - 1);
        let mut replacement = WriterProcess::start(&root, count + 1);
        assert!(receive(
            &mut reader,
            &[advertised_record(count + 1)],
            Some(&mut replacement)
        ));
        writers.push(replacement);
        assert_eq!(factory.dynamic_config().number_of_publishers(), live);
        for writer in &mut writers {
            drop(writer.0.stdin.take());
        }
        for writer in writers {
            writer.stop();
        }
        assert_eq!(factory.dynamic_config().number_of_publishers(), 0);
        observed.push((
            live,
            caps.max_nodes(),
            caps.max_publishers(),
            caps.max_subscribers(),
        ));
    }
    assert_eq!(
        observed,
        [
            (20, 68, 64, 4),
            (21, 68, 64, 4),
            (32, 68, 64, 4),
            (64, 68, 64, 4)
        ]
    );
}

#[test]
fn existing_service_keeps_its_capacity_and_still_exchanges_records() {
    let root = IsolatedRoot::mint("rgold");
    let legacy_node = node(&root.config());
    let name = REG_CHANNEL_SERVICE_NAME.try_into().unwrap();
    let legacy = legacy_node
        .service_builder(&name)
        .publish_subscribe::<[u8]>()
        .subscriber_max_buffer_size(256)
        .max_subscribers(4)
        .max_publishers(64)
        .open_or_create()
        .unwrap();
    assert_eq!(legacy.static_config().max_nodes(), 20);
    let legacy_reader = legacy.subscriber_builder().create().unwrap();

    let node = node(&root.config());
    let mut reader = RegistrationReader::open(&node).unwrap();
    let record = advertised_record(1);
    let mut writer = WriterProcess::start(&root, 1);
    assert!(receive(
        &mut reader,
        std::slice::from_ref(&record),
        Some(&mut writer)
    ));
    {
        let start = Instant::now();
        let sample = loop {
            if let Some(sample) = legacy_reader.receive().unwrap() {
                break sample;
            }
            assert!(
                start.elapsed() < DEADLINE,
                "legacy reader missed the record"
            );
            std::thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(decode_record(sample.payload()).unwrap(), record);
    }
    writer.stop();
    assert_eq!(legacy.dynamic_config().number_of_publishers(), 0);
    assert_eq!(
        open_control_service(&node)
            .unwrap()
            .static_config()
            .max_nodes(),
        20
    );

    drop(reader);
    drop(legacy_reader);
    drop(legacy);
    let _recreated = RegistrationReader::open(&node).unwrap();
    assert_eq!(
        open_control_service(&node)
            .unwrap()
            .static_config()
            .max_nodes(),
        68
    );
}

#[test]
fn a_writer_creates_the_service_once_for_many_topics() {
    let root = IsolatedRoot::mint("rgmany");
    let mut config = root.config();
    config.defaults.publish_subscribe.max_nodes = 80;
    let node = node(&config);
    let writer = RegistrationChannel::open(&node).unwrap();
    let records: Vec<_> = (1..=90).map(advertised_record).collect();
    for record in &records {
        assert!(writer.register(&record.topic, record.schema_hash));
    }
    let mut reader = RegistrationReader::open(&node).unwrap();
    assert!(receive(&mut reader, &records, None));
    let factory = open_control_service(&node).unwrap();
    assert_eq!(factory.dynamic_config().number_of_publishers(), 1);
    assert_eq!(factory.static_config().max_nodes(), 80);
}
