// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use cerulion_bag::{BagWriter, BagWriterConfig, ProducerAttribution, ProducerRecord, TopicSchema};
use cerulion_core::graph_replay::{RecordedCut, RecordedEndpoint};
use tempfile::TempDir;

const NS: u64 = 1_000_000_000;
fn body(n: u32) -> Vec<u8> {
    n.to_le_bytes().to_vec()
}
fn clock(n: u32) -> Vec<u8> {
    [n.to_le_bytes(), [0; 4]].concat()
}
fn packet(topic: &str, seq: u32, b: &[u8]) -> Vec<u8> {
    let mut h = WireHeader::new(fnv1a_hash(topic.as_bytes()), seq, 9000);
    h.total_size = (WireHeader::SIZE + b.len()) as u32;
    h.offset_table_offset = b.len() as u32;
    [h.as_bytes(), b].concat()
}
fn endpoint(topic: &str, publisher: bool) -> RecordedEndpoint {
    RecordedEndpoint {
        topic: topic.into(),
        publisher,
        schema_hash: fnv1a_hash(topic.as_bytes()),
    }
}
fn take(k: u64, topic: &str, seq: u32, epoch: u64, body: Vec<u8>, writer: u8) -> RecordedTake {
    RecordedTake {
        k,
        topic: topic.into(),
        seq,
        epoch,
        body,
        writer: [writer; 16],
        writer_token: None,
        source_ts: 10 + k as i64,
        received_ts: 20 + k as i64,
    }
}
fn output(topic: &str, cause: u64, seq: u32, b: u32, writer: u8) -> RecordedOutput {
    RecordedOutput {
        topic: topic.into(),
        cause,
        seq,
        ordinal: 0,
        writer: [writer; 16],
        len: 4,
        hash: fnv1a_hash(&body(b)),
    }
}
fn publish(topic: &str, b: u32) -> Emission {
    Emission {
        topic: topic.into(),
        schema_name: "std_msgs/UInt32".into(),
        schema_hash: fnv1a_hash(topic.as_bytes()),
        fixed_size: 4,
        frame: packet(topic, 967, &body(b)),
    }
}
struct Fixture {
    _dir: TempDir,
    path: std::path::PathBuf,
    logs: BTreeMap<String, Recording>,
}
impl Fixture {
    fn new(duplicate: bool) -> Self {
        Self::with_labels(duplicate, None)
    }

    fn with_labels(duplicate: bool, stage_label: Option<u128>) -> Self {
        Self::record(duplicate, stage_label, None)
    }

    fn record(duplicate: bool, stage_label: Option<u128>, sensor_health: Option<u64>) -> Self {
        let dir = TempDir::new().unwrap();
        let path = dir.path().join("inputs.mcap");
        let mut a = Recording {
            endpoints: vec![
                endpoint("/clock", false),
                endpoint("/sensor", false),
                endpoint("/scaled", true),
            ],
            ..Recording::default()
        };
        let mut b = Recording {
            endpoints: vec![
                endpoint("/clock", false),
                endpoint("/tf", false),
                endpoint("/tf_static", false),
                endpoint("/scaled", false),
                endpoint("/plan", true),
            ],
            ..Recording::default()
        };
        let mut c = Recording {
            endpoints: vec![endpoint("/plan", false), endpoint("/next", true)],
            ..Recording::default()
        };
        let mut w = BagWriter::create(&path, BagWriterConfig::default(), &[]).unwrap();
        for t in [
            "/sensor",
            "/scaled",
            "/tf",
            "/tf_static",
            "/clock",
            "/plan",
            "/next",
        ] {
            w.register_topic(&TopicSchema {
                topic: t.into(),
                schema_name: "test/value".into(),
                schema_hash: fnv1a_hash(t.as_bytes()),
                wire_fixed_size: if t == "/clock" { 8 } else { 4 },
            })
            .unwrap();
        }
        for (i, (sensor, offset, base)) in
            [(2, 3, 14), (4, 5, 20), (6, 9, 28)].into_iter().enumerate()
        {
            let seq = i as u32;
            let sec = 41 + seq;
            let epoch = u64::from(sec) * NS;
            let k = u64::from(seq) * 10 + 1;
            for (topic, bits) in [
                ("/sensor", body(sensor)),
                ("/scaled", body(sensor * 2)),
                ("/plan", body(base)),
                ("/next", body(base + 1)),
                ("/tf", body(offset)),
                ("/clock", clock(sec)),
            ] {
                let data = packet(topic, seq, &bits);
                let channel = w.channel_id(topic).unwrap();
                w.write_message(channel, seq, 0, 0, &[&data]).unwrap();
                if duplicate && topic == "/scaled" && seq == 1 {
                    w.write_message(channel, seq + 99, 0, 0, &[&data]).unwrap();
                }
            }
            a.takes.push(take(k, "/clock", seq, epoch, clock(sec), 1));
            a.takes
                .push(take(k + 1, "/sensor", seq, epoch, body(sensor), 2));
            a.outputs.push(output("/scaled", k + 1, seq, sensor * 2, 3));
            b.takes.push(take(k, "/clock", seq, epoch, clock(sec), 1));
            if seq == 0 {
                let data = packet("/tf_static", 0, &body(7));
                w.write_message(w.channel_id("/tf_static").unwrap(), 0, 0, 0, &[&data])
                    .unwrap();
                b.takes
                    .push(take(k + 1, "/tf_static", 0, epoch, body(7), 4));
            }
            b.takes
                .push(take(k + 2, "/tf", seq, epoch, body(offset), 5));
            b.takes
                .push(take(k + 3, "/scaled", seq, epoch, body(sensor * 2), 3));
            b.outputs.push(output("/plan", k + 3, seq, base, 6));
            let mut t = take(k, "/plan", seq, 0, body(base), 0);
            t.writer_token = Some(fnv1a_hash(&[6; 16]));
            c.takes.push(t);
            c.outputs.push(output("/next", k, seq, base + 1, 7));
        }
        if let Some(publisher_id) = stage_label {
            let channel_id = w.channel_id("/scaled").unwrap();
            let bytes = ProducerRecord {
                publisher_id,
                channel_id,
                attribution: ProducerAttribution::CatchUpPrefix { prefix_len: 3 },
            }
            .encode();
            w.write_message(w.frame_producers_channel_id(), 0, 0, 0, &[&bytes])
                .unwrap();
        }
        if let Some(count) = sensor_health {
            let stamp = json!({"version":2,"dropped_unwritten":0,"topics":{"/sensor":{
                "frames_recorded":count,"frames_lost":0,"gap_events":0,
                "single_observed_writer":format!("{:032x}", u128::from_le_bytes([2; 16]))
            }}});
            w.write_attachment(
                cerulion_bagd::RECORD_HEALTH_ATTACHMENT,
                "application/json",
                0,
                0,
                &serde_json::to_vec(&stamp).unwrap(),
            )
            .unwrap();
        }
        w.finalize().unwrap();
        Self {
            _dir: dir,
            path,
            logs: BTreeMap::from([("a".into(), a), ("b".into(), b), ("c".into(), c)]),
        }
    }

    fn execute(
        &self,
        policy: Schedule,
        gain: u32,
        extra: bool,
        omit: bool,
    ) -> Result<(Vec<u32>, Vec<u32>, Value), String> {
        let (mut static_tf, mut dynamic_tf) = (0, 0);
        let mut plans = Vec::new();
        let mut next = Vec::new();
        let report = run(
            &self.logs,
            &self.path,
            policy,
            None,
            |_, step| {
                let Step::Grant(g) = step else {
                    return Err("unexpected restore".into());
                };
                let value = u32::from_le_bytes(
                    g.frame[WireHeader::SIZE..WireHeader::SIZE + 4]
                        .try_into()
                        .unwrap(),
                );
                Ok(match g.endpoint.as_str() {
                    "/clock" => {
                        assert_eq!(g.epoch, u64::from(value) * NS);
                        Vec::new()
                    }
                    "/tf_static" => {
                        static_tf = value;
                        Vec::new()
                    }
                    "/tf" => {
                        dynamic_tf = value;
                        Vec::new()
                    }
                    "/sensor" if value == 4 && omit => Vec::new(),
                    "/sensor" if value == 4 && extra => vec![
                        publish("/scaled", gain * value),
                        publish("/scaled", gain * value + 1),
                    ],
                    "/sensor" => vec![publish("/scaled", gain * value)],
                    "/scaled" => vec![publish("/plan", value + static_tf + dynamic_tf)],
                    "/plan" => vec![publish("/next", value + 1)],
                    _ => return Err("unexpected grant".into()),
                })
            },
            |epoch, out| {
                let n = u32::from_le_bytes(out.frame[WireHeader::SIZE..].try_into().unwrap());
                assert_eq!(
                    WireHeader::read_from_buf(&out.frame).unwrap().timestamp_ns,
                    epoch
                );
                match out.topic.as_str() {
                    "/plan" => plans.push(n),
                    "/next" => next.push(n),
                    _ => {}
                }
                Ok(())
            },
        )?;
        Ok((plans, next, report))
    }
}

#[test]
fn canonical_clock_and_transform_delivery_drives_new_bytes_through_every_consumer() {
    let f = Fixture::new(false);
    let (recorded, _, report) = f.execute(Schedule::Pinned, 2, false, false).unwrap();
    assert_eq!(recorded, [14, 20, 28]);
    assert_eq!(report["verdict"], "identical");
    let (edited, next, report) = f.execute(Schedule::Pinned, 3, false, false).unwrap();
    assert_eq!(edited, [16, 24, 34]);
    assert_eq!(next, [17, 25, 35]);
    assert_eq!(report["first_difference"]["topic"], "/scaled");
}

#[test]
fn an_extra_emission_creates_exactly_one_new_turn_only_when_rederived() {
    let f = Fixture::new(false);
    let (p, n, report) = f.execute(Schedule::Rederive, 3, true, false).unwrap();
    assert_eq!(p, [16, 24, 25, 34]);
    assert_eq!(n, [17, 25, 26, 35]);
    assert_eq!(
        report["differences"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|v| v["kind"] == "extra")
            .count(),
        3
    );
    assert_eq!(
        f.execute(Schedule::Pinned, 3, true, false).unwrap().0,
        [16, 24, 34]
    );
}

#[test]
fn missing_slot_never_delivers_the_next_frame_or_a_recorded_substitute() {
    let f = Fixture::new(false);
    for policy in [Schedule::Rederive, Schedule::Pinned] {
        let (p, n, r) = f.execute(policy, 3, false, true).unwrap();
        assert_eq!((p, n), (vec![16, 34], vec![17, 35]));
        assert_eq!(
            r["differences"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|v| v["kind"] == "undelivered")
                .count(),
            2
        );
    }
}

#[test]
fn recording_evidence_is_checked_before_the_first_callback() {
    let mut f = Fixture::new(false);
    f.logs
        .get_mut("b")
        .unwrap()
        .takes
        .last_mut()
        .unwrap()
        .writer = [8; 16];
    assert!(f
        .execute(Schedule::Pinned, 2, false, false)
        .unwrap_err()
        .contains("writer or payload"));
    let dup = Fixture::new(true);
    assert!(dup
        .execute(Schedule::Rederive, 2, false, false)
        .unwrap_err()
        .contains("duplicate recorded wire sequence"));
    let mut f = Fixture::new(false);
    f.logs.get_mut("c").unwrap().takes[0].writer_token = Some(0);
    assert!(f
        .execute(Schedule::Rederive, 2, false, false)
        .unwrap_err()
        .contains("writer or payload"));
    let mut f = Fixture::new(false);
    f.logs.get_mut("c").unwrap().outputs[0].hash = fnv1a_hash(&body(99));
    assert!(f
        .execute(Schedule::Pinned, 2, false, false)
        .unwrap_err()
        .contains("recorded output disagrees"));
}

#[test]
fn pinned_refuses_observed_stale_tf_while_rederive_reports_and_reorders_it() {
    let mut f = Fixture::new(false);
    let b = f.logs.get_mut("b").unwrap();
    let tf = b
        .takes
        .iter()
        .position(|t| t.topic == "/tf" && t.epoch == 42 * NS)
        .unwrap();
    b.takes.swap(tf, tf + 1);
    let k = b.takes[tf].k;
    b.takes[tf].k = b.takes[tf + 1].k;
    b.takes[tf + 1].k = k;
    b.outputs[1].cause = b.takes[tf].k;
    assert!(f
        .execute(Schedule::Pinned, 3, false, false)
        .unwrap_err()
        .contains("canonical clock/TF"));
    let (p, _, report) = f.execute(Schedule::Rederive, 3, false, false).unwrap();
    assert_eq!(p, [16, 24, 34]);
    assert_eq!(report["first_difference"]["topic"], "/scaled");
    assert_eq!(report["first_difference"]["epoch"], 41 * NS);
    let (_, _, unchanged) = f.execute(Schedule::Rederive, 2, false, false).unwrap();
    assert_eq!(unchanged["first_difference"]["kind"], "reordered");
    assert_eq!(unchanged["first_difference"]["epoch"], 42 * NS);
}

#[test]
fn flashback_restores_every_worker_before_suffix_and_captures_only_edited_state() {
    let mut f = Fixture::new(false);
    f.logs.remove("c");
    for r in f.logs.values_mut() {
        r.cut = Some(RecordedCut {
            anchor_k: Some(9),
            pre_k: 9,
            open_k: 11,
            prime_takes: r
                .takes
                .iter()
                .filter(|t| t.k < 9 && matches!(t.topic.as_str(), "/clock" | "/tf" | "/tf_static"))
                .map(|t| t.k)
                .collect(),
            verify_from_k: None,
        });
    }
    let mut state = 0;
    let mut restored = BTreeSet::new();
    let mut tf = 0;
    let mut results = Vec::new();
    let report = run(
        &f.logs,
        &f.path,
        Schedule::Rederive,
        Some(42 * NS),
        |node, action| match action {
            Step::Restore(9) => {
                restored.insert(node.to_owned());
                if node == "b" {
                    state = 14
                }
                Ok(Vec::new())
            }
            Step::Restore(_) => Err("wrong restore point".into()),
            Step::Grant(g) => {
                if g.epoch >= 42 * NS {
                    assert_eq!(restored.len(), 2)
                }
                let v = u32::from_le_bytes(
                    g.frame[WireHeader::SIZE..WireHeader::SIZE + 4]
                        .try_into()
                        .unwrap(),
                );
                Ok(match g.endpoint.as_str() {
                    "/tf" => {
                        tf = v;
                        Vec::new()
                    }
                    "/sensor" => vec![publish("/scaled", v * 3)],
                    "/scaled" => {
                        state += 7 + tf + v;
                        vec![publish("/plan", state)]
                    }
                    _ => Vec::new(),
                })
            }
        },
        |epoch, e| {
            assert!(epoch >= 42 * NS);
            if e.topic == "/plan" {
                results.push(u32::from_le_bytes(
                    e.frame[WireHeader::SIZE..].try_into().unwrap(),
                ))
            }
            Ok(())
        },
    )
    .unwrap();
    assert_eq!(results, [38, 72]);
    assert_eq!(report["warmup"]["b"]["kind"], "restored");
}

#[test]
fn an_old_output_needs_a_single_recorded_port_and_the_complete_matching_stream() {
    let gid = u128::from_le_bytes([3; 16]);
    for with_witness in [false, true] {
        let mut f = Fixture::with_labels(false, with_witness.then_some(gid));
        for o in &mut f.logs.get_mut("a").unwrap().outputs {
            o.writer = [0; 16];
        }
        for t in &mut f.logs.get_mut("b").unwrap().takes {
            if t.topic == "/scaled" {
                t.writer = [0; 16];
            }
        }
        let res = f.execute(Schedule::Pinned, 3, false, false);
        if with_witness {
            assert_eq!(res.unwrap().0, [16, 24, 34])
        } else {
            assert!(res.unwrap_err().contains("single-writer bag attribution"))
        }
    }
    let swapped = Fixture::with_labels(false, Some(gid + 1));
    assert!(swapped
        .execute(Schedule::Pinned, 3, false, false)
        .unwrap_err()
        .contains("bag writer disagrees"));
}

#[test]
fn an_unidentified_boundary_take_needs_a_writer_witness_covering_the_actual_frames() {
    for (count, expected_error) in [
        (None, Some("no recorded boundary writer")),
        (Some(2), Some("bag attribution disagrees")),
        (Some(3), None),
    ] {
        let mut f = Fixture::record(false, None, count);
        for t in f
            .logs
            .get_mut("a")
            .unwrap()
            .takes
            .iter_mut()
            .filter(|t| t.topic == "/sensor")
        {
            t.writer = [0; 16];
        }
        let result = f.execute(Schedule::Pinned, 3, false, false);
        if let Some(why) = expected_error {
            assert!(result.unwrap_err().contains(why));
        } else {
            assert_eq!(result.unwrap().0, [16, 24, 34]);
        }
    }
}

#[test]
fn fanout_preserves_each_consumers_recorded_drops_and_actual_grant_writer() {
    let mut f = Fixture::new(false);
    let original = &f.logs["b"].takes;
    let takes = original
        .iter()
        .filter(|t| t.topic == "/clock" || t.topic == "/scaled" && t.seq != 1)
        .cloned()
        .collect();
    f.logs.insert(
        "d".into(),
        Recording {
            endpoints: vec![endpoint("/clock", false), endpoint("/scaled", false)],
            takes,
            ..Recording::default()
        },
    );
    let mut deliveries = Vec::new();
    let mut capture = Vec::new();
    run(
        &f.logs,
        &f.path,
        Schedule::Pinned,
        None,
        |node, s| {
            let Step::Grant(g) = s else { unreachable!() };
            let n = u32::from_le_bytes(
                g.frame[WireHeader::SIZE..WireHeader::SIZE + 4]
                    .try_into()
                    .unwrap(),
            );
            Ok(match (node, g.endpoint.as_str()) {
                ("a", "/sensor") => vec![publish("/scaled", n * 3)],
                ("b", "/scaled") => vec![publish("/plan", n)],
                ("c", "/plan") => vec![publish("/next", n)],
                ("d", "/scaled") => {
                    assert_eq!(g.writer, [3; 16]);
                    assert_eq!(g.received_ts - g.source_ts, 10);
                    deliveries.push((g.sequence, n));
                    Vec::new()
                }
                _ => Vec::new(),
            })
        },
        |_, o| {
            if o.topic == "/scaled" {
                capture.push(WireHeader::read_from_buf(&o.frame).unwrap().sequence)
            }
            Ok(())
        },
    )
    .unwrap();
    assert_eq!(deliveries, [(0, 6), (2, 18)]);
    assert_eq!(capture, [0, 1, 2]);
}

#[test]
fn the_first_recorded_wire_sequence_reaches_both_consumer_and_bag() {
    let mut f = Fixture::new(false);
    let publisher = f.logs.get_mut("a").unwrap();
    publisher.endpoints.push(endpoint("/status", true));
    let mut reader = Recording {
        endpoints: vec![endpoint("/status", false)],
        ..Recording::default()
    };
    for (i, trigger) in publisher
        .takes
        .iter()
        .filter(|t| t.topic == "/sensor")
        .enumerate()
    {
        let seq = 73 + i as u32;
        publisher
            .outputs
            .push(output("/status", trigger.k, seq, 17, 47));
        reader.takes.push(take(
            i as u64 + 1,
            "/status",
            seq,
            trigger.epoch,
            body(17),
            47,
        ));
    }
    f.logs.insert("reader".into(), reader);
    let mut delivered = Vec::new();
    let mut captured = Vec::new();
    run(
        &f.logs,
        &f.path,
        Schedule::Pinned,
        None,
        |_, step| {
            let Step::Grant(g) = step else { unreachable!() };
            if g.endpoint == "/status" {
                delivered.push(g.sequence);
            }
            Ok(if g.endpoint == "/sensor" {
                vec![publish("/status", 17)]
            } else {
                vec![]
            })
        },
        |_, out| {
            captured.push(WireHeader::read_from_buf(&out.frame).unwrap().sequence);
            Ok(())
        },
    )
    .unwrap();
    assert_eq!(delivered, [73, 74, 75]);
    assert_eq!(captured, [73, 74, 75]);

    f.logs
        .get_mut("a")
        .unwrap()
        .outputs
        .iter_mut()
        .find(|o| o.topic == "/status" && o.seq == 74)
        .unwrap()
        .seq = 80;
    assert!(
        matches!(Plan::load(&f.logs, &f.path, Schedule::Pinned), Err(e) if e.contains("non-contiguous recorded sequence on /status"))
    );
}

fn publisher_order(
    policy: Schedule,
    recorded: &[&str],
    actual: &[&str],
) -> (Value, Vec<(String, String)>) {
    let mut fixture = Fixture::new(false);
    fixture.logs.retain(|n, _| n == "a");
    let publisher = fixture.logs.get_mut("a").unwrap();
    publisher.endpoints.retain(|e| !e.publisher);
    publisher.outputs.clear();
    let sensor = publisher
        .takes
        .iter()
        .find(|t| t.topic == "/sensor")
        .unwrap()
        .k;
    for topic in ["/z", "/a", "/new"] {
        publisher.endpoints.push(endpoint(topic, true));
    }
    let payload = |topic: &str| match topic {
        "/z" => 100,
        "/a" => 200,
        "/new" => 300,
        _ => unreachable!(),
    };
    for &topic in recorded {
        publisher.outputs.push(output(
            topic,
            sensor,
            0,
            payload(topic),
            topic.as_bytes()[1],
        ));
    }
    for id in ["b", "c"] {
        fixture.logs.insert(
            id.into(),
            Recording {
                endpoints: vec![endpoint("/a", false), endpoint("/z", false)],
                ..Recording::default()
            },
        );
    }
    let mut observed = Vec::new();
    let report = run(
        &fixture.logs,
        &fixture.path,
        policy,
        None,
        |node, s| {
            let Step::Grant(g) = s else { unreachable!() };
            if node != "a" {
                observed.push((node.to_string(), g.endpoint.clone()));
                return Ok(Vec::new());
            }
            Ok(if g.endpoint == "/sensor" && g.sequence == 0 {
                actual.iter().map(|t| publish(t, payload(t))).collect()
            } else {
                Vec::new()
            })
        },
        |_, _| Ok(()),
    )
    .unwrap();
    (report, observed)
}

#[test]
fn swapping_retained_publishes_changes_the_verdict_but_extra_or_missing_alone_is_not_a_reorder() {
    let recorded = ["/z", "/a"];
    for policy in [Schedule::Pinned, Schedule::Rederive] {
        let (same, _) = publisher_order(policy, &recorded, &recorded);
        assert_eq!(same["verdict"], "identical");
        let (reversed, _) = publisher_order(policy, &recorded, &["/a", "/z"]);
        assert_eq!(reversed["verdict"], "diverged");
        let change = &reversed["first_difference"];
        assert_eq!(change["kind"], "output_reordered");
        assert_eq!(change["topic"], "/z");
        assert_eq!(change["after_topic"], "/a");
        assert_eq!(change["recorded_position"], 0);
        assert_eq!(change["cause"]["position"], 1);
        for (actual, kind) in [
            (&["/z", "/new", "/a"][..], "extra"),
            (&["/a"][..], "missing"),
        ] {
            let (r, _) = publisher_order(policy, &recorded, actual);
            assert_eq!(r["counts"][kind], 1);
            assert!(r["counts"]["output_reordered"].is_null());
        }
    }
}

#[test]
fn each_extra_emission_reaches_its_consumers_in_publish_order_before_later_outputs() {
    let (report, observed) = publisher_order(Schedule::Rederive, &[], &["/z", "/a"]);
    assert_eq!(
        observed,
        [
            ("b".into(), "/z".into()),
            ("c".into(), "/z".into()),
            ("b".into(), "/a".into()),
            ("c".into(), "/a".into())
        ]
    );
    let receipts: Vec<_> = report["deliveries"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|d| d["node"] != "a")
        .collect();
    let positions: Vec<_> = receipts
        .iter()
        .map(|d| {
            (
                d["producer"]["ordinal"].as_u64(),
                d["producer"]["position"].as_u64(),
            )
        })
        .collect();
    assert_eq!(
        positions,
        [
            (Some(0), Some(0)),
            (Some(0), Some(0)),
            (Some(0), Some(1)),
            (Some(0), Some(1))
        ]
    );
}
