// SPDX-License-Identifier: AGPL-3.0-only
//! A graph grant feeds one native input and waits for the tick that consumed it.

mod recording;

use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

use cerulion_bag::{BagReader, TopicSchema};
use cerulion_core::clock::VirtualClock;
use cerulion_core::graph::{
    adopt_file_stem_identity, parse_graph, resolve_output_topic, resolve_source,
    CrossProcessWiring, GraphConfig, GraphRuntime, NodeInfo,
};
use cerulion_core::graph_replay::{self as protocol, Command, Emission, Event, Grant};
use cerulion_core::read_outcome::{ReadOutcomeKind, ReadStageRole};
use cerulion_core::replay_feed::{replay_feed_topic, ReplayWiring};
use cerulion_core::transport::subscriber::DataOnlySubscriber;
use cerulion_core::wire::{MaxSliceLen, WireHeader};
use cerulion_core::{CerulionPublisher, TransportConfig, TransportManager};

fn detail(error: impl std::fmt::Display) -> String {
    error.to_string()
}

struct Port {
    name: String,
    schema: TopicSchema,
}

struct Ports {
    input: Port,
    outputs: Vec<Port>,
}

impl Ports {
    fn resolve(
        config: &GraphConfig,
        node_id: &str,
        info: &NodeInfo,
        reader: &BagReader,
    ) -> Result<Self, String> {
        use cerulion_core::graph::node::MacroPolicy;
        let node = config
            .native_nodes()
            .find(|n| n.id == node_id)
            .ok_or_else(|| format!("no native node '{node_id}' in graph"))?;
        let [input] = node.inputs.as_slice() else {
            return Err(format!(
                "native node '{node_id}' requires one wired trigger input"
            ));
        };
        let [meta] = info.input_meta() else {
            return Err(format!(
                "native node '{node_id}' has no unique declared trigger"
            ));
        };
        if !matches!(info.policy(), Some(MacroPolicy::DataTrigger { input_name }) if input_name == input.name)
            || !meta.trigger
            || meta.name != input.name
            || meta.accumulate
            || meta.consume != cerulion_core::graph::node::InputConsume::Fifo
            || info.throttle_ms().is_some()
        {
            return Err(format!(
                "native node '{node_id}' requires an unthrottled data trigger"
            ));
        }
        let channels = reader.channels().map_err(detail)?;
        let schema = |port: &str, topic: String, hash: u64| {
            let mut matches = channels.iter().filter(|c| c.topic == topic);
            let channel = matches
                .next()
                .ok_or_else(|| format!("missing native channel '{topic}'"))?;
            let descriptor = channel
                .descriptor
                .as_ref()
                .filter(|d| {
                    d.wire_header_version == cerulion_core::wire::WIRE_HEADER_VERSION
                        && d.hash_recipe == cerulion_core::trace::bag::HASH_RECIPE
                        && hash != 0
                        && d.schema_hash == hash
                })
                .ok_or_else(|| format!("native schema mismatch for '{topic}'"))?;
            if config.is_multi_publisher(&topic) || matches.next().is_some() {
                return Err(format!(
                    "native channel '{topic}' has ambiguous writers or schemas"
                ));
            }
            Ok(Port {
                name: port.to_owned(),
                schema: TopicSchema {
                    topic,
                    schema_name: channel.schema_name.clone(),
                    schema_hash: hash,
                    wire_fixed_size: descriptor.wire_fixed_size,
                },
            })
        };
        let input = schema(
            &input.name,
            resolve_source(&config.prefix, &input.source),
            meta.schema_hash,
        )?;
        let outputs = node
            .outputs
            .iter()
            .map(|output| {
                let meta = info
                    .output_meta()
                    .iter()
                    .find(|m| m.name == output.name)
                    .ok_or_else(|| {
                        format!("unknown native output '{}.{}'", node_id, output.name)
                    })?;
                let port = schema(
                    &output.name,
                    resolve_output_topic(&config.prefix, node_id, output),
                    meta.schema_hash,
                )?;
                if meta.wire_fixed_size != Some(port.schema.wire_fixed_size) {
                    return Err(format!(
                        "native output layout mismatch on '{}'",
                        port.schema.topic
                    ));
                }
                Ok(port)
            })
            .collect::<Result<Vec<_>, String>>()?;
        Ok(Self { input, outputs })
    }
}

struct Output {
    schema: TopicSchema,
    subscriber: DataOnlySubscriber,
    publisher: u128,
}

struct Native {
    runtime: GraphRuntime,
    node: String,
    input_name: String,
    input: TopicSchema,
    feed: CerulionPublisher,
    outputs: Vec<Output>,
    counts: Vec<u32>,
    clock: Arc<VirtualClock>,
    last_grant: Option<u64>,
}

/// Per-port counters and FIFO taps prove ordering within one port only.
fn check_output_order<'a>(
    node: &str,
    topics: impl IntoIterator<Item = &'a str>,
) -> Result<(), String> {
    let mut topics = topics.into_iter();
    if let Some(first) = topics.next() {
        if let Some(other) = topics.find(|&t| t != first) {
            return Err(format!("cannot prove native output order for '{node}' between '{first}' and '{other}' in one callback"));
        }
    }
    Ok(())
}

impl Native {
    fn build(
        config: GraphConfig,
        factories: indexmap::IndexMap<String, Box<dyn cerulion_core::graph::NodeEntry>>,
        node: &str,
        ports: Ports,
        clock: Arc<VirtualClock>,
        transport: &Arc<TransportManager>,
    ) -> Result<Self, String> {
        let wiring = ReplayWiring {
            replay_id: cerulion_core::replay_feed::new_replay_id().map_err(|e| e.detail)?,
            feeds: Some(Default::default()),
            ..ReplayWiring::default()
        };
        let mut runtime = GraphRuntime::build_for_replay(
            config,
            factories,
            transport,
            clock.clone(),
            None,
            CrossProcessWiring::requirements_only(None),
            &wiring,
        )
        .map_err(detail)?;
        let stages = runtime.read_outcome_stage_keys();
        let [stage] = stages.as_slice() else {
            return Err(format!(
                "native node '{node}' does not own a single input queue"
            ));
        };
        if stage.node != node
            || stage.role != ReadStageRole::Body
            || stage.input_idx != 0
            || !runtime.has_trigger_refill(node)
        {
            return Err(format!("native node '{node}' has no unified trigger queue"));
        }
        let max = (WireHeader::SIZE as u32)
            .checked_add(ports.input.schema.wire_fixed_size)
            .and_then(MaxSliceLen::try_new)
            .ok_or_else(|| {
                format!(
                    "invalid native input size on '{}'",
                    ports.input.schema.topic
                )
            })?;
        let feed = transport
            .create_publisher(&replay_feed_topic(&wiring.replay_id, stage), max, 0)
            .map_err(detail)?;
        runtime.enable_read_outcome_memory_sink();
        runtime.set_trace_limit(2);
        let mut counts = vec![0; ports.outputs.len()];
        if !runtime.replay_output_commits(node, &mut counts) || counts.iter().any(|&n| n != 0) {
            return Err(format!("native node '{node}' emitted outside a graph grant or cannot report its output commits"));
        }
        let ids = runtime
            .read_log_publisher_ids()
            .get(node)
            .map(Vec::as_slice)
            .unwrap_or_default();
        let outputs = ports
            .outputs
            .into_iter()
            .map(|port| {
                let publisher = ids
                    .iter()
                    .find_map(|(name, id)| (name == &port.name).then_some(*id))
                    .ok_or_else(|| {
                        format!(
                            "native publisher '{}' has no port identity",
                            port.schema.topic
                        )
                    })?;
                let subscriber = transport
                    .create_data_only_subscriber(&port.schema.topic)
                    .map_err(detail)?;
                Ok(Output {
                    schema: port.schema,
                    publisher,
                    subscriber,
                })
            })
            .collect::<Result<_, String>>()?;
        Ok(Self {
            runtime,
            node: node.to_owned(),
            input_name: ports.input.name,
            input: ports.input.schema,
            feed,
            outputs,
            counts,
            clock,
            last_grant: None,
        })
    }

    fn turn(&mut self, grant: &Grant) -> Result<Vec<Emission>, String> {
        use cerulion_core::clock::Clock;
        let topic = &self.input.topic;
        let header = fixed_frame(&grant.frame, &self.input)?;
        if &grant.endpoint != topic
            || grant.sequence != header.sequence
            || grant.epoch < self.clock.now_ns()
            || self.last_grant.is_some_and(|previous| grant.id <= previous)
            || self
                .runtime
                .replay_served_sequence(&self.node, &self.input_name)
                == Some(header.sequence)
        {
            return Err(format!(
                "invalid grant for native node '{}' on '{topic}'",
                self.node
            ));
        }
        self.clock.set(grant.epoch);
        if self.feed.publish_raw(&grant.frame).map_err(detail)? != 1 {
            return Err(format!(
                "native feed for '{topic}' did not deliver to exactly one queue"
            ));
        }
        self.runtime.clear_trace();
        self.runtime.step(Duration::ZERO);
        let trace = self.runtime.trace();
        if !matches!(trace, [fire] if fire.node_id.as_ref() == self.node && !fire.discarded)
            || !self.runtime.node_fatal_errors().is_empty()
            || !self.runtime.node_tick_panics().is_empty()
        {
            return Err(format!("native tick failed on '{topic}'"));
        }
        let reads = self.runtime.take_read_outcomes();
        let mut pops = reads.iter().filter(|r| {
            matches!(
                r.outcome.kind,
                ReadOutcomeKind::DrainedBatch | ReadOutcomeKind::Taken | ReadOutcomeKind::Served
            ) && r.outcome.popped != 0
        });
        if self
            .runtime
            .replay_served_sequence(&self.node, &self.input_name)
            != Some(header.sequence)
            || !matches!(pops.next(),Some(r) if r.outcome.served_seq == u64::from(header.sequence) && r.outcome.popped == 1)
            || pops.next().is_some()
        {
            return Err(format!(
                "native node '{}' did not consume the grant on '{topic}'",
                self.node
            ));
        }
        let mut curr = vec![0; self.counts.len()];
        if !self.runtime.replay_output_commits(&self.node, &mut curr) {
            return Err("native publish counts unavailable".into());
        }
        check_output_order(
            &self.node,
            self.outputs.iter().enumerate().filter_map(|(i, out)| {
                (curr[i] != self.counts[i]).then_some(out.schema.topic.as_str())
            }),
        )?;
        let mut emissions = Vec::new();
        for (i, out) in self.outputs.iter_mut().enumerate() {
            let mut frames = Vec::new();
            let mut captured = 0u32;
            let budget = out.subscriber.max_borrowed_samples().max(1);
            loop {
                let n = out
                    .subscriber
                    .drain_owned(budget, &mut frames)
                    .map_err(detail)?;
                for sample in frames.drain(..) {
                    if sample.origin() != out.publisher {
                        return Err(format!(
                            "foreign writer on native output '{}'",
                            out.schema.topic
                        ));
                    }
                    let frame = sample.payload();
                    fixed_frame(frame, &out.schema)?;
                    emissions.push(Emission {
                        topic: out.schema.topic.clone(),
                        schema_name: out.schema.schema_name.clone(),
                        schema_hash: out.schema.schema_hash,
                        fixed_size: out.schema.wire_fixed_size,
                        frame: frame.to_vec(),
                    });
                    captured = captured
                        .checked_add(1)
                        .ok_or("native emission limit exceeded")?;
                }
                if n < budget {
                    break;
                }
            }
            if curr[i].checked_sub(self.counts[i]) != Some(captured) {
                return Err(format!(
                    "native output capture lost a publish on '{}'",
                    out.schema.topic
                ));
            }
        }
        self.counts = curr;
        self.last_grant = Some(grant.id);
        Ok(emissions)
    }
}

fn fixed_frame(frame: &[u8], schema: &TopicSchema) -> Result<WireHeader, String> {
    WireHeader::read_from_buf(frame)
        .filter(|h| {
            h.schema_hash == schema.schema_hash
                && h.total_size as usize == frame.len()
                && frame.len() == WireHeader::SIZE + schema.wire_fixed_size as usize
                && h.offset_table_count == 0
                && (h.offset_table_offset == schema.wire_fixed_size
                    || h.offset_table_offset == h.total_size)
        })
        .ok_or_else(|| {
            format!(
                "native input or output '{}' requires a complete fixed-size wire frame",
                schema.topic
            )
        })
}

pub fn worker(graph_path: &Path, node_id: &str, bag_path: &Path) -> Result<(), String> {
    let mut control = protocol::connect().map_err(detail)?;
    // The loaded tick may never return. Keep watching the supervisor's socket
    // on a separate thread, so EOF releases this process and its SHM lease.
    let mut inbound = control.try_clone().map_err(detail)?;
    let (send, commands) = std::sync::mpsc::sync_channel(1);
    std::thread::Builder::new()
        .name("native-resim-control".into())
        .spawn(move || loop {
            let command: Command = protocol::recv(&mut inbound).unwrap_or_else(|error| {
                tracing::error!(%error, "native graph replay lost its supervisor");
                std::process::abort()
            });
            let finished = matches!(command, Command::Finish);
            match send.try_send(command) {
                Ok(()) if !finished => (),
                Ok(()) | Err(std::sync::mpsc::TrySendError::Disconnected(_)) => return,
                Err(std::sync::mpsc::TrySendError::Full(_)) => {
                    tracing::error!("native replay received an overlapping command");
                    std::process::abort()
                }
            }
        })
        .map_err(detail)?;
    let mut run = || -> Result<(), String> {
        let workspace = graph_path
            .parent()
            .and_then(Path::parent)
            .ok_or("invalid graph path")?;
        let mut config =
            parse_graph(&std::fs::read_to_string(graph_path).map_err(detail)?).map_err(detail)?;
        let name = graph_path
            .file_stem()
            .and_then(|s| s.to_str())
            .ok_or("invalid graph name")?;
        adopt_file_stem_identity(&mut config, name);
        let reader = BagReader::open(bag_path).map_err(detail)?;
        if !reader.completeness().map_err(detail)?.is_finalized() {
            return Err("native recording is not finalized".into());
        }
        recording::check_wiring(&config, node_id, &reader)?;
        config
            .nodes
            .retain(|node| !node.is_ros2() && node.id == node_id);
        config.process_groups.clear();
        config.process_group_order.clear();
        config.level_assignments = None;
        config.network = None;
        let factories =
            crate::graph_cmd::load_node_factories(workspace, &config, false).map_err(detail)?;
        let info = factories
            .get(node_id)
            .ok_or_else(|| format!("unknown native node '{node_id}'"))?
            .info()
            .map_err(detail)?;
        let ports = Ports::resolve(&config, node_id, &info, &reader)?;
        let recording = recording::project(&reader, node_id, &ports)?;
        let clock = Arc::new(VirtualClock::new());
        let transport = protocol::join_transport(TransportConfig {
            node_name: node_id.to_string(),
            clock: clock.clone(),
            subscriber_buffer_size: 16,
            network: None,
        })?
        .0;
        let mut native = Native::build(config, factories, node_id, ports, clock, &transport)?;
        protocol::send_registration(&mut control, recording).map_err(detail)?;
        protocol::send(
            &mut control,
            &Event::Parked {
                topics: vec![native.input.topic.clone()],
            },
        )
        .map_err(detail)?;
        loop {
            match commands.recv().map_err(detail)? {
                Command::Grant(grant) => {
                    let outputs = native.turn(&grant)?;
                    protocol::send(
                        &mut control,
                        &Event::Complete {
                            id: grant.id,
                            outputs,
                        },
                    )
                    .map_err(detail)?;
                }
                Command::Restore { .. } => {
                    return Err(format!(
                        "native node '{node_id}' has no applicable state anchor"
                    ))
                }
                Command::Finish => {
                    native.runtime.shutdown();
                    return protocol::send(&mut control, &Event::Finished).map_err(detail);
                }
            }
        }
    };
    let result = run();
    if let Err(reason) = &result {
        let _ = protocol::send(
            &mut control,
            &Event::Failed {
                reason: reason.clone(),
            },
        );
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerulion_core::graph::{DylibNodeEntry, NodeEntry};
    use cerulion_core::testing::{find_fixture_cdylib, iceoryx_test_config};
    use cerulion_core::ShmMessage;
    use native_ros2_messages::std_msgs::Int32;

    #[test]
    fn two_different_publishing_ports_need_a_cross_port_order_witness() {
        assert!(check_output_order("inc", []).is_ok());
        assert!(check_output_order("inc", ["/a", "/a"]).is_ok());
        let error = check_output_order("inc", ["/a", "/a", "/b"]).unwrap_err();
        for evidence in ["inc", "/a", "/b"] {
            assert!(error.contains(evidence));
        }
    }

    #[test]
    #[tracing_test::traced_test]
    #[ignore = "build test_node_resim_increment before running this cdylib fixture"]
    fn a_real_native_tick_only_consumes_the_granted_frame() {
        let clock = Arc::new(VirtualClock::new());
        let transport = TransportManager::init_for_test(
            TransportConfig {
                clock: clock.clone(),
                ..TransportConfig::default()
            },
            iceoryx_test_config(),
        )
        .unwrap();
        let config = parse_graph(
            "nodes:\n  - id: inc\n    type: test_node_resim_increment\n    inputs:\n      - {name: value, source: /plan}\n    outputs:\n      - {name: next, topic: /native, schema: std_msgs/Int32}\n",
        )
        .unwrap();
        let port = |name: &str, topic: &str| Port {
            name: name.to_owned(),
            schema: TopicSchema {
                topic: topic.to_owned(),
                schema_hash: Int32::SCHEMA_HASH,
                schema_name: "std_msgs/Int32".to_owned(),
                wire_fixed_size: 4,
            },
        };
        let cdylib =
            DylibNodeEntry::load(&find_fixture_cdylib("test_node_resim_increment")).unwrap();
        let mut factories = indexmap::IndexMap::<String, Box<dyn NodeEntry>>::new();
        factories.insert("inc".into(), Box::new(cdylib));
        let mut ordinary = transport
            .create_publisher("/plan", MaxSliceLen::try_new(44).unwrap(), 0)
            .unwrap();
        let mut node = Native::build(
            config,
            factories,
            "inc",
            Ports {
                input: port("value", "/plan"),
                outputs: vec![port("next", "/native")],
            },
            clock.clone(),
            &transport,
        )
        .unwrap();
        let grant = |id: u32, n: i32| {
            let epoch = (40 + u64::from(id)) * 1_000_000_000;
            let mut h = WireHeader::new(Int32::SCHEMA_HASH, id, epoch);
            let mut frame = vec![0; 44];
            h.total_size = 44;
            h.offset_table_offset = 4;
            h.write_to_buf(&mut frame);
            frame[40..].copy_from_slice(&n.to_le_bytes());
            Grant {
                recorded_take: None,
                source_ts: i64::try_from(epoch).unwrap(),
                received_ts: 0,
                id: u64::from(id),
                sequence: id,
                epoch,
                writer: [7; 16],
                endpoint: "/plan".into(),
                frame,
            }
        };
        ordinary.publish_raw(&grant(1, -100).frame).unwrap();
        for (id, input, want) in [(1, 16, 17i32), (2, 24, 25), (3, 34, 35)] {
            let emitted = node
                .turn(&grant(id, input))
                .expect("node grants a real callback");
            assert_eq!(emitted.len(), 1);
            assert_eq!(emitted[0].topic, "/native");
            assert_eq!(&emitted[0].frame[WireHeader::SIZE..], &want.to_le_bytes());
        }
        assert!(node
            .turn(&grant(1, 16))
            .unwrap_err()
            .contains("invalid grant"));
        let mut wrong_sequence = grant(4, 99);
        wrong_sequence.sequence = 3;
        assert!(node
            .turn(&wrong_sequence)
            .unwrap_err()
            .contains("invalid grant"));
        node.runtime.shutdown();
    }
}
