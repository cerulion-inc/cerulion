// SPDX-License-Identifier: AGPL-3.0-only
//! `host-pynode-graph`: Python node libraries in one production
//! `GraphRuntime` on a virtual clock. What only a running scheduler
//! produces needs it: the QoS events an `@on_event` handler reacts to, a
//! fatal node stopped while the rest of the graph runs, params resolved from
//! the graph file, and the `consume` and `unbounded_sync` firing rules.
//!
//! Each line is the test interface: `step=<s> topic=<t> seq=<n> ts=<ns>
//! out=<body hex>` for every frame a watched topic carried in step `s`, then
//! `node=<id> stopped=<bool>` per node and `fatal=<id> err=<reason>` per
//! fatal stop.

use cerulion_core::clock::{Clock, VirtualClock};
use cerulion_core::graph::node::{DylibNodeEntry, NodeEntry};
use cerulion_core::graph::{parse_graph, GraphRuntime};
use cerulion_core::transport::publisher::CerulionPublisher;
use cerulion_core::transport::TransportManager;
use cerulion_core::wire::{MaxSliceLen, WireHeader};
use cerulion_core::TransportConfig;
use indexmap::IndexMap;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Duration;

struct TopicAt<'a> {
    topic: &'a str,
    step: usize,
}

pub(crate) struct GraphArgs<'a> {
    graph: &'a str,
    steps: usize,
    step: Duration,
    nodes: Vec<(&'a str, &'a str)>,
    watch: Vec<&'a str>,
    attach: Vec<TopicAt<'a>>,
    detach: Vec<TopicAt<'a>>,
}

fn topic_at<'a>(option: &str, value: &'a str) -> Result<TopicAt<'a>, String> {
    let (topic, step) = value
        .rsplit_once('@')
        .ok_or_else(|| format!("{option} requires <topic>@<step>"))?;
    Ok(TopicAt {
        topic,
        step: step
            .parse()
            .map_err(|error| format!("{option} {value}: {error}"))?,
    })
}

pub(crate) fn parse(argv: &[String]) -> Result<GraphArgs<'_>, String> {
    let [graph, steps, step_ms, options @ ..] = argv else {
        return Err("host-pynode-graph requires <graph.yaml> <steps> <step_ms>".to_string());
    };
    let mut args = GraphArgs {
        graph,
        steps: steps
            .parse()
            .map_err(|error| format!("invalid step count: {error}"))?,
        step: Duration::from_millis(
            step_ms
                .parse()
                .map_err(|error| format!("invalid step length: {error}"))?,
        ),
        nodes: Vec::new(),
        watch: Vec::new(),
        attach: Vec::new(),
        detach: Vec::new(),
    };
    let mut options = options.iter();
    while let Some(option) = options.next() {
        let value = options
            .next()
            .ok_or_else(|| format!("{option} requires a value"))?;
        match option.as_str() {
            "--node" => args.nodes.push(
                value
                    .split_once('=')
                    .ok_or("--node requires <id>=<library path>")?,
            ),
            "--watch" => args.watch.push(value),
            "--attach" => args.attach.push(topic_at(option, value)?),
            "--detach" => args.detach.push(topic_at(option, value)?),
            other => return Err(format!("unknown host-pynode-graph option '{other}'")),
        }
    }
    Ok(args)
}

pub(crate) fn run(argv: &[String]) -> Result<ExitCode, String> {
    let args = parse(argv)?;
    let clock = Arc::new(VirtualClock::new());
    TransportManager::init(TransportConfig {
        node_name: "cerulion_py_fixture".to_string(),
        clock: Arc::clone(&clock) as Arc<dyn Clock>,
        ..Default::default()
    })
    .map_err(|error| error.to_string())?;
    let mgr = TransportManager::get().map_err(|error| error.to_string())?;
    let yaml =
        std::fs::read_to_string(args.graph).map_err(|error| format!("{}: {error}", args.graph))?;
    let config = parse_graph(&yaml).map_err(|error| error.to_string())?;
    let order: Vec<String> = config.nodes.iter().map(|node| node.id.clone()).collect();
    let mut factories: IndexMap<String, Box<dyn NodeEntry>> = IndexMap::new();
    for (id, path) in &args.nodes {
        let entry =
            DylibNodeEntry::load(std::path::Path::new(path)).map_err(|error| error.to_string())?;
        factories.insert((*id).to_string(), Box::new(entry));
    }
    let mut runtime = match GraphRuntime::build(config, factories, &mgr, clock) {
        Ok(runtime) => runtime,
        Err(error) => {
            println!("build code=1 err={error}");
            return Ok(ExitCode::FAILURE);
        }
    };
    let mut watched = Vec::with_capacity(args.watch.len());
    for topic in &args.watch {
        watched.push((
            *topic,
            mgr.create_subscriber(topic)
                .map_err(|error| format!("watch {topic}: {error}"))?,
        ));
    }
    let mut joined: Vec<(&str, CerulionPublisher)> = Vec::new();
    for step in 0..args.steps {
        for at in args.attach.iter().filter(|at| at.step == step) {
            let publisher = mgr
                .create_publisher(at.topic, MaxSliceLen::const_new(256), 0)
                .map_err(|error| format!("attach {}: {error}", at.topic))?;
            joined.push((at.topic, publisher));
        }
        for at in args.detach.iter().filter(|at| at.step == step) {
            joined.retain(|(topic, _)| *topic != at.topic);
        }
        runtime.step(args.step);
        for (topic, subscriber) in &mut watched {
            while let Some(sample) = subscriber
                .try_receive_one_owned()
                .map_err(|error| error.to_string())?
            {
                let frame = sample.payload();
                let header =
                    WireHeader::read_from_buf(frame).ok_or("watched frame has no wire header")?;
                let body: String = frame[WireHeader::SIZE..]
                    .iter()
                    .map(|byte| format!("{byte:02x}"))
                    .collect();
                println!(
                    "step={step} topic={topic} seq={} ts={} out={body}",
                    header.sequence, header.timestamp_ns
                );
            }
        }
    }
    for id in &order {
        println!("node={id} stopped={}", runtime.is_node_stopped(id));
    }
    for (id, reason) in runtime.node_fatal_errors() {
        println!("fatal={id} err={reason}");
    }
    runtime.shutdown();
    Ok(ExitCode::SUCCESS)
}
