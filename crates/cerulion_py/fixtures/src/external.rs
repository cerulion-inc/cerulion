// SPDX-License-Identifier: AGPL-3.0-only
//! Real external Python cdylib and dynamic ingress delivery probes.
use cerulion_core::clock::VirtualClock;
use cerulion_core::graph::node::{DylibNodeEntry, ExternalSource, NodeEntry};
use cerulion_core::graph::{parse_graph, GraphRuntime};
use cerulion_core::node_abi::{capability, CheckedNodeLibrary};
use cerulion_core::transport::subscriber::CerulionSubscriber;
use cerulion_core::transport::TransportManager;
use indexmap::IndexMap;
use std::io::Write;
use std::path::Path;
use std::process::ExitCode;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::time::{Duration, Instant};

pub(crate) fn parse(args: &[String]) -> Result<(&str, &str, &str, &str), String> {
    let [library, yaml, mode, topic] = args else {
        return Err("host-pynode-external requires <library> <graph.yaml> <mode> <topic>".into());
    };
    Ok((library, yaml, mode, topic))
}

fn report(sub: &mut CerulionSubscriber, step: usize) -> Result<usize, String> {
    let mut count = 0;
    while let Some(sample) = sub.try_receive_one_owned().map_err(|e| e.to_string())? {
        let raw: String = sample
            .payload()
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect();
        println!("step={step} raw={raw}");
        count += 1;
    }
    Ok(count)
}

pub(crate) fn run(mgr: &TransportManager, args: &[String]) -> Result<ExitCode, String> {
    let (library, yaml, mode, topic) = parse(args)?;
    let path = Path::new(library);
    // SAFETY: pytest supplies the trusted, locally built fixture cdylib.
    let checked = unsafe { CheckedNodeLibrary::load(path, u64::MAX) }.map_err(|e| e.to_string())?;
    let api = checked.api();
    println!(
        "external capability={} table={}",
        api.capabilities & capability::EXTERNAL != 0,
        !api.external.is_null()
    );
    if mode == "table" {
        return Ok(ExitCode::SUCCESS);
    }
    let yaml = std::fs::read_to_string(yaml).map_err(|e| e.to_string())?;
    let build = |suffix: &str| {
        let mut config = parse_graph(&yaml).map_err(|e| e.to_string())?;
        config.prefix.push_str(suffix);
        let node: Box<dyn NodeEntry> =
            Box::new(DylibNodeEntry::load(path).map_err(|e| e.to_string())?);
        GraphRuntime::build(
            config,
            IndexMap::from([("ext".into(), node)]),
            mgr,
            Arc::new(VirtualClock::new()),
        )
        .map_err(|e| e.to_string())
    };
    if mode == "raw_init_fail" {
        match build("") {
            Ok(_) => return Err("raw_init_fail unexpectedly built".into()),
            Err(error) => {
                if !error.contains("init boom after raw publisher") {
                    return Err(format!("unexpected init failure: {error}"));
                }
                println!(
                    "raw_publishers_after_init_failure={}",
                    mgr.topic_publisher_count(topic)
                );
                return Ok(ExitCode::SUCCESS);
            }
        }
    }
    let mut rt = build("")?;
    let entry = rt
        .node_entry_arc_for_test("ext")
        .ok_or("missing ext node")?;
    {
        let mut entry = entry.lock().map_err(|e| e.to_string())?;
        for _ in 0..2 {
            let source = match entry.external_source() {
                Some(ExternalSource::HostDriven) => "host_driven",
                Some(ExternalSource::Fd(_)) if entry.external_source_is_drained_doorbell_fd() => {
                    "doorbell_fd"
                }
                Some(ExternalSource::Fd(_)) => "device_fd",
                Some(_) => return Err("unexpected external source".into()),
                None => "none",
            };
            println!("source={source}");
        }
    }
    drop(entry);
    if matches!(mode, "negative" | "invalid") {
        return rt
            .run_live(&AtomicBool::new(false))
            .map(|()| ExitCode::SUCCESS)
            .map_err(|e| e.to_string());
    }
    let mut sub = mgr.create_subscriber(topic).map_err(|e| e.to_string())?;
    if mode == "raw" && mgr.dynamic_egress_record_hash_for_test(topic) != Some(15293913555552287199)
    {
        return Err("dynamic raw egress registration missing".into());
    }
    if matches!(mode, "device" | "doorbell") {
        rt.try_collect_external_sources_for_test()
            .map_err(|e| e.to_string())?;
        if rt.external_binding_count() != 1 {
            return Err("expected one external wait binding".into());
        }
        rt.run_live_step_once_for_test(Duration::ZERO);
        if !rt.reactor_built_for_test() {
            return Err("external live step did not build a WaitSet".into());
        }
        if report(&mut sub, 0)? != 0 {
            return Err("external node fired before the ring".into());
        }
        println!("waitset_ready");
        std::io::stdout().flush().map_err(|e| e.to_string())?;
        for step in 0..2 {
            // The first step ends when the peer rings the fd; the limit only
            // bounds the wait, so a stopped peer must not run it out.
            let duration = if step == 0 {
                Duration::from_secs(30)
            } else {
                Duration::from_millis(10)
            };
            let start = Instant::now();
            rt.run_live_step_once_for_test(duration);
            if step == 0 && start.elapsed() >= duration {
                return Err("fd did not wake the WaitSet before timeout".into());
            }
            report(&mut sub, step)?;
        }
    } else {
        rt.trigger_external("ext").map_err(|e| e.to_string())?;
        rt.step(Duration::from_millis(1));
        report(&mut sub, 0)?;
    }
    let shutdown_topic = format!("{topic}/shutdown");
    let _shutdown_sub = if mode == "raw" {
        Some(
            mgr.create_subscriber(&shutdown_topic)
                .map_err(|e| e.to_string())?,
        )
    } else {
        None
    };
    rt.shutdown();
    if mode == "raw" {
        println!(
            "raw_publishers_after_shutdown={}",
            mgr.topic_publisher_count(topic)
        );
        println!(
            "shutdown_publishers_after_shutdown={}",
            mgr.topic_publisher_count(&shutdown_topic)
        );
        build("-escaped-probe")?.shutdown();
        println!("escaped_handles_refused=true");
    }
    Ok(ExitCode::SUCCESS)
}
