// SPDX-License-Identifier: AGPL-3.0-only
//! `host-pynode-state`: drive one stable node library through the Flashback
//! state boundary (capture, bounded capture, restore, probe) between ticks.
//!
//! Every line is the test interface (`key=value` tokens, one event per line):
//! `state_type shape=<u64|none> inline_safe=<bool>` before init,
//! `state shape=<u64|none> inline_safe=<bool> probe=<bool>` after init, then one
//! line per script step, then `shutdown code=0`.

use super::{kind_label, load_pynode_with, HarnessClock, LoadedNode};
use cerulion_core::dynamic::FrameEncoder;
use cerulion_core::graph::node::NodeEntry;
use cerulion_core::state::{BoundedSink, VecSink};
use cerulion_core::transport::TransportManager;
use cerulion_core::wire::WireHeader;
use std::process::ExitCode;

/// Node-side queue depth of every accumulate input. The harness publishes every
/// frame of a tick before the node's accumulator drains, so the iceoryx queue
/// must hold the whole burst: the accumulator, not the queue, is then what
/// drops beyond the node's cap. 1024 is far above any cap the nodes allow (64).
pub(crate) const ACCUMULATE_QUEUE_DEPTH: usize = 1024;

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Step {
    Tick(usize),
    Frames(usize),
    Rewind(usize),
    Capture,
    Bounded(usize),
    RestoreAnchor,
    RestoreHex(Vec<u8>),
    Probe,
    Publish,
}

pub(crate) struct StateArgs<'a> {
    library: &'a str,
    steps: Vec<Step>,
    frames_per_tick: usize,
    params: Option<cerulion_core::graph::params::ParamValues>,
}

fn number(step: &str, text: &str) -> Result<usize, String> {
    text.parse::<usize>()
        .map_err(|error| format!("step '{step}': invalid number '{text}': {error}"))
}

fn decode_hex(step: &str, text: &str) -> Result<Vec<u8>, String> {
    if !text.len().is_multiple_of(2) || !text.is_ascii() {
        return Err(format!(
            "step '{step}': hex must be an even count of ASCII hex digits"
        ));
    }
    (0..text.len())
        .step_by(2)
        .map(|at| {
            u8::from_str_radix(&text[at..at + 2], 16)
                .map_err(|error| format!("step '{step}': invalid hex: {error}"))
        })
        .collect()
}

fn parse_step(step: &str) -> Result<Step, String> {
    let (name, argument) = match step.split_once(':') {
        Some((name, argument)) => (name, Some(argument)),
        None => (step, None),
    };
    match (name, argument) {
        ("tick", Some(n)) => Ok(Step::Tick(number(step, n)?)),
        ("frames", Some(n)) => {
            let frames = number(step, n)?;
            if frames > ACCUMULATE_QUEUE_DEPTH {
                return Err(format!(
                    "step '{step}': frames per tick must be at most {ACCUMULATE_QUEUE_DEPTH}"
                ));
            }
            Ok(Step::Frames(frames))
        }
        ("rewind", Some(n)) => Ok(Step::Rewind(number(step, n)?)),
        ("capture", None) => Ok(Step::Capture),
        ("bounded", Some(n)) => Ok(Step::Bounded(number(step, n)?)),
        ("restore", Some("anchor")) => Ok(Step::RestoreAnchor),
        ("restore", Some(rest)) => match rest.strip_prefix("hex:") {
            Some(hex) => Ok(Step::RestoreHex(decode_hex(step, hex)?)),
            None => Err(format!(
                "step '{step}': restore takes 'anchor' or 'hex:<HEX>'"
            )),
        },
        ("probe", None) => Ok(Step::Probe),
        ("publish", None) => Ok(Step::Publish),
        _ => Err(format!("unknown step '{step}'")),
    }
}

pub(crate) fn parse(argv: &[String]) -> Result<StateArgs<'_>, String> {
    let [library, script, options @ ..] = argv else {
        return Err("host-pynode-state requires <library> <script>".to_string());
    };
    let steps = script
        .split(',')
        .map(parse_step)
        .collect::<Result<Vec<_>, _>>()?;
    let mut args = StateArgs {
        library,
        steps,
        frames_per_tick: 1,
        params: None,
    };
    let mut options = options.iter();
    while let Some(option) = options.next() {
        match option.as_str() {
            "--frames-per-tick" => {
                let n = options.next().ok_or("--frames-per-tick requires a count")?;
                let frames = n
                    .parse::<usize>()
                    .map_err(|error| format!("--frames-per-tick: {error}"))?;
                if frames > ACCUMULATE_QUEUE_DEPTH {
                    return Err(format!(
                        "--frames-per-tick must be at most {ACCUMULATE_QUEUE_DEPTH}"
                    ));
                }
                args.frames_per_tick = frames;
            }
            "--params" => {
                let json = options.next().ok_or("--params requires a JSON object")?;
                args.params = Some(
                    cerulion_core::graph::params::params_from_json(json)
                        .map_err(|error| format!("--params: {error}"))?,
                );
            }
            other => return Err(format!("unknown host-pynode-state option '{other}'")),
        }
    }
    Ok(args)
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}

fn shape_text(shape: Option<u64>) -> String {
    shape.map_or_else(|| "none".to_string(), |shape| shape.to_string())
}

/// The fixed field a harness frame carries its counter in: `value` when the
/// schema has one, else the first fixed field (a builtin message such as
/// `Vector3`, written as a float so the node reads the counter numerically).
fn counter_field(layout: &cerulion_core::dynamic::WireLayout) -> Result<usize, String> {
    layout
        .fixed_fields
        .iter()
        .position(|field| field.name == "value")
        .or_else(|| (!layout.fixed_fields.is_empty()).then_some(0))
        .ok_or_else(|| format!("schema '{}' has no fixed field", layout.qualified_name))
}

/// Publish `frames` frames of tick `tick` on every input of `node`.
fn publish_tick(node: &mut LoadedNode, tick: usize, frames: usize) -> Result<(), String> {
    for (_, publisher, hash) in node.input_publishers.iter_mut() {
        let layout = node
            .schemas
            .layout_for_hash(*hash)
            .ok_or("input schema disappeared")?;
        let encoder = FrameEncoder::new(layout).map_err(|error| error.to_string())?;
        let zero_lengths = vec![0; layout.variable_fields.len()];
        let total = encoder
            .required_len(&zero_lengths)
            .map_err(|error| error.to_string())?;
        let field = counter_field(layout)?;
        let named_value = layout.fixed_fields[field].name == "value";
        for k in 0..frames {
            let counter = tick * 100 + k;
            let mut loan = publisher
                .loan_raw_uninit(total)
                .map_err(|error| error.to_string())?;
            for byte in loan.bytes_uninit_mut() {
                byte.write(0);
            }
            let mut loan = unsafe {
                // SAFETY: every byte in the exact-size loan was initialized above.
                loan.assume_init()
            };
            let mut cursor = encoder
                .begin(loan.bytes_mut(), &zero_lengths, (tick * 1000 + k) as u64)
                .map_err(|error| error.to_string())?;
            cursor.set_sequence(counter as u32);
            let value = cursor
                .fixed_field_mut_at(field)
                .map_err(|error| error.to_string())?;
            match (value.len(), named_value) {
                (4, true) => value.copy_from_slice(&(counter as u32).to_le_bytes()),
                (8, true) => value.copy_from_slice(&(counter as i64).to_le_bytes()),
                (4, false) => value.copy_from_slice(&(counter as f32).to_le_bytes()),
                (8, false) => value.copy_from_slice(&(counter as f64).to_le_bytes()),
                (size, _) => return Err(format!("unsupported fixture value width {size}")),
            }
            publisher
                .send_raw_loan(loan)
                .map_err(|error| error.to_string())?;
            publisher.check_subscriber_events();
            publisher
                .notify_sent_sample()
                .map_err(|error| error.to_string())?;
        }
    }
    Ok(())
}

/// Every frame the node's outputs carried since the last drain, oldest first.
fn drain_outputs(node: &mut LoadedNode) -> Result<Vec<Vec<u8>>, String> {
    let mut frames = Vec::new();
    for (_, subscriber) in node.output_subscribers.iter_mut() {
        while let Some(sample) = subscriber
            .try_receive_one_owned()
            .map_err(|error| error.to_string())?
        {
            frames.push(sample.payload()[WireHeader::SIZE..].to_vec());
        }
    }
    Ok(frames)
}

/// Publish tick `tick`'s frames, then do what the graph runtime does before
/// it fires a node: freeze every non-trigger input (an accumulate input fills
/// its host accumulator here).
fn stage_inputs(node: &mut LoadedNode, tick: usize, frames: usize) -> Result<(), String> {
    publish_tick(node, tick, frames)?;
    let names: Vec<String> = node
        .entry
        .info()
        .map_err(|error| error.to_string())?
        .input_meta()
        .iter()
        .filter(|meta| !meta.trigger)
        .map(|meta| meta.name.clone())
        .collect();
    if !names.is_empty() {
        node.entry.snapshot_inputs(&names);
    }
    Ok(())
}

fn run_tick(node: &mut LoadedNode, tick: usize, frames: usize) -> Result<(), String> {
    stage_inputs(node, tick, frames)?;
    match node.entry.tick() {
        Ok(()) => {
            let out = drain_outputs(node)?
                .last()
                .map(|body| hex(body))
                .unwrap_or_default();
            println!("tick={tick} code=0 out={out}");
        }
        Err(error) => {
            let text = error.to_string();
            let text = text
                .split_once(" error: ")
                .map(|(_, detail)| detail)
                .unwrap_or(&text);
            let out_frames = drain_outputs(node)?.len();
            println!(
                "tick={tick} code=1 {}err={text} out_frames={out_frames}",
                kind_label(&error)
            );
        }
    }
    Ok(())
}

pub(crate) fn run(mgr: &TransportManager, argv: &[String]) -> Result<ExitCode, String> {
    let args = parse(argv)?;
    let mut node = load_pynode_with(
        mgr,
        args.library,
        None,
        HarnessClock::Real.build(),
        Some(ACCUMULATE_QUEUE_DEPTH),
    )?;
    println!(
        "state_type shape={} inline_safe={}",
        shape_text(node.entry.state_shape()),
        node.entry.inline_safe()
    );
    if let Some(params) = &args.params {
        node.entry
            .set_params(params)
            .map_err(|error| format!("set_params: {error}"))?;
    }
    let context = node
        .context
        .take()
        .ok_or("node context was already taken")?;
    if let Err(error) = node.entry.init(context) {
        println!("init code=1 err={error}");
        return Ok(ExitCode::FAILURE);
    }
    println!(
        "state shape={} inline_safe={} probe={}",
        shape_text(node.entry.state_shape()),
        node.entry.inline_safe(),
        node.entry.cer_probe()
    );

    let mut frames = args.frames_per_tick;
    let mut counter = 0usize;
    let mut anchor: Option<Vec<u8>> = None;
    for step in &args.steps {
        match step {
            Step::Tick(count) => {
                for _ in 0..*count {
                    run_tick(&mut node, counter, frames)?;
                    counter += 1;
                }
            }
            Step::Frames(count) => frames = *count,
            Step::Rewind(to) => counter = *to,
            Step::Capture => {
                let mut sink = VecSink::new();
                match node.entry.capture_state(&mut sink) {
                    Ok(()) => {
                        println!(
                            "capture code=0 len={} hex={}",
                            sink.len(),
                            hex(sink.as_slice())
                        );
                        anchor = Some(sink.into_inner());
                    }
                    Err(error) => println!("capture code=1 err={error}"),
                }
            }
            Step::Bounded(cap) => {
                let mut buffer = vec![0u8; *cap];
                let mut sink = BoundedSink::new(&mut buffer);
                match node.entry.capture_state(&mut sink) {
                    Ok(()) => println!(
                        "bounded cap={cap} code=0 written={} hex={}",
                        sink.len(),
                        hex(sink.written())
                    ),
                    Err(error) => {
                        println!(
                            "bounded cap={cap} code=1 written={} err={error}",
                            sink.len()
                        )
                    }
                }
            }
            Step::RestoreAnchor => match &anchor {
                Some(bytes) => report_restore(node.entry.restore_state(bytes)),
                None => println!("restore code=1 err=no anchor was captured before this step"),
            },
            Step::RestoreHex(bytes) => report_restore(node.entry.restore_state(bytes)),
            Step::Probe => println!(
                "probe={} inline_safe={}",
                node.entry.cer_probe(),
                node.entry.inline_safe()
            ),
            Step::Publish => {
                // Frames an accumulate input holds unserved, as at an anchor
                // taken between a frame's arrival and the node's next fire.
                stage_inputs(&mut node, counter, frames)?;
                println!("publish={counter} frames={frames}");
                counter += 1;
            }
        }
    }
    if let Err(error) = node.entry.shutdown() {
        println!("shutdown code=1 err={error}");
        return Ok(ExitCode::FAILURE);
    }
    println!("shutdown code=0");
    Ok(ExitCode::SUCCESS)
}

fn report_restore(result: cerulion_core::error::TransportResult<()>) {
    match result {
        Ok(()) => println!("restore code=0"),
        Err(error) => println!("restore code=1 err={error}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(parts: &[&str]) -> Vec<String> {
        parts.iter().map(|part| (*part).to_string()).collect()
    }

    #[test]
    fn script_grammar_parses_every_step() {
        let argv = args(&[
            "lib.so",
            "tick:3,frames:12,rewind:1,capture,bounded:8,restore:anchor,restore:hex:0aFf,restore:hex:,probe,publish",
            "--frames-per-tick",
            "4",
        ]);
        let parsed = parse(&argv).expect("valid script");
        assert_eq!(parsed.frames_per_tick, 4);
        assert_eq!(
            parsed.steps,
            vec![
                Step::Tick(3),
                Step::Frames(12),
                Step::Rewind(1),
                Step::Capture,
                Step::Bounded(8),
                Step::RestoreAnchor,
                Step::RestoreHex(vec![0x0a, 0xff]),
                Step::RestoreHex(Vec::new()),
                Step::Probe,
                Step::Publish,
            ]
        );
    }

    #[test]
    fn bad_scripts_are_refused_before_any_load() {
        for script in [
            "tick",
            "tick:x",
            "tick:-1",
            "bounded:",
            "restore:hex:abc",
            "restore:hex:zz",
            "restore:nope",
            "capture:1",
            "wobble",
            "",
            "tick:1,,probe",
            "frames:99999",
        ] {
            assert!(
                parse(&args(&["lib.so", script])).is_err(),
                "script {script:?} must be refused"
            );
        }
        assert!(parse(&args(&["lib.so"])).is_err());
        assert!(parse(&args(&["lib.so", "probe", "--frames-per-tick"])).is_err());
        assert!(parse(&args(&["lib.so", "probe", "--frames-per-tick", "x"])).is_err());
        assert!(parse(&args(&["lib.so", "probe", "--params", "[1]"])).is_err());
        assert!(parse(&args(&["lib.so", "probe", "--wat"])).is_err());
    }

    #[test]
    fn params_flag_is_accepted() {
        let argv = args(&["lib.so", "probe", "--params", "{\"gain\":2.5}"]);
        assert!(parse(&argv).expect("valid").params.is_some());
    }

    #[test]
    fn hex_decoding_matches_hand_written_bytes() {
        assert_eq!(decode_hex("s", "00ff10").unwrap(), vec![0x00, 0xff, 0x10]);
        assert_eq!(hex(&[0x00, 0xff, 0x10]), "00ff10");
        assert!(decode_hex("s", "é").is_err());
    }
}
