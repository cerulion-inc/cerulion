// SPDX-License-Identifier: AGPL-3.0-only
//! Exercise the generated entry and read the frames committed to shared memory.

use super::*;
// The prelude has no detached publisher or manual entry context.
use cerulion_core::{
    clock::VirtualClock,
    graph::node::{AnyPublisher, AnySubscriber, NodeContext, NodeEntry, ShutdownSignal},
    transport::{TransportConfig, TransportManager},
    wire::MaxSliceLen,
};
use cerulion_rcp::{MotionState, Observation, Outcome, OutcomeKind};
use std::sync::Arc;

// Swap a single output for a real publisher with a smaller payload limit.
fn replace_port(entry: &mut So101DriverEntry, port: &str, publisher: AnyPublisher) -> AnyPublisher {
    let slot = entry.context.as_mut().unwrap().publisher_mut(port).unwrap();
    std::mem::replace(slot, publisher)
}

#[test]
fn stop_is_delivered_on_the_faulting_fire() {
    let clock = Arc::new(VirtualClock::new());
    let config = TransportConfig {
        clock: clock.clone(),
        ..Default::default()
    };
    let bus = TransportManager::detached_with_config(config, Default::default()).unwrap();
    let movement = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"a":{"position":1.0,"speed":1.0}},"stop_generation":0}}"#;
    let bad = movement.replace(":1,", ":9007199254740992,");
    let stop = r#"{"call_id":7,"tool":"estop","args":{"reason":"stop"}}"#;
    let clear =
        r#"{"call_id":8,"tool":"estop_clear","args":{"reason":"reset","stop_generation":1}}"#;
    let resume = r#"{"call_id":10,"tool":"move_joints","args":{"targets":{"a":{"position":1.0,"speed":1.0}},"stop_generation":1}}"#;
    // A missing command batch advances an active ramp instead. The
    // observation at its head still says Moving when staging starts.
    for (case, (batch, target_limit, fail_obs, fail_reply)) in [
        (&[bad.as_str(), stop][..], 0, false, false),
        (&[stop, "{"], 0, false, false),
        (&["{", stop], 0, false, false),
        (&["{", stop, "{"], 0, false, false),
        (&["{"], 0, false, false),
        (&[stop], 72, false, false),  // first loan
        (&[stop], 80, false, false),  // nested header flush
        (&[stop], 96, false, false),  // name
        (&[stop], 105, false, false), // position alignment and data
        (&[stop], 112, false, false), // position
        (&[stop], 0, true, false),
        (&[stop], 0, false, true),
        (&[stop], 0, true, true),
        (&[stop], 80, true, false),
        (&[stop], 80, true, true),
        (&[], 0, true, false),
        (&[], 0, true, true), // no fresh sample: only Moving is pending
        (&[], 112, false, false),
        (&[], 0, false, true),
        (&[clear, resume], 0, false, false),
        (&[clear, resume], 0, false, true),
        (&[clear, resume], 0, true, false),
        (&[clear], 0, false, true), // only the clear reply is due
    ]
    .into_iter()
    .enumerate()
    {
        let topic = |name: &str| format!("driver/{}/{case}/{name}", std::process::id());
        let publisher = |name| {
            bus.create_publisher(&topic(name), MaxSliceLen::const_new(4096), 0)
                .unwrap()
        };
        let sub = |name: &str| bus.create_subscriber(&topic(name)).unwrap();
        let mut feedback = publisher("joint_state");
        let mut commands = publisher("command");
        let outputs = ["joint_target", "observation", "outcome"]
            .map(|name| (name.into(), AnyPublisher::Ipc(publisher(name))));
        let inputs =
            ["joint_state", "command"].map(|name| (name.into(), AnySubscriber::Ipc(sub(name))));
        let mut target = sub("joint_target");
        let mut observation = sub("observation");
        let mut outcome = sub("outcome");
        let mut entry = So101DriverEntry::new();
        entry
            .init(NodeContext::with_runtime_env(
                outputs.into_iter().collect(),
                inputs.into_iter().collect(),
                clock.clone(),
                ShutdownSignal::new(),
                Default::default(),
            ))
            .unwrap();
        {
            let mut state = feedback.loan_proxy::<JointState>().unwrap();
            state.set_header_bytes(&[0; 32]).unwrap();
            state.set_name_bytes(b"\x01\0\0\0\x01\0\0\0a").unwrap();
            state.set_position(&[0.125]).unwrap();
            state.set_velocity(&[0.0]).unwrap();
            state.set_effort(&[0.0]).unwrap();
        }
        let mut send = |text: &str| {
            commands
                .loan_proxy::<RosString>()
                .unwrap()
                .set_data(text)
                .unwrap()
        };
        if batch.is_empty() && fail_reply && !fail_obs {
            send(
                r#"{"call_id":9,"tool":"estop_clear","args":{"reason":"idle","stop_generation":0}}"#,
            );
        }
        send(movement);
        entry.snapshot_inputs(&["command".into(), "joint_state".into()]);
        entry.tick().unwrap();
        let read = |observation: &mut cerulion_core::transport::subscriber::CerulionSubscriber| {
            observation
                .try_view::<RosString, _>(|v| Observation::parse(v.data().unwrap()).unwrap())
                .unwrap()
                .unwrap()
        };
        assert_eq!(read(&mut observation).motion, MotionState::Idle);
        target.try_view::<JointState, _>(|_| ()).unwrap().unwrap();
        let fire = |entry: &mut So101DriverEntry| {
            entry.snapshot_inputs(&["command".into(), "joint_state".into()]);
            entry.tick().unwrap();
        };
        let clearing = batch.first() == Some(&clear);
        if clearing {
            send(stop);
            fire(&mut entry);
            assert!(read(&mut observation).stop.latched);
            target.try_view_raw(|_| ()).unwrap().unwrap();
            outcome.try_view_raw(|_| ()).unwrap().unwrap();
            send(clear);
            fire(&mut entry);
            assert!(!read(&mut observation).stop.latched);
            outcome.try_view_raw(|_| ()).unwrap().unwrap(); // interrupted move
            if batch.len() == 2 {
                send(resume);
                clock.advance_ms(1);
            }
        }
        let mut saved = Vec::new();
        for (port, limit) in [
            ("joint_target", target_limit),
            ("observation", if fail_obs { 80 } else { 0 }),
            ("outcome", if fail_reply { 80 } else { 0 }),
        ] {
            if limit != 0 {
                let name = format!("small_{port}");
                let small = bus
                    .create_publisher(&topic(&name), MaxSliceLen::const_new(limit), 0)
                    .unwrap();
                saved.push((
                    port,
                    replace_port(&mut entry, port, AnyPublisher::Ipc(small)),
                    sub(&name),
                ));
            }
        }
        let advance =
            (batch.is_empty() && !(fail_obs && fail_reply)) || (clearing && batch.len() == 2);
        if advance {
            let mut state = feedback.loan_proxy::<JointState>().unwrap();
            let mut header = [0; 32];
            header[4..8].copy_from_slice(&250_000_000_u32.to_le_bytes());
            state.set_header_bytes(&header).unwrap();
            state.set_name_bytes(b"\x01\0\0\0\x01\0\0\0a").unwrap();
            state.set_position(&[0.175]).unwrap();
            state.set_velocity(&[0.25]).unwrap();
            state.set_effort(&[0.0]).unwrap();
        }
        for text in batch.iter().filter(|_| !clearing) {
            send(text);
        }
        fire(&mut entry);
        let position = if advance { 0.175 } else { 0.125 };
        let generation = batch.len().max(1) as u64;
        let mut check_target = |expected: bool| {
            assert_eq!(
                target
                    .try_view::<JointState, _>(|v| {
                        assert_eq!(v.name_bytes(), b"\x01\0\0\0\x01\0\0\0a");
                        assert!(v.velocity().is_empty() && v.effort().is_empty());
                        v.position().to_vec()
                    })
                    .unwrap(),
                expected.then_some(vec![position]),
                "case {case}"
            );
        };
        let mut check_observation = |expected| {
            if expected {
                let stopped = read(&mut observation);
                assert_eq!(
                    (
                        stopped.motion,
                        stopped.stop.latched,
                        stopped.stop.generation
                    ),
                    (MotionState::Stopped, true, generation),
                    "case {case}"
                );
            } else {
                assert!(observation.try_view_raw(|_| ()).unwrap().is_none());
            }
        };
        let mut reply = || {
            outcome
                .try_view::<RosString, _>(|v| Outcome::parse(v.data().unwrap()).unwrap())
                .unwrap()
        };
        if clearing {
            if !fail_reply && !fail_obs {
                assert_eq!(
                    target
                        .try_view::<JointState, _>(|v| v.position().to_vec())
                        .unwrap(),
                    Some(vec![0.375])
                );
                assert_eq!(read(&mut observation).motion, MotionState::Moving);
                let ack = reply().unwrap();
                assert_eq!(
                    (ack.call_id, ack.outcome, ack.stop.latched),
                    (8, OutcomeKind::Completed, false)
                );
            } else {
                check_target(true);
                assert!(reply().is_none());
                for (port, original, mut small) in saved {
                    assert!(small.try_view_raw(|_| ()).unwrap().is_none());
                    replace_port(&mut entry, port, original);
                }
                if fail_obs {
                    fire(&mut entry);
                    assert!(reply().is_none());
                }
                let stopped = read(&mut observation);
                assert_eq!(
                    (
                        stopped.motion,
                        stopped.stop.latched,
                        stopped.stop.generation
                    ),
                    (MotionState::Stopped, true, 2)
                );
                fire(&mut entry);
                let rejected = reply().unwrap();
                assert_eq!(
                    (rejected.call_id, rejected.outcome),
                    (8, OutcomeKind::Rejected)
                );
            }
            continue;
        }
        check_target(target_limit == 0);
        check_observation(!fail_obs);
        let has_stop = batch.contains(&stop);
        let check_ack = |ack: Outcome| {
            let (seq, generation) = if batch[0] == stop { (3, 1) } else { (4, 2) };
            assert_eq!(
                (
                    ack.call_id,
                    ack.outcome,
                    ack.observation_seq,
                    ack.stop.generation,
                    ack.stop.latched
                ),
                (7, OutcomeKind::Completed, seq, generation, true)
            );
        };
        if has_stop && !fail_reply && target_limit == 0 {
            check_ack(reply().unwrap());
        } else {
            assert!(reply().is_none());
        }
        if saved.is_empty() {
            if !has_stop {
                fire(&mut entry);
                let ack = reply().unwrap();
                assert_eq!(
                    (ack.call_id, ack.outcome, ack.observation_seq),
                    (1, OutcomeKind::Preempted, 3)
                );
            }
            continue;
        }
        if fail_reply && !fail_obs && target_limit == 0 && has_stop {
            // A persistent reply failure must not wedge later stops.
            for _ in 0..3 {
                fire(&mut entry);
                assert!(reply().is_none());
            }
            send(stop);
            fire(&mut entry);
            check_target(true);
            let stopped = read(&mut observation);
            assert_eq!((stopped.stop.latched, stopped.stop.generation), (true, 2));
            assert!(reply().is_none());
            continue;
        }
        for (port, original, mut small) in saved {
            assert!(
                small.try_view_raw(|_| ()).unwrap().is_none(),
                "{case}: {port}"
            );
            replace_port(&mut entry, port, original);
        }
        let mut checkpoint = cerulion_core::state::VecSink::new();
        entry.capture_state(&mut checkpoint).unwrap();
        entry.restore_state(checkpoint.as_slice()).unwrap();
        send(r#"{"call_id":8,"tool":"estop_clear","args":{"reason":"retry","stop_generation":1}}"#);
        fire(&mut entry);
        check_target(target_limit != 0);
        check_observation(fail_obs);
        let mut next = reply();
        if has_stop && (target_limit != 0 || fail_reply) || fail_reply && advance {
            let ack = next.take().unwrap();
            if has_stop {
                check_ack(ack);
            } else {
                assert_eq!(ack.call_id, 9);
            }
        }
        for id in [1, 8] {
            if next.is_none() {
                fire(&mut entry);
                next = reply();
            }
            let result = next.take().unwrap();
            assert_eq!(result.call_id, id, "case {case}");
            assert_eq!(
                result.outcome,
                if id == 1 {
                    OutcomeKind::Preempted
                } else {
                    OutcomeKind::Rejected
                }
            );
        }
    }
}

#[test]
fn incomplete_joint_loans_never_reach_subscribers() {
    let bus =
        TransportManager::detached_with_config(Default::default(), Default::default()).unwrap();
    let topic = format!("driver/{}/fields", std::process::id());
    let mut publisher = bus
        .create_publisher(&topic, MaxSliceLen::const_new(256), 0)
        .unwrap();
    let mut sub = bus.create_subscriber(&topic).unwrap();
    // Direct loans are armed by default, just like the generated Ok path.
    for mask in 0..32 {
        {
            let mut loan = publisher.loan_proxy::<JointState>().unwrap();
            if mask & 1 != 0 {
                loan.set_header_bytes(&[0; 16]).unwrap();
            }
            if mask & 2 != 0 {
                loan.set_name_bytes(b"\x01\0\0\0\x01\0\0\0a").unwrap();
            }
            if mask & 4 != 0 {
                loan.set_position(&[0.125]).unwrap();
            }
            if mask & 8 != 0 {
                loan.set_velocity(&[]).unwrap();
            }
            if mask & 16 != 0 {
                loan.set_effort(&[]).unwrap();
            }
        }
        assert_eq!(
            sub.try_view_raw(|_| ()).unwrap().is_some(),
            mask == 31,
            "mask {mask}"
        );
    }
    // Fail each setter with all four sibling fields complete.
    for field in 0..5 {
        {
            let mut loan = publisher.loan_proxy::<JointState>().unwrap();
            let results = [
                loan.set_header_bytes(if field == 0 { &[0; 256] } else { &[0; 16] }),
                loan.set_name_bytes(if field == 1 {
                    &[0; 256]
                } else {
                    b"\x01\0\0\0\x01\0\0\0a"
                }),
                loan.set_position(if field == 2 { &[0.; 32] } else { &[0.125] }),
                loan.set_velocity(if field == 3 { &[0.; 32] } else { &[] }),
                loan.set_effort(if field == 4 { &[0.; 32] } else { &[] }),
            ];
            for (index, result) in results.into_iter().enumerate() {
                assert_eq!(result.is_err(), index == field);
            }
        }
        assert!(sub.try_view_raw(|_| ()).unwrap().is_none(), "field {field}");
    }
}
