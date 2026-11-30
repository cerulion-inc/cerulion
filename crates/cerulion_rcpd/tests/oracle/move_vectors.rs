// SPDX-License-Identifier: AGPL-3.0-only
//! RCP 2 `move_joints` vectors: admission in the documented order, dispatch,
//! the driver's outcome, the deadline stop and cancellation, over MCP
//! against a hand-driven stand-in driver. Each test cites the `docs/rcp.md`
//! section it pins.

use std::sync::atomic::Ordering;
use std::time::Duration;

use rmcp::model::{CallToolRequest, CallToolRequestParams};
use rmcp::service::PeerRequestOptions;
use serde_json::{json, Value};

use super::arm_vectors::{call, stages, without_receipt, Rig, CARD, URDF, WAIT};
use super::receipt_pairs;

fn target(joint: &str, position: f64, speed: f64) -> Value {
    json!({"targets":{(joint):{"position":position,"speed":speed}}})
}

/// How a refusal rig starts before its inputs: whether the Body is
/// confirmed, the daemon latched, and what the driver last observed.
#[derive(Clone, Copy)]
enum Before {
    Nothing { confirmed: bool, latched: bool },
    Observed { generation: u64, latched: bool },
    Aged,
}

#[tokio::test]
async fn every_move_refusal_is_receipted_without_publication() {
    // docs/rcp.md, Arm driver tools: "The first failed check returns
    // `invalid_args`, `unknown_joint`, `body_mismatch`, `body_unconfirmed`,
    // `limits_missing`, `out_of_limits`, `estopped` or `source_stale`, in that
    // order", each receipted `denied` with no command published; "an array in
    // any argument returns `invalid_args`".
    let mismatched = CARD.replace("elbow, shoulder", "shoulder");
    let incomplete = URDF.replace(" effort=\"3\"", "");
    let locked = Before::Nothing {
        confirmed: true,
        latched: true,
    };
    let two = |a: (&str, f64, f64), b: (&str, f64, f64)| json!({"targets":{(a.0):{"position":a.1,"speed":a.2},(b.0):{"position":b.1,"speed":b.2}}});
    for (card, urdf, before, inputs) in [
        (
            CARD,
            URDF,
            locked,
            vec![
                (json!({}), "invalid_args"),
                (json!({"targets":{}}), "invalid_args"),
                (
                    json!({"targets":{"shoulder":{"position":1,"speed":null}}}),
                    "invalid_args",
                ),
                (
                    json!({"targets":{"shoulder":{"position":"x","speed":1}}}),
                    "invalid_args",
                ),
                (
                    json!({"targets":{"shoulder":{"position":0,"speed":1,"accel":1}}}),
                    "invalid_args",
                ),
                (
                    json!({"targets":{"shoulder":{"position":0,"speed":1}},"x":1}),
                    "invalid_args",
                ),
                (
                    json!({"targets":{"tip":{"position":"x","speed":1}}}),
                    "invalid_args",
                ),
                // A joint target is an object, never an array of its fields.
                (json!({"targets":{"shoulder":[0.5, 0.25]}}), "invalid_args"),
                (
                    json!({"targets":{"shoulder":{"position":[0.5],"speed":0.25}}}),
                    "invalid_args",
                ),
                (
                    json!({"targets":[{"shoulder":{"position":0.5,"speed":0.25}}]}),
                    "invalid_args",
                ),
                (target("tip", 0.0, 1.0), "unknown_joint"),
                (target("wrist", 0.0, 1.0), "unknown_joint"),
                (
                    two(("shoulder", 9.0, 1.0), ("wrist", 0.0, 1.0)),
                    "unknown_joint",
                ),
                (target("shoulder", 1.5001, 2.0), "out_of_limits"),
                (target("shoulder", -1.2501, 2.0), "out_of_limits"),
                (target("shoulder", -1.25, 2.0001), "out_of_limits"),
                (target("shoulder", -1.25, 0.0), "out_of_limits"),
                (target("shoulder", -1.25, -1.0), "out_of_limits"),
                (
                    two(("shoulder", 0.0, 1.0), ("elbow", 2.6, 0.5)),
                    "out_of_limits",
                ),
                // Bounds are inclusive; the latch is checked next.
                (target("shoulder", -1.25, 2.0), "estopped"),
                (target("shoulder", 1.5, 2.0), "estopped"),
            ],
        ),
        (
            &mismatched,
            URDF,
            Before::Nothing {
                confirmed: false,
                latched: true,
            },
            vec![
                (target("wrist", 0.0, 1.0), "unknown_joint"),
                (target("shoulder", 0.0, 1.0), "body_mismatch"),
            ],
        ),
        (
            CARD,
            &incomplete,
            Before::Nothing {
                confirmed: false,
                latched: true,
            },
            vec![(target("shoulder", 0.0, 1.0), "body_unconfirmed")],
        ),
        (
            CARD,
            &incomplete,
            locked,
            vec![
                (target("shoulder", 0.0, 1.0), "limits_missing"),
                (target("shoulder", 9.0, 1.0), "limits_missing"),
            ],
        ),
        (
            CARD,
            URDF,
            Before::Nothing {
                confirmed: true,
                latched: false,
            },
            vec![(target("shoulder", -1.25, 2.0), "source_stale")],
        ),
        (
            CARD,
            URDF,
            Before::Observed {
                generation: 0,
                latched: false,
            },
            vec![
                // The driver has not observed the elbow.
                (target("elbow", 1.0, 0.5), "source_stale"),
                // 1 rad at 1e-300 rad/s cannot be a deadline.
                (target("shoulder", 1.25, 1e-300), "out_of_limits"),
            ],
        ),
        (
            CARD,
            URDF,
            Before::Observed {
                generation: 0,
                latched: true,
            },
            vec![(target("shoulder", 1.0, 0.5), "estopped")],
        ),
        (
            CARD,
            URDF,
            Before::Observed {
                generation: 3,
                latched: false,
            },
            vec![(target("shoulder", 1.0, 0.5), "estopped")],
        ),
        (
            CARD,
            URDF,
            Before::Aged,
            vec![(target("shoulder", 1.0, 0.5), "source_stale")],
        ),
    ] {
        let (confirmed, start_latched) = match before {
            Before::Nothing { confirmed, latched } => (confirmed, latched),
            Before::Observed { .. } | Before::Aged => (true, false),
        };
        let mut rig = Rig::start(card, urdf, confirmed, start_latched).await;
        match before {
            Before::Nothing { .. } => {}
            Before::Observed {
                generation,
                latched,
            } => rig.observe(generation, latched).await,
            Before::Aged => {
                rig.observe(0, false).await;
                tokio::time::sleep(Duration::from_millis(1100)).await;
            }
        }
        let checks = inputs.len();
        for (args, expected) in inputs {
            let (error, result) = call(&rig.client, "move_joints", args.clone()).await;
            assert!(error, "{result}");
            assert_eq!(result["error"]["code"], expected, "{args}");
        }
        assert!(rig.driver.quiet_for(Duration::from_millis(50)).await);
        assert_eq!(rig.stages("move_joints"), vec!["denied"; checks]);
    }
}

#[tokio::test]
async fn move_joints_lists_each_joint_within_its_urdf_limits() {
    // docs/rcp.md, Arm driver tools: position bounds are inclusive and speed
    // must be positive and at most the URDF maximum.
    let rig = Rig::start(CARD, URDF, true, false).await;
    let tools = rig.client.list_all_tools().await.unwrap();
    let schema = &tools
        .iter()
        .find(|t| t.name == "move_joints")
        .unwrap()
        .input_schema;
    assert_eq!(
        schema["properties"]["targets"]["properties"]["shoulder"],
        json!({"type":"object","additionalProperties":false,"required":["position","speed"],
            "properties":{"position":{"type":"number","minimum":-1.25,"maximum":1.5},
            "speed":{"type":"number","exclusiveMinimum":0,"maximum":2.0}}})
    );
    assert_eq!(
        schema["properties"]["targets"]["properties"]
            .as_object()
            .unwrap()
            .keys()
            .collect::<Vec<_>>(),
        ["elbow", "gripper", "shoulder"]
    );
}

#[tokio::test]
async fn an_answered_move_returns_the_driver_outcome_without_a_stop() {
    // docs/rcp.md, Arm driver tools: "A move writes an intent receipt before
    // publishing." and "An answered command returns `operation_id`,
    // `outcome`, optional `reason`, `observation_seq`, optional `joints`,
    // `stop` and a terminal `receipt`."
    let stop = json!({"latched":false,"generation":0,"motion":"stopped"});
    for (answer, terminal) in [
        (
            json!({"outcome":"completed","observation_seq":12,
                "joints":{"shoulder":{"target":1.0,"final":0.9995}},"stop":stop}),
            "ok",
        ),
        (
            json!({"outcome":"rejected","reason":"joint limit","observation_seq":12,"stop":stop}),
            "error:rejected",
        ),
        (
            json!({"outcome":"preempted","reason":"hold","observation_seq":12,"stop":stop}),
            "error:preempted",
        ),
    ] {
        let mut rig = Rig::start(CARD, URDF, true, false).await;
        rig.observe(0, false).await;
        let (moved, id) = tokio::join!(
            call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)),
            async {
                let raw = rig.driver.next_raw().await;
                let id = serde_json::from_str::<Value>(&raw).unwrap()["call_id"].clone();
                assert_eq!(
                    raw,
                    format!(
                        r#"{{"call_id":{id},"tool":"move_joints","args":{{"targets":{{"shoulder":{{"position":1.0,"speed":0.5}}}},"stop_generation":0}}}}"#
                    )
                );
                assert_eq!(stages(&rig.receipts, "move_joints"), ["intent"]);
                let mut frame = answer.clone();
                frame["call_id"] = id.clone();
                rig.driver.answer(&frame);
                id
            }
        );
        assert!(!moved.0);
        assert_eq!(moved.1["receipt"], rig.newest_receipt());
        let mut expected = answer.clone();
        expected["operation_id"] = id;
        assert_eq!(without_receipt(moved.1), expected);
        assert_eq!(rig.stages("move_joints"), ["intent", terminal]);
        assert!(!rig.latch.load(Ordering::SeqCst));
        assert!(rig.driver.quiet_for(Duration::from_millis(200)).await);
    }
}

#[tokio::test]
async fn hold_or_estop_preempts_a_waiting_move() {
    // docs/rcp.md, Arm driver tools: "`hold` and `estop` can reach the driver
    // while a move waits for an outcome."
    for (tool, latched, generation) in [("hold", false, 0), ("estop", true, 1)] {
        let mut rig = Rig::start(CARD, URDF, true, false).await;
        rig.observe(0, false).await;
        let (movement, (urgent, id)) = tokio::join!(
            call(&rig.client, "move_joints", target("shoulder", 1.5, 2.0)),
            async {
                let command = rig.driver.next().await;
                let (urgent, ()) = tokio::join!(call(&rig.client, tool, json!({})), async {
                    let frame = rig.driver.next().await;
                    assert_eq!(frame["tool"], tool);
                    assert_eq!(frame["args"]["stop_generation"], generation);
                    rig.driver
                        .outcome(&command, "preempted", Some(tool), latched, generation);
                    rig.driver
                        .outcome(&frame, "completed", None, latched, generation);
                });
                (urgent, command["call_id"].clone())
            }
        );
        assert!(!movement.0 && !urgent.0);
        assert_eq!(movement.1["operation_id"], id);
        assert_eq!(movement.1["outcome"], "preempted");
        assert_eq!(movement.1["reason"], tool);
        assert_eq!(urgent.1["outcome"], "completed");
        assert_eq!(rig.latch.load(Ordering::SeqCst), latched);
        assert_eq!(rig.stages("move_joints"), ["intent", "error:preempted"]);
        assert_eq!(rig.stages(tool), ["intent", "ok"]);
    }
}

#[tokio::test]
async fn an_estop_while_a_move_waits_to_dispatch_publishes_nothing_for_it() {
    // docs/rcp.md, Arm driver tools: each refusal publishes no command. A
    // move queued behind another checks the latch again once it holds the
    // call lock; the journal's own latch check at publish is pinned by the
    // `gate` and `arm_gate` unit tests.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let (first, second, ()) = tokio::join!(
        call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)),
        async {
            // Admitted, then queued behind the first move's dispatch.
            tokio::time::sleep(Duration::from_millis(200)).await;
            call(&rig.client, "move_joints", target("shoulder", -1.0, 0.5)).await
        },
        async {
            let first = rig.driver.next().await;
            tokio::time::sleep(Duration::from_millis(400)).await;
            let (stopped, ()) = tokio::join!(call(&rig.client, "estop", json!({})), async {
                let stop = rig.driver.next().await;
                assert_eq!(stop["tool"], "estop");
                rig.driver.outcome(&stop, "completed", None, true, 1);
            });
            assert_eq!(stopped.1["outcome"], "completed");
            rig.driver
                .outcome(&first, "preempted", Some("estop"), true, 1);
        }
    );
    assert_eq!(first.1["outcome"], "preempted");
    assert!(second.0);
    assert_eq!(second.1["error"]["code"], "estopped");
    assert!(rig.driver.quiet_for(Duration::from_millis(200)).await);
    assert_eq!(
        rig.stages("move_joints"),
        ["intent", "error:preempted", "denied"]
    );
}

#[tokio::test]
async fn a_silent_move_reports_uncertainty_and_queues_an_estop() {
    // docs/rcp.md, Arm driver tools: "If the driver does not answer, the
    // result is `unknown` with `may_have_executed: true`, and the daemon
    // engages the e-stop." The move has no distance, so its deadline is 3 s.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let (movement, ()) = tokio::join!(
        call(&rig.client, "move_joints", target("shoulder", 0.25, 0.5)),
        async {
            let command = rig.driver.next().await;
            assert_eq!(command["tool"], "move_joints");
            let stop = rig.driver.next().await;
            assert_eq!(stop["tool"], "estop");
            assert_eq!(stop["args"]["stop_generation"], 1);
            rig.driver.outcome(&stop, "completed", None, true, 1);
        }
    );
    assert_eq!(movement.1["outcome"], "unknown");
    assert_eq!(movement.1["may_have_executed"], true);
    assert!(rig.latch.load(Ordering::SeqCst));
    assert_eq!(rig.stages("move_joints"), ["intent", "error:unknown"]);
}

fn cancellable(args: Value) -> CallToolRequest {
    CallToolRequest::new(
        CallToolRequestParams::new("move_joints").with_arguments(args.as_object().unwrap().clone()),
    )
}

/// Wait until the receipt log holds `count` `move_joints` stages.
async fn stages_reach(rig: &Rig, count: usize) -> Vec<String> {
    tokio::time::timeout(WAIT, async {
        loop {
            let stages = rig.stages("move_joints");
            if stages.len() >= count {
                return stages;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap()
}

#[tokio::test]
async fn a_move_cancelled_in_flight_still_records_its_outcome() {
    // docs/rcp.md, Arm driver tools: "After dispatch, the deadline and
    // receipt still apply if the MCP client cancels its request."
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let request = cancellable(target("shoulder", 1.0, 0.5));
    let handle = rig
        .client
        .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
        .await
        .unwrap();
    let command = rig.driver.next().await;
    assert_eq!(command["tool"], "move_joints");
    handle.cancel(None).await.unwrap();
    rig.driver.outcome(&command, "completed", None, false, 0);
    assert_eq!(stages_reach(&rig, 2).await, ["intent", "ok"]);
    assert!(!rig.latch.load(Ordering::SeqCst));
    assert!(rig.driver.quiet_for(Duration::from_millis(200)).await);
}

#[tokio::test]
async fn a_move_cancelled_before_dispatch_is_never_published() {
    // docs/rcp.md, Arm driver tools: "A `move_joints`, `hold` or
    // `estop_clear` whose MCP request is cancelled or dropped before it is
    // published is never published and is receipted `denied`."
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let (first, ()) = tokio::join!(
        call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)),
        async {
            let first = rig.driver.next().await;
            let request = cancellable(target("shoulder", -1.0, 0.5));
            let handle = rig
                .client
                .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
                .await
                .unwrap();
            // The second move waits behind the first one's dispatch.
            tokio::time::sleep(Duration::from_millis(200)).await;
            handle.cancel(None).await.unwrap();
            rig.driver.observe(0, false);
            tokio::time::sleep(Duration::from_millis(100)).await;
            rig.driver.outcome(&first, "completed", None, false, 0);
        }
    );
    assert_eq!(first.1["outcome"], "completed");
    // Cancelled while it waited for the call lock: no intent is written.
    assert_eq!(stages_reach(&rig, 3).await, ["intent", "ok", "denied"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(200)).await);
    assert!(!rig.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn a_session_that_ends_during_a_move_engages_the_stop_and_records_it_unknown() {
    // docs/rcp.md, Arm driver tools: when stdio ends while a move is queued
    // or dispatched and unanswered, the daemon engages the e-stop before
    // it exits: it publishes `estop`, waits at most one second
    // for the driver to acknowledge it, then records the move
    // `error:unknown`."
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    // 1 rad at 0.1 rad/s: its 13 s deadline outlives the session's end.
    let request = cancellable(target("shoulder", 1.25, 0.1));
    let pending = rig
        .client
        .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
        .await
        .unwrap();
    assert_eq!(rig.driver.next().await["tool"], "move_joints");
    let Rig {
        client,
        mut driver,
        receipts,
        latch,
        session,
        ..
    } = rig;
    // The client closes the session, as a stdio client closes stdin.
    client.cancel().await.unwrap();
    let stop = driver.next().await;
    assert_eq!(
        stop["args"],
        json!({"reason":"the MCP session ended during a move","stop_generation":1})
    );
    driver.outcome(&stop, "completed", None, true, 1);
    session.await.unwrap().unwrap();
    drop(pending);
    assert!(latch.load(Ordering::SeqCst));
    let pairs = receipt_pairs(&receipts);
    let tail: Vec<(&str, &str)> = pairs[pairs.len() - 3..]
        .iter()
        .map(|(verb, stage)| (verb.as_str(), stage.as_str()))
        .collect();
    assert_eq!(
        tail,
        [
            ("estop", "intent"),
            ("estop", "ok"),
            ("move_joints", "error:unknown")
        ]
    );
    assert_eq!(
        stages(&receipts, "move_joints"),
        ["intent", "error:unknown"]
    );
    assert!(driver.quiet_for(Duration::from_millis(200)).await);
}

#[tokio::test]
async fn http_shutdown_stops_an_unanswered_move_and_refuses_new_motion() {
    // docs/rcp.md, Arm driver tools: HTTP shutdown stops unanswered moves,
    // records them unknown and refuses new moves.
    use cerulion_rcpd::http::{BearerToken, HttpServer};
    use cerulion_rcpd::manifest::RobotIdentity;
    use cerulion_rcpd::observer::GraphSource;
    use http_body_util::{BodyExt, Full};
    use hyper::body::Bytes;
    use hyper::{Request, StatusCode};
    use hyper_util::{client::legacy::Client, rt::TokioExecutor};

    let mut rig = Rig::start(CARD, URDF, true, false).await;
    let feed = GraphSource::new(
        rig.manager.clone(),
        RobotIdentity {
            robot: "arm".into(),
            nodes: vec![],
        },
    )
    .feed();
    let server = HttpServer::bind_with_tools(
        "127.0.0.1:0".parse().unwrap(),
        BearerToken::from_env_value(Some("http-shutdown-fixture".into())).unwrap(),
        feed,
        rig.host.clone(),
        vec![],
    )
    .await
    .unwrap();
    let addr = server.local_addr().unwrap();
    let (stop_tx, stop_rx) = tokio::sync::oneshot::channel::<()>();
    let serving = tokio::spawn(server.serve(async {
        let _ = stop_rx.await;
    }));
    let http = Client::builder(TokioExecutor::new()).build_http::<Full<Bytes>>();
    let post = |message: Value, session: Option<&str>| {
        let mut builder = Request::post(format!("http://{addr}/mcp"))
            .header("authorization", "Bearer http-shutdown-fixture")
            .header("content-type", "application/json")
            .header("accept", "application/json, text/event-stream");
        if let Some(session) = session {
            builder = builder.header("mcp-session-id", session);
        }
        http.request(
            builder
                .body(Full::new(Bytes::from(message.to_string())))
                .unwrap(),
        )
    };
    let initialized = post(
        json!({
            "jsonrpc":"2.0","id":1,"method":"initialize","params":{
                "protocolVersion":"2025-06-18","capabilities":{},
                "clientInfo":{"name":"test","version":"1"}
            }
        }),
        None,
    )
    .await
    .unwrap();
    assert_eq!(initialized.status(), StatusCode::OK);
    let session = initialized.headers()["mcp-session-id"]
        .to_str()
        .unwrap()
        .to_owned();
    initialized.into_body().collect().await.unwrap();
    assert_eq!(
        post(
            json!({"jsonrpc":"2.0","method":"notifications/initialized"}),
            Some(&session)
        )
        .await
        .unwrap()
        .status(),
        StatusCode::ACCEPTED
    );

    rig.observe(0, false).await;
    let request = post(
        json!({
            "jsonrpc":"2.0","id":2,"method":"tools/call","params":{
                "name":"move_joints","arguments":target("shoulder", 1.25, 0.1)
            }
        }),
        Some(&session),
    );
    let pending = tokio::spawn(request);
    assert_eq!(rig.driver.next().await["tool"], "move_joints");

    stop_tx.send(()).unwrap();
    let stop = rig.driver.next().await;
    assert_eq!(stop["tool"], "estop");
    assert_eq!(stop["args"]["stop_generation"], 1);
    rig.driver.outcome(&stop, "completed", None, true, 1);
    serving.await.unwrap();
    assert_eq!(
        stages(&rig.receipts, "move_joints"),
        ["intent", "error:unknown"]
    );
    assert_eq!(stages(&rig.receipts, "estop"), ["intent", "ok"]);
    let (is_error, refused) = call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)).await;
    assert!(is_error);
    assert_eq!(refused["error"]["code"], "session_ended");
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
    pending.abort();
    let _ = pending.await;
}

#[tokio::test]
async fn a_session_end_stop_waits_about_a_second_for_a_silent_driver() {
    // docs/rcp.md, Arm driver tools: the daemon "publishes `estop`, waits at
    // most one second for the driver to acknowledge it, then records the move
    // `error:unknown`".
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let request = cancellable(target("shoulder", 1.25, 0.1));
    let pending = rig
        .client
        .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
        .await
        .unwrap();
    assert_eq!(rig.driver.next().await["tool"], "move_joints");
    let Rig {
        client,
        mut driver,
        receipts,
        session,
        ..
    } = rig;
    client.cancel().await.unwrap();
    assert_eq!(driver.next().await["tool"], "estop");
    let stopped_at = std::time::Instant::now();
    session.await.unwrap().unwrap();
    // The stop's wait is one second, not the two an `estop` call waits;
    // the bound is loose for a loaded machine.
    let waited = stopped_at.elapsed();
    assert!(
        waited >= Duration::from_millis(900) && waited < Duration::from_secs(4),
        "{waited:?}"
    );
    drop(pending);
    assert_eq!(stages(&receipts, "estop"), ["intent", "error:unknown"]);
    assert_eq!(
        stages(&receipts, "move_joints"),
        ["intent", "error:unknown"]
    );
}

#[tokio::test]
async fn a_session_that_ends_with_no_move_unanswered_publishes_nothing() {
    // docs/rcp.md, Arm driver tools: "A session that ends with no move in
    // flight publishes nothing."
    for answered_move in [false, true] {
        let mut rig = Rig::start(CARD, URDF, true, false).await;
        rig.observe(0, false).await;
        if answered_move {
            let (moved, ()) = tokio::join!(
                call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)),
                async {
                    let command = rig.driver.next().await;
                    rig.driver.outcome(&command, "completed", None, false, 0);
                }
            );
            assert_eq!(moved.1["outcome"], "completed");
        }
        let Rig {
            client,
            mut driver,
            receipts,
            latch,
            session,
            ..
        } = rig;
        client.cancel().await.unwrap();
        session.await.unwrap().unwrap();
        assert!(driver.quiet_for(Duration::from_millis(200)).await);
        assert!(!latch.load(Ordering::SeqCst));
        assert!(stages(&receipts, "estop").is_empty());
        let expected: &[&str] = if answered_move {
            &["intent", "ok"]
        } else {
            &[]
        };
        assert_eq!(stages(&receipts, "move_joints"), expected);
    }
}

#[tokio::test]
async fn a_move_queued_after_a_hold_reads_the_new_fence_and_is_published() {
    // docs/rcp.md, Arm driver tools: "A move queued after the hold is
    // published after it."
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let (held, ()) = tokio::join!(call(&rig.client, "hold", json!({})), async {
        let hold = rig.driver.next().await;
        rig.driver.outcome(&hold, "completed", None, false, 0);
    });
    assert_eq!(held.1["outcome"], "completed");
    let (moved, ()) = tokio::join!(
        call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)),
        async {
            let command = rig.driver.next().await;
            assert_eq!(command["tool"], "move_joints");
            rig.driver.outcome(&command, "completed", None, false, 0);
        }
    );
    assert_eq!(moved.1["outcome"], "completed");
    assert_eq!(rig.stages("move_joints"), ["intent", "ok"]);
}

#[tokio::test]
async fn a_remote_move_is_refused_on_a_private_observation() {
    // docs/rcp.md, scope: cached private state stays local, and a move needs
    // a fresh observation the caller may read.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    let private = rig
        .manager
        .exclude_remote_topic(&rig.driver.observation_topic)
        .unwrap();
    rig.observe(0, false).await;
    assert_eq!(
        rig.remote("move_joints", target("shoulder", 1.0, 0.5))
            .await,
        "local_only"
    );
    drop(private);
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
    assert_eq!(rig.stages("move_joints"), ["denied"]);
}

#[tokio::test]
async fn a_move_deadline_counts_the_travel_time() {
    // docs/rcp.md, Arm driver tools: "Its deadline is the greatest absolute
    // target distance divided by its requested speed, plus three seconds."
    // 1.5 rad at 0.5 rad/s is 3 s, so an answer after 4 s still arrives in
    // time; a bare three second deadline would have expired.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let (moved, ()) = tokio::join!(
        call(&rig.client, "move_joints", target("shoulder", -1.25, 0.5)),
        async {
            let command = rig.driver.next().await;
            tokio::time::sleep(Duration::from_secs(4)).await;
            rig.driver.outcome(&command, "completed", None, false, 0);
        }
    );
    assert_eq!(moved.1["outcome"], "completed");
    assert_eq!(rig.stages("move_joints"), ["intent", "ok"]);
    assert!(!rig.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn a_move_without_a_durable_intent_is_not_published() {
    // docs/rcp.md, Arm driver tools: "A move writes an intent receipt before
    // publishing."
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    rig.sink.fail_next_sync_for_test();
    let (error, reply) = call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)).await;
    assert!(error);
    assert_eq!(reply["error"]["code"], "receipt_failed");
    assert_eq!(reply["receipt"], Value::Null);
    assert!(rig.driver.quiet_for(Duration::from_millis(200)).await);
    assert!(rig.stages("move_joints").is_empty());
}

#[tokio::test]
async fn a_move_whose_terminal_receipt_fails_engages_the_stop() {
    // docs/rcp.md, Arm driver tools: an answer the daemon cannot receipt is
    // `unknown`, and the daemon engages the e-stop.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let (moved, ()) = tokio::join!(
        call(&rig.client, "move_joints", target("shoulder", 1.0, 0.5)),
        async {
            let command = rig.driver.next().await;
            rig.sink.fail_next_sync_for_test();
            rig.driver.outcome(&command, "completed", None, false, 0);
            let stop = rig.driver.next().await;
            assert_eq!(stop["tool"], "estop");
            assert_eq!(stop["args"]["reason"], "move outcome unknown");
            rig.driver.outcome(&stop, "completed", None, true, 1);
        }
    );
    assert_eq!(moved.1["outcome"], "unknown");
    assert_eq!(moved.1["may_have_executed"], true);
    assert_eq!(
        moved.1["reason"],
        "the terminal receipt could not be written"
    );
    assert!(rig.latch.load(Ordering::SeqCst));
    assert_eq!(rig.stages("move_joints"), ["intent"]);
    assert_eq!(rig.stages("estop"), ["intent", "ok"]);
}
