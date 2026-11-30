// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use arm_vectors::{call, Rig, URDF};
use rmcp::model::{CallToolRequest, CallToolRequestParams};
use rmcp::service::PeerRequestOptions;

fn short_arc() -> Value {
    json!({"position":{"x":0.09427546655,"y":0.03334870921,"z":0.},
        "approach":{"x":0.9427546655,"y":0.3334870921,"z":0.},"speed":0.05})
}

#[tokio::test]
async fn a_reachable_endpoint_across_an_unreachable_chord_sends_no_motion() {
    // docs/rcp.md:887-899. The endpoints are on a 0.1 m circle at 0.25 and
    // 1 radian. On their chord, point 5/22 is 4.829 mm inside the circle;
    // point 6/22 is 5.472 mm inside. No joint pose can put the tip there.
    let mut rig = Rig::start(&rotary_tip_card(), URDF, true, false).await;
    rig.observe(0, false).await;
    let goal = json!({"position":{"x":0.05403023059,"y":0.08414709848,"z":0.},
        "approach":{"x":0.5403023059,"y":0.8414709848,"z":0.},"speed":0.05});
    let (error, r) = call(&rig.client, "move_tip", goal).await;
    assert!(error, "{r}");
    assert_eq!(r["error"]["code"], "unreachable");
    assert_eq!(r["waypoints_completed"], 0);
    assert_eq!(r["waypoints_dispatched"], 0);
    assert!(r["tip"]["position_error_m"].as_f64().unwrap() < 0.0001);
    assert!(r["tip"].get("nearest_reachable_position").is_some());
    let w = &r["tip"]["failed_waypoint"];
    assert_eq!(
        (w["index"].as_u64(), w["total"].as_u64()),
        (Some(6), Some(22))
    );
    assert!((w["position"]["x"].as_f64().unwrap() - 0.0852018754).abs() < 1e-9);
    assert!((w["position"]["y"].as_f64().unwrap() - 0.0409422239).abs() < 1e-9);
    assert_eq!(rig.stages("move_tip"), ["denied"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(60)).await);
}

// Withhold observation 70 until the first terminal receipt. The driver
// finished the command, but the daemon has not confirmed its waypoint.
async fn finish_first(rig: &mut Rig) {
    let first = rig.driver.next().await;
    assert_eq!(first["tool"], "move_joints");
    assert!(
        (first["args"]["targets"]["shoulder"]["position"]
            .as_f64()
            .unwrap()
            - 0.28)
            .abs()
            < 0.001
    );
    rig.driver.answer(
        &json!({"call_id":first["call_id"],"outcome":"completed","observation_seq":70,
        "stop":{"latched":false,"generation":0,"motion":"stopped"}}),
    );
    tokio::time::timeout(Duration::from_secs(2), async {
        while rig.stages("move_tip") != ["intent", "ok"] {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn a_hold_or_estop_between_segments_stops_the_rest_of_the_path() {
    // docs/rcp.md:910-917. Each path has three targets; only the first ran.
    for stop in ["hold", "estop"] {
        let mut rig = Rig::start(&rotary_tip_card(), URDF, true, false).await;
        rig.observe(0, false).await;
        let client = rig.client.peer().clone();
        let motion = tokio::spawn(async move { call(&client, "move_tip", short_arc()).await });
        finish_first(&mut rig).await;
        let client = rig.client.peer().clone();
        let stopping = tokio::spawn(async move { call(&client, stop, json!({})).await });
        let f = rig.driver.next().await;
        assert_eq!(f["tool"], stop);
        rig.driver.outcome(
            &f,
            "completed",
            None,
            stop == "estop",
            u64::from(stop == "estop"),
        );
        assert_eq!(stopping.await.unwrap().1["outcome"], "completed");
        let (error, r) = motion.await.unwrap();
        assert_eq!(error, stop == "estop", "{r}");
        if error {
            assert_eq!(r["error"]["code"], "estopped");
        } else {
            assert_eq!(r["outcome"], "preempted");
            assert_eq!(r["reason"], "hold");
        }
        assert_eq!(r["waypoints_dispatched"], 1);
        assert_eq!(r["waypoints_completed"], 0);
        assert_eq!(r["waypoints_total"], 3);
        assert!(rig.driver.quiet_for(Duration::from_millis(65)).await);
    }
}

#[tokio::test]
async fn cancelling_between_segments_never_publishes_the_next_target() {
    // docs/rcp.md:820-826,910-917. The completed segment keeps its receipt.
    let mut rig = Rig::start(&rotary_tip_card(), URDF, true, false).await;
    rig.observe(0, false).await;
    let req = CallToolRequest::new(
        CallToolRequestParams::new("move_tip")
            .with_arguments(short_arc().as_object().unwrap().clone()),
    );
    let handle = rig
        .client
        .send_cancellable_request(req.into(), PeerRequestOptions::no_options())
        .await
        .unwrap();
    finish_first(&mut rig).await;
    handle.cancel(None).await.unwrap();
    tokio::time::timeout(Duration::from_secs(2), async {
        while rig.stages("move_tip").len() < 3 {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    assert_eq!(rig.stages("move_tip"), ["intent", "ok", "denied"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(65)).await);
}

#[tokio::test]
async fn missing_or_off_path_waypoint_feedback_never_starts_another_segment() {
    // docs/rcp.md:910-919. A completed setpoint is not proof of the hand's pose.
    for (reading, code) in [(None, "source_stale"), (Some(-1.), "path_deviation")] {
        let mut rig = Rig::start(&rotary_tip_card(), URDF, true, false).await;
        let mut feed = rig
            .manager
            .create_publisher_simple(&rig.driver.observation_topic, MaxSliceLen::const_new(4096))
            .unwrap();
        rig.observe(0, false).await;
        let client = rig.client.peer().clone();
        let motion = tokio::spawn(async move { call(&client, "move_tip", short_arc()).await });
        finish_first(&mut rig).await;
        if let Some(q) = reading {
            publish_json(
                &mut feed,
                &json!({"seq":70,"observed_at_ns":700_000_000,
                "joints":{"shoulder":{"position":q,"velocity":0.,"effort":0.}},
                "motion":"idle","operation":null,"stop":{"latched":false,"generation":0}}),
            );
        }
        let (error, r) = motion.await.unwrap();
        assert!(error);
        assert_eq!(r["error"]["code"], code, "{r}");
        assert_eq!(r["waypoints_completed"], 0);
        assert_eq!(r["waypoints_dispatched"], 1);
        assert_eq!(r["waypoints_total"], 3);
        assert_eq!(rig.stages("move_tip"), ["intent", "ok", "denied"]);
        assert!(rig.driver.quiet_for(Duration::from_millis(65)).await);
    }
}

#[tokio::test]
async fn a_final_driver_completion_needs_fresh_feedback_at_the_endpoint() {
    // For the last 0.34 rad waypoint on a 0.1 m arm, 0.28 rad is about
    // 6 mm short. A driver completion alone proves neither pose nor travel.
    for (reading, code) in [(Some(0.28), "path_deviation"), (None, "source_stale")] {
        let mut rig = Rig::start(&rotary_tip_card(), URDF, true, false).await;
        rig.observe(0, false).await;
        let client = rig.client.peer().clone();
        let motion = tokio::spawn(async move { call(&client, "move_tip", short_arc()).await });
        finish_tip_arc(&mut rig, &[0.28, 0.31]).await;
        let last = rig.driver.next().await;
        assert!(
            (last["args"]["targets"]["shoulder"]["position"]
                .as_f64()
                .unwrap()
                - 0.34)
                .abs()
                < 0.001
        );
        rig.driver.answer(
            &json!({"call_id":last["call_id"],"outcome":"completed","observation_seq":72,
            "stop":{"latched":false,"generation":0,"motion":"stopped"}}),
        );
        if let Some(position) = reading {
            publish_json(
                &mut rig.driver.observations,
                &json!({"seq":72,"observed_at_ns":3_600_000_000u64,
                "joints":{"shoulder":{"position":position,"velocity":0.,"effort":0.}},
                "motion":"idle","operation":null,"stop":{"latched":false,"generation":0}}),
            );
        }
        let (error, result) = motion.await.unwrap();
        assert!(error, "{result}");
        assert_eq!(result["error"]["code"], code);
        assert_eq!(result["waypoints_dispatched"], 3);
        assert_eq!(result["waypoints_completed"], 2);
        assert_eq!(result["waypoints_total"], 3);
        assert_eq!(
            rig.stages("move_tip"),
            ["intent", "ok", "intent", "ok", "intent", "ok", "denied"]
        );
        assert!(rig.driver.quiet_for(Duration::from_millis(50)).await);
    }
}

#[tokio::test]
async fn an_unrepresentable_ramp_or_an_oversized_plan_is_refused_before_dispatch() {
    // docs/rcp.md:820-824,910-919. Neither request can form a bounded plan.
    let mut rig = Rig::start(&rotary_tip_card(), URDF, true, false).await;
    let mut oversized = short_arc();
    oversized["position"]["x"] = 20.into();
    let mut slow = short_arc();
    slow["speed"] = json!(1e-300);
    for goal in [oversized, slow] {
        rig.observe(0, false).await;
        let (error, r) = call(&rig.client, "move_tip", goal).await;
        assert!(error);
        assert_eq!(r["error"]["code"], "out_of_limits");
        assert_eq!(r["waypoints_completed"], 0);
        assert_eq!(r["waypoints_dispatched"], 0);
    }
    assert_eq!(rig.stages("move_tip"), ["denied", "denied"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(65)).await);
}
