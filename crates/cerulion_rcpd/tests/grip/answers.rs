// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use arm_vectors::{call, Rig, URDF};
use cerulion_core::CerulionPublisher;
use tokio::task::JoinHandle;

struct Hands {
    rig: Rig,
    feedback: CerulionPublisher,
    seq: u64,
    rotary: f64,
    sliding: f64,
}

impl Hands {
    async fn new() -> Self {
        let card = rotary_tip_card() + "grippers:\n  forearm: {joint: elbow, open: 0, closed: 2}\n  gripper: {joint: gripper, open: 0.03515625, closed: 0.00390625}\n";
        let rig = Rig::start(&card, URDF, true, false).await;
        let feedback = rig
            .manager
            .create_publisher_simple(&rig.driver.observation_topic, MaxSliceLen::const_new(4096))
            .unwrap();
        Self {
            rig,
            feedback,
            seq: 20,
            rotary: 1.,
            sliding: 0.01953125,
        }
    }

    fn publish(&mut self, generation: u64, latched: bool) {
        self.seq += 1;
        let joint = |position| json!({"position":position,"velocity":0,"effort":0});
        publish_json(
            &mut self.feedback,
            &json!({"seq":self.seq,"observed_at_ns":self.seq*50_000_000,
            "motion":"idle","operation":null,"stop":{"latched":latched,"generation":generation},
            "joints":{"shoulder":joint(0.),"elbow":joint(self.rotary),"gripper":joint(self.sliding)}}),
        );
    }

    async fn observe(&mut self, generation: u64, latched: bool) -> Value {
        self.publish(generation, latched);
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let (_, state) = call(&self.rig.client, "state", json!({})).await;
                if state["seq"] == self.seq {
                    return state;
                }
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap()
    }

    fn start(&self, name: &'static str, args: Value) -> JoinHandle<(bool, Value)> {
        let peer = self.rig.client.peer().clone();
        tokio::spawn(async move { call(&peer, name, args).await })
    }

    async fn command(&mut self, name: &'static str, args: Value) -> Value {
        let answer = self.start(name, args);
        let frame = self.rig.driver.next().await;
        assert_eq!(
            frame["tool"],
            if name == "move_tip" {
                "move_joints"
            } else {
                name
            }
        );
        if name == "move_tip" {
            self.publish(0, false);
            self.rig.driver.answer(&json!({"call_id":frame["call_id"],"outcome":"completed",
                "observation_seq":self.seq,"stop":{"latched":false,"generation":0,"motion":"stopped"}}));
        } else {
            self.rig.driver.outcome(&frame, "completed", None, false, 0);
        }
        let (error, reply) = answer.await.unwrap();
        assert!(!error);
        assert_eq!(reply["outcome"], "completed");
        reply
    }

    async fn grasp(&mut self, name: &str) -> Value {
        let answer = self.start("grasp", json!({"gripper":name}));
        let command = self.rig.driver.next().await;
        assert_eq!(command["tool"], "move_joints");
        self.rig
            .driver
            .outcome(&command, "completed", None, false, 0);
        let mut cadence = tokio::time::interval(Duration::from_millis(15));
        tokio::time::timeout(Duration::from_secs(3), async {
            while !answer.is_finished() {
                cadence.tick().await;
                self.publish(0, false);
            }
        })
        .await
        .unwrap();
        let (error, reply) = answer.await.unwrap();
        assert!(!error);
        reply
    }

    async fn release_at(&mut self, name: &str, position: f64) -> Value {
        let answer = self.start("release", json!({"gripper":name}));
        let frame = self.rig.driver.next().await;
        assert_eq!(frame["tool"], "move_joints");
        match name {
            "forearm" => self.rotary = position,
            "gripper" => self.sliding = position,
            _ => unreachable!("only the two fixture jaws can release"),
        }
        self.publish(0, false);
        self.rig.driver.answer(&json!({"call_id":frame["call_id"],"outcome":"completed",
            "observation_seq":self.seq,"stop":{"latched":false,"generation":0,"motion":"stopped"}}));
        let (error, reply) = answer.await.unwrap();
        assert!(!error, "{reply}");
        assert_eq!(reply["outcome"], "completed");
        assert_eq!(reply["gripper_position"], position);
        reply
    }
}

#[tokio::test]
async fn every_carry_answer_reports_each_grip_and_release_reports_the_open_jaw() {
    // docs/rcp.md:944-963. Positive change means closure for both directions.
    let mut h = Hands::new().await;
    let tools = h.rig.client.list_all_tools().await.unwrap();
    for name in [
        "state",
        "move_tip",
        "move_joints",
        "hold",
        "grasp",
        "release",
    ] {
        let description = tools
            .iter()
            .find(|t| t.name == name)
            .unwrap()
            .description
            .as_deref()
            .unwrap();
        assert!(description.contains("grip"));
        assert!(description.contains(
            "If slipping is true, set the object down where it is safe and grasp it again."
        ));
    }
    assert!(h.observe(0, false).await.get("grip").is_none());
    for group in ["forearm", "gripper"] {
        assert_eq!(h.grasp(group).await["holding"], true);
    }
    // Drain the last grasp feedback before aging the cached observation.
    h.observe(0, false).await;
    h.rig.host.journal().age_driver_observation_for_test();
    for (name, args) in [
        ("state", json!({})),
        (
            "move_joints",
            json!({"targets":{"shoulder":{"position":0.1,"speed":0.5}}}),
        ),
    ] {
        let (error, reply) = call(&h.rig.client, name, args).await;
        assert_eq!(error, name == "move_joints");
        if error {
            assert_eq!(reply["error"]["code"], "source_stale");
        }
        assert_eq!(
            reply["grip"]["forearm"],
            json!({"position":null,"settled_position":1.0,
            "holding":null,"change_fraction":null,"slipping":null})
        );
    }
    h.rotary = 1.125;
    h.sliding = 0.017578125;
    let advice = "Set the object down where it is safe and grasp it again.";
    let expected = json!({
        "forearm":{"position":1.125,"settled_position":1.0,"change_fraction":0.0625,"holding":true,"slipping":true,"message":advice},
        "gripper":{"position":0.017578125,"settled_position":0.01953125,"change_fraction":0.0625,"holding":true,"slipping":true,"message":advice}
    });
    assert_eq!(h.observe(0, false).await["grip"], expected);
    for (name, args) in [
        (
            "move_tip",
            json!({"position":{"x":0.1,"y":0,"z":0},"speed":0.1}),
        ),
        (
            "move_joints",
            json!({"targets":{"shoulder":{"position":0.1,"speed":0.5}}}),
        ),
        ("hold", json!({})),
    ] {
        assert_eq!(h.command(name, args).await["grip"], expected, "{name}");
    }
    let (error, refused) = call(&h.rig.client, "release", json!({"gripper":"missing"})).await;
    assert!(error);
    assert_eq!(refused["error"]["code"], "invalid_args");
    assert_eq!(refused["grip"], expected);
    assert!(h.rig.driver.quiet_for(Duration::from_millis(50)).await);

    let opening = h.start("release", json!({"gripper":"gripper"}));
    let frame = h.rig.driver.next().await;
    assert_eq!(frame["args"]["targets"]["gripper"]["position"], 0.03515625);
    h.sliding = 0.03515625;
    h.rotary = 1.;
    let remaining = h.observe(0, false).await;
    let steady = &remaining["grip"]["forearm"];
    let released = json!({"position":0.03515625,"settled_position":0.01953125,
        "change_fraction":-0.5,"holding":false,"slipping":false});
    assert_eq!(steady["slipping"], false);
    h.rig
        .driver
        .answer(&json!({"call_id":frame["call_id"],"outcome":"completed",
        "observation_seq":h.seq,"stop":{"latched":false,"generation":0,"motion":"stopped"}}));
    let (error, reply) = opening.await.unwrap();
    assert!(!error);
    assert_eq!(reply["holding"], false);
    assert_eq!(reply["gripper_position"], 0.03515625);
    assert_eq!(reply["grip"], json!({"forearm":steady,"gripper":released}));
    assert!(h.observe(0, false).await["grip"].get("gripper").is_none());
}

#[tokio::test]
async fn release_opening_tolerance_includes_both_boundaries() {
    let mut h = Hands::new().await;
    h.observe(0, false).await;
    // The 0.03125 m stroke gives a 0.0015625 m tolerance around 0.03515625 m.
    for (position, holding) in [
        (0.03359375, json!(false)),
        (0.03671875, json!(false)),
        (0.0335, Value::Null),
        (0.0368, Value::Null),
    ] {
        let release = h.release_at("gripper", position).await;
        assert_eq!(release.get("holding"), Some(&holding), "{release}");
        assert!(release.get("grip").is_none());
    }
}

#[tokio::test]
async fn a_blocked_release_still_reports_measured_slip_from_the_grasp_baseline() {
    let mut h = Hands::new().await;
    // For a 2 rad stroke closing toward 2, 0.06 rad is exactly 3%.
    let advice = "Set the object down where it is safe and grasp it again.";
    for (position, fraction, slipping) in [(1.06, 0.03, false), (1.125, 0.0625, true)] {
        h.rotary = 1.;
        h.observe(0, false).await;
        assert_eq!(h.grasp("forearm").await["holding"], true);
        let release = h.release_at("forearm", position).await;
        assert_eq!(release.get("holding"), Some(&Value::Null));
        let grip = &release["grip"]["forearm"];
        assert_eq!(grip["position"], position);
        assert_eq!(grip["settled_position"], 1.);
        assert!((grip["change_fraction"].as_f64().unwrap() - fraction).abs() < 1e-12);
        assert_eq!(grip.get("holding"), Some(&Value::Null));
        assert_eq!(grip["slipping"], slipping, "{grip}");
        assert_eq!(
            grip.get("message").and_then(Value::as_str),
            slipping.then_some(advice)
        );
        assert!(h.observe(0, false).await.get("grip").is_none());
    }
}

#[tokio::test]
async fn direct_jaw_targets_end_only_the_addressed_grasp_across_sessions() {
    let mut h = Hands::new().await;
    h.observe(0, false).await;
    for group in ["forearm", "gripper"] {
        assert_eq!(h.grasp(group).await["holding"], true);
    }
    let jaw = |position| json!({"targets":{"elbow":{"position":position,"speed":0.5}}});
    let (error, refused) = call(&h.rig.client, "move_joints", jaw(3.)).await;
    assert!(error);
    assert_eq!(refused["error"]["code"], "out_of_limits");
    assert_eq!(refused["grip"]["forearm"]["holding"], true);
    assert!(h.rig.driver.quiet_for(Duration::from_millis(30)).await);

    let feed = GraphSource::new(
        h.rig.manager.clone(),
        cerulion_rcpd::manifest::RobotIdentity {
            robot: "arm".into(),
            nodes: vec![],
        },
    )
    .feed();
    let server = RcpServer::with_tools(feed, h.rig.host.clone(), vec![]);
    let (client, peer) = tokio::io::duplex(65536);
    let session = tokio::spawn(server.serve_session(peer));
    let client = ().serve(client).await.unwrap();
    // The second caller opens and then re-closes before the owner reads state.
    for position in [0., 1.] {
        let peer = client.peer().clone();
        let args = jaw(position);
        let reply = tokio::spawn(async move { call(&peer, "move_joints", args).await });
        let frame = h.rig.driver.next().await;
        assert_eq!(frame["args"]["targets"]["elbow"]["position"], position);
        h.rotary = position;
        h.publish(0, false);
        h.rig.driver.outcome(&frame, "completed", None, false, 0);
        let (error, reply) = reply.await.unwrap();
        assert!(!error && reply["outcome"] == "completed");
        assert!(reply.get("grip").is_none());
    }
    let state = h.observe(0, false).await;
    assert!(state["grip"].get("forearm").is_none());
    assert_eq!(state["grip"]["gripper"]["holding"], true);
    client.cancel().await.unwrap();
    session.await.unwrap().unwrap();
}

#[tokio::test]
async fn a_nonholding_grasp_and_a_cleared_estop_cannot_restore_an_old_baseline() {
    // docs/rcp.md:946-952. Stop and clear between reads, so an empty result must survive clear.
    let mut h = Hands::new().await;
    h.observe(0, false).await;
    assert_eq!(h.grasp("forearm").await["holding"], true);
    h.rotary = 2.;
    assert_eq!(h.grasp("forearm").await["holding"], false);
    h.rotary = 1.;
    assert!(h.observe(0, false).await.get("grip").is_none());
    assert_eq!(h.grasp("forearm").await["holding"], true);
    let stop = h.start("estop", json!({}));
    let frame = h.rig.driver.next().await;
    h.rig.driver.outcome(&frame, "completed", None, true, 1);
    assert_eq!(stop.await.unwrap().1["graph_acknowledged"], true);
    assert!(h.observe(1, true).await.get("grip").is_none());
    let clear = h.start("estop_clear", json!({}));
    let frame = h.rig.driver.next().await;
    assert_eq!(frame["tool"], "estop_clear");
    h.rig.driver.outcome(&frame, "completed", None, false, 1);
    assert_eq!(clear.await.unwrap().1["outcome"], "completed");
    assert!(h.observe(1, false).await.get("grip").is_none());
}

#[tokio::test]
async fn a_motion_waits_for_its_outcome_observation_before_reporting_a_stable_grasp() {
    // docs/rcp.md:953-955. The fresh but earlier observation would say no slip.
    let mut h = Hands::new().await;
    h.observe(0, false).await;
    assert_eq!(h.grasp("forearm").await["holding"], true);
    let answer = h.start(
        "move_joints",
        json!({"targets":{"shoulder":{"position":0.1,"speed":0.5}}}),
    );
    let command = h.rig.driver.next().await;
    h.rig
        .driver
        .answer(&json!({"call_id":command["call_id"],"outcome":"completed",
        "observation_seq":h.seq+1, "stop":{"latched":false,"generation":0,"motion":"stopped"}}));
    tokio::time::timeout(Duration::from_secs(2), async {
        while h.rig.stages("move_joints") != ["intent", "ok"] {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    h.rotary = 1.125;
    h.publish(0, false);
    let (error, reply) = answer.await.unwrap();
    assert!(!error);
    assert_eq!(reply["grip"]["forearm"]["slipping"], true);
    assert_eq!(reply["grip"]["forearm"]["position"], 1.125);
}

#[tokio::test]
async fn a_second_session_cannot_read_the_first_grasp_and_its_release_ends_that_grasp() {
    // docs/rcp.md:954-964. The baseline is private; both clients operate the same jaw.
    let mut h = Hands::new().await;
    h.observe(0, false).await;
    assert_eq!(h.grasp("forearm").await["holding"], true);
    let feed = GraphSource::new(
        h.rig.manager.clone(),
        cerulion_rcpd::manifest::RobotIdentity {
            robot: "arm".into(),
            nodes: vec![],
        },
    )
    .feed();
    let server = RcpServer::with_tools(feed, h.rig.host.clone(), vec![]);
    let (client, peer) = tokio::io::duplex(65536);
    let session = tokio::spawn(server.serve_session(peer));
    let client = ().serve(client).await.unwrap();
    let (error, state) = call(&client, "state", json!({})).await;
    assert!(!error && state["joints"]["elbow"]["position"] == 1.);
    assert!(state.get("grip").is_none());
    let peer = client.peer().clone();
    let release =
        tokio::spawn(async move { call(&peer, "release", json!({"gripper":"forearm"})).await });
    let frame = h.rig.driver.next().await;
    // The second session gets no old jaw sample in the release result.
    h.rig
        .driver
        .answer(&json!({"call_id":frame["call_id"],"outcome":"completed",
        "observation_seq":h.seq+1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}));
    let (error, opened) = release.await.unwrap();
    assert!(!error && opened["outcome"] == "completed");
    assert!(opened.get("grip").is_none());
    assert_eq!(opened.get("holding"), Some(&Value::Null));
    assert_eq!(opened.get("gripper_position"), Some(&Value::Null));
    assert!(h.observe(0, false).await.get("grip").is_none());
    client.cancel().await.unwrap();
    session.await.unwrap().unwrap();
}

#[tokio::test]
async fn refused_unequal_coupled_finger_speeds_publish_nothing_and_keep_grip_tracking() {
    let card = r#"schema: rcp.card/1
identity: {make: Test, model: Coupled, serial: "1", hardware_revision: "1", firmware: "1"}
embodiment: arm
sensors: []
groups:
  arm: [shoulder]
  gripper: [finger_left, finger_right]
grippers:
  gripper:
    joints:
      - {joint: finger_left, open: 0.04, closed: 0.0}
      - {joint: finger_right, open: 0.04, closed: 0.0}
"#;
    let urdf = r#"<robot name="coupled">
        <link name="base"/><link name="arm_link"/><link name="left"/><link name="right"/>
        <joint name="shoulder" type="revolute">
            <parent link="base"/><child link="arm_link"/><axis xyz="0 0 1"/>
            <limit lower="-2" upper="2" velocity="2" effort="10"/>
        </joint>
        <joint name="finger_left" type="prismatic">
            <parent link="arm_link"/><child link="left"/><axis xyz="0 1 0"/>
            <limit lower="0" upper="0.04" velocity="0.2" effort="20"/>
        </joint>
        <joint name="finger_right" type="prismatic">
            <parent link="arm_link"/><child link="right"/><axis xyz="0 -1 0"/>
            <limit lower="0" upper="0.04" velocity="0.2" effort="20"/>
            <mimic joint="finger_left"/>
        </joint>
    </robot>"#;
    let mut rig = Rig::start(card, urdf, true, false).await;
    let mut feedback = rig
        .manager
        .create_publisher_simple(&rig.driver.observation_topic, MaxSliceLen::const_new(4096))
        .unwrap();
    let mut seq = 1u64;
    let publish = |fb: &mut CerulionPublisher, seq: &mut u64| {
        *seq += 1;
        let joint = |position| json!({"position":position,"velocity":0,"effort":0});
        publish_json(
            fb,
            &json!({"seq":*seq,"observed_at_ns":*seq*50_000_000,
                "motion":"idle","operation":null,"stop":{"latched":false,"generation":0},
                "joints":{"shoulder":joint(0.),"finger_left":joint(0.02),"finger_right":joint(0.02)}}),
        );
    };
    publish(&mut feedback, &mut seq);
    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let (_, state) = call(&rig.client, "state", json!({})).await;
            if state["seq"] == seq {
                break;
            }
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();

    let peer = rig.client.peer().clone();
    let grasp = tokio::spawn(async move { call(&peer, "grasp", json!({})).await });
    let cmd = rig.driver.next().await;
    assert_eq!(cmd["tool"], "move_joints");
    rig.driver.outcome(&cmd, "completed", None, false, 0);
    let mut cadence = tokio::time::interval(Duration::from_millis(15));
    tokio::time::timeout(Duration::from_secs(3), async {
        while !grasp.is_finished() {
            cadence.tick().await;
            publish(&mut feedback, &mut seq);
        }
    })
    .await
    .unwrap();
    let (error, grasped) = grasp.await.unwrap();
    assert!(!error && grasped["holding"] == true, "{grasped}");

    publish(&mut feedback, &mut seq);
    let before = tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let (_, state) = call(&rig.client, "state", json!({})).await;
            if state["seq"] == seq {
                return state;
            }
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    assert_eq!(before["grip"]["gripper"]["holding"], true);

    let (error, refused) = call(
        &rig.client,
        "move_joints",
        json!({"targets":{
            "finger_left":{"position":0.02,"speed":0.01},
            "finger_right":{"position":0.02,"speed":0.02}
        }}),
    )
    .await;
    assert!(error, "{refused}");
    assert_eq!(refused["error"]["code"], "invalid_args", "{refused}");
    assert_eq!(refused["grip"]["gripper"]["holding"], true, "{refused}");
    assert!(rig.driver.quiet_for(Duration::from_millis(50)).await);

    publish(&mut feedback, &mut seq);
    let after = tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let (_, state) = call(&rig.client, "state", json!({})).await;
            if state["seq"] == seq {
                return state;
            }
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    assert_eq!(after["grip"]["gripper"]["holding"], true, "{after}");
}
