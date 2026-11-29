// SPDX-License-Identifier: AGPL-3.0-only

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use cerulion_core::{
    message::ShmMessage, wire::MaxSliceLen, CerulionPublisher, CerulionSubscriber, TransportManager,
};
use cerulion_rcp::CommandFrame;
use cerulion_rcpd::{
    camera::CameraHost, journal::Journal, manifest::RcpManifest, observer::GraphSource,
    server::RcpServer,
};
use cerulion_rcpd::{
    tools::{ensure_latch_file, latch_path, ReceiptLock, ToolHost},
    Rcp,
};
use native_ros2_messages::std_msgs::String as RosString;
use rmcp::{
    model::{CallToolRequest, CallToolRequestParams},
    service::{Peer, PeerRequestOptions, RunningService},
    RoleClient, ServiceExt,
};
use serde_json::{json, Value};

use super::{
    oracle::{manager, publish_json, unique},
    receipt_pairs,
};

const CARD: &str = include_str!("../fixtures/body-arm-card.yaml");
const URDF: &str = include_str!("../fixtures/body-arm.urdf");
const WAIT: Duration = Duration::from_secs(15);

struct Driver {
    commands: CerulionSubscriber,
    outcomes: CerulionPublisher,
    observations: CerulionPublisher,
    seen: VecDeque<Value>,
}

impl Driver {
    fn drain(&mut self) {
        self.commands
            .try_receive(|msg| {
                let ros = RosString::build_reader(msg.payload());
                let text = ros.data().unwrap();
                CommandFrame::parse(text).expect("typed command");
                self.seen.push_back(serde_json::from_str(text).unwrap());
            })
            .unwrap();
    }

    async fn next(&mut self) -> Value {
        tokio::time::timeout(WAIT, async {
            loop {
                self.drain();
                if let Some(frame) = self.seen.pop_front() {
                    return frame;
                }
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("driver received command")
    }

    fn outcome(
        &mut self,
        command: &Value,
        kind: &str,
        reason: Option<&str>,
        latched: bool,
        generation: u64,
    ) {
        let mut frame = json!({"call_id":command["call_id"],"outcome":kind,"observation_seq":11,
            "stop":{"latched":latched,"generation":generation,"motion":"stopped"}});
        if let Some(reason) = reason {
            frame["reason"] = reason.into();
        }
        publish_json(&mut self.outcomes, &frame);
    }

    fn observe(&mut self, generation: u64, latched: bool) {
        publish_json(
            &mut self.observations,
            &json!({
                "seq":11,"observed_at_ns":17,"motion":if latched {"stopped"} else {"idle"},"operation":null,
                "stop":{"latched":latched,"generation":generation},
                "joints":{"shoulder":{"position":0.25,"velocity":0,"effort":0}},
            }),
        );
    }
}

struct Rig {
    client: RunningService<RoleClient, ()>,
    driver: Driver,
    receipts: PathBuf,
    latch: Arc<AtomicBool>,
    cameras: CameraHost,
    front: Option<CerulionPublisher>,
    manager: Arc<TransportManager>,
    host: Arc<ToolHost>,
    _dir: tempfile::TempDir,
}

impl Rig {
    async fn start(card: &str, urdf: &str, confirmed: bool, latched: bool) -> Self {
        Self::start_with_cameras(card, urdf, confirmed, latched, false).await
    }

    async fn start_with_cameras(
        card: &str,
        urdf: &str,
        confirmed: bool,
        latched: bool,
        with_cameras: bool,
    ) -> Self {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir(dir.path().join("body")).unwrap();
        std::fs::write(dir.path().join("body/robot-card.yaml"), card).unwrap();
        std::fs::write(dir.path().join("body/robot.urdf"), urdf).unwrap();
        let tag = unique("arm_vectors");
        let camera_yaml = if with_cameras {
            format!("  cameras: {{front: /{tag}/front, spare: /{tag}/spare}}\n")
        } else {
            String::new()
        };
        let manifest = dir.path().join("rcp.yaml");
        std::fs::write(&manifest, format!("robot: arm\ndriver:\n  command_topic: /{tag}/commands\n  outcome_topic: /{tag}/outcomes\n  observation_topic: /{tag}/observations\n{camera_yaml}")).unwrap();
        let mut loaded = RcpManifest::load_full_for(&manifest, Rcp::V2).unwrap();
        if confirmed {
            Arc::get_mut(loaded.body.as_mut().unwrap())
                .unwrap()
                .confirm_for_test();
        }
        let receipts = dir.path().join("receipts.jsonl");
        let mgr = manager("arm_vectors");
        let latch = Arc::new(AtomicBool::new(false));
        let lock = ReceiptLock::acquire(&receipts).unwrap();
        ensure_latch_file(&receipts).unwrap();
        let journal = Journal::spawn(
            mgr.clone(),
            loaded.journal.clone(),
            loaded.journal_state(),
            latch.clone(),
        )
        .unwrap();
        let publisher = |topic: &str| {
            mgr.create_publisher_simple(topic, MaxSliceLen::const_new(4096))
                .unwrap()
        };
        let driver = Driver {
            commands: mgr.create_subscriber(&loaded.journal.calls_topic).unwrap(),
            outcomes: publisher(&loaded.journal.results_topic),
            observations: publisher(&loaded.driver.as_ref().unwrap().observation_topic),
            seen: VecDeque::new(),
        };
        let front = with_cameras.then(|| publisher(&format!("/{tag}/front")));
        let cameras =
            CameraHost::spawn(mgr.clone(), loaded.driver.as_ref().unwrap().cameras.clone())
                .unwrap();
        let host = ToolHost::open(loaded.tools, journal, latch.clone(), &receipts, lock)
            .unwrap()
            .with_rcp(Rcp::V2)
            .with_body(loaded.body)
            .with_camera_feed(cameras.feed());
        latch.store(latched, Ordering::SeqCst);
        let feed = GraphSource::new(mgr.clone(), loaded.identity).feed();
        let host = Arc::new(host);
        let server = RcpServer::with_tools(feed, host.clone(), loaded.state);
        let (client, peer) = tokio::io::duplex(65536);
        tokio::spawn(async move { server.serve(peer).await.unwrap().waiting().await });
        let client = ().serve(client).await.unwrap();
        Self {
            client,
            driver,
            receipts,
            latch,
            cameras,
            front,
            manager: mgr,
            host,
            _dir: dir,
        }
    }

    async fn observe(&mut self, generation: u64, latched: bool) {
        self.driver.observe(generation, latched);
        tokio::time::timeout(WAIT, async {
            loop {
                let (_, state) = call(&self.client, "state", json!({})).await;
                if state["stop"] == json!({"generation":generation,"latched":latched}) {
                    assert_eq!(state["observed_at_ns"], 17);
                    break;
                }
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap();
    }
}

async fn call(client: &Peer<RoleClient>, name: &str, args: Value) -> (bool, Value) {
    let reply = client
        .call_tool(
            CallToolRequestParams::new(name.to_owned())
                .with_arguments(args.as_object().unwrap().clone()),
        )
        .await
        .unwrap();
    (
        reply.is_error == Some(true),
        serde_json::from_str(&reply.content[0].as_text().unwrap().text).unwrap(),
    )
}

fn target(joint: &str, position: f64, speed: f64) -> Value {
    json!({"targets":{(joint):{"position":position,"speed":speed}}})
}

#[test]
fn the_driver_section_is_versioned_and_excludes_the_journal() {
    // docs/rcp.md:704-707.
    let manifest = "driver: {command_topic: /cmd, outcome_topic: /out, observation_topic: /obs}\n";
    assert!(RcpManifest::parse(manifest)
        .unwrap_err()
        .contains("CERULION_RCP=2"));
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("rcp.yaml");
    for (suffix, error) in [
        ("journal: {}\n", "cannot both be set"),
        ("state: [{name: arm, topic: /obs}]\n", "used once"),
    ] {
        std::fs::write(&path, format!("{manifest}{suffix}")).unwrap();
        assert!(RcpManifest::load_full_for(&path, Rcp::V2)
            .unwrap_err()
            .to_string()
            .contains(error));
    }
}

#[tokio::test]
async fn every_move_refusal_is_receipted_without_publication() {
    // docs/rcp.md:713-720.
    let mismatched = CARD.replace("elbow, shoulder", "shoulder");
    let incomplete = URDF.replace(" effort=\"3\"", "");
    for (card, urdf, confirmed, latched, inputs) in [
        (
            CARD,
            URDF,
            true,
            true,
            vec![
                (json!({"targets":{}}), "invalid_args"),
                (
                    json!({"targets":{"shoulder":{"position":1,"speed":null}}}),
                    "invalid_args",
                ),
                (target("tip", 0.0, 1.0), "unknown_joint"),
                (target("shoulder", 1.5001, 2.0), "out_of_limits"),
                (target("shoulder", -1.25, 2.0001), "out_of_limits"),
                (target("shoulder", -1.25, 0.0), "out_of_limits"),
                (target("shoulder", -1.25, 2.0), "estopped"),
            ],
        ),
        (
            &mismatched,
            URDF,
            false,
            true,
            vec![(target("shoulder", 0.0, 1.0), "body_mismatch")],
        ),
        (
            CARD,
            URDF,
            false,
            true,
            vec![(target("shoulder", 0.0, 1.0), "body_unconfirmed")],
        ),
        (
            CARD,
            &incomplete,
            true,
            true,
            vec![(target("shoulder", 0.0, 1.0), "limits_missing")],
        ),
        (
            CARD,
            URDF,
            true,
            false,
            vec![(target("shoulder", -1.25, 2.0), "source_stale")],
        ),
    ] {
        let mut rig = Rig::start(card, urdf, confirmed, latched).await;
        let checks = inputs.len();
        for (args, expected) in inputs {
            let (error, result) = call(&rig.client, "move_joints", args).await;
            assert!(error, "{result}");
            assert_eq!(result["error"]["code"], expected);
        }
        rig.driver.drain();
        assert!(rig.driver.seen.is_empty());
        assert_eq!(
            receipt_pairs(&rig.receipts),
            vec![("move_joints".into(), "denied".into()); checks]
        );
    }
}

#[tokio::test]
async fn hold_and_estop_preempt_waiting_moves_and_clear_names_the_stop_generation() {
    // docs/rcp.md:722-739.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    let tools = rig.client.list_all_tools().await.unwrap();
    let mv = tools.iter().find(|t| t.name == "move_joints").unwrap();
    assert_eq!(
        mv.input_schema["properties"]["targets"]["properties"]["shoulder"]["properties"],
        json!({"position":{"type":"number","minimum":-1.25,"maximum":1.5},
            "speed":{"type":"number","exclusiveMinimum":0,"maximum":2.0}})
    );
    for (tool, latched, generation) in [("hold", false, 0), ("estop", true, 1)] {
        rig.observe(0, false).await;
        let args = target("shoulder", 1.5, 2.0);
        let (movement, (urgent, id)) =
            tokio::join!(call(&rig.client, "move_joints", args.clone()), async {
                let command = rig.driver.next().await;
                assert_eq!(
                    command["args"],
                    json!({"targets":args["targets"],"stop_generation":0})
                );
                assert_eq!(
                    receipt_pairs(&rig.receipts).last(),
                    Some(&("move_joints".into(), "intent".into()))
                );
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
            });
        assert!(!movement.0 && !urgent.0);
        assert_eq!(movement.1["operation_id"], id);
        assert_eq!(movement.1["outcome"], "preempted");
        assert_eq!(movement.1["reason"], tool);
        assert_eq!(urgent.1["outcome"], "completed");
    }
    let (refused, hold) = call(&rig.client, "hold", json!({})).await;
    assert!(refused);
    assert_eq!(hold["error"]["code"], "estopped");
    rig.driver.drain();
    assert!(rig.driver.seen.is_empty());
    rig.observe(1, true).await;
    for (acknowledged, outcome) in [(0, "unknown"), (1, "completed")] {
        let (clear, ()) = tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
            let frame = rig.driver.next().await;
            assert_eq!(frame["tool"], "estop_clear");
            assert_eq!(frame["args"], json!({"reason":"","stop_generation":1}));
            assert!(rig.latch.load(Ordering::SeqCst));
            rig.driver
                .outcome(&frame, "completed", None, false, acknowledged);
        });
        assert_eq!(clear.1["outcome"], outcome);
        assert_eq!(rig.latch.load(Ordering::SeqCst), acknowledged == 0);
    }
    assert!(latch_path(&rig.receipts).exists());
}

#[tokio::test]
async fn a_silent_move_reports_uncertainty_and_queues_an_estop() {
    // docs/rcp.md:722-728.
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
    assert!(receipt_pairs(&rig.receipts).contains(&("move_joints".into(), "error:unknown".into())));
}

#[tokio::test]
async fn cancelling_a_dispatched_move_does_not_cancel_the_deadline_stop() {
    // docs/rcp.md:722-726.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, false).await;
    let args = target("shoulder", 0.25, 0.5);
    let request = CallToolRequest::new(
        CallToolRequestParams::new("move_joints").with_arguments(args.as_object().unwrap().clone()),
    );
    let handle = rig
        .client
        .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
        .await
        .unwrap();
    assert_eq!(rig.driver.next().await["tool"], "move_joints");
    handle.cancel(None).await.unwrap();
    let stop = rig.driver.next().await;
    assert_eq!(stop["tool"], "estop");
    rig.driver.outcome(&stop, "completed", None, true, 1);
    assert!(rig.latch.load(Ordering::SeqCst));
    tokio::time::timeout(WAIT, async {
        while !receipt_pairs(&rig.receipts)
            .contains(&("move_joints".into(), "error:unknown".into()))
        {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
}
#[tokio::test]
async fn look_serves_exact_png_bytes_while_latched_and_never_publishes_a_command() {
    // docs/rcp.md:743-752.
    use base64::Engine as _;
    use native_ros2_messages::sensor_msgs::CompressedImage;
    use rmcp::model::ReadResourceRequestParams;
    const PNG: &str = "iVBORw0KGgoAAAANSUhEUgAAAAIAAAABCAIAAAB7QOjdAAAAD0lEQVR4nGP4EyBnFPAHAAopAum7t5LIAAAAAElFTkSuQmCC";
    let codec = base64::engine::general_purpose::STANDARD;
    let bytes = codec.decode(PNG).unwrap();
    let mut rig = Rig::start_with_cameras(CARD, URDF, false, true, true).await;
    let body = rig
        .client
        .read_resource(ReadResourceRequestParams::new("robot://body"))
        .await
        .unwrap();
    let body = serde_json::to_value(body).unwrap();
    let body: Value = serde_json::from_str(body["contents"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(
        body["sensors"],
        json!([
            {"name":"front","kind":"camera","available":true},
            {"name":"wrist","kind":"camera","available":false},
        ])
    );
    assert_eq!(
        body["differences"],
        json!([{"kind":"camera_not_in_card","camera":"spare"}])
    );
    for (args, error) in [
        (json!({"camera":"wrist"}), "invalid_args"),
        (json!({"camera":"front"}), "source_stale"),
        (json!({"camera":5}), "invalid_args"),
    ] {
        let (is_error, reply) = call(&rig.client, "look", args).await;
        assert!(is_error);
        assert_eq!(reply["error"]["code"], error);
    }
    let camera = rig.front.as_mut().unwrap();
    let private = rig.manager.exclude_remote_topic(camera.topic()).unwrap();
    let seq = u64::from(camera.sequence());
    {
        let mut frame = camera.loan_proxy::<CompressedImage>().unwrap();
        frame
            .with_header(|header| {
                header.set_frame_id("")?;
                header.stamp.sec = 2;
                header.stamp.nanosec = 10;
                Ok(())
            })
            .unwrap();
        frame.set_format("png").unwrap();
        frame.set_data(&bytes).unwrap();
    }
    tokio::time::timeout(WAIT, async {
        while rig.cameras.feed().lookup("front").is_err() {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    let params = CallToolRequestParams::new("look")
        .with_arguments(json!({"camera":"front"}).as_object().unwrap().clone());
    let expected = json!({"camera":"front","seq":seq,"observed_at_ns":2_000_000_010u64,
        "mime_type":"image/png","width":2,"height":1,
        "sha256":"5134db1bc51068b10e9adbb72fb51ccd1493c440d32a19c9c4ba48f4d6248567"});
    for _ in 0..2 {
        let result = rig.client.call_tool(params.clone()).await.unwrap();
        assert_eq!(result.content.len(), 2);
        assert_ne!(result.is_error, Some(true));
        assert_eq!(
            serde_json::from_str::<Value>(&result.content[0].as_text().unwrap().text).unwrap(),
            expected
        );
        let image = result.content[1].as_image().unwrap();
        assert_eq!(image.mime_type, "image/png");
        assert_eq!(image.data, PNG);
        assert_eq!(codec.decode(&image.data).unwrap(), bytes);
    }
    drop(rig.front.take());
    drop(private);
    let denied = cerulion_rcpd::caller::scope(
        "iroh:camera-oracle".into(),
        rig.host.call(
            "look",
            Some(json!({"camera":"front"}).as_object().unwrap().clone()),
        ),
    )
    .await;
    assert_eq!(denied.is_error, Some(true));
    assert_eq!(denied.content.len(), 1);
    let refusal: Value = serde_json::from_str(&denied.content[0].as_text().unwrap().text).unwrap();
    assert_eq!(refusal["error"]["code"], "local_only");
    rig.driver.drain();
    assert!(rig.driver.seen.is_empty());
    assert!(rig.latch.load(Ordering::SeqCst));
    assert_eq!(
        receipt_pairs(&rig.receipts),
        ["denied", "denied", "denied", "ok", "ok", "denied"]
            .map(|outcome| ("look".into(), outcome.into()))
    );
}
