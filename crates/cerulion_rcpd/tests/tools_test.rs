// SPDX-License-Identifier: AGPL-3.0-only
//! The tool surface through an in-process MCP client, against a stand-in graph
//! thread that answers the journaled calls: the hand-written event/effect
//! vectors of [`oracle`] run against the `ToolHost` daemon, beside plain tests
//! of the state, audit and scope paths.
//!
//! Transport isolation is per test (`init_for_test` SHM roots, unique topics),
//! so the tests run in parallel.

#[path = "oracle/arm_vectors.rs"]
mod arm_vectors;
#[path = "grip/answers.rs"]
mod grip_answers;
#[path = "oracle/locate_vectors.rs"]
mod locate_vectors;
#[path = "oracle/look_vectors.rs"]
mod look_vectors;
#[path = "oracle/move_vectors.rs"]
mod move_vectors;
mod oracle;
#[path = "tip/path.rs"]
mod tip_path;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::time::Duration;

use cerulion_core::wire::MaxSliceLen;
use cerulion_core::TransportManager;
use cerulion_rcpd::journal::Journal;
use cerulion_rcpd::manifest::LoadedManifest;
use cerulion_rcpd::observer::GraphSource;
use cerulion_rcpd::server::RcpServer;
use cerulion_rcpd::tools::{ReceiptLock, ToolHost, ESTOP_CLEAR_TOOL, ESTOP_TOOL};
use cerulion_rcpd::RcpdError;
use oracle::{manager, manifest, publish_json, unique};
use rmcp::model::{ReadResourceRequestParams, ResourceContents};
use rmcp::ServiceExt;
use serde_json::{json, Value};

static REMOTE_COUNTER_LOCK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

/// The `ToolHost` daemon for the vectors: a `ToolHost` behind `RcpServer`,
/// built as the binary builds it.
struct ToolHostDaemon {
    receipts: PathBuf,
}

impl oracle::Daemon for ToolHostDaemon {
    fn boot(
        mgr: &Arc<TransportManager>,
        manifest: &LoadedManifest,
        receipts: &Path,
    ) -> (Self, tokio::io::DuplexStream) {
        let host = open_host_as_configured(mgr, manifest, receipts).expect("host");
        let feed = GraphSource::new(mgr.clone(), manifest.identity.clone()).feed();
        let server = RcpServer::with_tools(feed, host, manifest.state.clone());
        let (client_io, server_io) = tokio::io::duplex(64 * 1024);
        tokio::spawn(async move {
            if let Ok(server) = server.serve(server_io).await {
                let _ = server.waiting().await;
            }
        });
        let daemon = Self {
            receipts: receipts.to_path_buf(),
        };
        (daemon, client_io)
    }

    fn entries(&self) -> Vec<(String, String)> {
        receipt_pairs(&self.receipts)
    }
}

/// The receipt log at `path` as `(verb, outcome)`, `error:<detail>` for an
/// error outcome, after checking its chain. A log with no lines has no chain
/// to check (the audit refuses an empty log).
fn receipt_pairs(path: &Path) -> Vec<(String, String)> {
    let entries = cerud::receipt::read_all(path).expect("read receipts");
    if !entries.is_empty() {
        let report = cerulion_rcpd::audit::verify_log(path).expect("chain intact");
        assert_eq!(report.entries, entries.len());
    }
    entries
        .iter()
        .map(|r| {
            let outcome = serde_json::to_value(&r.outcome).expect("outcome");
            let tag = match outcome.get("detail").and_then(Value::as_str) {
                Some(detail) => format!("error:{detail}"),
                None => outcome["outcome"].as_str().unwrap_or("").to_string(),
            };
            (r.verb.clone(), tag)
        })
        .collect()
}

/// One test per vector, each against a fresh `ToolHost`.
macro_rules! vectors {
    ($($name:ident),* $(,)?) => {$(
        #[tokio::test(flavor = "multi_thread")]
        async fn $name() {
            oracle::run::<ToolHostDaemon>(oracle::vectors::$name()).await;
        }
    )*};
}

vectors!(
    the_tool_list_is_the_manifest_then_estop_then_estop_clear,
    each_call_is_published_once_answered_by_its_call_id_and_receipted,
    an_undeclared_tool_and_bad_arguments_never_reach_the_graph,
    a_name_no_tool_can_have_is_receipted_under_a_fixed_verb,
    a_silent_graph_times_out_and_the_call_may_have_run,
    estop_refuses_motion_and_lets_reads_run,
    a_latch_left_by_an_earlier_daemon_refuses_motion,
    an_irreversible_tool_is_receipted_labelled_and_latch_gated,
    a_clear_reopens_motion_and_a_later_estop_closes_it_again,
    a_clear_with_nothing_latched_is_receipted_and_publishes_nothing,
    a_clear_opens_a_latch_left_by_an_earlier_daemon,
    an_undeletable_latch_file_keeps_the_estop_engaged,
    under_operator_clearing_the_agent_cannot_clear,
    estop_does_not_wait_behind_a_call_in_flight,
    an_estop_during_a_waiting_clear_is_not_cleared_by_it,
);

#[tokio::test(flavor = "multi_thread")]
async fn racing_engages_and_clears_leave_the_latch_the_log_and_the_graph_agreeing() {
    oracle::properties::racing_engages_and_clears_leave_the_latch_the_log_and_the_graph_agreeing::<
        ToolHostDaemon,
    >()
    .await;
}

fn open_host(
    mgr: &Arc<TransportManager>,
    loaded: &LoadedManifest,
    receipts: &Path,
) -> Result<Arc<ToolHost>, RcpdError> {
    let lock = ReceiptLock::acquire(receipts)?;
    let latch = Arc::new(AtomicBool::new(false));
    let journal = Journal::spawn(
        mgr.clone(),
        loaded.journal.clone(),
        loaded.state.clone(),
        latch.clone(),
    )?;
    ToolHost::open(loaded.tools.clone(), journal, latch, receipts, lock).map(Arc::new)
}

/// [`open_host`] with the manifest's `limits.estop_clear` applied, as the
/// binary applies it.
fn open_host_as_configured(
    mgr: &Arc<TransportManager>,
    loaded: &LoadedManifest,
    receipts: &Path,
) -> Result<Arc<ToolHost>, RcpdError> {
    let lock = ReceiptLock::acquire(receipts)?;
    let latch = Arc::new(AtomicBool::new(false));
    let journal = Journal::spawn(
        mgr.clone(),
        loaded.journal.clone(),
        loaded.state.clone(),
        latch.clone(),
    )?;
    ToolHost::open(loaded.tools.clone(), journal, latch, receipts, lock)
        .map(|host| Arc::new(host.with_estop_clear(loaded.limits.estop_clear)))
}

#[tokio::test(flavor = "multi_thread")]
async fn a_second_daemon_on_the_same_receipt_log_is_refused() {
    let dir = tempfile::tempdir().expect("tempdir");
    let loaded = manifest(dir.path(), &unique("lock"));
    let receipts = dir.path().join("log.jsonl");
    let mgr = manager("lock");
    let first = open_host(&mgr, &loaded, &receipts).expect("first daemon");
    let names: Vec<String> = first.list().iter().map(|t| t.name.to_string()).collect();
    assert!(
        names.iter().any(|n| n == ESTOP_CLEAR_TOOL),
        "a host built without with_estop_clear serves estop_clear: {names:?}"
    );
    let second = open_host(&mgr, &loaded, &receipts);
    let Err(RcpdError::Receipts { reason, .. }) = second else {
        panic!("a second daemon must be refused");
    };
    assert!(reason.contains("another cerulion-rcpd"), "{reason}");
    drop(first);
    open_host(&mgr, &loaded, &receipts).expect("the lock is released with the daemon");
}

#[tokio::test(flavor = "multi_thread")]
async fn the_state_resource_serves_the_newest_frame() {
    let session = oracle::Session::<ToolHostDaemon>::open(&oracle::Given::fresh()).await;
    for _ in 0..3 {
        let (is_error, _) = session.call("arm.step", &json!({ "q": [0.0, 0.0] })).await;
        assert!(!is_error);
    }
    // The state frame follows its answer by microseconds; poll briefly.
    let mut newest = Value::Null;
    for _ in 0..200 {
        let result = session
            .client()
            .read_resource(ReadResourceRequestParams::new("robot://state/arm"))
            .await
            .expect("read state");
        let ResourceContents::TextResourceContents { text, .. } = &result.contents[0] else {
            panic!("state is text");
        };
        newest = serde_json::from_str(text).expect("JSON");
        if newest == json!({ "n": 3 }) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(newest, json!({ "n": 3 }));
    let missing = session
        .client()
        .read_resource(ReadResourceRequestParams::new("robot://state/ghost"))
        .await;
    assert!(
        missing.is_err(),
        "an undeclared state resource does not exist"
    );
    session.stop();
}

#[tokio::test(flavor = "multi_thread")]
async fn cached_private_state_is_counted_and_refused_after_its_producer_exits() {
    let _counter_guard = REMOTE_COUNTER_LOCK.lock().await;
    let dir = tempfile::tempdir().unwrap();
    let prefix = unique("cached_private");
    let loaded = manifest(dir.path(), &prefix);
    let mgr = manager("cached_private");
    let topic = format!("/{prefix}/state");
    let scope = mgr.exclude_remote_topic(&topic).unwrap();
    let journal = Journal::spawn(
        Arc::clone(&mgr),
        loaded.journal,
        loaded.state,
        Arc::new(AtomicBool::new(false)),
    )
    .unwrap();
    let mut private = mgr
        .create_publisher_simple(&topic, MaxSliceLen::const_new(4096))
        .unwrap();
    let private_oracle = json!({"n": 11});
    publish_json(&mut private, &private_oracle);
    for _ in 0..200 {
        if journal.state("arm").as_deref() == Some("{\"n\":11}") {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(journal.state("arm").as_deref(), Some("{\"n\":11}"));
    drop(private);
    drop(scope);
    drop(mgr.acquire_remote_topic_lease(&topic).unwrap());
    let refused = mgr.remote_access_refusals();
    assert!(journal.remote_state("arm").is_err());
    assert_eq!(mgr.remote_access_refusals(), refused + 1);
    assert_eq!(journal.remote_state("unknown").unwrap(), None);
    let mut public = mgr
        .create_publisher_simple(&topic, MaxSliceLen::const_new(4096))
        .unwrap();
    publish_json(&mut public, &json!({"n": 23}));
    for _ in 0..200 {
        if journal.state("arm").as_deref() == Some("{\"n\":23}") {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(
        journal.remote_state("arm").unwrap().as_deref(),
        Some("{\"n\":23}")
    );
    drop(public);
    assert_eq!(
        journal.remote_state("arm").unwrap().as_deref(),
        Some("{\"n\":23}")
    );
}

#[test]
fn the_audit_follows_rotation_and_catches_an_altered_entry() {
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("log.jsonl");
    {
        let mut log =
            cerud::receipt::ReceiptLog::open_with_limits(&path, 2048, 2).expect("open log");
        for i in 0..60 {
            log.record(
                "rcp-agent",
                "arm.step",
                &format!("{i:064}"),
                cerud::receipt::ReceiptOutcome::Ok,
            )
            .expect("record");
        }
    }
    assert!(
        cerud::receipt::rotated_path(&path, 2).exists(),
        "the log rotated"
    );
    let report = cerulion_rcpd::audit::verify_log(&path).expect("intact");
    assert!(!report.from_genesis, "the oldest files were deleted");
    assert_eq!(report.files.len(), 3);

    let text = std::fs::read_to_string(&path).expect("read");
    let tampered = text.replacen("\"arm.step\"", "\"arm.fly\"", 1);
    assert_ne!(text, tampered);
    std::fs::write(&path, tampered).expect("write");
    let err = cerulion_rcpd::audit::verify_log(&path).expect_err("altered");
    assert!(err.contains("altered"), "{err}");

    assert!(cerulion_rcpd::audit::verify_log(&dir.path().join("absent.jsonl")).is_err());
}

fn write_log(path: &Path, max_bytes: u64, entries: usize) {
    let mut log =
        cerud::receipt::ReceiptLog::open_with_limits(path, max_bytes, 2).expect("open log");
    for i in 0..entries {
        log.record(
            "rcp-agent",
            "arm.step",
            &format!("{i:064}"),
            cerud::receipt::ReceiptOutcome::Ok,
        )
        .expect("record");
    }
}

#[test]
fn the_audit_refuses_a_cut_head_and_a_missing_rotated_file() {
    let dir = tempfile::tempdir().expect("tempdir");
    let flat = dir.path().join("flat.jsonl");
    write_log(&flat, 0, 10);
    cerulion_rcpd::audit::verify_log(&flat).expect("intact before the cut");
    let text = std::fs::read_to_string(&flat).expect("read");
    let cut: String = text.lines().skip(3).map(|l| format!("{l}\n")).collect();
    std::fs::write(&flat, cut).expect("write");
    let err = cerulion_rcpd::audit::verify_log(&flat).expect_err("head cut");
    assert!(err.contains("removed from the head"), "{err}");

    let rotated = dir.path().join("rotated.jsonl");
    write_log(&rotated, 2048, 60);
    assert!(
        cerud::receipt::rotated_path(&rotated, 2).exists(),
        "the log rotated"
    );
    std::fs::remove_file(cerud::receipt::rotated_path(&rotated, 1)).expect("delete .1");
    let err = cerulion_rcpd::audit::verify_log(&rotated).expect_err("gap");
    assert!(err.contains("is missing"), "{err}");
}

#[tokio::test(flavor = "multi_thread")]
async fn tools_list_labels_every_safety_class() {
    let session = oracle::Session::<ToolHostDaemon>::open(&oracle::Given::fresh()).await;
    let tools: BTreeMap<String, Value> = session
        .client()
        .list_all_tools()
        .await
        .expect("list")
        .into_iter()
        .map(|t| {
            let json = serde_json::to_value(&t).expect("tool JSON");
            (t.name.to_string(), json)
        })
        .collect();
    // (name, description, readOnlyHint, destructiveHint)
    let expected = [
        (
            "arm.step",
            "one period (safety class: reversible)",
            false,
            false,
        ),
        ("arm.peek", "read only (safety class: read)", true, false),
        (
            "arm.cut",
            "cut the cable (safety class: irreversible)",
            false,
            true,
        ),
    ];
    for (name, description, read_only, destructive) in expected {
        let tool = &tools[name];
        assert_eq!(tool["description"], json!(description), "{tool}");
        assert_eq!(
            tool["annotations"]["readOnlyHint"],
            json!(read_only),
            "{tool}"
        );
        assert_eq!(
            tool["annotations"]["destructiveHint"],
            json!(destructive),
            "{tool}"
        );
        assert_eq!(tool["annotations"]["openWorldHint"], json!(false), "{tool}");
    }
    for (name, destructive) in [(ESTOP_TOOL, false), (ESTOP_CLEAR_TOOL, true)] {
        let tool = &tools[name];
        assert_eq!(
            tool["annotations"]["destructiveHint"],
            json!(destructive),
            "{tool}"
        );
        assert_eq!(tool["annotations"]["idempotentHint"], json!(true), "{tool}");
    }
    let estop = tools[ESTOP_TOOL]["description"].as_str().expect("text");
    assert!(estop.contains("estop_clear"), "{estop}");
    session.stop();
}

#[tokio::test]
async fn local_only_journal_refuses_remote_tools_but_delivers_local_calls_and_emergency_stop() {
    let _counter_guard = REMOTE_COUNTER_LOCK.lock().await;
    let dir = tempfile::tempdir().unwrap();
    let prefix = unique("local_only");
    let loaded = manifest(dir.path(), &prefix);
    let mgr = manager("local_only");
    let _scope = mgr
        .exclude_remote_topic(&loaded.journal.calls_topic)
        .unwrap();
    let graph = oracle::graph::Graph::spawn(mgr.clone(), &prefix);
    let host = open_host(&mgr, &loaded, &dir.path().join("receipts/log.jsonl")).unwrap();
    let args = json!({"q":[1.25,-2.5]}).as_object().unwrap().clone();
    let before = mgr.remote_access_refusals();
    let denied = cerulion_rcpd::caller::scope(
        "iroh:peer".into(),
        host.call("arm.step", Some(args.clone())),
    )
    .await;
    assert_eq!(denied.is_error, Some(true));
    assert!(denied.content[0]
        .as_text()
        .unwrap()
        .text
        .contains("local_only"));
    assert!(mgr.remote_access_refusals() > before);
    let local = host.call("arm.step", Some(args)).await;
    assert_ne!(local.is_error, Some(true));
    let stopped = cerulion_rcpd::caller::scope(
        "iroh:peer".into(),
        host.call(
            ESTOP_TOOL,
            Some(json!({"reason":"halt"}).as_object().unwrap().clone()),
        ),
    )
    .await;
    assert_ne!(stopped.is_error, Some(true));
    let delivered = graph.stop();
    assert_eq!(delivered.len(), 2);
    assert_eq!(delivered[0]["tool"], "arm.step");
    assert_eq!(delivered[0]["args"], json!({"q":[1.25,-2.5]}));
    assert_eq!(delivered[1]["tool"], ESTOP_TOOL);
}

#[tokio::test]
async fn state_serves_the_declared_tool_point_from_the_observation_while_stopped() {
    // docs/rcp.md:772-782. A 0.1 m lever rotated 0.25 rad about +z.
    let card = arm_vectors::CARD.replace("[elbow, shoulder]", "[shoulder]\n  forearm: [elbow]")
        + "tips: {arm: {link: shoulder_link, point: [0.1, 0, 0], approach: [1, 0, 0]}}\n";
    let mut rig = arm_vectors::Rig::start(&card, arm_vectors::URDF, false, true).await;
    rig.observe(2, true).await;
    let (error, state) = arm_vectors::call(&rig.client, "state", json!({})).await;
    assert!(!error);
    assert_eq!(state["estopped"], true);
    assert_eq!(state["stop"]["latched"], true);
    assert_eq!(state["estop_clear_policy"], "agent");
    let tip = &state["tips"]["arm"];
    for (axis, v) in [("x", 0.968912421711), ("y", 0.247403959255), ("z", 0.)] {
        assert!((tip["position"][axis].as_f64().unwrap() - 0.1 * v).abs() < 1e-12);
        assert!((tip["approach"][axis].as_f64().unwrap() - v).abs() < 1e-12);
    }
    assert_eq!(rig.stages("state").last().unwrap(), "ok");
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}

fn rotary_tip_card() -> String {
    arm_vectors::CARD.replace("[elbow, shoulder]", "[shoulder]\n  forearm: [elbow]")
        + "tips: {arm: {link: shoulder_link, point: [0.1, 0, 0], approach: [1, 0, 0]}}\n"
}

#[tokio::test]
async fn tip_and_gripper_calls_explain_which_stop_needs_attention() {
    // docs/rcp.md:799-804, 904-906.
    let card =
        rotary_tip_card() + "grippers: {gripper: {joint: gripper, open: 0.04, closed: 0.001}}\n";
    for daemon_latched in [false, true] {
        let mut rig = arm_vectors::Rig::start(&card, arm_vectors::URDF, true, daemon_latched).await;
        rig.observe(0, true).await;
        for (name, args) in [
            (
                "move_tip",
                json!({"position":{"x":0.1,"y":0,"z":0},"speed":0.05}),
            ),
            ("grasp", json!({})),
            ("release", json!({})),
        ] {
            let (error, reply) = arm_vectors::call(&rig.client, name, args).await;
            assert!(error);
            assert_eq!(reply["error"]["code"], "estopped");
            let message = reply["error"]["message"].as_str().unwrap();
            assert_eq!(message.contains("estop_clear"), daemon_latched, "{message}");
            if !daemon_latched {
                assert!(message.contains("check the driver's stop"), "{message}");
            }
            assert_eq!(rig.stages(name), ["denied"]);
        }
        assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
    }
}

async fn finish_tip_arc(rig: &mut arm_vectors::Rig, angles: &[f64]) -> (u64, f64) {
    let mut feedback = rig
        .manager
        .create_publisher_simple(&rig.driver.observation_topic, MaxSliceLen::const_new(4096))
        .unwrap();
    let mut last = (0, 0.);
    for (i, &q) in angles.iter().enumerate() {
        let command = rig.driver.next().await;
        assert_eq!(command["tool"], "move_joints");
        assert_eq!(command["args"]["stop_generation"], 0);
        let targets = command["args"]["targets"].as_object().unwrap();
        assert_eq!(targets.len(), 1);
        let joint = &targets["shoulder"];
        let radians = joint["position"].as_f64().unwrap();
        assert!((radians - q).abs() < 0.001, "{q}: {joint}");
        assert!(
            (joint["speed"].as_f64().unwrap() - 0.5).abs() < 0.005,
            "{joint}"
        );
        let seq = 70 + i;
        publish_json(
            &mut feedback,
            &json!({"seq":seq,"observed_at_ns":seq*50_000_000,
            "joints":{"shoulder":{"position":q,"velocity":0.,"effort":0.}},
            "motion":"idle","operation":null,"stop":{"latched":false,"generation":0}}),
        );
        rig.driver.answer(
            &json!({"call_id":command["call_id"],"observation_seq":seq,"outcome":"completed",
            "stop":{"latched":false,"generation":0,"motion":"stopped"}}),
        );
        last = (command["call_id"].as_u64().unwrap(), radians);
    }
    last
}

#[tokio::test]
async fn a_nominally_stationary_tip_command_bounds_a_newer_driver_sample() {
    // docs/rcp.md, Cartesian tip motion. A 0.10 m lever at 0.05 m/s
    // must ramp at no more than 0.50 rad/s, even if the driver starts
    // from 0.26 rad rather than the 0.25 rad the planner observed.
    for _ in 0..2 {
        let mut rig =
            arm_vectors::Rig::start(&rotary_tip_card(), arm_vectors::URDF, true, false).await;
        rig.observe(0, false).await;
        let args =
            json!({"position":{"x":0.0968912421710645,"y":0.0247403959254523,"z":0.},"speed":0.05});
        let (reply, ()) = tokio::join!(arm_vectors::call(&rig.client, "move_tip", args), async {
            let frame = rig.driver.next().await;
            let joint = &frame["args"]["targets"]["shoulder"];
            assert_eq!(frame["tool"], "move_joints");
            assert!((joint["position"].as_f64().unwrap() - 0.25).abs() < 1e-9);
            let rate = joint["speed"].as_f64().unwrap();
            assert!(rate > 0. && rate <= 0.5 + 1e-12, "{rate}");
            assert!((0.26 - 0.25) / rate >= 0.02 - 1e-12);
            let seq = rig.driver.observe(0, false);
            rig.driver
                .answer(&json!({"call_id":frame["call_id"],"outcome":"completed",
                "observation_seq":seq,"stop":{"latched":false,"generation":0,"motion":"stopped"}}));
        });
        assert!(!reply.0);
        assert_eq!(reply.1["outcome"], "completed");
        assert_eq!(rig.stages("move_tip"), ["intent", "ok"]);
    }
}

#[tokio::test]
async fn move_tip_sends_only_admitted_joint_targets_and_receipts_each_segment() {
    // docs/rcp.md, Cartesian tip motion. On a 0.1 m lever, a 0.09 rad swing
    // takes three 0.03 rad increments and 0.05 m/s needs 0.5 rad/s.
    let mut rig = arm_vectors::Rig::start(&rotary_tip_card(), arm_vectors::URDF, true, false).await;
    rig.observe(0, false).await;
    let args = json!({"position":{"x":0.09427546655,"y":0.03334870921,"z":0.},
        "approach":{"x":0.9427546655,"y":0.3334870921,"z":0.},"speed":0.05});
    let peer = rig.client.peer().clone();
    let task = tokio::spawn(async move { arm_vectors::call(&peer, "move_tip", args).await });
    let (id, radians) = finish_tip_arc(&mut rig, &[0.28, 0.31, 0.34]).await;
    let (error, result) = task.await.unwrap();
    assert!(!error, "{result}");
    assert_eq!(result["operation_id"], id);
    assert_eq!(result["outcome"], "completed");
    assert_eq!(result["waypoints_dispatched"], 3);
    assert_eq!(result["waypoints_completed"], 3);
    assert_eq!(result["waypoints_total"], 3);
    let tip = &result["tip"];
    assert_eq!(tip["group"], "arm");
    assert!(tip["position_error_m"].as_f64().unwrap() < 0.0001);
    assert!(tip["approach_error_deg"].as_f64().unwrap() < 0.1);
    assert!(
        (tip["approach_change_deg"].as_f64().unwrap() - (radians - 0.25).to_degrees()).abs() < 1e-9
    );
    assert!(tip["roll_change_deg"].as_f64().unwrap() < 1e-9);
    assert_eq!(
        rig.stages("move_tip"),
        ["intent", "ok", "intent", "ok", "intent", "ok"]
    );
}

#[tokio::test]
async fn move_tip_reports_small_admitted_twist_and_refuses_a_larger_twist() {
    // docs/rcp.md:878-891. A 0.1 m lever can turn from 0.25 to 0.39 rad
    // about z within 10 degrees. Reaching 1 rad would need over 40 degrees.
    let card = rotary_tip_card().replace("approach: [1, 0, 0]", "approach: [0, 0, 1]");
    let mut rig = arm_vectors::Rig::start(&card, arm_vectors::URDF, true, false).await;
    rig.observe(0, false).await;
    let args = json!({
        "position":{"x":0.09249090599,"y":0.03801884151,"z":0.},
        "approach":{"x":0,"y":0,"z":4},
        "speed":0.05,
    });
    let peer = rig.client.peer().clone();
    let task = tokio::spawn(async move { arm_vectors::call(&peer, "move_tip", args).await });
    let (_, radians) = finish_tip_arc(&mut rig, &[0.285, 0.32, 0.355, 0.39]).await;
    let (error, result) = task.await.unwrap();
    assert!(!error);
    assert_eq!(result["outcome"], "completed");
    let tip = &result["tip"];
    assert!(tip["position_error_m"].as_f64().unwrap() <= 0.005);
    assert_eq!(tip["target"]["approach"], json!({"x":0.0,"y":0.0,"z":1.0}));
    assert_eq!(tip["approach_error_deg"].as_f64(), Some(0.));
    assert_eq!(tip["approach_change_deg"].as_f64(), Some(0.));
    let twist = tip["roll_change_deg"].as_f64().unwrap();
    assert!((twist - (radians - 0.25).to_degrees()).abs() < 1e-9);
    assert!(twist <= 10.);
    rig.observe(0, false).await;
    let far = json!({"position":{"x":0.05403023059,"y":0.08414709848,"z":0.},
        "approach":{"x":0,"y":0,"z":4},"speed":0.05});
    let (error, reply) = arm_vectors::call(&rig.client, "move_tip", far).await;
    assert!(error);
    assert_eq!(reply["error"]["code"], "unreachable");
    assert!(reply["error"]["message"]
        .as_str()
        .unwrap()
        .contains("move_joints"));
    assert_eq!(
        rig.stages("move_tip"),
        ["intent", "ok", "intent", "ok", "intent", "ok", "intent", "ok", "denied"]
    );
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}

#[tokio::test]
async fn invalid_or_unreachable_cartesian_goals_never_publish() {
    // docs/rcp.md:864-883. A horizontal rotary arm cannot move up one metre.
    let mut rig = arm_vectors::Rig::start(&rotary_tip_card(), arm_vectors::URDF, true, false).await;
    rig.observe(0, false).await;
    let args = json!({"position":{"x":0.1,"y":0,"z":1},"speed":0.05});
    for (key, value) in [
        ("speed", json!(0.)),
        ("speed", json!(0.251)),
        ("speed", Value::Null),
        ("tip", json!("missing")),
        ("position", json!([0, 0, 0])),
        ("approach", json!({"x":0,"y":0,"z":0})),
        ("extra", true.into()),
    ] {
        let mut bad = args.clone();
        bad[key] = value;
        let (error, result) = arm_vectors::call(&rig.client, "move_tip", bad).await;
        assert!(error);
        assert_eq!(result["error"]["code"], "invalid_args");
    }
    let (error, result) = arm_vectors::call(&rig.client, "move_tip", args).await;
    assert!(error);
    assert_eq!(result["error"]["code"], "unreachable");
    let best = &result["tip"];
    assert_eq!(best.get("nearest_reachable_position"), Some(&Value::Null));
    assert!((1.0..1.001).contains(&best["position_error_m"].as_f64().unwrap()));
    assert_eq!(best["planned"]["position"]["z"], 0.);
    assert!(best["approach_error_deg"].is_null());
    assert!(best["approach_change_deg"].as_f64().unwrap() <= 5.);
    assert!(best["roll_change_deg"].as_f64().unwrap() < 1e-9);
    rig.observe(0, false).await;
    let sideways =
        json!({"position":{"x":0.1,"y":0,"z":0},"speed":0.05,"approach":{"x":0,"y":0,"z":1}});
    let (error, result) = arm_vectors::call(&rig.client, "move_tip", sideways).await;
    assert!(error);
    assert_eq!(result["error"]["code"], "unreachable");
    assert!(result["tip"]["position_error_m"].as_f64().unwrap() < 0.0001);
    assert_eq!(result["tip"]["approach_error_deg"], 90.);
    assert_eq!(
        result["tip"].get("nearest_reachable_position"),
        Some(&Value::Null)
    );
    assert!(result["error"]["message"]
        .as_str()
        .unwrap()
        .contains("no nearby position"));
    assert!((result["tip"]["approach_change_deg"].as_f64().unwrap() - 14.3239).abs() < 0.05);
    // The +x approach can be met on the arc, but a metre below the request
    // is outside the height search.
    rig.observe(0, false).await;
    let far = json!({"position":{"x":0.1,"y":0,"z":1},"speed":0.05,"approach":{"x":1,"y":0,"z":0}});
    let (error, result) = arm_vectors::call(&rig.client, "move_tip", far).await;
    assert!(error);
    assert_eq!(result["error"]["code"], "unreachable");
    assert_eq!(
        result["tip"].get("nearest_reachable_position"),
        Some(&Value::Null)
    );
    assert!(rig.stages("move_tip").iter().all(|s| s == "denied"));
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}

#[tokio::test]
async fn unreachable_tip_suggests_the_nearest_position_without_moving() {
    // docs/rcp.md:895-906. The slide ends at x=1.5 and its
    // tip is 10 cm ahead. Every shorter x on the rail is feasible at z=0.
    // On the diagonal rail x-z=0.10, both (0.10,0) and (0.11,0.01)
    // are 1 cm from (0.11,0); the unchanged height wins.
    for (axis, x, z, wanted_x, aim) in [
        ("1 0 0", 1.62, 0.01, 1.60, false),
        ("1 0 0", 1.62, 0.01, 1.60, true),
        ("1 0 0", 0., -0.01, 0., true),
        ("1 0 1", 0.11, 0., 0.10, true),
    ] {
        let rail = arm_vectors::URDF
            .replacen(
                "name=\"shoulder\" type=\"revolute\"",
                "name=\"shoulder\" type=\"prismatic\"",
                1,
            )
            .replacen(
                "<axis xyz=\"0 0 1\"/>",
                &format!("<axis xyz=\"{axis}\"/>"),
                1,
            );
        let mut rig = arm_vectors::Rig::start(&rotary_tip_card(), &rail, true, false).await;
        let mut args = json!({"position":{"x":x,"y":0,"z":z},"speed":0.05});
        if aim {
            args["approach"] = json!({"x":3,"y":0,"z":0});
        }
        let mut previous = None;
        for _ in 0..2 {
            rig.observe(0, false).await;
            let (error, reply) = arm_vectors::call(&rig.client, "move_tip", args.clone()).await;
            assert!(error);
            assert_eq!(reply["error"]["code"], "unreachable");
            let tip = &reply["tip"];
            let expected = aim.then(|| json!({"x":1.0,"y":0.0,"z":0.0}));
            assert_eq!(tip["target"]["approach"], json!(expected));
            let guidance = reply["error"]["message"].as_str().unwrap();
            assert!(guidance.contains("tip.nearest_reachable_position"));
            assert!(guidance.contains("move_joints"));
            let p = tip
                .get("nearest_reachable_position")
                .expect("a reachable retry");
            for (axis, want) in [("x", wanted_x), ("y", 0.), ("z", 0.)] {
                assert!((p[axis].as_f64().unwrap() - want).abs() < 1e-12, "{tip}");
            }
            if let Some(first) = previous.replace(tip.clone()) {
                assert_eq!(
                    serde_json::to_vec(tip).unwrap(),
                    serde_json::to_vec(&first).unwrap()
                );
            }
        }
        assert_eq!(rig.stages("move_tip"), ["denied"; 2]);
        assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
    }
}

#[tokio::test]
async fn multiple_tips_require_selection_and_obey_body_admission_before_motion() {
    // docs/rcp.md:864-883, "Specify tip by group name if more than one is declared".
    let card = rotary_tip_card().replace(
        "tips: {arm:",
        "tips: {forearm: {link: elbow_link, point: [0,0,0], approach: [0,0,1]}, arm:",
    );
    let mut rig = arm_vectors::Rig::start(&card, arm_vectors::URDF, false, false).await;
    let mut args = json!({"position":{"x":0.1,"y":0,"z":0},"speed":0.1});
    let tools = rig.client.list_all_tools().await.unwrap();
    let tool = tools.iter().find(|t| t.name == "move_tip").unwrap();
    let description = tool.description.as_deref().unwrap();
    assert!(description.contains("straight line"));
    assert!(description.contains("straight up first"));
    assert!(description.contains("tip.failed_waypoint"));
    assert!(description.contains("waypoints_completed"));
    assert!(description.contains("5 degrees"));
    assert!(description.contains("10 degrees"));
    assert!(description.contains("finite nonzero approach"));
    assert!(description.contains("tip.target.approach"));
    assert!(description.contains("tip.nearest_reachable_position"));
    assert!(description.contains("same approach"));
    assert!(description.contains("use move_joints on the arm's roll joint"));
    assert!(description.contains("approach_change_deg"));
    assert!(description.contains("roll_change_deg"));
    assert_eq!(
        tool.input_schema["required"],
        json!(["position", "speed", "tip"])
    );
    for (tip, code) in [(None, "invalid_args"), (Some("arm"), "body_unconfirmed")] {
        if let Some(tip) = tip {
            args["tip"] = tip.into();
        }
        let (error, reply) = arm_vectors::call(&rig.client, "move_tip", args.clone()).await;
        assert!(error);
        assert_eq!(reply["error"]["code"], code);
    }
    assert_eq!(rig.stages("move_tip"), ["denied", "denied"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}

#[tokio::test]
async fn prismatic_gripper_uses_its_own_speed_unit_and_a_settled_measurement() {
    // docs/rcp.md:927-932,954-956. A 0.5 m stroke with 2 m/s maximum defaults to 0.2 m/s.
    let card = arm_vectors::CARD
        .replace("[elbow, shoulder]", "[elbow, gripper]")
        .replace("gripper: [gripper]", "jaw: [shoulder]")
        + "grippers: {jaw: {joint: shoulder, open: 0.6, closed: 0.1}}\n";
    let urdf =
        arm_vectors::URDF.replace("shoulder\" type=\"revolute", "shoulder\" type=\"prismatic");
    let mut rig = arm_vectors::Rig::start(&card, &urdf, true, false).await;
    let mut feedback = rig
        .manager
        .create_publisher_simple(&rig.driver.observation_topic, MaxSliceLen::const_new(4096))
        .unwrap();
    let tools = rig.client.list_all_tools().await.unwrap();
    for (name, target) in [("release", 0.6), ("grasp", 0.1)] {
        let before = if name == "release" { 20_u64 } else { 150 };
        publish_json(
            &mut feedback,
            &json!({"seq":before,"observed_at_ns":before*50_000_000,
            "joints":{"shoulder":{"position":0.25,"velocity":0,"effort":0}},
            "motion":"idle","operation":null,"stop":{"latched":false,"generation":0}}),
        );
        tokio::time::timeout(Duration::from_secs(3), async {
            while arm_vectors::call(&rig.client, "state", json!({})).await.1["seq"] != before {
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap();
        let tool = tools.iter().find(|t| t.name == name).unwrap();
        assert!(tool.description.as_ref().unwrap().contains("jaw: m/s"));
        let peer = rig.client.peer().clone();
        let result = tokio::spawn(async move { arm_vectors::call(&peer, name, json!({})).await });
        let frame = rig.driver.next().await;
        assert_eq!(frame["tool"], "move_joints");
        assert_eq!(
            frame["args"]["targets"],
            json!({"shoulder":{"position":target,"speed":0.2}})
        );
        assert_eq!(rig.stages(name), ["intent"]);
        let mut seq = before + 1;
        rig.driver.answer(
            &json!({"call_id":frame["call_id"],"outcome":"completed","observation_seq":seq,
            "stop":{"latched":false,"generation":0,"motion":"stopped"}}),
        );
        {
            let mut cadence = tokio::time::interval(Duration::from_millis(20));
            while !result.is_finished() && seq < before + 110 {
                cadence.tick().await;
                publish_json(
                    &mut feedback,
                    &json!({"seq":seq,"observed_at_ns":seq*50_000_000u64,"joints":{"shoulder":{"position":0.2,"velocity":0,"effort":0}},
                    "motion":"idle","operation":null,"stop":{"latched":false,"generation":0}}),
                );
                seq += 1;
            }
        }
        let (error, reply) = result.await.unwrap();
        assert!(!error);
        assert_eq!(reply["outcome"], "completed");
        assert_eq!(reply["gripper"], "jaw");
        if name == "grasp" {
            assert_eq!(reply["holding"], true);
            assert_eq!(reply["gripper_position"], 0.2);
        } else {
            // docs/rcp.md:954-956. A measured partial opening proves neither a hold nor a release.
            assert_eq!(reply["gripper_position"], 0.2);
            assert_eq!(reply.get("holding"), Some(&Value::Null));
        }
        assert_eq!(rig.stages(name), ["intent", "ok"]);
    }
}

#[tokio::test]
async fn gripper_selection_and_speed_refusals_publish_nothing() {
    // docs/rcp.md:887-902, "Specify gripper if more than one group is declared".
    let card=arm_vectors::CARD.replace("[elbow, shoulder]","[shoulder]\n  finger: [elbow]")
        + "grippers: {gripper: {joint: gripper, open: 0.04, closed: 0.001}, finger: {joint: elbow, open: 0, closed: 2}}\n";
    let mut rig = arm_vectors::Rig::start(&card, arm_vectors::URDF, true, false).await;
    for name in ["grasp", "release"] {
        for (args, code) in [
            (json!({}), "invalid_args"),
            (json!({"gripper":"bad"}), "invalid_args"),
            (json!({"gripper":"finger","speed":null}), "invalid_args"),
            (json!({"gripper":"finger","speed":1.001}), "out_of_limits"),
            (json!({"gripper":"gripper","speed":0}), "out_of_limits"),
            (json!({"gripper":"finger"}), "source_stale"),
        ] {
            let (error, reply) = arm_vectors::call(&rig.client, name, args).await;
            assert!(error);
            assert_eq!(reply["error"]["code"], code);
        }
        assert!(rig.stages(name).iter().all(|s| s == "denied"));
    }
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}

#[tokio::test]
async fn a_completed_close_without_new_feedback_does_not_claim_a_grip() {
    // docs/rcp.md:894-902. The outcome is durable even if the gripper cannot be observed settling.
    let card = arm_vectors::CARD.replace("[elbow, shoulder]", "[elbow]\n  hand: [shoulder]")
        + "grippers: {hand: {joint: shoulder, open: 1.0, closed: 0.0}}\n";
    let mut rig = arm_vectors::Rig::start(&card, arm_vectors::URDF, true, false).await;
    rig.observe(0, false).await;
    let peer = rig.client.peer().clone();
    let result =
        tokio::spawn(async move { arm_vectors::call(&peer, "grasp", json!({"speed":0.4})).await });
    let command = rig.driver.next().await;
    assert_eq!(
        command["args"]["targets"]["shoulder"],
        json!({"position":0.,"speed":0.4})
    );
    rig.driver.outcome(&command, "completed", None, false, 0);
    let (error, reply) = tokio::time::timeout(Duration::from_secs(3), result)
        .await
        .unwrap()
        .unwrap();
    assert!(!error);
    assert_eq!(reply["outcome"], "completed");
    assert_eq!(rig.stages("grasp"), ["intent", "ok"]);
    assert_eq!(reply.get("holding"), Some(&Value::Null));
    assert_eq!(reply.get("gripper_position"), Some(&Value::Null));
}
