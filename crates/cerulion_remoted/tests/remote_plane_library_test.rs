// SPDX-License-Identifier: AGPL-3.0-only
//! The remote plane hosted as a library: [`RemotePlane`] over a temporary state
//! root, a [`KeyProvider`] that holds its keys in memory (no key file is
//! written), and its schema metadata from an injected local network daemon
//! control socket or, for `RemotePlane::in_process`, an in-process
//! `SchemaSource`.
//!
//! Every endpoint is loopback iroh with the relay disabled and every await is
//! bounded. Keys come from fixed seeds; each expected value is a hand-written
//! literal (the topic, its schema name, the refusal text), never a second run.

mod common;
// This test uses only the local network daemon from the provider fixture.
#[allow(dead_code)]
#[path = "local_schema_provider/fixture.rs"]
mod fixture;

use std::collections::HashMap;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerud::client::OpsClient;
use cerud::error::CerudError;
use cerud::receipt::{read_all, verify_chain, ReceiptOutcome};
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{
    GatewayEgressPolicy, GatewayPlan, SchemaDoc, SchemaEncoding, SchemaServing, TopicSchema,
    TransportConfig, TransportManager,
};
use cerulion_link::{
    alpn, dial, open_frame_stream, read_frame, write_frame, Endpoint, EndpointAddr, QuicOpsStream,
    RelayConfig, DEFAULT_MAX_FRAME_LEN,
};
use cerulion_netd::iroh_plane::IrohMirrorPlane;
use cerulion_netd::mirror::{MirrorError, MirrorPlane};
use cerulion_netd::registry::TopicKey;
use cerulion_netd::wan::{WanRegistry, WanRobot};
use cerulion_pairing::format::{PrincipalKind, PublicKey, RootSet};
use cerulion_pairing::verify::TrustStore;
use cerulion_remoted::estop_lease::EstopLatchRecord;
use cerulion_remoted::{
    BoundPlane, DeviceAccountIndex, KeyFiles, KeyProvider, RemotePlane, RemotedConfig,
    RemotedError, SchemaSource, WireRequest, WireResponse,
};
use common::{
    bounded, disabled_endpoint, loopback_addr, pk, sk, CHASSIS, MAC_KEY, OWNER, ROBOT_ID, T_NOW,
};
use fixture::LocalNetd;
use tokio::sync::oneshot;
use tokio::task::JoinHandle;

/// The identity the hosted plane is given; every wire reply names it.
const ROBOT: &str = "library-host";
/// The hosted plane's device key seed; its public half is the endpoint id.
const ROBOT_SEED: u8 = 71;
/// A desk the owner has paired.
const DESK_SEED: u8 = 72;
/// A key nobody has paired.
const STRANGER_SEED: u8 = 73;
const TOPIC: &str = "/library/reading";
const SCHEMA: &str = "example_msgs/Reading";
/// The provider's error when no daemon answers on the control socket.
const NO_DAEMON: &str = "cannot reach the local network daemon";

/// A key provider that holds both keys in memory and records each MAC key
/// request's `required` flag.
struct MemoryKeys {
    device: Result<[u8; 32], String>,
    asked_mac: Mutex<Vec<bool>>,
}

impl MemoryKeys {
    fn new(seed: u8) -> Self {
        MemoryKeys {
            device: Ok([seed; 32]),
            asked_mac: Mutex::new(Vec::new()),
        }
    }
    fn refusing(reason: &str) -> Self {
        MemoryKeys {
            device: Err(reason.to_owned()),
            asked_mac: Mutex::new(Vec::new()),
        }
    }
    fn asked_mac(&self) -> Vec<bool> {
        self.asked_mac.lock().unwrap().clone()
    }
}

impl KeyProvider for MemoryKeys {
    fn device_key(&self) -> Result<[u8; 32], RemotedError> {
        self.device.clone().map_err(RemotedError::DeviceKey)
    }
    fn store_mac_key(&self, required: bool) -> Result<Vec<u8>, RemotedError> {
        self.asked_mac.lock().unwrap().push(required);
        Ok(MAC_KEY.to_vec())
    }
}

fn public(seed: u8) -> PublicKey {
    pk(&sk(seed))
}

/// Write a claimed trust store bound to `robot` and a side map that pairs the
/// desk with the owner, both MAC'd with the provider's key, under `root`.
fn provision(root: &Path, robot: PublicKey) {
    let remoted = root.join("remoted");
    std::fs::create_dir_all(&remoted).unwrap();
    let mut store = TrustStore::provision(
        ROBOT_ID,
        robot,
        RootSet::new(vec![pk(&sk(1))], 1).unwrap(),
        CHASSIS,
        0,
    )
    .unwrap()
    .with_path(remoted.join("trust_store"));
    store
        .claim(OWNER, CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();
    store.save(MAC_KEY).unwrap();
    let mut index = DeviceAccountIndex::new().with_path(remoted.join("device_index.json"));
    index.bind(public(DESK_SEED), OWNER);
    index.save(MAC_KEY).unwrap();
}

/// [`RemotePlane::bind`] under the step bound.
trait BindBounded {
    async fn bind_bounded(self, keys: &dyn KeyProvider) -> Result<BoundPlane, RemotedError>;
}

impl BindBounded for RemotePlane {
    async fn bind_bounded(self, keys: &dyn KeyProvider) -> Result<BoundPlane, RemotedError> {
        bounded("bind", self.bind(keys)).await
    }
}

/// Every file under `<root>/remoted/` with its bytes, sorted by name.
fn state_files(root: &Path) -> Vec<(String, Vec<u8>)> {
    let Ok(entries) = std::fs::read_dir(root.join("remoted")) else {
        return Vec::new();
    };
    let mut files: Vec<_> = entries
        .map(|entry| {
            let path = entry.unwrap().path();
            let name = path.file_name().unwrap().to_string_lossy().into_owned();
            (name, std::fs::read(&path).unwrap())
        })
        .collect();
    files.sort();
    files
}

/// A bound plane serving on its own task until [`Hosted::stop`].
struct Hosted {
    address: EndpointAddr,
    stop: oneshot::Sender<()>,
    task: JoinHandle<Result<(), RemotedError>>,
}

impl Hosted {
    fn start(bound: BoundPlane) -> Self {
        let address = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());
        let (stop, stopped) = oneshot::channel::<()>();
        let task = tokio::spawn(bound.serve(async move {
            let _ = stopped.await;
        }));
        Hosted {
            address,
            stop,
            task,
        }
    }
    async fn stop(self) {
        let _ = self.stop.send(());
        bounded("plane stops", self.task)
            .await
            .expect("serve task joins")
            .expect("serve returns Ok");
    }
}

/// One `cerulion/wire/2` control request from `desk` and its reply.
async fn wire_requests(desk: &Endpoint, plane: &Hosted, requests: &[WireRequest]) -> Vec<Vec<u8>> {
    let connection = bounded("dial wire", dial(desk, plane.address.clone(), alpn::WIRE))
        .await
        .expect("wire dial");
    let (mut send, mut recv) = bounded("open control", open_frame_stream(&connection))
        .await
        .expect("control stream");
    let mut replies = Vec::new();
    for request in requests {
        let bytes = serde_json::to_vec(request).unwrap();
        bounded("send request", write_frame(&mut send, &bytes))
            .await
            .unwrap();
        replies.push(
            bounded("read reply", read_frame(&mut recv, DEFAULT_MAX_FRAME_LEN))
                .await
                .unwrap(),
        );
    }
    connection.close(0u32.into(), b"test finished");
    replies
}

/// The result of each call in one ops session.
type CallResults = Vec<Result<serde_json::Value, CerudError>>;

/// One ops session from `desk`: the server's handshake name, then each verb
/// with its args and each result.
async fn ops_calls(
    desk: &Endpoint,
    plane: &Hosted,
    calls: Vec<(&'static str, serde_json::Value)>,
) -> (String, CallResults) {
    let connection = bounded("dial ops", dial(desk, plane.address.clone(), alpn::OPS))
        .await
        .expect("ops dial");
    let (send, recv) = bounded("open ops stream", open_frame_stream(&connection))
        .await
        .expect("ops stream");
    let stream = QuicOpsStream::new(send, recv);
    let results = bounded(
        "ops session",
        tokio::task::spawn_blocking(move || {
            let mut client = OpsClient::connect_current(stream).expect("ops handshake");
            let server = client.server_name().to_owned();
            let results = calls
                .into_iter()
                .map(|(verb, args)| client.call(verb, args))
                .collect();
            (server, results)
        }),
    )
    .await
    .expect("ops session joins");
    drop(connection);
    results
}

/// Each receipt's verb and outcome, in log order.
fn receipt_rows(root: &Path) -> Vec<(String, ReceiptOutcome)> {
    read_all(&root.join("remoted").join("receipts.log"))
        .unwrap()
        .into_iter()
        .map(|receipt| (receipt.verb, receipt.outcome))
        .collect()
}

fn remote_error(result: &Result<serde_json::Value, CerudError>) -> (String, String) {
    match result {
        Err(CerudError::Remote { kind, message }) => (kind.clone(), message.clone()),
        other => panic!("expected a remote error, got {other:?}"),
    }
}

/// Register `TOPIC` as `SCHEMA` with the local daemon in the plane's namespace.
fn register_topic(netd: &LocalNetd) {
    let plan = GatewayPlan {
        egress_policy: GatewayEgressPolicy::AllowAll,
        announce: vec![TOPIC.into()],
        ingress: vec![],
    };
    let serving = SchemaServing {
        egress_qos: Vec::new(),
        served_topics: vec![TOPIC.into()],
        topic_schemas: vec![TopicSchema {
            topic: TOPIC.into(),
            schema_name: SCHEMA.into(),
        }],
        schema_hashes: vec![],
        schema_docs: vec![],
    };
    let namespace = serde_json::to_string(&netd.manager.iox_config()).unwrap();
    netd.client()
        .register_egress(&plan, &serving, Some(&namespace))
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_library_host_serves_the_catalog_through_the_injected_control_socket() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let netd = LocalNetd::start();
    register_topic(&netd);
    let _publisher = netd
        .manager
        .create_publisher_simple(TOPIC, MaxSliceLen::const_new(256))
        .unwrap();
    let keys = MemoryKeys::new(ROBOT_SEED);
    let bound = RemotePlane::new(root.path(), ROBOT, netd.path.clone(), RelayConfig::Disabled)
        .with_transport(netd.manager.clone())
        .bind_bounded(&keys)
        .await
        .expect("the library entry binds");
    assert_eq!(*bound.endpoint_id().as_bytes(), public(ROBOT_SEED).0);
    // bind publishes the public endpoint facts under the injected root.
    let facts: serde_json::Value = serde_json::from_slice(
        &std::fs::read(root.path().join("remoted").join("beacon_facts.json")).unwrap(),
    )
    .unwrap();
    assert_eq!(facts["eid"], hex::encode(public(ROBOT_SEED).0));
    assert_eq!(facts["claimable"], "0", "the store is claimed");
    let plane = Hosted::start(bound);
    let desk = disabled_endpoint([DESK_SEED; 32]).await;

    let schema = WireRequest::Schema {
        topic: TOPIC.into(),
    };
    let replies = wire_requests(
        &desk,
        &plane,
        &[WireRequest::Catalog, WireRequest::Catalog, schema],
    )
    .await;
    let WireResponse::Catalog(catalog) = serde_json::from_slice(&replies[0]).unwrap() else {
        panic!(
            "expected a catalog: {}",
            String::from_utf8_lossy(&replies[0])
        );
    };
    assert_eq!(catalog.robot, ROBOT);
    assert_eq!(catalog.error, None);
    let rows: Vec<_> = catalog
        .entries
        .iter()
        .filter(|row| row.topic == TOPIC)
        .collect();
    assert_eq!(rows.len(), 1, "one row for {TOPIC}: {:?}", catalog.entries);
    assert_eq!(rows[0].schema_name.as_deref(), Some(SCHEMA));
    assert_eq!(
        replies[0], replies[1],
        "a repeated catalog is byte-identical"
    );
    // The schema route reads the same daemon: it knows the topic's type and has
    // no custom closure for it.
    let WireResponse::Schema(schema) = serde_json::from_slice(&replies[2]).unwrap() else {
        panic!(
            "expected a schema reply: {}",
            String::from_utf8_lossy(&replies[2])
        );
    };
    assert_eq!(
        (schema.robot.as_str(), schema.requested.as_str()),
        (ROBOT, TOPIC)
    );
    assert!(schema.docs.is_empty());
    let error = schema.error.unwrap_or_default();
    assert!(error.contains("no custom schema closure"), "error: {error}");

    plane.stop().await;
    netd.shutdown();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_control_socket_with_no_daemon_refuses_the_catalog_with_the_provider_error() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let manager = fixture::manager(false);
    let absent = root.path().join("no-daemon.sock");
    let keys = MemoryKeys::new(ROBOT_SEED);
    let bound = RemotePlane::new(root.path(), ROBOT, absent, RelayConfig::Disabled)
        .with_transport(manager)
        .bind_bounded(&keys)
        .await
        .unwrap();
    let plane = Hosted::start(bound);
    let desk = disabled_endpoint([DESK_SEED; 32]).await;

    let replies = wire_requests(&desk, &plane, &[WireRequest::Catalog]).await;
    match serde_json::from_slice(&replies[0]).unwrap() {
        WireResponse::Error { message, .. } => {
            assert!(message.contains(NO_DAEMON), "message: {message}")
        }
        other => panic!("expected the provider error, got {other:?}"),
    }
    plane.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_in_process_schema_source_names_the_catalog_and_serves_the_closure() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let manager = fixture::manager(false);
    let _publisher = manager
        .create_publisher_simple(TOPIC, MaxSliceLen::const_new(256))
        .unwrap();
    let reads = Arc::new(AtomicUsize::new(0));
    let counted = reads.clone();
    let source: SchemaSource = Arc::new(move || {
        counted.fetch_add(1, Ordering::SeqCst);
        SchemaServing {
            egress_qos: Vec::new(),
            served_topics: vec![TOPIC.into()],
            topic_schemas: vec![TopicSchema {
                topic: TOPIC.into(),
                schema_name: SCHEMA.into(),
            }],
            schema_hashes: vec![],
            schema_docs: vec![SchemaDoc {
                qualified: SCHEMA.into(),
                encoding: SchemaEncoding::Msg,
                text: "float64 value\n".into(),
                deps: vec![],
            }],
        }
    });
    let keys = MemoryKeys::new(ROBOT_SEED);
    let bound = RemotePlane::in_process(root.path(), ROBOT, RelayConfig::Disabled, source)
        .with_transport(manager)
        .bind_bounded(&keys)
        .await
        .expect("the in-process entry binds");
    let plane = Hosted::start(bound);
    let desk = disabled_endpoint([DESK_SEED; 32]).await;

    let schema = WireRequest::Schema {
        topic: TOPIC.into(),
    };
    let replies = wire_requests(&desk, &plane, &[WireRequest::Catalog, schema]).await;
    let WireResponse::Catalog(catalog) = serde_json::from_slice(&replies[0]).unwrap() else {
        panic!(
            "expected a catalog: {}",
            String::from_utf8_lossy(&replies[0])
        );
    };
    assert_eq!(catalog.error, None);
    let rows: Vec<_> = catalog
        .entries
        .iter()
        .filter(|row| row.topic == TOPIC)
        .collect();
    assert_eq!(rows.len(), 1, "one row for {TOPIC}: {:?}", catalog.entries);
    assert_eq!(rows[0].schema_name.as_deref(), Some(SCHEMA));
    let WireResponse::Schema(schema) = serde_json::from_slice(&replies[1]).unwrap() else {
        panic!(
            "expected a schema reply: {}",
            String::from_utf8_lossy(&replies[1])
        );
    };
    assert_eq!(schema.error, None);
    let docs: Vec<_> = schema
        .docs
        .iter()
        .map(|doc| (doc.qualified.as_str(), doc.text.as_str()))
        .collect();
    assert_eq!(docs, vec![(SCHEMA, "float64 value\n")]);
    assert_eq!(
        reads.load(Ordering::SeqCst),
        2,
        "each metadata reply reads the source once"
    );
    plane.stop().await;
}

#[tokio::test]
async fn an_in_process_host_with_no_keys_binds_nothing_and_writes_nothing() {
    let root = tempfile::tempdir().unwrap();
    let keys = KeyFiles {
        key_file: root.path().join("remoted").join("device_key"),
        store_mac_key_file: root.path().join("remoted").join("trust_store.mac_key"),
    };
    let source: SchemaSource = Arc::new(SchemaServing::default);
    let refused = RemotePlane::in_process(root.path(), ROBOT, RelayConfig::Disabled, source)
        .bind_bounded(&keys)
        .await;
    assert!(
        matches!(refused, Err(RemotedError::DeviceKey(_))),
        "a fresh state root is refused at the device key"
    );
    assert_eq!(state_files(root.path()), Vec::new(), "nothing is written");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_library_host_refuses_the_daemon_only_verbs_by_name() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let keys = MemoryKeys::new(ROBOT_SEED);
    let bound = RemotePlane::new(
        root.path(),
        ROBOT,
        root.path().join("no-daemon.sock"),
        RelayConfig::Disabled,
    )
    .bind_bounded(&keys)
    .await
    .unwrap();
    let plane = Hosted::start(bound);
    let desk = disabled_endpoint([DESK_SEED; 32]).await;

    let (server, results) = ops_calls(
        &desk,
        &plane,
        vec![
            ("inventory", serde_json::json!({})),
            ("restart", serde_json::json!({"graph": "demo"})),
            ("engage-estop", serde_json::json!({})),
            ("clear-estop", serde_json::json!({})),
        ],
    )
    .await;
    assert_eq!(
        server, "cerulion-remote-plane",
        "a library host is not the daemon"
    );
    assert!(results[0].is_ok(), "inventory is served: {:?}", results[0]);
    let (kind, message) = remote_error(&results[1]);
    assert_eq!(kind, "unsupported_host");
    assert!(
        message.contains("restart is served only by the cerulion-remoted daemon"),
        "message: {message}"
    );
    assert!(message.contains("systemd"), "message: {message}");
    let (kind, message) = remote_error(&results[2]);
    assert_eq!(kind, "unsupported_host");
    assert!(
        message.contains("engage-estop is served only by the cerulion-remoted daemon"),
        "message: {message}"
    );
    assert!(
        message.contains("stop through the host's own stop path"),
        "message: {message}"
    );
    let (kind, message) = remote_error(&results[3]);
    assert_eq!(kind, "unsupported_host");
    assert!(
        message.contains("clear-estop is served only by the cerulion-remoted daemon"),
        "message: {message}"
    );

    // The authorizer still runs first: an unpaired key is denied, not refused.
    let stranger = disabled_endpoint([STRANGER_SEED; 32]).await;
    let (_, results) = ops_calls(
        &stranger,
        &plane,
        vec![
            ("restart", serde_json::json!({"graph": "demo"})),
            ("engage-estop", serde_json::json!({})),
            ("clear-estop", serde_json::json!({})),
        ],
    )
    .await;
    assert_eq!(remote_error(&results[0]).0, "denied");
    assert_eq!(remote_error(&results[1]).0, "denied");
    assert_eq!(remote_error(&results[2]).0, "denied");
    plane.stop().await;

    // Every call is receipted; a refusal is an error outcome with no intent row.
    let unsupported = || ReceiptOutcome::Error("unsupported_host".into());
    assert_eq!(
        receipt_rows(root.path()),
        vec![
            ("inventory".into(), ReceiptOutcome::Ok),
            ("restart".into(), unsupported()),
            ("engage-estop".into(), unsupported()),
            ("clear-estop".into(), unsupported()),
            ("restart".into(), ReceiptOutcome::Denied),
            ("engage-estop".into(), ReceiptOutcome::Denied),
            ("clear-estop".into(), ReceiptOutcome::Denied),
        ]
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_daemon_configuration_serves_the_real_restart_verb() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    let keys = MemoryKeys::new(ROBOT_SEED);
    let bound = config.daemon_plane().bind_bounded(&keys).await.unwrap();
    let plane = Hosted::start(bound);
    let desk = disabled_endpoint([DESK_SEED; 32]).await;

    // An empty graph name fails validation before any systemd command runs
    // (`RestartVerb` validates the name before it checks the host), so this
    // reaches the real verb on every platform without running anything.
    let (server, results) = ops_calls(
        &desk,
        &plane,
        vec![("restart", serde_json::json!({"graph": ""}))],
    )
    .await;
    let (kind, message) = remote_error(&results[0]);
    assert_eq!(kind, "verb_error");
    assert!(
        message.contains("graph name is empty"),
        "message: {message}"
    );
    assert_eq!(server, "cerulion-remoted");
    plane.stop().await;
}

#[tokio::test]
async fn a_key_provider_error_surfaces_from_bind_before_any_other_key_is_read() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let keys = MemoryKeys::refusing("the host keystore is locked");
    let before = state_files(root.path());
    let error = RemotePlane::new(
        root.path(),
        ROBOT,
        root.path().join("s"),
        RelayConfig::Disabled,
    )
    .bind_bounded(&keys)
    .await
    .err()
    .expect("bind fails");
    assert_eq!(
        state_files(root.path()),
        before,
        "a refused bind changes no state file"
    );
    assert!(
        matches!(&error, RemotedError::DeviceKey(reason) if reason == "the host keystore is locked"),
        "error: {error:?}"
    );
    assert_eq!(keys.asked_mac(), Vec::<bool>::new());
}

#[tokio::test]
async fn the_mac_key_is_required_only_when_trust_state_exists() {
    let fresh = tempfile::tempdir().unwrap();
    let keys = MemoryKeys::new(ROBOT_SEED);
    let before = state_files(fresh.path());
    let error = RemotePlane::new(
        fresh.path(),
        ROBOT,
        fresh.path().join("s"),
        RelayConfig::Disabled,
    )
    .bind_bounded(&keys)
    .await
    .err()
    .expect("a fresh root has no trust store");
    assert_eq!(
        state_files(fresh.path()),
        before,
        "a refused bind changes no state file"
    );
    assert!(matches!(error, RemotedError::Store(_)), "error: {error:?}");
    assert_eq!(keys.asked_mac(), vec![false]);

    let provisioned = tempfile::tempdir().unwrap();
    provision(provisioned.path(), public(ROBOT_SEED));
    let keys = MemoryKeys::new(ROBOT_SEED);
    let bound = RemotePlane::new(
        provisioned.path(),
        ROBOT,
        provisioned.path().join("s"),
        RelayConfig::Disabled,
    )
    .bind_bounded(&keys)
    .await
    .unwrap();
    assert_eq!(keys.asked_mac(), vec![true]);
    Hosted::start(bound).stop().await;
}

#[tokio::test]
async fn a_device_key_that_is_not_the_stores_key_is_refused() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let keys = MemoryKeys::new(STRANGER_SEED);
    let before = state_files(root.path());
    let error = RemotePlane::new(
        root.path(),
        ROBOT,
        root.path().join("s"),
        RelayConfig::Disabled,
    )
    .bind_bounded(&keys)
    .await
    .err()
    .expect("a store for another device is refused");
    assert_eq!(
        state_files(root.path()),
        before,
        "a refused bind changes no state file"
    );
    assert!(
        matches!(error, RemotedError::ProvisioningMismatch(_)),
        "error: {error:?}"
    );
}

/// A provider that returns an empty MAC key even when trust state exists.
struct EmptyMacKeys;

impl KeyProvider for EmptyMacKeys {
    fn device_key(&self) -> Result<[u8; 32], RemotedError> {
        Ok([ROBOT_SEED; 32])
    }
    fn store_mac_key(&self, _required: bool) -> Result<Vec<u8>, RemotedError> {
        Ok(Vec::new())
    }
}

#[tokio::test]
async fn an_empty_mac_key_for_existing_trust_state_is_a_mac_key_error() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let before = state_files(root.path());
    let error = RemotePlane::new(
        root.path(),
        ROBOT,
        root.path().join("s"),
        RelayConfig::Disabled,
    )
    .bind_bounded(&EmptyMacKeys)
    .await
    .err()
    .expect("an empty key cannot verify the existing store");
    assert_eq!(
        state_files(root.path()),
        before,
        "a refused bind changes no state file"
    );
    match error {
        RemotedError::MacKey(message) => {
            assert!(
                message.contains("empty trust-store MAC key"),
                "message: {message}"
            );
            assert!(
                message.contains("no key file to name"),
                "a provider without a file says so: {message}"
            );
        }
        other => panic!("expected a MAC key error, got {other:?}"),
    }
}

#[tokio::test]
async fn an_empty_mac_key_file_for_existing_trust_state_names_the_file() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let key_file = root.path().join("remoted").join("device_key");
    let mac_file = root.path().join("remoted").join("trust_store.mac_key");
    std::fs::write(&key_file, [ROBOT_SEED; 32]).unwrap();
    std::fs::write(&mac_file, b"").unwrap();
    let before = state_files(root.path());
    let error = RemotePlane::new(
        root.path(),
        ROBOT,
        root.path().join("s"),
        RelayConfig::Disabled,
    )
    .bind_bounded(&KeyFiles {
        key_file,
        store_mac_key_file: mac_file.clone(),
    })
    .await
    .err()
    .expect("an empty key file cannot verify the existing store");
    assert_eq!(
        state_files(root.path()),
        before,
        "a refused bind changes no state file"
    );
    match error {
        RemotedError::MacKey(message) => {
            assert!(
                message.contains("empty trust-store MAC key"),
                "message: {message}"
            );
            assert!(
                message.contains(&mac_file.display().to_string()),
                "the message names the key file: {message}"
            );
        }
        other => panic!("expected a MAC key error, got {other:?}"),
    }
}

// ── shutdown with an outbound demand on a dead peer ─────────────────────────

/// The seed of the peer that dies without closing (see [`FrozenPeer`]).
const DEAD_PEER_SEED: u8 = 75;
/// The robot name the outbound demand dials.
const DEAD_PEER: &str = "dead-peer";

/// A daemon plane over `root` whose outbound control shares `manager`'s
/// isolated namespace with the test's outbound client.
async fn daemon_on(root: &Path, manager: &Arc<TransportManager>) -> Hosted {
    let config = RemotedConfig::from_state_root(root, RelayConfig::Disabled, false);
    let bound = config
        .daemon_plane()
        .with_transport(manager.clone())
        .bind_bounded(&MemoryKeys::new(ROBOT_SEED))
        .await
        .unwrap();
    Hosted::start(bound)
}

/// The test's own isolated shared-memory namespace.
fn isolated_manager() -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig::default(),
        cerulion_core::testing::iceoryx_test_config(),
    )
    .unwrap()
}

/// Once `desk` completes a wire handshake the accept loop runs, so the
/// outbound control socket, bound before it, is listening.
async fn wait_until_serving(desk: &Endpoint, plane: &Hosted) {
    wire_requests(desk, plane, &[]).await;
}

/// A peer on a runtime of its own that accepts one wire connection and then
/// blocks that runtime, so it never answers, acknowledges or closes: a peer
/// that died without closing. Dropping it unblocks the runtime, which ends.
struct FrozenPeer {
    _thaw: std::sync::mpsc::Sender<()>,
}

/// Start a [`FrozenPeer`]: its registry entry, the signal that it accepted
/// a connection and froze, and the guard that keeps it frozen.
async fn frozen_peer() -> (WanRobot, oneshot::Receiver<()>, FrozenPeer) {
    let (bound_tx, bound) = oneshot::channel();
    let (accepted_tx, accepted) = oneshot::channel();
    let (thaw, frozen) = std::sync::mpsc::channel::<()>();
    std::thread::spawn(move || {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async move {
            let endpoint = disabled_endpoint([DEAD_PEER_SEED; 32]).await;
            let robot = WanRobot {
                eid: endpoint.id(),
                direct_addrs: endpoint
                    .bound_sockets()
                    .into_iter()
                    .map(|address| match address {
                        SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
                            SocketAddr::from((Ipv4Addr::LOCALHOST, v4.port()))
                        }
                        SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
                            SocketAddr::from((Ipv6Addr::LOCALHOST, v6.port()))
                        }
                        address => address,
                    })
                    .collect(),
            };
            let _ = bound_tx.send(robot);
            let accepted = cerulion_link::accept_one(&endpoint).await;
            // Signal only an accepted connection: otherwise the sender drops
            // unsent and the demand's wait fails instead of taking a failed
            // accept for a frozen peer.
            if matches!(accepted, Ok(Some(_))) {
                let _ = accepted_tx.send(());
            }
            let _thawed = frozen.recv();
            drop(accepted);
        });
    });
    let robot = bounded("the frozen peer binds", bound)
        .await
        .expect("the frozen peer binds");
    (robot, accepted, FrozenPeer { _thaw: thaw })
}

/// Demand a topic of a [`FrozenPeer`] through the daemon's outbound control
/// socket, on a thread as the network daemon does, and return once the
/// demand has dialed the peer and the peer froze.
async fn demand_on_a_dead_peer(
    root: &Path,
    manager: Arc<TransportManager>,
) -> (std::thread::JoinHandle<Result<(), MirrorError>>, FrozenPeer) {
    let (robot, accepted, peer) = frozen_peer().await;
    let plane = IrohMirrorPlane::new_shared(
        manager,
        Arc::new(WanRegistry::new(
            HashMap::from([(DEAD_PEER.to_owned(), robot)]),
            [ROBOT_SEED; 32],
            RelayConfig::Disabled,
        )),
        root.join("remoted").join("outbound.sock"),
    )
    .unwrap();
    let demand = std::thread::spawn(move || {
        plane.ensure_mirror(&TopicKey::new(DEAD_PEER, "/dead/reading"), 7)
    });
    bounded("the outbound demand dials the peer", accepted)
        .await
        .expect("the peer accepted the demand's connection");
    assert!(!demand.is_finished(), "the demand waits on the dead peer");
    (demand, peer)
}

/// The result of a demand thread, joined off the runtime's workers.
async fn joined(
    demand: std::thread::JoinHandle<Result<(), MirrorError>>,
) -> Result<(), MirrorError> {
    bounded(
        "the outbound demand returns",
        tokio::task::spawn_blocking(move || demand.join()),
    )
    .await
    .expect("join task completes")
    .expect("demand thread did not panic")
}

/// Within this bound the daemon stops while an outbound demand waits on a
/// peer that died without closing: the cancel, then at most the endpoint
/// close's 3 s allowance (whose own bound `host.rs` pins). Without the cancel
/// the stop waits out the 15 s dial timeout before it starts to close.
const STOP_BOUND: Duration = Duration::from_secs(6);

/// The endpoint close's allowance, which the serve drives the close for.
const CLOSE_ALLOWANCE: Duration = Duration::from_secs(3);

/// Within this bound a daemon whose close outlives its allowance returns from
/// the serve: the allowance, then the outbound control shutdown and
/// scheduling. The measured serve returns about 10 ms past the allowance.
const SERVE_BOUND: Duration = Duration::from_secs(6);

/// The daemon stops promptly while an outbound demand waits on a peer that
/// died without closing: the stop cancels the demand.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_daemon_stops_promptly_while_an_outbound_demand_waits_on_a_dead_peer() {
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let manager = isolated_manager();
    let plane = daemon_on(root.path(), &manager).await;
    let desk = disabled_endpoint([DESK_SEED; 32]).await;
    wait_until_serving(&desk, &plane).await;
    let (demand, peer) = demand_on_a_dead_peer(root.path(), manager).await;

    let started = Instant::now();
    plane.stop().await;
    let stopped = started.elapsed();
    assert!(
        joined(demand).await.is_err(),
        "a cancelled demand reports no mirror"
    );
    assert!(
        stopped < STOP_BOUND,
        "the daemon took {stopped:?} to stop, over the {STOP_BOUND:?} bound"
    );
    drop(peer);
    bounded("desk close", desk.close()).await;
}

/// An e-stop the daemon answered before it stops stays answered, receipted
/// and latched when the stop then cancels an outbound demand waiting on a
/// dead peer, and the stop is as prompt: the cancel ends the demand, never the
/// safety state.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_estop_answered_before_the_stop_survives_the_outbound_cancel() {
    const REASON: &str = "stop while an outbound demand waits";
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let manager = isolated_manager();
    let plane = daemon_on(root.path(), &manager).await;
    let desk = disabled_endpoint([DESK_SEED; 32]).await;
    wait_until_serving(&desk, &plane).await;
    let (demand, peer) = demand_on_a_dead_peer(root.path(), manager).await;

    let (server, results) = ops_calls(
        &desk,
        &plane,
        vec![("engage-estop", serde_json::json!({ "reason": REASON }))],
    )
    .await;
    assert_eq!(server, "cerulion-remoted");
    let engaged = results[0].as_ref().expect("engage-estop is answered");
    assert_eq!(engaged["engaged"], true);
    let started = Instant::now();
    plane.stop().await;
    let stopped = started.elapsed();
    assert!(
        joined(demand).await.is_err(),
        "a cancelled demand reports no mirror"
    );
    assert!(
        stopped < STOP_BOUND,
        "the daemon took {stopped:?} to stop, over the {STOP_BOUND:?} bound"
    );

    // Read after the stop: the cancel rolled none of it back.
    assert_eq!(
        receipt_rows(root.path()),
        vec![("engage-estop".into(), ReceiptOutcome::Ok)]
    );
    let receipts = read_all(&root.path().join("remoted").join("receipts.log")).unwrap();
    assert_eq!(receipts[0].caller, hex::encode(public(DESK_SEED).0));
    verify_chain(&receipts).expect("the receipt chain is intact");
    let latch = EstopLatchRecord::parse_strict(
        &std::fs::read(root.path().join("remoted").join("estop.latch")).unwrap(),
    )
    .expect("the e-stop latch persists across the stop");
    assert_eq!(latch.reason, REASON);
    assert_eq!(latch.actor, hex::encode(public(DESK_SEED).0));
    drop(peer);
    bounded("desk close", desk.close()).await;
}

/// An ops stream whose reads, once `armed`, wait for one `release` first: a
/// reply the daemon sent then stays unread on the desk until the test lets it.
struct HeldReads<S> {
    stream: S,
    armed: Arc<std::sync::atomic::AtomicBool>,
    release: Option<std::sync::mpsc::Receiver<()>>,
}

impl<S: std::io::Read> std::io::Read for HeldReads<S> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if self.armed.load(Ordering::SeqCst) {
            if let Some(release) = self.release.take() {
                let _released = release.recv();
            }
        }
        self.stream.read(buf)
    }
}

impl<S: std::io::Write> std::io::Write for HeldReads<S> {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.stream.write(buf)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.stream.flush()
    }
}

/// An e-stop whose final reply is still in flight when the stop cancels an
/// outbound demand waiting on a dead peer reaches the desk. The desk's ops
/// connection is served before the stop and stays open through the shutdown
/// stage; the stop starts once the daemon has receipted the e-stop, and the
/// desk reads the reply only after the daemon has stopped and closed its
/// endpoint.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_estop_reply_in_flight_at_the_outbound_cancel_reaches_the_open_connection() {
    const REASON: &str = "reply in flight while the stop cancels a demand";
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let manager = isolated_manager();
    let plane = daemon_on(root.path(), &manager).await;
    let desk = disabled_endpoint([DESK_SEED; 32]).await;
    wait_until_serving(&desk, &plane).await;
    let (demand, peer) = demand_on_a_dead_peer(root.path(), manager).await;

    let connection = bounded("dial ops", dial(&desk, plane.address.clone(), alpn::OPS))
        .await
        .expect("ops dial");
    let (send, recv) = bounded("open ops stream", open_frame_stream(&connection))
        .await
        .expect("ops stream");
    let armed = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let (release, released) = std::sync::mpsc::channel();
    let (connected_tx, connected) = oneshot::channel();
    let (go, gone) = std::sync::mpsc::channel::<()>();
    let held = armed.clone();
    let estop = tokio::task::spawn_blocking(move || {
        let stream = HeldReads {
            stream: QuicOpsStream::new(send, recv),
            armed: held.clone(),
            release: Some(released),
        };
        let mut client = OpsClient::connect_current(stream).expect("ops handshake");
        let _ = connected_tx.send(client.server_name().to_owned());
        gone.recv().expect("the test starts the e-stop");
        held.store(true, Ordering::SeqCst);
        client.call("engage-estop", serde_json::json!({ "reason": REASON }))
    });
    let server = bounded("ops handshake", connected)
        .await
        .expect("the ops session is served");
    assert_eq!(server, "cerulion-remoted");
    go.send(()).unwrap();
    // Receipted means the daemon ran the e-stop and writes its reply next;
    // the desk holds its read, so the reply stays in flight through the stop.
    let receipts = root.path().join("remoted").join("receipts.log");
    bounded("the daemon receipts the e-stop", async {
        while read_all(&receipts).map_or(0, |rows| rows.len()) == 0 {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await;
    assert!(!estop.is_finished(), "the desk has not read the reply");
    assert!(
        connection.close_reason().is_none(),
        "the connection is open"
    );

    let started = Instant::now();
    plane.stop().await;
    let stopped = started.elapsed();
    assert!(
        joined(demand).await.is_err(),
        "a cancelled demand reports no mirror"
    );
    assert!(
        stopped < STOP_BOUND,
        "the daemon took {stopped:?} to stop, over the {STOP_BOUND:?} bound"
    );
    assert!(
        connection.close_reason().is_some(),
        "the stop closed the connection that stayed open through it"
    );

    release.send(()).unwrap();
    let engaged = bounded("the desk reads the reply", estop)
        .await
        .expect("the e-stop session did not panic")
        .expect("the e-stop reply in flight at the stop reaches the desk");
    assert_eq!(engaged["engaged"], true);
    assert_eq!(
        receipt_rows(root.path()),
        vec![("engage-estop".into(), ReceiptOutcome::Ok)]
    );
    let receipts = read_all(&receipts).unwrap();
    assert_eq!(receipts[0].caller, hex::encode(public(DESK_SEED).0));
    verify_chain(&receipts).expect("the receipt chain is intact");
    let latch = EstopLatchRecord::parse_strict(
        &std::fs::read(root.path().join("remoted").join("estop.latch")).unwrap(),
    )
    .expect("the e-stop latch persists across the stop");
    assert_eq!(latch.reason, REASON);
    drop(peer);
    bounded("desk close", desk.close()).await;
}

/// A daemon that drops its runtime the moment the serve returns, as the binary
/// does, still closes its open connections: the desk's served connection,
/// open through the stop, ends with the daemon's CONNECTION_CLOSE, not a
/// timeout. The daemon and the desk run on runtimes of their own, so dropping
/// the daemon's leaves the desk to observe the close.
#[test]
fn a_daemon_that_drops_its_runtime_after_the_serve_still_closes_its_connections() {
    const STEP: Duration = Duration::from_secs(20);
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    let daemon = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let desk_runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let manager = isolated_manager();
    let bound = daemon.block_on(async {
        RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false)
            .daemon_plane()
            .with_transport(manager.clone())
            .bind_bounded(&MemoryKeys::new(ROBOT_SEED))
            .await
            .unwrap()
    });
    let address = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());
    let (stop, stopped) = oneshot::channel::<()>();
    let serving = daemon.spawn(bound.serve(async move {
        let _ = stopped.await;
    }));

    // A served wire connection the desk keeps open through the stop.
    let desk = desk_runtime.block_on(disabled_endpoint([DESK_SEED; 32]));
    let (closed_tx, closed) = std::sync::mpsc::channel();
    desk_runtime.block_on(async {
        let connection = bounded("dial wire", dial(&desk, address, alpn::WIRE))
            .await
            .expect("wire dial");
        let (mut send, mut recv) = bounded("open control", open_frame_stream(&connection))
            .await
            .expect("control stream");
        let bytes = serde_json::to_vec(&WireRequest::Catalog).unwrap();
        bounded("send request", write_frame(&mut send, &bytes))
            .await
            .unwrap();
        bounded("read reply", read_frame(&mut recv, DEFAULT_MAX_FRAME_LEN))
            .await
            .expect("the daemon served the connection");
        tokio::spawn(async move {
            let _streams = (send, recv);
            let _ = closed_tx.send(connection.closed().await);
        });
    });

    let started = Instant::now();
    let _ = stop.send(());
    daemon
        .block_on(async { tokio::time::timeout(SERVE_BOUND, serving).await })
        .expect("the serve returned within its bound")
        .expect("serve task joins")
        .expect("serve returns Ok");
    let served = started.elapsed();
    let served_ms = served.as_millis();
    drop(daemon);
    let reason = closed
        .recv_timeout(STEP)
        .expect("the desk observes the end of its connection");
    let finished_in_time = served < CLOSE_ALLOWANCE;
    eprintln!(
        "daemon_runtime_drop_close: served_ms={served_ms} close_finished_in_time={finished_in_time} reason={reason:?}"
    );
    assert!(
        served < CLOSE_ALLOWANCE,
        "the serve took {served:?} to return, not within the {CLOSE_ALLOWANCE:?} close allowance"
    );
    assert!(
        matches!(reason, cerulion_link::ConnectionError::ApplicationClosed(_)),
        "the desk saw {reason:?}, not the daemon's CONNECTION_CLOSE"
    );
    desk_runtime.block_on(async { bounded("desk close", desk.close()).await });
}

/// A second desk of the owner, which stops answering (see [`frozen_dialer`]).
const FROZEN_DESK_SEED: u8 = 74;

/// A peer on a runtime of its own that dials the daemon's wire plane, is
/// served one request, then blocks that runtime: it never acknowledges the
/// daemon's close. Dropping the guard unblocks the runtime, which ends.
fn frozen_dialer(address: EndpointAddr, seed: u8) -> std::sync::mpsc::Sender<()> {
    let (served_tx, served) = std::sync::mpsc::channel();
    let (thaw, frozen) = std::sync::mpsc::channel::<()>();
    std::thread::spawn(move || {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async move {
            let endpoint = disabled_endpoint([seed; 32]).await;
            let connection = bounded("frozen dial", dial(&endpoint, address, alpn::WIRE))
                .await
                .expect("frozen dial");
            let (mut send, mut recv) = bounded("frozen stream", open_frame_stream(&connection))
                .await
                .expect("frozen stream");
            let bytes = serde_json::to_vec(&WireRequest::Catalog).unwrap();
            bounded("frozen request", write_frame(&mut send, &bytes))
                .await
                .unwrap();
            bounded("frozen reply", read_frame(&mut recv, DEFAULT_MAX_FRAME_LEN))
                .await
                .expect("the daemon served the frozen peer");
            let _ = served_tx.send(());
            let _thawed = frozen.recv();
            drop((send, recv, connection, endpoint));
        });
    });
    served
        .recv_timeout(Duration::from_secs(20))
        .expect("the frozen peer was served");
    thaw
}

/// With peers that stop answering, so the daemon's close cannot complete
/// within its allowance, a daemon that drops its runtime as soon as the serve
/// returns still delivers CONNECTION_CLOSE to a live desk on a served
/// connection.
#[test]
fn a_daemon_whose_close_outlives_its_allowance_still_closes_a_live_connection() {
    const STEP: Duration = Duration::from_secs(20);
    let root = tempfile::tempdir().unwrap();
    provision(root.path(), public(ROBOT_SEED));
    // The frozen peer is a second desk of the same owner.
    let mut index =
        DeviceAccountIndex::new().with_path(root.path().join("remoted").join("device_index.json"));
    index.bind(public(DESK_SEED), OWNER);
    index.bind(public(FROZEN_DESK_SEED), OWNER);
    index.save(MAC_KEY).unwrap();
    let daemon = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let desk_runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let manager = isolated_manager();
    let bound = daemon.block_on(async {
        RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false)
            .daemon_plane()
            .with_transport(manager.clone())
            .bind_bounded(&MemoryKeys::new(ROBOT_SEED))
            .await
            .unwrap()
    });
    let address = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());
    let (stop, stopped) = oneshot::channel::<()>();
    let serving = daemon.spawn(bound.serve(async move {
        let _ = stopped.await;
    }));

    let desk = desk_runtime.block_on(disabled_endpoint([DESK_SEED; 32]));
    let (closed_tx, closed) = std::sync::mpsc::channel();
    desk_runtime.block_on(async {
        let connection = bounded("dial wire", dial(&desk, address.clone(), alpn::WIRE))
            .await
            .expect("wire dial");
        let (mut send, mut recv) = bounded("open control", open_frame_stream(&connection))
            .await
            .expect("control stream");
        let bytes = serde_json::to_vec(&WireRequest::Catalog).unwrap();
        bounded("send request", write_frame(&mut send, &bytes))
            .await
            .unwrap();
        bounded("read reply", read_frame(&mut recv, DEFAULT_MAX_FRAME_LEN))
            .await
            .expect("the daemon served the connection");
        tokio::spawn(async move {
            let _streams = (send, recv);
            let _ = closed_tx.send(connection.closed().await);
        });
    });
    // Peers that stop answering: one served inbound, and an outbound demand.
    let frozen = frozen_dialer(address, FROZEN_DESK_SEED);
    let (demand, peer) = daemon.block_on(demand_on_a_dead_peer(root.path(), manager));

    let started = Instant::now();
    let _ = stop.send(());
    daemon
        .block_on(async { tokio::time::timeout(SERVE_BOUND, serving).await })
        .expect("the serve returned within its bound")
        .expect("serve task joins")
        .expect("serve returns Ok");
    let served = started.elapsed();
    let served_ms = served.as_millis();
    drop(daemon);
    let reason = closed
        .recv_timeout(STEP)
        .expect("the desk observes the end of its connection");
    eprintln!(
        "daemon_close_outlives_allowance: served_ms={served_ms} close_finished_in_time={} reason={reason:?}",
        served < CLOSE_ALLOWANCE
    );
    assert!(
        served < SERVE_BOUND,
        "the serve took {served:?} to return, over the {SERVE_BOUND:?} bound"
    );
    assert!(
        matches!(reason, cerulion_link::ConnectionError::ApplicationClosed(_)),
        "the desk saw {reason:?}, not the daemon's CONNECTION_CLOSE"
    );
    let _demand = demand.join();
    drop((frozen, peer));
    desk_runtime.block_on(async { bounded("desk close", desk.close()).await });
}
