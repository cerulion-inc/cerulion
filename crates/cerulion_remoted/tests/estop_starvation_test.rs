// SPDX-License-Identifier: AGPL-3.0-only
//! — the un-starvable e-stop channel, over REAL iroh endpoints.
//!
//! The safety requirement: a legitimate remote `engage-estop` must reach the lease
//! within a SMALL bounded latency without waiting behind other sessions. Ops
//! sessions SERIALIZED behind one permit would let a stalled/reconnect-loop
//! attacker delay a legitimate e-stop up to the session deadline. The daemon
//! serves sessions CONCURRENTLY over a shared `Arc<OpsServer>` whose receipt
//! sink is a brief-append `Mutex`, caps unpaired `OpsBootstrapOnly`, refused,
//! and skeleton connections at 64 permits with a 5 s opening-frame deadline so
//! throwaway peers cannot saturate the runtime's 512-thread blocking pool, and
//! keeps paired `OpsAdmit` sessions exempt from that 64-permit cap (paired
//! sessions still share the runtime's 512-thread blocking pool with one
//! another).
//!
//! Every await is bounded so CI can never hang; every oracle is hand-built (real
//! crypto, deterministic fixed-seed keys — Principle #13); the lease + receipt
//! state is asserted against the shared handle / a disk reload, never a
//! self-compare.

mod common;

use std::time::{Duration, Instant};

use cerud::lease::EstopState;
use cerud::receipt::{read_all, verify_chain, ReceiptOutcome};

use common::{build_robot, disabled_endpoint, loopback_addr, run_client, with_serving, OWNER};

/// The concrete latency ceiling for a remote `engage-estop` while hostile
/// sessions are stalled in-flight. With concurrent serving the e-stop
/// returns in well under this; serialized behind one permit it blocks on a staller's
/// session and exceeds it — so this bound is the discriminating pin.
const ESTOP_CEILING: Duration = Duration::from_secs(3);
/// How long each hostile staller holds its session (well over the ceiling, so a
/// serialized model would make the e-stop wait this long, but under the harness
/// bound so the test never hangs).
const STALL_SECS: u64 = 6;
/// Number of concurrent stalled sessions for the concurrency-vs-serialization
/// pin (the 600-session saturation test below pins the blocking-pool cap).
const STALLERS: usize = 3;
/// How long a close that must come is waited for. The wait returns at the close, so a
/// passing run does not spend it. It is far under the 120 s session deadline that a
/// connection the server never closes would wait for.
const CLOSE_WAIT: Duration = Duration::from_secs(30);

/// The ops serving of `r` with its bootstrap first-frame deadline set to
/// `deadline`; the session deadline stays 120 s.
fn ops_with_first_frame_deadline(
    r: &common::Robot,
    deadline: Duration,
) -> std::sync::Arc<cerulion_remoted::OpsServing> {
    std::sync::Arc::new(
        cerulion_remoted::OpsServing::new(
            r.shared.clone(),
            r.lease.clone(),
            r.sessions.clone(),
            r.clock.clone(),
            &r.receipt_path,
            r.dir.clone(),
            "cerulion-remoted-test",
        )
        .expect("ops serving builds")
        .with_bootstrap_first_frame_deadline_for_test(deadline),
    )
}

// ── doc pins ──────────────────────────────────────────────────────────────────

#[test]
fn ops_session_deadline_is_the_120s_value_the_docs_cite() {
    // DOC PIN: `docs/remote_plane.md` documents the per-session
    // deadline as 120 s (the resource bound that unwedges a stalled session, no
    // longer a serialization point). This hard-codes the value the doc cites, so
    // the constant cannot silently drift out from under the doc — re-tuning it
    // fails THIS test, forcing the doc to be updated in the same change (the
    // sibling of the 500 ms deadman pin in cerud/tests/constants_test.rs).
    assert_eq!(
        cerulion_remoted::ops::OPS_SESSION_DEADLINE,
        Duration::from_secs(120),
        "docs/remote_plane.md cites a 120 s per-session deadline; update the doc if you re-tune it"
    );
}

#[test]
fn bootstrap_first_frame_deadline_is_the_5s_value_the_docs_cite() {
    assert_eq!(
        cerulion_remoted::ops::OPS_BOOTSTRAP_FIRST_FRAME_DEADLINE,
        Duration::from_secs(5),
        "docs/remote_plane.md cites a 5 s bootstrap first-frame deadline; update the doc if you re-tune it"
    );
}

// ── the headline safety pin ───────────────────────────────────────────────────

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn estop_is_served_under_multiple_stalled_sessions_within_a_small_bound() {
    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([230; 32]).await;
    let estop_client = disabled_endpoint([70; 32]).await; // paired → runs engage-estop
    let estop_key = *estop_client.id().as_bytes();
    let robot_key = *robot.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    // The e-stop client is a paired OWNER; the stallers are UNPAIRED (the
    // bootstrap surface admits any TLS-authed key — the realistic attacker).
    let r = build_robot(
        dir.path(),
        robot_key,
        /*claim_owner=*/ true,
        &[(estop_key, OWNER)],
    );

    // Build the staller endpoints up front (distinct keys, all unpaired).
    let mut stallers = Vec::new();
    for i in 0..STALLERS {
        stallers.push(disabled_endpoint([80 + i as u8; 32]).await);
    }

    let (elapsed, estop_res) = with_serving(&r, &robot, async {
        // Drive STALLERS concurrent hostile sessions (each opens the ops session,
        // completes the cerud handshake, then stalls) TOGETHER with a timed e-stop.
        // `tokio::join!` polls all concurrently; each staller's own future returns
        // only after its stall, but the e-stop future TIMES ITSELF internally, so
        // the measured latency is the e-stop's alone.
        let estop_fut = async {
            // Give the stallers a beat to establish their sessions first (in a
            // serialized model the first staller now holds the permit).
            tokio::time::sleep(Duration::from_millis(1000)).await;
            let start = Instant::now();
            let res = run_client(&estop_client, robot_addr.clone(), |c| {
                c.call("engage-estop", serde_json::json!({}))
            })
            .await;
            (start.elapsed(), res)
        };

        // A fixed fan-out of stallers (STALLERS == 3).
        let s0 = run_client(&stallers[0], robot_addr.clone(), |_c| {
            std::thread::sleep(Duration::from_secs(STALL_SECS));
        });
        let s1 = run_client(&stallers[1], robot_addr.clone(), |_c| {
            std::thread::sleep(Duration::from_secs(STALL_SECS));
        });
        let s2 = run_client(&stallers[2], robot_addr.clone(), |_c| {
            std::thread::sleep(Duration::from_secs(STALL_SECS));
        });

        let (_, _, _, out) = tokio::join!(s0, s1, s2, estop_fut);
        out
    })
    .await;

    // The e-stop was served + the lease reached the Engaged floor.
    let engaged = estop_res.expect("engage-estop is served despite the stalled sessions");
    assert_eq!(engaged["engaged"], true);
    assert_eq!(engaged["by"], hex::encode(estop_key));

    // THE discriminating assert: the e-stop reached the lease within the small
    // ceiling. A serialized model would block it on a staller's ~6 s session and
    // BLOW this bound (a serialized server fails exactly here).
    assert!(
        elapsed < ESTOP_CEILING,
        "engage-estop took {elapsed:?}, exceeding the {ESTOP_CEILING:?} ceiling — the safety \
         floor was starved by the stalled sessions (a serialized ops plane)"
    );

    // The lease is durably in the Engaged floor (the effect actually happened).
    {
        let lease = r.lease.lock().unwrap();
        assert_eq!(
            lease.estop(),
            &EstopState::Engaged {
                by: hex::encode(estop_key)
            }
        );
    }

    // Hash-chain integrity: the e-stop's receipt landed and the chain verifies
    // (the stallers ran no verb, so exactly one receipt — the e-stop outcome).
    let rx = read_all(&r.receipt_path).expect("read receipts");
    assert_eq!(rx.len(), 1, "the served e-stop is receipted exactly once");
    assert_eq!(rx[0].verb, "engage-estop");
    assert_eq!(rx[0].outcome, ReceiptOutcome::Ok);
    verify_chain(&rx).expect("the receipt chain is intact after the concurrent run");
}

// ── concurrent-append hash-chain integrity ────────────────────────────────────

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn concurrent_appends_keep_the_hash_chain_intact() {
    // Five PAIRED clients run a verb CONCURRENTLY, so the shared hash-chained
    // receipt sink takes five concurrent appends. The sink's brief-append
    // `Mutex` serializes each append atomically, so the interleaved entries still
    // form ONE valid chain with contiguous seqs — the concurrency invariant that
    // replaces the whole-session serialization.
    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([231; 32]).await;
    let robot_key = *robot.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    // Five distinct paired device keys, all bound to OWNER.
    let mut clients = Vec::new();
    for i in 0..5 {
        clients.push(disabled_endpoint([90 + i as u8; 32]).await);
    }
    let bindings: Vec<([u8; 32], _)> = clients
        .iter()
        .map(|c| (*c.id().as_bytes(), OWNER))
        .collect();
    let r = build_robot(dir.path(), robot_key, /*claim_owner=*/ true, &bindings);

    let results = with_serving(&r, &robot, async {
        let f0 = run_client(&clients[0], robot_addr.clone(), |c| {
            c.call("inventory", serde_json::json!({}))
        });
        let f1 = run_client(&clients[1], robot_addr.clone(), |c| {
            c.call("inventory", serde_json::json!({}))
        });
        let f2 = run_client(&clients[2], robot_addr.clone(), |c| {
            c.call("inventory", serde_json::json!({}))
        });
        let f3 = run_client(&clients[3], robot_addr.clone(), |c| {
            c.call("inventory", serde_json::json!({}))
        });
        let f4 = run_client(&clients[4], robot_addr.clone(), |c| {
            c.call("inventory", serde_json::json!({}))
        });
        let (r0, r1, r2, r3, r4) = tokio::join!(f0, f1, f2, f3, f4);
        [r0, r1, r2, r3, r4]
    })
    .await;

    // Every concurrent inventory succeeded.
    for res in &results {
        assert!(
            res.as_ref().expect("inventory served")["arch"].is_string(),
            "each concurrent paired inventory is served"
        );
    }

    // Exactly five receipts, all Ok, contiguous seqs, chain intact — proof the
    // concurrent appends serialized correctly at the shared sink.
    let rx = read_all(&r.receipt_path).expect("read receipts");
    assert_eq!(rx.len(), 5, "five concurrent verbs → five receipts");
    assert!(rx
        .iter()
        .all(|e| e.verb == "inventory" && e.outcome == ReceiptOutcome::Ok));
    for (i, e) in rx.iter().enumerate() {
        assert_eq!(
            e.seq, i as u64,
            "seqs are contiguous 0..5 under concurrency"
        );
    }
    verify_chain(&rx).expect("the hash chain is intact under concurrent appends");
}

// ── lease reconnect e2e (stable per-pairing token; e-stop persists) ───────────

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn estop_persists_across_a_reconnect_and_a_different_token_cannot_take_the_floor_over_iroh() {
    // The lease over reconnects, proven over REAL iroh: the engager token is the
    // STABLE per-pairing device key (`caller.id`), not the ephemeral QUIC
    // connection. Two DIFFERENT connections from the SAME device key present the
    // SAME token (so a reconnect re-engages under it); e-stop STATE persists across
    // the reconnect; a DIFFERENT paired device key cannot take the floor.
    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([232; 32]).await;
    let owner_client = disabled_endpoint([71; 32]).await; // token A (reconnects)
    let other_client = disabled_endpoint([72; 32]).await; // token B (different key)
    let owner_key = *owner_client.id().as_bytes();
    let other_key = *other_client.id().as_bytes();
    let robot_key = *robot.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    // BOTH device keys map to OWNER (both PAIRED so both reach the e-stop floor),
    // but they are DIFFERENT tokens (the token is the device key, not the account).
    let r = build_robot(
        dir.path(),
        robot_key,
        /*claim_owner=*/ true,
        &[(owner_key, OWNER), (other_key, OWNER)],
    );

    let (first, reengage, persisted, cleared_reengage, other_engage, final_estop) =
        with_serving(&r, &robot, async {
            // Connection 1 (token A): engage the floor.
            let first = run_client(&owner_client, robot_addr.clone(), |c| {
                c.call("engage-estop", serde_json::json!({}))
            })
            .await;

            // Connection 2 (token A, a NEW QUIC connection — the reconnect): re-engage.
            // The response echoes the CALLER identity, so its `by` == token A proves
            // this second, distinct connection authenticated as the SAME stable token.
            let reengage = run_client(&owner_client, robot_addr.clone(), |c| {
                c.call("engage-estop", serde_json::json!({}))
            })
            .await;
            // The floor PERSISTED across the reconnect: the new connection did not
            // reset it (idempotent-keep-first → the lease engager is still token A).
            let persisted = r.lease.lock().unwrap().estop().clone();

            // Clear the floor test-side (no clear verb yet), then a THIRD connection
            // from token A re-engages as the FIRST engager after the clear.
            r.lease.lock().unwrap().clear_estop();
            let cleared_reengage = run_client(&owner_client, robot_addr.clone(), |c| {
                c.call("engage-estop", serde_json::json!({}))
            })
            .await;

            // Connection from token B (a DIFFERENT paired key) while the floor is up:
            // it engages successfully (any paired session may) but does NOT take the
            // floor from token A (idempotent-keep-first — the lease keeps token A).
            let other_engage = run_client(&other_client, robot_addr.clone(), |c| {
                c.call("engage-estop", serde_json::json!({}))
            })
            .await;
            let final_estop = r.lease.lock().unwrap().estop().clone();

            (
                first,
                reengage,
                persisted,
                cleared_reengage,
                other_engage,
                final_estop,
            )
        })
        .await;

    // Connection 1 engaged; the response echoes the caller = token A.
    let f = first.expect("connection 1 engages the floor");
    assert_eq!(f["engaged"], true);
    assert_eq!(
        f["by"],
        hex::encode(owner_key),
        "connection 1 authenticated as token A"
    );

    // Connection 2 (a distinct reconnect) authenticated as the SAME stable token A —
    // the engager is the per-pairing device key, NOT the ephemeral QUIC connection.
    let re = reengage.expect("the reconnect re-engages");
    assert_eq!(
        re["by"],
        hex::encode(owner_key),
        "the reconnect (a NEW connection) presents the SAME stable per-pairing token (device key A)"
    );
    // e-stop STATE persisted across the reconnect (the new connection did not drop
    // the floor).
    assert_eq!(
        persisted,
        EstopState::Engaged {
            by: hex::encode(owner_key)
        },
        "e-stop state persists across the reconnect (still engaged by token A)"
    );

    // The third connection (token A, after the clear) also authenticated as token A.
    let cr = cleared_reengage.expect("connection 3 re-engages after the clear");
    assert_eq!(
        cr["by"],
        hex::encode(owner_key),
        "a reconnect after a clear presents the SAME stable token (device key A)"
    );

    // Token B engaged (any paired session may); its response echoes ITS OWN caller
    // id (token B), but the LEASE floor stays owned by token A.
    let ob = other_engage.expect("token B may engage the floor");
    assert_eq!(ob["engaged"], true);
    assert_eq!(
        ob["by"],
        hex::encode(other_key),
        "the e-stop response echoes the calling token (B)"
    );

    // The durable lease state proves a DIFFERENT token could NOT take the floor:
    // it is engaged by token A throughout (idempotent-keep-first).
    assert_eq!(
        final_estop,
        EstopState::Engaged {
            by: hex::encode(owner_key)
        },
        "a DIFFERENT token cannot take the e-stop floor from the first engager (token A)"
    );

    // Every engage was receipted and the chain is intact (four engage-estop calls).
    let rx = read_all(&r.receipt_path).expect("read receipts");
    assert_eq!(rx.len(), 4, "four engage-estop calls → four receipts");
    assert!(rx
        .iter()
        .all(|e| e.verb == "engage-estop" && e.outcome == ReceiptOutcome::Ok));
    // The first two engages carry token A, the last (after clear) also A, the
    // token-B call carries token B (the CALLER identity is the device key).
    assert_eq!(rx[0].caller, hex::encode(owner_key));
    assert_eq!(rx[3].caller, hex::encode(other_key));
    verify_chain(&rx).expect("the receipt chain is intact across the reconnects");
}

/// Outgoing demand waits use control workers, leaving inbound ops independent.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn shared_endpoint_outbound_saturation_does_not_delay_estop_delivery() {
    use cerulion_netd::iroh_plane::IrohMirrorPlane;
    use cerulion_netd::mirror::MirrorPlane;
    use cerulion_netd::registry::TopicKey;
    use cerulion_netd::wan::{WanRegistry, WanRobot};
    use std::collections::HashMap;
    use std::sync::Arc;

    const OUTBOUND_CLIENTS: usize = 32;
    let dir = tempfile::tempdir().unwrap();
    let robot_seed = [233; 32];
    let robot = disabled_endpoint(robot_seed).await;
    let estop_client = disabled_endpoint([73; 32]).await;
    let estop_key = *estop_client.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());
    let r = build_robot(
        dir.path(),
        *robot.id().as_bytes(),
        true,
        &[(estop_key, OWNER)],
    );
    let manager = cerulion_core::TransportManager::init_for_test(
        cerulion_core::TransportConfig::default(),
        cerulion_core::testing::iceoryx_test_config(),
    )
    .unwrap();
    let socket = dir.path().join("outbound.sock");
    let service = cerulion_netd::shared_endpoint::OutboundServer::start(
        socket.clone(),
        robot.clone(),
        tokio::runtime::Handle::current(),
        robot_seed,
        manager.clone(),
    )
    .unwrap();
    let stalled = disabled_endpoint([234; 32]).await;
    let stalled_id = stalled.id();
    let addresses: Vec<_> = stalled
        .bound_sockets()
        .iter()
        .map(|address| match address {
            std::net::SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
                std::net::SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, v4.port()))
            }
            std::net::SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
                std::net::SocketAddr::from((std::net::Ipv6Addr::LOCALHOST, v6.port()))
            }
            address => *address,
        })
        .collect();
    let (accepted_tx, mut accepted_rx) = tokio::sync::mpsc::channel(OUTBOUND_CLIENTS);
    let staller = tokio::spawn(async move {
        let mut connections = Vec::new();
        while let Some(accepted) = cerulion_link::accept_one(&stalled).await.unwrap() {
            connections.push(accepted.connection);
            if accepted_tx.send(()).await.is_err() {
                break;
            }
        }
    });
    let mut workers = Vec::new();
    for _ in 0..OUTBOUND_CLIENTS {
        let plane = IrohMirrorPlane::new_shared(
            manager.clone(),
            Arc::new(WanRegistry::new(
                HashMap::from([(
                    "stalled".into(),
                    WanRobot {
                        eid: stalled_id,
                        direct_addrs: addresses.clone(),
                    },
                )]),
                robot_seed,
                cerulion_link::RelayConfig::Disabled,
            )),
            socket.clone(),
        )
        .unwrap();
        workers.push(std::thread::spawn(move || {
            plane.ensure_mirror(&TopicKey::new("stalled", "/saturated"), 7)
        }));
    }
    common::bounded("all outbound demands connected", async {
        for _ in 0..OUTBOUND_CLIENTS {
            accepted_rx.recv().await.expect("outgoing wire connection");
        }
    })
    .await;
    assert_eq!(service.active_clients().unwrap(), OUTBOUND_CLIENTS);
    let started = Instant::now();
    let engaged = with_serving(
        &r,
        &robot,
        run_client(&estop_client, robot_addr, |client| {
            client.call("engage-estop", serde_json::json!({}))
        }),
    )
    .await
    .expect("inbound e-stop delivered during outbound saturation");
    eprintln!(
        "estop_outbound_saturation: estop_delay_us={}",
        started.elapsed().as_micros()
    );
    assert!(started.elapsed() < ESTOP_CEILING);
    assert_eq!(engaged["engaged"], true);
    assert_eq!(
        r.lease.lock().unwrap().estop(),
        &EstopState::Engaged {
            by: hex::encode(estop_key),
        }
    );
    let receipts = read_all(&r.receipt_path).unwrap();
    assert_eq!(receipts.len(), 1);
    assert_eq!(receipts[0].verb, "engage-estop");
    assert_eq!(receipts[0].outcome, ReceiptOutcome::Ok);
    verify_chain(&receipts).unwrap();
    staller.abort();
    let _ = staller.await;
    // Each close duration goes to this test's own output, so any run, a CI run
    // included, shows where its teardown spent its time.
    let closing = Instant::now();
    tokio::task::spawn_blocking(move || {
        drop(service);
        for worker in workers {
            assert!(worker.join().unwrap().is_err());
        }
    })
    .await
    .unwrap();
    let drop_service_us = closing.elapsed().as_micros();
    eprintln!("estop_outbound_saturation: drop_service_us={drop_service_us}");
    let close_robot = Instant::now();
    common::bounded("shared endpoint close", robot.close()).await;
    let close_robot_us = close_robot.elapsed().as_micros();
    eprintln!("estop_outbound_saturation: close_robot_us={close_robot_us}");
    let close_client = Instant::now();
    common::bounded("e-stop client close", estop_client.close()).await;
    let close_client_us = close_client.elapsed().as_micros();
    let close_ms = closing.elapsed().as_millis();
    eprintln!("estop_outbound_saturation: close_client_us={close_client_us} close_ms={close_ms}");
}

/// Run an ops client closure on an OS thread (not tokio's blocking pool) so the
/// client never contends for the robot's blocking pool in starvation tests.
async fn run_client_off_blocking_pool<F, R>(
    client: &cerulion_link::Endpoint,
    robot_addr: cerulion_link::EndpointAddr,
    f: F,
) -> R
where
    F: FnOnce(&mut cerud::client::OpsClient<cerulion_link::QuicOpsStream>) -> R + Send + 'static,
    R: Send + 'static,
{
    let conn = common::bounded(
        "dial",
        cerulion_link::dial(client, robot_addr, cerulion_link::alpn::OPS),
    )
    .await
    .expect("dial ok");
    let (send, recv) = common::bounded("open_bi", cerulion_link::open_frame_stream(&conn))
        .await
        .expect("open_bi ok");
    let ops = cerulion_link::QuicOpsStream::new(send, recv);
    let (tx, rx) = tokio::sync::oneshot::channel();
    let thread = std::thread::spawn(move || {
        let mut client = cerud::client::OpsClient::connect_current(ops).expect("cerud handshake");
        let _ = tx.send(f(&mut client));
    });
    let out = common::bounded("off-pool client task", rx)
        .await
        .expect("off-pool client returned a value");
    let _ = thread.join();
    drop(conn);
    out
}

/// Wait for `conn` to close within `budget` and return its QUIC application
/// close reason bytes if it closed with `ApplicationClosed`. Any other outcome is
/// reported to stderr with the time it took.
async fn wait_app_close_reason(
    conn: &cerulion_link::Connection,
    budget: Duration,
) -> Option<Vec<u8>> {
    let start = Instant::now();
    match tokio::time::timeout(budget, conn.closed()).await {
        Ok(cerulion_link::ConnectionError::ApplicationClosed(close)) => Some(close.reason.to_vec()),
        other => {
            let elapsed = start.elapsed();
            eprintln!("wait_app_close_reason: {other:?} after {elapsed:?} (budget {budget:?})");
            None
        }
    }
}

/// The reason the server closes the connection of `stall` with, at most `within` after
/// its dial began.
///
/// The server announces a close in ONE packet. When that packet is lost, the client sees
/// seconds later that the connection is gone, but not why. So a connection that gives no
/// reason in time is tried again, at most three times in all.
async fn close_reason_of<S, F>(mut stall: impl FnMut() -> F, within: Duration) -> Option<Vec<u8>>
where
    F: std::future::Future<Output = (cerulion_link::Connection, S)>,
{
    for _ in 0..3 {
        let until = Instant::now() + within;
        let (conn, _streams) = stall().await;
        let left = until.saturating_duration_since(Instant::now());
        let reason = wait_app_close_reason(&conn, left).await;
        if reason.is_some() {
            return reason;
        }
    }
    None
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn bootstrap_session_completes_normally_within_first_frame_deadline() {
    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([235; 32]).await;
    let peer = disabled_endpoint([75; 32]).await;
    let peer_key = *peer.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    let r = build_robot(dir.path(), *robot.id().as_bytes(), true, &[]);
    let viewer_account = cerulion_pairing::format::AccountId([21; 32]);
    let pres_hex = common::viewer_presentation_hex(viewer_account, peer_key);

    let paired = with_serving(&r, &robot, async {
        run_client(&peer, robot_addr.clone(), move |c| {
            c.call(
                "pair",
                serde_json::json!({ "presentation_postcard": pres_hex }),
            )
        })
        .await
    })
    .await
    .expect("unpaired bootstrap pair verb completes promptly within first-frame deadline");

    assert_eq!(paired["paired"], true);
    assert_eq!(
        r.classify
            .classify_accept(cerulion_link::alpn::OPS, &peer_key),
        cerulion_remoted::AcceptDecision::OpsAdmit
    );

    let rx = read_all(&r.receipt_path).expect("read receipts");
    assert_eq!(
        rx.len(),
        2,
        "mutating pair writes intent + outcome receipts"
    );
    verify_chain(&rx).expect("receipt chain intact");

    common::bounded("robot close", robot.close()).await;
    common::bounded("peer close", peer.close()).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn estop_is_served_under_600_stalled_bootstrap_sessions_within_bound() {
    use std::sync::Arc;

    const STALLED_CONNECTIONS: usize = 600;
    const UNPAIRED_CAP: usize = 64;
    const EXCESS_CONNECTIONS: usize = STALLED_CONNECTIONS - UNPAIRED_CAP;
    const MIN_ACTIVE_STALLERS: usize = UNPAIRED_CAP;
    const CLIENT_ENDPOINTS: usize = 6;
    const MAX_CONCURRENT_DIALS: usize = 12;

    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([240; 32]).await;
    let estop_client = disabled_endpoint([74; 32]).await;
    let estop_key = *estop_client.id().as_bytes();
    let robot_key = *robot.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    let r = build_robot(dir.path(), robot_key, true, &[(estop_key, OWNER)]);

    // Multiplex 600 real QUIC connections across 6 unpaired endpoints so macOS's
    // 256-FD soft limit is respected while establishing 600 distinct connections.
    let mut endpoints = Vec::with_capacity(CLIENT_ENDPOINTS);
    for i in 0..CLIENT_ENDPOINTS {
        endpoints.push(Arc::new(disabled_endpoint([100 + i as u8; 32]).await));
    }

    let (cap_refused, held_open_before, held_open_after, elapsed, estop_res) =
        with_serving(&r, &robot, async {
            let dial_gate = Arc::new(tokio::sync::Semaphore::new(MAX_CONCURRENT_DIALS));

            // 1. Fill all 64 unpaired permits with stalled bootstrap sessions
            //    that complete the cerud Hello handshake and then park inside
            //    `serve_connection` on the blocking pool (120 s session
            //    deadline). Reading Ack proves synchronously that every permit
            //    is held and guarantees these 64 stalled peers stay alive
            //    through the excess flood and the `engage-estop` measurement.
            let hello = serde_json::to_vec(&cerud::protocol::Hello::current()).unwrap();
            let hello_len = (hello.len() as u32).to_be_bytes();
            let mut active_tasks = tokio::task::JoinSet::new();
            for idx in 0..UNPAIRED_CAP {
                let ep = Arc::clone(&endpoints[idx % CLIENT_ENDPOINTS]);
                let addr = robot_addr.clone();
                let gate = Arc::clone(&dial_gate);
                let hello = hello.clone();
                active_tasks.spawn(async move {
                    let _permit = gate.acquire_owned().await.unwrap();
                    let conn = cerulion_link::dial(&ep, addr, cerulion_link::alpn::OPS)
                        .await
                        .expect("active bootstrap staller dial completes TLS");
                    let (mut send, mut recv) = cerulion_link::open_frame_stream(&conn)
                        .await
                        .expect("active bootstrap staller open_bi");
                    send.write_all(&hello_len)
                        .await
                        .expect("write bootstrap hello len");
                    send.write_all(&hello).await.expect("write bootstrap hello");
                    let mut ack_len_buf = [0u8; 4];
                    recv.read_exact(&mut ack_len_buf)
                        .await
                        .expect("read bootstrap ack len");
                    let ack_len = u32::from_be_bytes(ack_len_buf) as usize;
                    let mut ack_buf = vec![0u8; ack_len];
                    recv.read_exact(&mut ack_buf)
                        .await
                        .expect("read bootstrap ack");
                    let reply: cerud::protocol::HandshakeReply =
                        serde_json::from_slice(&ack_buf).expect("decode bootstrap ack");
                    assert!(
                        matches!(reply, cerud::protocol::HandshakeReply::Ack { .. }),
                        "expected Ack for stalled bootstrap peer, got {reply:?}"
                    );
                    (conn, send, recv)
                });
            }
            let mut held = Vec::with_capacity(UNPAIRED_CAP);
            while let Some(res) = active_tasks.join_next().await {
                held.push(res.expect("active staller task did not panic"));
            }

            // 2. Flood the remaining 536 unpaired bootstrap connections (600
            //    total) with 1-byte stallers and confirm each hits the
            //    64-permit cap.
            let mut excess_tasks = tokio::task::JoinSet::new();
            for idx in UNPAIRED_CAP..STALLED_CONNECTIONS {
                let ep = Arc::clone(&endpoints[idx % CLIENT_ENDPOINTS]);
                let addr = robot_addr.clone();
                let gate = Arc::clone(&dial_gate);
                excess_tasks.spawn(async move {
                    let _permit = gate.acquire_owned().await.unwrap();
                    let stall = || async {
                        let conn = cerulion_link::dial(&ep, addr.clone(), cerulion_link::alpn::OPS)
                            .await
                            .expect("excess unpaired dial completes TLS");
                        let stream = cerulion_link::open_frame_stream(&conn).await;
                        if let Ok((mut send, recv)) = stream {
                            let _ = send.write_all(&[0x00]).await;
                            return (conn, Some((send, recv)));
                        }
                        (conn, None)
                    };
                    close_reason_of(stall, Duration::from_secs(5)).await
                });
            }
            let mut cap_refused = 0usize;
            while let Some(res) = excess_tasks.join_next().await {
                if res.expect("excess dial task did not panic").as_deref()
                    == Some(b"unpaired session cap".as_slice())
                {
                    cap_refused += 1;
                }
            }

            let held_open_before = held
                .iter()
                .filter(|(conn, _, _)| conn.close_reason().is_none())
                .count();

            let start = Instant::now();
            let res = tokio::time::timeout(
                ESTOP_CEILING + Duration::from_secs(2),
                run_client_off_blocking_pool(&estop_client, robot_addr.clone(), |c| {
                    c.call("engage-estop", serde_json::json!({}))
                }),
            )
            .await;
            let elapsed = start.elapsed();

            let held_open_after = held
                .iter()
                .filter(|(conn, _, _)| conn.close_reason().is_none())
                .count();

            drop(held);
            (cap_refused, held_open_before, held_open_after, elapsed, res)
        })
        .await;

    let engaged = estop_res
        .expect("engage-estop did not time out behind 600 stalled bootstrap sessions")
        .expect("engage-estop succeeded");
    assert_eq!(engaged["engaged"], true);
    assert_eq!(engaged["by"], hex::encode(estop_key));
    assert!(
        elapsed < ESTOP_CEILING,
        "engage-estop took {elapsed:?}, exceeding {ESTOP_CEILING:?} under 600 stalled bootstrap sessions"
    );
    assert_eq!(
        held_open_before, UNPAIRED_CAP,
        "all {UNPAIRED_CAP} stalled bootstrap peers must be open before engage-estop, got {held_open_before}"
    );
    assert!(
        (MIN_ACTIVE_STALLERS..=UNPAIRED_CAP).contains(&held_open_after),
        "at least {MIN_ACTIVE_STALLERS} (and at most {UNPAIRED_CAP}) stalled bootstrap peers must \
         still hold their connections after engage-estop completes, got {held_open_after}"
    );
    assert_eq!(
        cap_refused, EXCESS_CONNECTIONS,
        "all {EXCESS_CONNECTIONS} excess unpaired connections must hit the unpaired session cap, \
         got {cap_refused}"
    );

    {
        let lease = r.lease.lock().unwrap();
        assert_eq!(
            lease.estop(),
            &EstopState::Engaged {
                by: hex::encode(estop_key)
            }
        );
    }
    let rx = read_all(&r.receipt_path).expect("read receipts");
    assert_eq!(rx.len(), 1);
    assert_eq!(rx[0].verb, "engage-estop");
    assert_eq!(rx[0].outcome, ReceiptOutcome::Ok);
    verify_chain(&rx).expect("receipt chain intact");

    common::bounded("robot endpoint close", robot.close()).await;
    common::bounded("estop client close", estop_client.close()).await;
    for ep in endpoints {
        common::bounded("staller endpoint close", ep.close()).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn stalled_refused_and_skeleton_connections_share_the_unpaired_cap() {
    // A stalled connection takes its permit a moment after its dial returns. A machine
    // that stops in that moment lets the 65th in first, so that attempt says nothing
    // about the cap and a fresh robot is tried. With a wrong cap the 65th gets in on
    // every attempt.
    const ATTEMPTS: usize = 3;
    for attempt in 1..=ATTEMPTS {
        if the_65th_connection_is_refused(attempt == ATTEMPTS).await {
            return;
        }
    }
}

/// One attempt. `false` when the 65th connection got a permit before one of the 64, which
/// fails the test on the `last` attempt.
async fn the_65th_connection_is_refused(last: bool) -> bool {
    use std::sync::Arc;

    const UNPAIRED_CAP: usize = 64;
    /// A refusal at the cap comes at once; the 10 s handshake deadline is no refusal.
    /// It is asked for up to three times, so a paused machine costs one try.
    const CAP_CLOSE_WAIT: Duration = Duration::from_secs(2);
    const CAP_REASON: &[u8] = b"unpaired session cap";
    const CLIENT_ENDPOINTS: usize = 4;
    // All four loopback client endpoints share 127.0.0.1, so cap concurrent
    // dials at PER_SOURCE_PENDING (4) to stay within the pre-TLS IP admission cap.
    const MAX_CONCURRENT_DIALS: usize = 4;

    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([241; 32]).await;
    let estop_client = disabled_endpoint([76; 32]).await;
    let estop_key = *estop_client.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    let r = build_robot(
        dir.path(),
        *robot.id().as_bytes(),
        true,
        &[(estop_key, OWNER)],
    );

    let mut endpoints = Vec::with_capacity(CLIENT_ENDPOINTS);
    for i in 0..CLIENT_ENDPOINTS {
        endpoints.push(Arc::new(disabled_endpoint([110 + i as u8; 32]).await));
    }
    let extra_unpaired = disabled_endpoint([119; 32]).await;

    let (refused_65th_wire, refused_65th_ops, held_open_after, elapsed, estop_res) =
        with_serving(&r, &robot, async {
            // Saturate all 64 permits with stalled refused wire connections
            // (unpaired peer on cerulion/wire/2 -> Refuse -> skeleton report
            // bounded by 10 s HANDSHAKE_DEADLINE).
            let dial_gate = Arc::new(tokio::sync::Semaphore::new(MAX_CONCURRENT_DIALS));
            let mut dial_tasks = tokio::task::JoinSet::new();
            for idx in 0..UNPAIRED_CAP {
                let ep = Arc::clone(&endpoints[idx % CLIENT_ENDPOINTS]);
                let addr = robot_addr.clone();
                let gate = Arc::clone(&dial_gate);
                dial_tasks.spawn(async move {
                    let _permit = gate.acquire_owned().await.unwrap();
                    let conn = cerulion_link::dial(&ep, addr, cerulion_link::alpn::WIRE)
                        .await
                        .expect("refused wire dial completes TLS");
                    let (send, recv) = cerulion_link::open_frame_stream(&conn)
                        .await
                        .expect("open_bi on refused wire connection");
                    (conn, send, recv)
                });
            }
            let mut held = Vec::with_capacity(UNPAIRED_CAP);
            while let Some(res) = dial_tasks.join_next().await {
                held.push(res.expect("dial task did not panic"));
            }

            // Let all 64 handlers classify and acquire their permits.
            tokio::time::sleep(Duration::from_millis(150)).await;

            // The 65th refused wire connection AND a 65th unpaired ops
            // bootstrap connection must both be closed immediately with
            // `unpaired session cap`.
            let dial = |alpn: &'static [u8]| {
                let addr = robot_addr.clone();
                let peer = &extra_unpaired;
                async move {
                    let conn =
                        common::bounded("dial the 65th", cerulion_link::dial(peer, addr, alpn))
                            .await
                            .expect("65th TLS completes");
                    (conn, ())
                }
            };
            let refused_65th_wire =
                close_reason_of(|| dial(cerulion_link::alpn::WIRE), CAP_CLOSE_WAIT).await;
            let refused_65th_ops =
                close_reason_of(|| dial(cerulion_link::alpn::OPS), CAP_CLOSE_WAIT).await;

            // Paired engage-estop is exempt from the shared 64-permit cap.
            let start = Instant::now();
            let res = run_client_off_blocking_pool(&estop_client, robot_addr.clone(), |c| {
                c.call("engage-estop", serde_json::json!({}))
            })
            .await;
            let elapsed = start.elapsed();

            let held_open_after = held
                .iter()
                .filter(|(conn, _, _)| conn.close_reason().is_none())
                .count();

            drop(held);
            (
                refused_65th_wire,
                refused_65th_ops,
                held_open_after,
                elapsed,
                res,
            )
        })
        .await;

    let judged = refused_65th_wire.as_deref() == Some(CAP_REASON)
        && refused_65th_ops.as_deref() == Some(CAP_REASON)
        && held_open_after == UNPAIRED_CAP;
    if judged || last {
        assert_eq!(
            held_open_after, UNPAIRED_CAP,
            "all {UNPAIRED_CAP} stalled refused wire connections must remain open through engage-estop, got {held_open_after}"
        );

        assert_eq!(
            refused_65th_wire.as_deref(),
            Some(CAP_REASON),
            "65th refused wire connection must be closed at the unpaired cap"
        );
        assert_eq!(
            refused_65th_ops.as_deref(),
            Some(CAP_REASON),
            "ops bootstrap must share the same 64-permit cap with refused/skeleton connections"
        );
        let engaged = estop_res.expect("paired engage-estop is exempt from the unpaired cap");
        assert_eq!(engaged["engaged"], true);
        assert_eq!(engaged["by"], hex::encode(estop_key));
        assert!(
            elapsed < ESTOP_CEILING,
            "engage-estop took {elapsed:?}, exceeding {ESTOP_CEILING:?}"
        );
    }

    common::bounded("robot close", robot.close()).await;
    common::bounded("estop client close", estop_client.close()).await;
    common::bounded("extra client close", extra_unpaired.close()).await;
    for ep in endpoints {
        common::bounded("staller endpoint close", ep.close()).await;
    }
    judged
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn bootstrap_first_frame_deadline_closes_one_byte_staller_and_frees_permit() {
    use std::sync::Arc;

    const UNPAIRED_CAP: usize = 64;
    const CLIENT_ENDPOINTS: usize = 4;
    // All four loopback client endpoints share 127.0.0.1, so cap concurrent
    // dials at PER_SOURCE_PENDING (4) to stay within the pre-TLS IP admission cap.
    const MAX_CONCURRENT_DIALS: usize = 4;

    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([242; 32]).await;
    let staller = disabled_endpoint([77; 32]).await;
    let next_peer = disabled_endpoint([78; 32]).await;
    let next_peer_key = *next_peer.id().as_bytes();
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    let mut r = build_robot(dir.path(), *robot.id().as_bytes(), true, &[]);
    // Leave OPS_SESSION_DEADLINE at 120 s; shorten ONLY the bootstrap
    // first-frame deadline so 0-byte, 1-byte, and mid-payload stallers are
    // closed in ~300 ms rather than 120 s.
    r.ops = ops_with_first_frame_deadline(&r, Duration::from_millis(300));

    let mut pool = Vec::with_capacity(CLIENT_ENDPOINTS);
    for i in 0..CLIENT_ENDPOINTS {
        pool.push(Arc::new(disabled_endpoint([120 + i as u8; 32]).await));
    }

    let viewer_account = cerulion_pairing::format::AccountId([22; 32]);
    let pres_hex = common::viewer_presentation_hex(viewer_account, next_peer_key);

    let (zero_byte_reason, one_byte_reason, mid_payload_reason, next_peer_res) =
        with_serving(&r, &robot, async {
            // A server that is late on the 300 ms is late in every try. A paused machine or
            // a lost close packet costs one try.
            let prompt = Duration::from_secs(3);
            let dial = |what: &'static str| {
                let addr = robot_addr.clone();
                let staller = &staller;
                async move {
                    common::bounded(
                        what,
                        cerulion_link::dial(staller, addr, cerulion_link::alpn::OPS),
                    )
                    .await
                    .expect(what)
                }
            };

            // 1. 0-byte staller (never opens a bidi stream).
            let r0 = close_reason_of(
                || async { (dial("dial 0-byte").await, ()) },
                prompt,
            )
            .await;

            // 2. 1-byte staller (opens bidi stream, sends 1 byte of prefix).
            let r1 = close_reason_of(
                || async {
                    let conn = dial("dial 1-byte").await;
                    let (mut send, recv) =
                        common::bounded("open_bi 1-byte", cerulion_link::open_frame_stream(&conn))
                            .await
                            .expect("open_bi 1-byte");
                    send.write_all(&[0x00]).await.expect("write 1 byte");
                    (conn, (send, recv))
                },
                prompt,
            )
            .await;

            // 3. Mid-payload staller (sends 4-byte length = 64 + 4 bytes of payload).
            let r2 = close_reason_of(
                || async {
                    let conn = dial("dial mid-payload").await;
                    let (mut send, recv) = common::bounded(
                        "open_bi mid-payload",
                        cerulion_link::open_frame_stream(&conn),
                    )
                    .await
                    .expect("open_bi mid-payload");
                    send.write_all(&[0, 0, 0, 64, b'{', b'"', b'x', b'"'])
                        .await
                        .expect("write partial payload");
                    (conn, (send, recv))
                },
                prompt,
            )
            .await;

            // 4. Fill all 64 permits with 1-byte stallers, wait for the 300 ms
            //    first-frame deadline to close them and free all permits, then
            //    verify a subsequent unpaired peer completes `pair`.
            let dial_gate = Arc::new(tokio::sync::Semaphore::new(MAX_CONCURRENT_DIALS));
            let mut tasks = tokio::task::JoinSet::new();
            for idx in 0..UNPAIRED_CAP {
                let ep = Arc::clone(&pool[idx % CLIENT_ENDPOINTS]);
                let addr = robot_addr.clone();
                let gate = Arc::clone(&dial_gate);
                tasks.spawn(async move {
                    let _permit = gate.acquire_owned().await.unwrap();
                    let conn = cerulion_link::dial(&ep, addr, cerulion_link::alpn::OPS)
                        .await
                        .expect("dial staller wave");
                    if let Ok((mut send, recv)) = cerulion_link::open_frame_stream(&conn).await {
                        let _ = send.write_all(&[0x00]).await;
                        (conn, Some((send, recv)))
                    } else {
                        (conn, None)
                    }
                });
            }
            let mut wave = Vec::with_capacity(UNPAIRED_CAP);
            while let Some(res) = tasks.join_next().await {
                wave.push(res.expect("wave task"));
            }
            // `Reset`: the server forgot the connection and its close packet was lost. It is
            // closed all the same, but a lost packet must stay the exception.
            let mut lost_notices = 0;
            for (wave_idx, (conn, _)) in wave.iter().enumerate() {
                match tokio::time::timeout(CLOSE_WAIT, conn.closed()).await {
                    Ok(cerulion_link::ConnectionError::ApplicationClosed(close)) => assert_eq!(
                        &close.reason[..],
                        b"ops bootstrap first-frame deadline",
                        "every 1-byte staller must close on the first-frame deadline (wave {wave_idx})"
                    ),
                    Ok(cerulion_link::ConnectionError::Reset) => lost_notices += 1,
                    other => panic!("1-byte staller {wave_idx} was not closed: {other:?}"),
                }
            }
            assert!(
                lost_notices <= UNPAIRED_CAP / 4,
                "{lost_notices} of {UNPAIRED_CAP} stallers never heard why they were closed"
            );
            drop(wave);

            let next_peer_res = run_client(&next_peer, robot_addr.clone(), move |c| {
                c.call(
                    "pair",
                    serde_json::json!({ "presentation_postcard": pres_hex }),
                )
            })
            .await;

            (r0, r1, r2, next_peer_res)
        })
        .await;

    assert_eq!(
        zero_byte_reason.as_deref(),
        Some(b"ops bootstrap first-frame deadline".as_slice())
    );
    assert_eq!(
        one_byte_reason.as_deref(),
        Some(b"ops bootstrap first-frame deadline".as_slice())
    );
    assert_eq!(
        mid_payload_reason.as_deref(),
        Some(b"ops bootstrap first-frame deadline".as_slice())
    );
    let paired = next_peer_res.expect("subsequent bootstrap peer succeeds after permits are freed");
    assert_eq!(paired["paired"], true);

    common::bounded("robot close", robot.close()).await;
    common::bounded("staller close", staller.close()).await;
    common::bounded("next peer close", next_peer.close()).await;
    for ep in pool {
        common::bounded("pool close", ep.close()).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn bootstrap_first_frame_error_arms() {
    let dir = tempfile::tempdir().unwrap();
    let robot = disabled_endpoint([243; 32]).await;
    let peer = disabled_endpoint([79; 32]).await;
    let robot_addr = loopback_addr(robot.id(), &robot.bound_sockets());

    let mut r = build_robot(dir.path(), *robot.id().as_bytes(), true, &[]);
    // A first-frame deadline far past every wait below: each arm must close on
    // its own error, so a close that waited for the deadline is the 60 s wrong
    // path against a 30 s wait.
    r.ops = ops_with_first_frame_deadline(&r, Duration::from_secs(60));

    let (eof_reason, huge_closed, poisoned_reason) = with_serving(&r, &robot, async {
        // 1. Clean EOF mid-prefix -> closed promptly with incomplete first frame.
        let open = |what: &'static str| {
            let addr = robot_addr.clone();
            let peer = &peer;
            async move {
                let conn = common::bounded(
                    what,
                    cerulion_link::dial(peer, addr, cerulion_link::alpn::OPS),
                )
                .await
                .expect(what);
                let (send, recv) = common::bounded(what, cerulion_link::open_frame_stream(&conn))
                    .await
                    .expect(what);
                (conn, send, recv)
            }
        };
        let eof_reason = close_reason_of(
            || async {
                let (conn, mut send, recv) = open("open eof").await;
                send.write_all(&[0x00]).await.expect("write 1 byte");
                send.finish().expect("finish mid-prefix");
                (conn, (send, recv))
            },
            CLOSE_WAIT,
        )
        .await;

        // 2. Declared length > MAX_FRAME_BYTES -> preloads only 4 bytes and
        //    cerud::protocol::read_frame rejects with FrameTooLarge without
        //    allocating len bytes or waiting for payload bytes.
        let (_c_huge, mut s_huge, mut r_huge) = open("open huge").await;
        let huge_len = (cerud::protocol::MAX_FRAME_BYTES as u32) + 1;
        s_huge
            .write_all(&huge_len.to_be_bytes())
            .await
            .expect("write oversized length prefix");
        // The server closes the stream without sending any Ack bytes after
        // cerud rejects FrameTooLarge, without waiting for 16 MiB of payload.
        let mut buf = [0u8; 64];
        let huge_closed = matches!(
            tokio::time::timeout(CLOSE_WAIT, r_huge.read(&mut buf)).await,
            Ok(Ok(None)) | Ok(Err(_))
        );

        // 3. ReceiptSinkPoisoned on a bootstrap connection still closes with
        //    `ops receipt sink poisoned` after preloading a valid Hello frame.
        r.ops.poison_receipt_sink_for_test();
        let hello = serde_json::to_vec(&cerud::protocol::Hello::current()).unwrap();
        let hello_len = (hello.len() as u32).to_be_bytes();
        let poisoned_reason = close_reason_of(
            || async {
                let (conn, mut send, recv) = open("open poisoned").await;
                send.write_all(&hello_len).await.expect("write len");
                send.write_all(&hello).await.expect("write hello");
                (conn, (send, recv))
            },
            CLOSE_WAIT,
        )
        .await;

        (eof_reason, huge_closed, poisoned_reason)
    })
    .await;

    assert_eq!(
        eof_reason.as_deref(),
        Some(b"ops bootstrap incomplete first frame".as_slice())
    );
    assert!(
        huge_closed,
        "oversized length prefix must be rejected promptly without waiting for payload"
    );
    assert_eq!(
        poisoned_reason.as_deref(),
        Some(b"ops receipt sink poisoned".as_slice())
    );
    assert!(
        read_all(&r.receipt_path).expect("read receipts").is_empty(),
        "no receipt was written by any rejected bootstrap error arm"
    );

    common::bounded("robot close", robot.close()).await;
    common::bounded("peer close", peer.close()).await;
}
