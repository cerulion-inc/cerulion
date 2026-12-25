// SPDX-License-Identifier: AGPL-3.0-only
//! The live SPDP/SEDP discovery backend — a [`DdsDiscovery`] impl over
//! `ros2-client`/`rustdds`.
//!
//! [`LiveDiscovery::discover`] builds a one-per-process `RawDiscoveryParticipant`,
//! starts the node spinner, and runs a bounded discovery window on one
//! `smol::LocalExecutor` (the demos-bridge pump's exact executor shape). The
//! window harvest has TWO halves (the wire rung):
//!
//! * **Endpoints — a loss-proof DB SNAPSHOT.** At window end we snapshot the
//!   participant's internal DiscoveryDB via rustdds 0.14.2's
//!   [`crate::participant::DiscoveryParticipant::discovered_writers`] /
//!   [`discovered_readers`](crate::participant::DiscoveryParticipant::discovered_readers) accessors
//!   and map each `DiscoveredWriterData`/`DiscoveredReaderData` into a DDS-free
//!   [`DiscoveredEndpoint`] (`snapshot_endpoints` → the pure
//!   `map_snapshot_endpoints`). The DB is maintained by rustdds's own discovery
//!   threads, so this is loss-proof (vs the bounded ros2-client status channel)
//!   AND carries each endpoint's SEDP `USER_DATA` — where the REP-2011 RIHS01
//!   type hash rides. The published cerulion-rustdds fork is retained only for
//!   its participant lease duration knob. Endpoints whose GUID prefix
//!   matches OUR participant's (the discovery node's own parameter-service
//!   readers/writers) are filtered STRUCTURALLY and counted (live P0 fix 2; see
//!   [`crate::DiscoveryResult::own_endpoints_hidden`]) — a GUID match, never a
//!   name heuristic.
//! * **Nodes + participants — the event stream.** The `ros_discovery_info`
//!   `ParticipantEntitiesInfo` node table (the endpoint→node service join) and
//!   remote-participant vendor ids (SPDP, the correlation-mapping key) are still
//!   harvested from the `collect_endpoints` `NodeEvent` loop, which also PACES
//!   the window. That channel is `async_channel::bounded(8)`, so a large graph's
//!   join-burst CAN drop node announcements (the loud
//!   [`crate::wire::should_warn_node_table_miss`] warn keys off exactly that,
//!   per hash-bearing participant): the lossy-channel caveat now applies ONLY to
//!   the node/participant side; the endpoint + type-hash harvest above is
//!   loss-proof. Our OWN node's looped-back PEI is filtered from the table by
//!   participant prefix (`split_off_own_nodes` — the node-side own-filter twin).
//!
//! # Live-peer exercise
//!
//! The window needs a live DDS peer, so its behavior is proven against
//! a real ROS 2 / CycloneDDS graph (the `#[ignore]`d `live_discovery_box_test.rs`,
//! run inside the ROS 2 container). This module compiles cross-platform (macOS +
//! Linux) exactly like the demos bridge.

use std::time::Instant;

use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use futures::{Stream, StreamExt};
use ros2_client::ros2::{policy, QosPolicies, QosPolicyBuilder};
use ros2_client::rustdds::{
    DomainParticipant, DomainParticipantStatusEvent, StatusEvented as _, TopicKind, GUID,
};

use crate::participant::RawDiscoveryParticipant;
use crate::pei_cdr::adapter::PeiCdrAdapter;
use crate::pei_cdr::DecodedPei;
use crate::{
    DdsDiscovery, DdsError, DiscoveredEndpoint, DiscoveredNode, DiscoveredParticipant,
    DiscoveredQos, DiscoveryParams, DiscoveryResult, EndpointKind, QosDurability, QosReliability,
};

/// The production [`DdsDiscovery`] backend. Stateless — a fresh participant is
/// built (and dropped, releasing the one-per-process slot) per `discover` call.
#[derive(Debug, Default, Clone, Copy)]
pub struct LiveDiscovery;

impl DdsDiscovery for LiveDiscovery {
    fn discover(&self, params: &DiscoveryParams) -> Result<DiscoveryResult, DdsError> {
        let participant = RawDiscoveryParticipant::new(params.domain_id, &params.only_networks)?;
        let own_guid = participant.guid();
        let dp = participant.domain_participant();

        // Subscribe directly to ros_discovery_info with our dual-width (16-byte
        // and 24-byte GID) CDR adapter. Because RawDiscoveryParticipant does
        // not build a ros2_client::Context/Node, we publish nothing on
        // ros_discovery_info (avoiding malformed 16-byte PEIs on Humble
        // networks) and avoid ros2_client's compile-time ROS_DISTRO mismatch
        // error.
        let pei_qos = QosPolicyBuilder::new()
            .durability(policy::Durability::TransientLocal)
            .reliable(ros2_client::ros2::Duration::ZERO)
            .history(policy::History::KeepAll)
            .ownership(policy::Ownership::Shared)
            .build();
        let pei_topic = dp
            .create_topic(
                ros2_client::builtin_topics::ros_discovery::TOPIC_NAME.to_string(),
                ros2_client::builtin_topics::ros_discovery::TYPE_NAME.to_string(),
                &pei_qos,
                TopicKind::NoKey,
            )
            .map_err(|e| DdsError::ContextBuild {
                domain_id: params.domain_id,
                cause: format!("create ros_discovery_info topic: {e:?}"),
            })?;
        let pei_subscriber =
            dp.create_subscriber(&pei_qos)
                .map_err(|e| DdsError::ContextBuild {
                    domain_id: params.domain_id,
                    cause: format!("create ros_discovery_info subscriber: {e:?}"),
                })?;
        let pei_reader = pei_subscriber
            .create_simple_datareader_no_key::<DecodedPei, PeiCdrAdapter>(&pei_topic, Some(pei_qos))
            .map_err(|e| DdsError::ContextBuild {
                domain_id: params.domain_id,
                cause: format!("create ros_discovery_info datareader: {e:?}"),
            })?;

        let dds_status_listener = dp.status_listener();
        let deadline = Instant::now() + params.window;

        let (nodes, participants, decode_failures, decoded_samples, closed_early) =
            smol::block_on(async {
                let dds_stream = dds_status_listener.as_async_status_stream();
                // Only a deserialization failure means a malformed sample arrived.
                // Other reader errors (poisoned lock, internal error, unknown key)
                // are not decode failures and are not counted as such.
                let pei_stream = pei_reader.as_async_stream().filter_map(|res| async move {
                match res {
                    Ok(sample) => Some(Ok(sample.into_value())),
                    Err(e) if pei_read_error_is_decode_failure(&e) => Some(Err(format!("{e:?}"))),
                    Err(e) => {
                        tracing::warn!(
                            error = %e,
                            "cerulion_dds: ros_discovery_info reader error (not a decode failure)"
                        );
                        None
                    }
                }
            });
                collect_live_streams(dds_stream, pei_stream, deadline).await
            });
        if closed_early {
            tracing::warn!(
                "cerulion_dds: the discovery status channel closed BEFORE the collection \
                 window elapsed (the node spinner exited early) — the node/participant harvest \
                 may be PARTIAL"
            );
        }
        if decode_failures > 1 {
            tracing::warn!(
                total_failures = decode_failures,
                "cerulion_dds: ros_discovery_info decode failures observed during window"
            );
        }

        let own_prefix: [u8; 12] = own_guid.to_bytes()[..12].try_into().expect("16 >= 12");
        let (nodes, own_nodes_hidden) = split_off_own_nodes(nodes, own_prefix);
        if own_nodes_hidden > 0 {
            tracing::debug!(
                count = own_nodes_hidden,
                "cerulion_dds: our own discovery node hidden from the ros_discovery_info node \
                 table (own-prefix filter)"
            );
        }

        let (endpoints, own_endpoints_hidden) = snapshot_endpoints(dp, own_guid);

        tracing::info!(
            count = endpoints.len(),
            nodes = nodes.len(),
            participants = participants.len(),
            own_hidden = own_endpoints_hidden,
            pei_decode_failures = decode_failures,
            "cerulion_dds: discovery window elapsed"
        );
        Ok(DiscoveryResult {
            endpoints,
            own_endpoints_hidden,
            nodes,
            participants,
            ros_discovery_info_decode_failures: decode_failures,
            ros_discovery_info_decoded_samples: decoded_samples,
        })
    }
}

/// Which ready source the collector serves this round.
enum Picked {
    Pei(Option<Result<DecodedPei, String>>),
    Dds(Option<Box<DomainParticipantStatusEvent>>),
    Deadline,
}

/// Drive the DDS participant-status stream and the dual-width
/// ros_discovery_info stream concurrently until deadline.
///
/// Pure over any two async streams so unit tests can exercise both 16-byte and
/// 24-byte PEIs, decode-failure counting, rate-limited logging, and early
/// stream closure with no live DDS peer.
pub(crate) async fn collect_live_streams<D, P>(
    dds_stream: D,
    pei_stream: P,
    deadline: Instant,
) -> (
    Vec<DiscoveredNode>,
    Vec<DiscoveredParticipant>,
    usize,
    usize,
    bool,
)
where
    D: Stream<Item = DomainParticipantStatusEvent>,
    P: Stream<Item = Result<DecodedPei, String>>,
{
    let mut nodes: Vec<DiscoveredNode> = Vec::new();
    let mut participants: Vec<DiscoveredParticipant> = Vec::new();
    let mut decode_latch = FailureRegimeLatch::new();
    let mut closed_early = false;
    let mut pei_open = true;
    let mut prefer_dds_next = false;
    let mut decoded_samples = 0usize;

    let timer = smol::Timer::at(deadline);
    futures::pin_mut!(dds_stream, pei_stream, timer);

    loop {
        if collect_deadline_reached(Instant::now(), deadline) {
            break;
        }
        let dds_next = dds_stream.next();
        if pei_open {
            let pei_next = pei_stream.next();
            // select is biased toward its first argument, so a
            // ros_discovery_info stream that is always ready would win every
            // round and starve the DDS status stream. Alternate which stream
            // is polled first so each ready stream is served every other round.
            let prefer_dds = prefer_dds_next;
            prefer_dds_next = !prefer_dds_next;
            let picked = if prefer_dds {
                match futures::future::select(
                    futures::future::select(dds_next, pei_next),
                    timer.as_mut(),
                )
                .await
                {
                    futures::future::Either::Left((futures::future::Either::Left((dds, _)), _)) => {
                        Picked::Dds(dds.map(Box::new))
                    }
                    futures::future::Either::Left((
                        futures::future::Either::Right((pei, _)),
                        _,
                    )) => Picked::Pei(pei),
                    futures::future::Either::Right((_, _)) => Picked::Deadline,
                }
            } else {
                match futures::future::select(
                    futures::future::select(pei_next, dds_next),
                    timer.as_mut(),
                )
                .await
                {
                    futures::future::Either::Left((futures::future::Either::Left((pei, _)), _)) => {
                        Picked::Pei(pei)
                    }
                    futures::future::Either::Left((
                        futures::future::Either::Right((dds, _)),
                        _,
                    )) => Picked::Dds(dds.map(Box::new)),
                    futures::future::Either::Right((_, _)) => Picked::Deadline,
                }
            };
            match picked {
                Picked::Pei(Some(Ok(pei))) => {
                    if let Some(suppressed) = decode_latch.on_success() {
                        tracing::info!(
                            suppressed,
                            total_failures = decode_latch.total_failures(),
                            "cerulion_dds: ros_discovery_info decoding recovered"
                        );
                    }
                    decoded_samples += 1;
                    merge_decoded_pei(&mut nodes, &pei);
                }
                Picked::Pei(Some(Err(err))) => match decode_latch.on_failure() {
                    RegimeDecision::Loud => {
                        tracing::warn!(
                            error = %err,
                            "cerulion_dds: rejected ros_discovery_info sample"
                        );
                    }
                    RegimeDecision::StillFailing { total, suppressed } => {
                        tracing::warn!(
                            error = %err,
                            total_failures = total,
                            suppressed,
                            "cerulion_dds: ros_discovery_info decode failures continuing"
                        );
                    }
                    RegimeDecision::Suppressed { suppressed } => {
                        tracing::debug!(
                            error = %err,
                            suppressed,
                            "cerulion_dds: rejected ros_discovery_info sample (suppressed)"
                        );
                    }
                },
                Picked::Pei(None) => {
                    pei_open = false;
                }
                Picked::Dds(Some(event)) => {
                    let event = *event;
                    if let Some(p) = event_participant(&event) {
                        upsert_participant(&mut participants, p);
                    }
                }
                Picked::Dds(None) => {
                    closed_early = true;
                    // The status stream closing ends collection, but samples
                    // already queued on ros_discovery_info are still consumed
                    // first, as they were when that stream was polled first.
                    if pei_open {
                        while !collect_deadline_reached(Instant::now(), deadline) {
                            let Some(Some(item)) =
                                futures::FutureExt::now_or_never(pei_stream.next())
                            else {
                                break;
                            };
                            match item {
                                Ok(pei) => {
                                    if let Some(suppressed) = decode_latch.on_success() {
                                        tracing::info!(
                                            suppressed,
                                            total_failures = decode_latch.total_failures(),
                                            "cerulion_dds: ros_discovery_info decoding recovered"
                                        );
                                    }
                                    decoded_samples += 1;
                                    merge_decoded_pei(&mut nodes, &pei);
                                }
                                Err(err) => match decode_latch.on_failure() {
                                    RegimeDecision::Loud => {
                                        tracing::warn!(
                                            error = %err,
                                            "cerulion_dds: rejected ros_discovery_info sample"
                                        );
                                    }
                                    RegimeDecision::StillFailing { total, suppressed } => {
                                        tracing::warn!(
                                            error = %err,
                                            total_failures = total,
                                            suppressed,
                                            "cerulion_dds: ros_discovery_info decode failures continuing"
                                        );
                                    }
                                    RegimeDecision::Suppressed { suppressed } => {
                                        tracing::debug!(
                                            error = %err,
                                            suppressed,
                                            "cerulion_dds: rejected ros_discovery_info sample (suppressed)"
                                        );
                                    }
                                },
                            }
                        }
                    }
                    break;
                }
                Picked::Deadline => break,
            }
        } else {
            match futures::future::select(dds_next, timer.as_mut()).await {
                futures::future::Either::Left((Some(event), _)) => {
                    if let Some(p) = event_participant(&event) {
                        upsert_participant(&mut participants, p);
                    }
                }
                futures::future::Either::Left((None, _)) => {
                    closed_early = true;
                    break;
                }
                futures::future::Either::Right((_, _)) => break,
            }
        }
    }

    (
        nodes,
        participants,
        decode_latch.total_failures() as usize,
        decoded_samples,
        closed_early,
    )
}

/// True only when a ros_discovery_info reader error is a deserialization
/// failure, i.e. a sample arrived but could not be decoded. Poisoned,
/// Internal and UnknownKey reader errors are not decode failures.
pub(crate) fn pei_read_error_is_decode_failure(e: &ros2_client::ros2::ReadError) -> bool {
    matches!(e, ros2_client::ros2::ReadError::Deserialization { .. })
}

/// Fold one width-agnostic DecodedPei into the node table with snapshot
/// semantics (replaces this participant's prior nodes while leaving other
/// participants untouched).
fn merge_decoded_pei(nodes: &mut Vec<DiscoveredNode>, pei: &DecodedPei) {
    let prefix = pei.participant_prefix;
    nodes.retain(|n| n.participant_prefix != prefix);
    for n in &pei.nodes {
        nodes.push(DiscoveredNode {
            namespace: n.namespace.clone(),
            name: n.name.clone(),
            participant_prefix: prefix,
        });
    }
}

/// Extract a remote participant's vendor identity from an SPDP
/// `ParticipantDiscovered` event, keyed by its 12-byte GUID prefix (the first 12
/// bytes of its 16-byte GUID). Returns `None` for any other status event.
/// `DomainParticipantStatusEvent` is `#[non_exhaustive]`, so the catch-all is
/// required.
fn event_participant(event: &DomainParticipantStatusEvent) -> Option<DiscoveredParticipant> {
    match event {
        DomainParticipantStatusEvent::ParticipantDiscovered { dpd } => Some(
            discovered_participant_from_parts(dpd.guid, dpd.vendor_id.vendor_id),
        ),
        _ => None,
    }
}

/// The pure core of [`event_participant`]: build the DDS-free
/// [`DiscoveredParticipant`] from a participant's 16-byte GUID + its RTPS vendor
/// id bytes (the two nameable fields the match arm reads off the un-nameable
/// `ParticipantDescription`). Extracted so the guid-prefix extraction + the
/// vendor-id carry are oracle-testable with hand-built inputs (rustdds's
/// `ParticipantDescription`/`VendorId` cannot be constructed outside rustdds —
/// see the module tests). Pure.
fn discovered_participant_from_parts(guid: GUID, vendor_id: [u8; 2]) -> DiscoveredParticipant {
    let bytes = guid.to_bytes();
    let guid_prefix: [u8; 12] = bytes[..12].try_into().expect("16 >= 12");
    DiscoveredParticipant {
        guid_prefix,
        vendor_id,
    }
}

/// Upsert a discovered participant by GUID prefix (a
/// participant may re-announce; the latest vendor id wins). Prefix is the stable
/// identity, so this dedupes to one entry per participant.
fn upsert_participant(list: &mut Vec<DiscoveredParticipant>, p: DiscoveredParticipant) {
    if let Some(existing) = list.iter_mut().find(|e| e.guid_prefix == p.guid_prefix) {
        existing.vendor_id = p.vendor_id;
    } else {
        list.push(p);
    }
}

/// The pure half of the deadline check: has the collect window closed? Extracted so
/// the predicate is oracle-testable without time control.
fn collect_deadline_reached(now: Instant, deadline: Instant) -> bool {
    now >= deadline
}

/// Split the attach participant's OWN nodes out of
/// the harvested node table. ros2-client publishes our own discovery node's
/// `ParticipantEntitiesInfo` on `ros_discovery_info` and rustdds loops it back
/// to our own reader, so without this filter EVERY window's table contains
/// `/cerulion_attach/discovery` — which (a) masks a
/// table-emptiness loss diagnostic (the wire rung's per-participant miss
/// predicate is robust to it, but the table should still be accurate), and (b)
/// offers a join target no FOREIGN endpoint can ever match (our own endpoints
/// are filtered out of the endpoint list). Structural GUID-prefix match — the
/// node-side twin of the endpoint own-filter, never a name heuristic. Returns
/// `(foreign nodes in input order, hidden count)`. Pure — oracle-tested.
fn split_off_own_nodes(
    nodes: Vec<DiscoveredNode>,
    own_prefix: [u8; 12],
) -> (Vec<DiscoveredNode>, usize) {
    let before = nodes.len();
    let foreign: Vec<DiscoveredNode> = nodes
        .into_iter()
        .filter(|n| n.participant_prefix != own_prefix)
        .collect();
    let hidden = before - foreign.len();
    (foreign, hidden)
}

// ───────────────────── DiscoveryDB snapshot → endpoints ────────────────────
//
// The wire rung: endpoints are harvested from a window-end snapshot
// of the participant's loss-proof internal DiscoveryDB (provided by rustdds
// 0.14.2; the fork is retained only for the participant lease knob), NOT the
// lossy event stream. The mapping is split so the load-bearing logic — the
// USER_DATA→type_hash parse, the GUID carry, and the own-prefix filter — is a
// PURE function over plain field values (`map_snapshot_endpoints`),
// oracle-tested with hand-built inputs; the live `snapshot_endpoints` adaptor
// is a thin field-extraction shell over the rustdds discovery structs (which
// need crate-internal builders and so are exercised against a live peer).

/// Plain per-endpoint field values extracted from a DiscoveryDB snapshot
/// (`DiscoveredWriterData`/`DiscoveredReaderData`) — the input to the PURE
/// `map_snapshot_endpoints` mapper, so the snapshot→[`DiscoveredEndpoint`]
/// logic is unit-testable without constructing rustdds discovery structs.
#[derive(Debug)]
struct SnapshotEndpointFields {
    kind: EndpointKind,
    /// Raw DDS topic name (`rt/utlidar/cloud`).
    topic_name: String,
    /// Raw DDS type name (`sensor_msgs::msg::dds_::PointCloud2_`).
    type_name: String,
    /// The endpoint's own 16-byte RTPS GUID.
    guid: [u8; 16],
    /// Summarized offered/requested QoS.
    qos: DiscoveredQos,
    /// The endpoint's SEDP `USER_DATA` — the RAW blob as rustdds hands it,
    /// i.e. CDR-ENCAPSULATED (`[u32 length][typehash=RIHS01_…;][padding]`; the
    /// wire.rs parse seam strips the prefix). REAL on the
    /// published rustdds 0.14.2 dependency (the Cerulion fork is retained only
    /// for its participant lease duration knob).
    user_data: Vec<u8>,
}

/// Map a DiscoveryDB snapshot of endpoint fields into `(foreign endpoints,
/// own_hidden count)`: each entry becomes a [`DiscoveredEndpoint`] — the RIHS01
/// hash parsed from its `USER_DATA` via
/// [`crate::wire::parse_type_hash_from_user_data`], its GUID carried as
/// `writer_guid` — EXCEPT entries whose GUID prefix matches `own_prefix` (our
/// participant's own parameter-service endpoints), which are COUNTED, not
/// collected. Deterministic (input order preserved). Pure — oracle-tested.
fn map_snapshot_endpoints(
    snapshot: Vec<SnapshotEndpointFields>,
    own_prefix: [u8; 12],
) -> (Vec<DiscoveredEndpoint>, usize) {
    let mut foreign: Vec<DiscoveredEndpoint> = Vec::new();
    let mut own_hidden: usize = 0;
    for f in snapshot {
        if f.guid[..12] == own_prefix {
            own_hidden += 1;
            continue;
        }
        foreign.push(DiscoveredEndpoint {
            dds_topic: f.topic_name,
            type_name: f.type_name,
            qos: f.qos,
            kind: f.kind,
            type_hash: crate::wire::parse_type_hash_from_user_data(&f.user_data),
            writer_guid: Some(f.guid),
        });
    }
    (foreign, own_hidden)
}

/// Snapshot the participant's loss-proof DiscoveryDB at window end and map it to
/// `(foreign endpoints, own_hidden)`. THIN adaptor: it extracts plain field
/// values from each fork-provided `DiscoveredWriterData`/`DiscoveredReaderData`
/// (topic/type via the topic-data accessors, GUID via the endpoint proxy, the
/// summarized QoS, and the REAL SEDP `USER_DATA`) and defers the map +
/// own-prefix filter to the pure `map_snapshot_endpoints`. The rustdds field
/// access is exercised against a live peer; the mapping logic is unit-tested.
fn snapshot_endpoints(
    participant: &DomainParticipant,
    own_guid: GUID,
) -> (Vec<DiscoveredEndpoint>, usize) {
    let mut snapshot: Vec<SnapshotEndpointFields> = Vec::new();
    for w in participant.discovered_writers() {
        let topic_data = &w.publication_topic_data;
        snapshot.push(SnapshotEndpointFields {
            kind: EndpointKind::Writer,
            topic_name: topic_data.topic_name().clone(),
            // `type_name` is a bare pub field on PublicationBuiltinTopicData
            // (only the subscription side has the accessor method upstream).
            type_name: topic_data.type_name.clone(),
            guid: w.writer_proxy.remote_writer_guid.to_bytes(),
            qos: summarize_qos(&topic_data.qos()),
            user_data: w.user_data.clone(),
        });
    }
    for r in participant.discovered_readers() {
        let topic_data = &r.subscription_topic_data;
        snapshot.push(SnapshotEndpointFields {
            kind: EndpointKind::Reader,
            topic_name: topic_data.topic_name().clone(),
            type_name: topic_data.type_name().clone(),
            guid: r.reader_proxy.remote_reader_guid.to_bytes(),
            qos: summarize_qos(&topic_data.qos()),
            user_data: r.user_data.clone(),
        });
    }
    let own_prefix: [u8; 12] = own_guid.to_bytes()[..12].try_into().expect("16 >= 12");
    map_snapshot_endpoints(snapshot, own_prefix)
}

/// Summarize a rustdds [`QosPolicies`] into the DDS-free [`DiscoveredQos`].
fn summarize_qos(qos: &QosPolicies) -> DiscoveredQos {
    let reliability = match qos.reliability() {
        Some(policy::Reliability::Reliable { .. }) => QosReliability::Reliable,
        Some(policy::Reliability::BestEffort) => QosReliability::BestEffort,
        None => QosReliability::Unknown,
    };
    let durability = match qos.durability() {
        Some(policy::Durability::Volatile) => QosDurability::Volatile,
        Some(policy::Durability::TransientLocal) => QosDurability::TransientLocal,
        Some(policy::Durability::Transient) => QosDurability::Transient,
        Some(policy::Durability::Persistent) => QosDurability::Persistent,
        None => QosDurability::Unknown,
    };
    DiscoveredQos {
        reliability,
        durability,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;
    use std::time::Duration;

    use ros2_client::rustdds::GUID;

    use super::*;

    /// A distinct "our participant" GUID for the own-prefix filter test — a
    /// random prefix (`new_participant_guid`), so a snapshot endpoint built under
    /// a different prefix is FOREIGN to it.
    fn own_guid() -> GUID {
        GUID::new_participant_guid()
    }

    /// A 16-byte endpoint GUID = participant `prefix` (first 12 bytes) + a
    /// distinct entity `tail` — models a real endpoint GUID under a participant.
    fn endpoint_guid(prefix: [u8; 12], tail: u8) -> [u8; 16] {
        let mut g = [tail; 16];
        g[..12].copy_from_slice(&prefix);
        g
    }

    /// A hand-built [`SnapshotEndpointFields`] — the DiscoveryDB-snapshot payload
    /// shape the pure [`map_snapshot_endpoints`] mapper consumes (the
    /// replacement for the old `EndpointDescription` event oracle). QoS is fixed
    /// to best_effort/volatile; override the field directly where a test needs a
    /// specific profile.
    fn snap(
        kind: EndpointKind,
        topic: &str,
        ty: &str,
        guid: [u8; 16],
        user_data: &[u8],
    ) -> SnapshotEndpointFields {
        SnapshotEndpointFields {
            kind,
            topic_name: topic.to_string(),
            type_name: ty.to_string(),
            guid,
            qos: DiscoveredQos {
                reliability: QosReliability::BestEffort,
                durability: QosDurability::Volatile,
            },
            user_data: user_data.to_vec(),
        }
    }

    /// A flood-filler status event that maps to no participant, keeping the
    /// DDS status stream perpetually Ready without fabricating participants.
    fn flood_event() -> DomainParticipantStatusEvent {
        DomainParticipantStatusEvent::TopicDetected {
            name: "rt/flood".to_string(),
            type_name: "std_msgs::msg::dds_::String_".to_string(),
        }
    }

    /// The deadline check under a sustained event flood on the production
    /// collector: the flood must NOT starve the deadline. `futures::future::select`
    /// polls recv first, so without the top-of-loop `Instant` check a
    /// perpetually-Ready channel keeps the loop consuming events past the window,
    /// this test's flooder runs 60 s past the 200 ms deadline, and the collector
    /// would only return when the flooder stopped (elapsed >= ~60 s, failing the
    /// 5 s bound). The `Instant` check breaks at the deadline regardless of recv
    /// readiness. The wrong path is 60 s and the bound is 5 s, so a stalled CI VM
    /// that pauses the right path for seconds cannot be mistaken for it.
    #[test]
    fn sustained_event_flood_cannot_starve_the_deadline() {
        let (tx, rx) = async_channel::bounded::<DomainParticipantStatusEvent>(8);
        let window = Duration::from_millis(200);
        let deadline = Instant::now() + window;
        let flood_stop = deadline + Duration::from_secs(60);

        let (nodes, participants, decode_failures, closed_early, elapsed) =
            smol::block_on(async move {
                let ex = smol::LocalExecutor::new();
                let flood = ex.spawn(async move {
                    while Instant::now() < flood_stop {
                        if tx.send(flood_event()).await.is_err() {
                            return;
                        }
                    }
                });
                let started = Instant::now();
                let pei_stream = futures::stream::pending::<Result<DecodedPei, String>>();
                let (nodes, parts, fails, _decoded, closed) =
                    ex.run(collect_live_streams(rx, pei_stream, deadline)).await;
                let elapsed = started.elapsed();
                drop(flood);
                (nodes, parts, fails, closed, elapsed)
            });

        assert!(
            elapsed < Duration::from_secs(5),
            "the deadline must bound the collect regardless of stream readiness \
             (elapsed {elapsed:?}; without the deadline check this runs until the flooder stops at ~60 s)"
        );
        assert!(!closed_early, "the channel never closed before the break");
        assert_eq!(decode_failures, 0);
        assert!(nodes.is_empty(), "the flood must not fabricate a node");
        assert!(
            participants.is_empty(),
            "the flood must not fabricate a participant"
        );
    }

    /// Counts the status events a stream hands out, so a test can tell whether
    /// the collector consumed any DDS status event at all.
    struct CountingStatusStream {
        taken: std::rc::Rc<std::cell::Cell<usize>>,
    }

    impl Stream for CountingStatusStream {
        type Item = DomainParticipantStatusEvent;

        fn poll_next(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<Option<Self::Item>> {
            self.taken.set(self.taken.get() + 1);
            std::task::Poll::Ready(Some(flood_event()))
        }
    }

    /// A ros_discovery_info stream that is always ready with a rejected sample,
    /// the "continuously-ready PEI stream" case.
    fn always_ready_rejected_peis() -> impl Stream<Item = Result<DecodedPei, String>> {
        futures::stream::poll_fn(|_| {
            std::task::Poll::Ready(Some(Err("malformed ros_discovery_info".to_string())))
        })
    }

    /// When the DDS status stream has closed and ros_discovery_info stays
    /// ready, draining the queued samples must still stop at the deadline.
    /// The collector runs on its own thread and the test waits at most 5 s, so
    /// a regression fails instead of hanging the suite.
    #[test]
    fn closed_status_stream_with_ready_pei_stream_still_honors_deadline() {
        let (done_tx, done_rx) = std::sync::mpsc::channel::<std::time::Duration>();
        let worker = std::thread::spawn(move || {
            let dds_stream = futures::stream::empty::<DomainParticipantStatusEvent>();
            let started = Instant::now();
            let deadline = started + Duration::from_millis(300);
            let _ = smol::block_on(collect_live_streams(
                dds_stream,
                always_ready_rejected_peis(),
                deadline,
            ));
            let _ = done_tx.send(started.elapsed());
        });
        let elapsed = done_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("collector must return at the deadline when the status stream is closed and ros_discovery_info stays ready");
        worker.join().expect("collector thread must not panic");
        assert!(
            elapsed < Duration::from_secs(3),
            "collector overran its 300 ms deadline (elapsed {elapsed:?})"
        );
    }

    /// A continuously-ready ros_discovery_info stream must not starve the DDS
    /// status stream: status events queued during the window are still consumed.
    #[test]
    fn continuously_ready_pei_stream_does_not_starve_dds_status_events() {
        let taken = std::rc::Rc::new(std::cell::Cell::new(0usize));
        let dds_stream = CountingStatusStream {
            taken: taken.clone(),
        };
        let deadline = Instant::now() + Duration::from_millis(200);
        let (_nodes, _parts, decode_failures, _decoded, _closed) = smol::block_on(
            collect_live_streams(dds_stream, always_ready_rejected_peis(), deadline),
        );
        assert!(
            decode_failures > 0,
            "the PEI stream must have been consumed"
        );
        assert!(
            taken.get() > 0,
            "DDS status events must be consumed while ros_discovery_info stays ready"
        );
    }

    /// A DDS status stream that closes BEFORE the deadline returns the partial
    /// node set collected so far and flags closed_early.
    #[test]
    fn closed_channel_returns_partial_set_and_flags_closed_early() {
        let part_guid = GUID::new_participant_guid();
        let pei = decoded_pei_for(part_guid, &[("/robot", "talker")]);

        let (dds_tx, dds_rx) = async_channel::unbounded::<DomainParticipantStatusEvent>();
        dds_tx.send_blocking(flood_event()).expect("send");
        drop(dds_tx);

        let pei_stream = futures::stream::iter([Ok(pei)]);
        let deadline = Instant::now() + Duration::from_secs(30);
        let (nodes, participants, decode_failures, _decoded, closed_early) =
            smol::block_on(collect_live_streams(dds_rx, pei_stream, deadline));

        assert!(closed_early, "a pre-deadline close must be flagged");
        assert_eq!(decode_failures, 0);
        assert!(participants.is_empty(), "no ParticipantDiscovered was sent");
        assert_eq!(nodes.len(), 1);
        assert_eq!(nodes[0].name, "talker");
        assert_eq!(nodes[0].fully_qualified_name(), "/robot/talker");
    }

    /// The deadline predicate's oracle vector (pure half).
    #[test]
    fn collect_deadline_predicate_oracle() {
        let t0 = Instant::now();
        let later = t0 + Duration::from_millis(10);
        assert!(!collect_deadline_reached(t0, later), "before the deadline");
        assert!(collect_deadline_reached(later, later), "at the deadline");
        assert!(
            collect_deadline_reached(later + Duration::from_millis(1), later),
            "past the deadline"
        );
    }

    // ─────────────────── snapshot → DiscoveredEndpoint mapper ───────────────
    //
    // The endpoint mapping + own-prefix filter moved off the (lossy)
    // event stream onto the pure `map_snapshot_endpoints` over a DiscoveryDB
    // snapshot. These tests pin that pure fn with hand-built field values (the
    // live `snapshot_endpoints` adaptor's rustdds field extraction is
    // exercised against a live peer).

    /// The own-endpoint filter over the pure snapshot mapper: endpoints whose
    /// GUID prefix matches OUR participant (the discovery node's own
    /// parameter-service endpoints) are HIDDEN and COUNTED — foreign endpoints
    /// pass through untouched, in input order. Structural GUID match: the own
    /// endpoints carry a robot-looking topic name, proving no name heuristic. A
    /// writer AND a reader of ours are both filtered (both kinds).
    #[test]
    fn map_snapshot_own_prefix_endpoints_are_hidden_and_counted() {
        let ours = own_guid();
        let own_prefix: [u8; 12] = ours.to_bytes()[..12].try_into().unwrap();
        // One of OURS (writer, robot-looking topic), one FOREIGN (distinct
        // prefix), and a second of OURS as a Reader (both kinds filtered).
        let snapshot = vec![
            snap(
                EndpointKind::Writer,
                "rt/utlidar/cloud",
                "sensor_msgs::msg::dds_::PointCloud2_",
                endpoint_guid(own_prefix, 0x07),
                b"",
            ),
            snap(
                EndpointKind::Writer,
                "rt/foreign/topic",
                "acme_msgs::msg::dds_::Widget_",
                endpoint_guid([0xAB; 12], 0x01),
                b"typehash=RIHS01_ab;",
            ),
            snap(
                EndpointKind::Reader,
                "rt/utlidar/cloud",
                "sensor_msgs::msg::dds_::PointCloud2_",
                endpoint_guid(own_prefix, 0x09),
                b"",
            ),
        ];
        let (endpoints, own_hidden) = map_snapshot_endpoints(snapshot, own_prefix);
        assert_eq!(own_hidden, 2, "both of our own endpoints must be counted");
        assert_eq!(endpoints.len(), 1, "only the foreign endpoint survives");
        assert_eq!(endpoints[0].kind, EndpointKind::Writer);
        assert_eq!(endpoints[0].dds_topic, "rt/foreign/topic");
        assert_eq!(endpoints[0].type_hash.as_deref(), Some("RIHS01_ab"));
    }

    /// Retargeted from `enriched_endpoint_carries_type_hash_and_writer_guid`:
    /// a writer endpoint's SEDP `USER_DATA` `typehash=` is parsed into
    /// [`DiscoveredEndpoint::type_hash`], its GUID carried into `writer_guid`, and
    /// its kind/topic/type pass through verbatim (hand oracle).
    #[test]
    fn map_snapshot_writer_carries_type_hash_and_guid() {
        let g = endpoint_guid([0x0a; 12], 0x01);
        let snapshot = vec![snap(
            EndpointKind::Writer,
            "rt/widget",
            "acme_msgs::msg::dds_::Widget_",
            g,
            b"enclave=/robot;typehash=RIHS01_ab;",
        )];
        // own_prefix is 0xff.. → distinct from g's 0x0a.. prefix (nothing hidden).
        let (endpoints, own_hidden) = map_snapshot_endpoints(snapshot, [0xff; 12]);
        assert_eq!(own_hidden, 0);
        assert_eq!(endpoints.len(), 1);
        assert_eq!(endpoints[0].kind, EndpointKind::Writer);
        assert_eq!(endpoints[0].dds_topic, "rt/widget");
        assert_eq!(endpoints[0].type_name, "acme_msgs::msg::dds_::Widget_");
        assert_eq!(endpoints[0].type_hash.as_deref(), Some("RIHS01_ab"));
        assert_eq!(endpoints[0].writer_guid, Some(g));
    }

    /// Production-path parity: the LIVE blob is
    /// CDR-ENCAPSULATED (`[u32 len][content][padding]` — the shape captured
    /// from a live Jazzy peer), and the snapshot mapper feeds it to the wire.rs parse
    /// seam RAW — the strip must compose through `map_snapshot_endpoints`, not
    /// only in the wire.rs unit oracles (whose naked twins pin the fall-through).
    #[test]
    fn map_snapshot_encapsulated_user_data_parses_hash() {
        let g = endpoint_guid([0x0b; 12], 0x01);
        // [u32 LE len=19]["typehash=RIHS01_ab;"][1 pad byte → 20, 4-aligned].
        let mut ud: Vec<u8> = vec![19, 0, 0, 0];
        ud.extend_from_slice(b"typehash=RIHS01_ab;");
        ud.push(0);
        let snapshot = vec![snap(
            EndpointKind::Writer,
            "rt/widget",
            "acme_msgs::msg::dds_::Widget_",
            g,
            &ud,
        )];
        let (endpoints, _own) = map_snapshot_endpoints(snapshot, [0xff; 12]);
        assert_eq!(endpoints.len(), 1);
        assert_eq!(endpoints[0].type_hash.as_deref(), Some("RIHS01_ab"));
    }

    /// A READER endpoint with EMPTY `USER_DATA` maps to kind Reader with
    /// NO type hash (pre-Iron / non-ROS peer), the GUID still carried.
    #[test]
    fn map_snapshot_reader_empty_user_data_has_no_hash() {
        let g = endpoint_guid([0x0c; 12], 0x02);
        let snapshot = vec![snap(
            EndpointKind::Reader,
            "rt/cmd_vel",
            "geometry_msgs::msg::dds_::Twist_",
            g,
            b"",
        )];
        let (endpoints, _own) = map_snapshot_endpoints(snapshot, [0xff; 12]);
        assert_eq!(endpoints.len(), 1);
        assert_eq!(endpoints[0].kind, EndpointKind::Reader);
        assert_eq!(endpoints[0].type_hash, None, "empty USER_DATA → no hash");
        assert_eq!(endpoints[0].writer_guid, Some(g));
    }

    /// Malformed `USER_DATA` (non-UTF-8 bytes, or a segment with no
    /// `=`) yields NO hash — never a panic (the `parse_user_data` tolerance,
    /// exercised through the mapper).
    #[test]
    fn map_snapshot_malformed_user_data_has_no_hash() {
        // Non-UTF-8 bytes.
        let g1 = endpoint_guid([0x0d; 12], 0x03);
        let (eps1, _) = map_snapshot_endpoints(
            vec![snap(
                EndpointKind::Writer,
                "rt/x",
                "acme::msg::dds_::X_",
                g1,
                &[0xff, 0xfe, 0x00],
            )],
            [0xff; 12],
        );
        assert_eq!(eps1[0].type_hash, None);
        // A `typehash` segment with no `=` (and no other typehash) → no hash.
        let g2 = endpoint_guid([0x0d; 12], 0x04);
        let (eps2, _) = map_snapshot_endpoints(
            vec![snap(
                EndpointKind::Writer,
                "rt/y",
                "acme::msg::dds_::Y_",
                g2,
                b"typehash;enclave=/",
            )],
            [0xff; 12],
        );
        assert_eq!(eps2[0].type_hash, None);
    }

    /// The summarized QoS carried on the snapshot field passes through
    /// the mapper untouched (the report's QoS cell survives the harvest change).
    #[test]
    fn map_snapshot_qos_passes_through() {
        let g = endpoint_guid([0x0e; 12], 0x05);
        let mut f = snap(EndpointKind::Writer, "rt/z", "acme::msg::dds_::Z_", g, b"");
        f.qos = DiscoveredQos {
            reliability: QosReliability::Reliable,
            durability: QosDurability::TransientLocal,
        };
        let (endpoints, _own) = map_snapshot_endpoints(vec![f], [0xff; 12]);
        assert_eq!(
            endpoints[0].qos,
            DiscoveredQos {
                reliability: QosReliability::Reliable,
                durability: QosDurability::TransientLocal,
            }
        );
    }

    fn prefix_of(g: GUID) -> [u8; 12] {
        g.to_bytes()[..12].try_into().unwrap()
    }

    fn decoded_pei_for(part_guid: GUID, node_pairs: &[(&str, &str)]) -> DecodedPei {
        use crate::pei_cdr::{DecodedNodeInfo, GidWidth};
        DecodedPei {
            participant_prefix: prefix_of(part_guid),
            gid_width: GidWidth::Bytes16,
            nodes: node_pairs
                .iter()
                .map(|(ns, name)| DecodedNodeInfo {
                    namespace: (*ns).to_owned(),
                    name: (*name).to_owned(),
                })
                .collect(),
        }
    }

    /// A decoded ros_discovery_info PEI folds into the node table via the
    /// production collect_live_streams collector, keyed by participant prefix.
    #[test]
    fn ros_discovery_info_builds_node_table() {
        let part_guid = GUID::new_participant_guid();
        let pei = decoded_pei_for(part_guid, &[("/robot", "talker")]);

        let dds_stream = futures::stream::empty::<DomainParticipantStatusEvent>();
        let pei_stream = futures::stream::iter([Ok(pei)]);
        let deadline = Instant::now() + Duration::from_secs(30);
        let (nodes, _parts, decode_failures, _decoded, _closed) =
            smol::block_on(collect_live_streams(dds_stream, pei_stream, deadline));

        assert_eq!(decode_failures, 0);
        assert_eq!(nodes.len(), 1);
        assert_eq!(nodes[0].name, "talker");
        assert_eq!(nodes[0].participant_prefix, prefix_of(part_guid));
        assert_eq!(nodes[0].fully_qualified_name(), "/robot/talker");
    }

    /// Two same-named nodes on different participants must both survive.
    #[test]
    fn merge_decoded_pei_keeps_same_named_nodes_on_different_participants() {
        let a = GUID::new_participant_guid();
        let b = GUID::new_participant_guid();
        let mut nodes: Vec<DiscoveredNode> = Vec::new();
        merge_decoded_pei(&mut nodes, &decoded_pei_for(a, &[("/robot", "talker")]));
        merge_decoded_pei(&mut nodes, &decoded_pei_for(b, &[("/robot", "talker")]));
        assert_eq!(
            nodes.len(),
            2,
            "same-named nodes on distinct participants both survive"
        );
        let prefixes: BTreeSet<[u8; 12]> = nodes.iter().map(|n| n.participant_prefix).collect();
        assert!(prefixes.contains(&prefix_of(a)));
        assert!(prefixes.contains(&prefix_of(b)));
        assert!(nodes
            .iter()
            .all(|n| n.name == "talker" && n.namespace == "/robot"));
    }

    /// A participant re-announcing with a changed node list replaces its whole
    /// set: dropped nodes are pruned while other participants stay untouched.
    #[test]
    fn merge_decoded_pei_replaces_participant_snapshot_and_prunes() {
        let a = GUID::new_participant_guid();
        let b = GUID::new_participant_guid();
        let mut nodes: Vec<DiscoveredNode> = Vec::new();
        merge_decoded_pei(
            &mut nodes,
            &decoded_pei_for(a, &[("/", "alpha"), ("/", "beta")]),
        );
        merge_decoded_pei(&mut nodes, &decoded_pei_for(b, &[("/", "gamma")]));
        assert_eq!(nodes.len(), 3);

        merge_decoded_pei(&mut nodes, &decoded_pei_for(a, &[("/", "alpha")]));
        let names: BTreeSet<&str> = nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(nodes.len(), 2, "beta pruned on snapshot replace");
        assert!(names.contains("alpha"));
        assert!(names.contains("gamma"), "other participant's set survives");
        assert!(!names.contains("beta"), "dropped node is pruned");
    }

    /// A multi-node PEI folds every hosted node under one participant prefix.
    #[test]
    fn merge_decoded_pei_multi_node_pei() {
        let a = GUID::new_participant_guid();
        let mut nodes: Vec<DiscoveredNode> = Vec::new();
        merge_decoded_pei(
            &mut nodes,
            &decoded_pei_for(a, &[("/", "n1"), ("/robot", "n2"), ("/robot/sub", "n3")]),
        );
        assert_eq!(nodes.len(), 3);
        assert!(nodes.iter().all(|n| n.participant_prefix == prefix_of(a)));
        let fqns: BTreeSet<String> = nodes.iter().map(|n| n.fully_qualified_name()).collect();
        assert!(fqns.contains("/n1"));
        assert!(fqns.contains("/robot/n2"));
        assert!(fqns.contains("/robot/sub/n3"));
    }

    // ─────────────── own-node filter ────────────────────────────────────────

    /// The headline pin: an OWN-NODE-ONLY table —
    /// exactly what a window harvests when every REMOTE PEI dropped in the
    /// bounded(8) join burst but our own node's looped-back PEI survived — is
    /// EMPTY after the filter, so table-keyed loss diagnostics can actually
    /// fire (without the filter, `/cerulion_attach/discovery` sits in the table forever and
    /// an emptiness check is structurally unreachable on the live path).
    #[test]
    fn split_off_own_nodes_own_only_input_empties_the_table() {
        let ours = own_guid();
        let own_prefix: [u8; 12] = ours.to_bytes()[..12].try_into().unwrap();
        let nodes = vec![DiscoveredNode {
            namespace: "/cerulion_attach".to_string(),
            name: "discovery".to_string(),
            participant_prefix: own_prefix,
        }];
        let (foreign, hidden) = split_off_own_nodes(nodes, own_prefix);
        assert!(
            foreign.is_empty(),
            "an own-node-only table must filter to EMPTY"
        );
        assert_eq!(hidden, 1);
    }

    /// Foreign nodes pass through in input order;
    /// only own-prefix entries are hidden (structural match — an own node with
    /// a robot-looking name is still filtered, a foreign node named
    /// `discovery` is still kept: no name heuristic).
    #[test]
    fn split_off_own_nodes_keeps_foreign_in_order() {
        let ours = own_guid();
        let own_prefix: [u8; 12] = ours.to_bytes()[..12].try_into().unwrap();
        let nodes = vec![
            DiscoveredNode {
                namespace: "/robot".to_string(),
                name: "talker".to_string(),
                participant_prefix: [0xAB; 12],
            },
            DiscoveredNode {
                namespace: "/robot".to_string(),
                name: "camera_driver".to_string(), // robot-looking, but OURS
                participant_prefix: own_prefix,
            },
            DiscoveredNode {
                namespace: "/".to_string(),
                name: "discovery".to_string(), // ours-looking, but FOREIGN
                participant_prefix: [0xCD; 12],
            },
        ];
        let (foreign, hidden) = split_off_own_nodes(nodes, own_prefix);
        assert_eq!(hidden, 1, "only the own-prefix node is hidden");
        let names: Vec<&str> = foreign.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, vec!["talker", "discovery"], "input order preserved");
    }

    // ───────────── GID width pins ───────────────────────────────────────────

    /// The feature-WIRING pin: the `jazzy` feature
    /// must select ros2-client's 16-byte-GID (Iron+) world — the width
    /// `ros_discovery_info` PEIs are encoded with across the wire rung's whole
    /// functional domain. ros2-client keys the width on its `iron` feature
    /// (`gid.rs`: `GID_LENGTH` 16 from `iron` on, 24 below) and our `jazzy`
    /// feature maps to `ros2-client/jazzy` ⊇ `iron`; a fat-fingered mapping
    /// (e.g. `jazzy = ["live", "ros2-client/humble"]`) compiles a 24-byte `Gid`
    /// and fails BOTH arms here. `Gid` (and `GID_LENGTH`) live in a PRIVATE
    /// ros2-client module, so the width pin rides `size_of_val` on a real
    /// `pei.gid()` value (`Gid` is a bare `[u8; GID_LENGTH]` newtype — its size
    /// IS the wire width).
    #[cfg(feature = "jazzy")]
    #[test]
    fn jazzy_feature_selects_the_16_byte_gid_world() {
        let pei = ros2_client::entities_info::ParticipantEntitiesInfo::new(
            GUID::new_participant_guid().into(),
            Vec::new(),
        );
        assert_eq!(
            std::mem::size_of_val(&pei.gid()),
            16,
            "the jazzy build must carry the 16-byte (Iron+) Gid"
        );
        assert!(
            ros2_client::COMPILED_ROS_DISTRO >= ros2_client::RosDistro::Iron,
            "the jazzy build must compile an Iron+ distro (got {})",
            ros2_client::COMPILED_ROS_DISTRO
        );
    }

    /// The DEFAULT-flip tripwire: the crate's
    /// default features must stay on `jazzy`. The failure it guards against is the
    /// `humble` default compiling the 24-byte-GID world — every Iron+ network's
    /// `ros_discovery_info` failed to decode, the node table stayed empty, and
    /// the wire rung was structurally inert with a fully GREEN suite. This test
    /// is deliberately UNCONDITIONAL in the live module (a `#[cfg(feature =
    /// "jazzy")]` gate would VANISH with the flip and stay green): reverting
    /// `default = ["jazzy"]` fails it in the default `cargo test` run. NB: a
    /// DELIBERATE humble-only test run (`--no-default-features --features
    /// humble` + `cargo test`) fails it by design — that build is structurally
    /// inert on the rung's functional domain, and the CI gate only ever
    /// cargo-CHECKs the humble opt-in.
    #[test]
    fn default_build_stays_on_the_16_byte_gid_jazzy_world() {
        // Bound first so the assert sees a variable, not a cfg!-expanded
        // boolean literal (clippy::assertions_on_constants safety across
        // toolchains).
        let jazzy_enabled = cfg!(feature = "jazzy");
        assert!(
            jazzy_enabled,
            "cerulion_dds must default to the `jazzy` (16-byte-GID, Iron+) feature — a `humble` \
             default re-inerts the wire rung on every Iron+ network"
        );
    }

    // ──────────────── participant vendor mapping + upsert (d.7) ─────────────

    /// The pure core of the `ParticipantDiscovered` arm —
    /// `discovered_participant_from_parts` extracts the 12-byte prefix from the
    /// GUID and carries the vendor id verbatim (hand oracle). NB: the match arm
    /// itself cannot be exercised hermetically because rustdds's
    /// `ParticipantDescription`/`VendorId` are not constructible outside rustdds
    /// (`mod messages` is private); this pins the load-bearing extraction.
    #[test]
    fn discovered_participant_from_parts_extracts_prefix_and_vendor() {
        let g = GUID::new_participant_guid();
        let dp = discovered_participant_from_parts(g, [0x01, 0x10]); // Cyclone
        assert_eq!(dp.guid_prefix, prefix_of(g));
        assert_eq!(dp.vendor_id, [0x01, 0x10]);
    }

    /// `upsert_participant` dedups by GUID prefix and the
    /// LATEST vendor id wins on re-announce (the SPDP re-announcement path).
    #[test]
    fn upsert_participant_dedups_by_prefix_latest_vendor_wins() {
        let a = GUID::new_participant_guid();
        let b = GUID::new_participant_guid();
        let mut parts: Vec<DiscoveredParticipant> = Vec::new();
        upsert_participant(
            &mut parts,
            discovered_participant_from_parts(a, [0x01, 0x10]), // Cyclone
        );
        upsert_participant(
            &mut parts,
            discovered_participant_from_parts(b, [0x01, 0x0F]), // Fast DDS
        );
        assert_eq!(parts.len(), 2);
        // A re-announces with a DIFFERENT vendor id → dedup, latest wins.
        upsert_participant(
            &mut parts,
            discovered_participant_from_parts(a, [0x01, 0x0F]),
        );
        assert_eq!(parts.len(), 2, "re-announce dedups by prefix");
        let a_entry = parts
            .iter()
            .find(|p| p.guid_prefix == prefix_of(a))
            .expect("A present");
        assert_eq!(a_entry.vendor_id, [0x01, 0x0F], "latest vendor id wins");
    }

    /// Dual-width live stream test: a single discovery window decodes both a
    /// 24-byte (Humble) PEI and a 16-byte (Jazzy) PEI from different
    /// participants into the same node table, and counts + rate-limits rejected
    /// samples without dropping valid peers.
    #[tracing_test::traced_test]
    #[test]
    fn collect_live_streams_merges_16_and_24_byte_peis_and_counts_failures() {
        use crate::pei_cdr::{DecodedNodeInfo, GidWidth};

        let humble_pei = DecodedPei {
            participant_prefix: [0x11; 12],
            nodes: vec![DecodedNodeInfo {
                namespace: "/".to_string(),
                name: "humble_talker".to_string(),
            }],
            gid_width: GidWidth::Bytes24,
        };
        let jazzy_pei = DecodedPei {
            participant_prefix: [0x22; 12],
            nodes: vec![DecodedNodeInfo {
                namespace: "/robot".to_string(),
                name: "jazzy_listener".to_string(),
            }],
            gid_width: GidWidth::Bytes16,
        };

        let (dds_tx, dds_rx) = async_channel::unbounded::<DomainParticipantStatusEvent>();
        let (pei_tx, pei_rx) = async_channel::unbounded::<Result<DecodedPei, String>>();

        pei_tx.send_blocking(Ok(humble_pei)).expect("send humble");
        pei_tx
            .send_blocking(Err(crate::DdsError::PeiDecodeAmbiguous.to_string()))
            .expect("send ambiguous");
        pei_tx
            .send_blocking(Err("truncated payload".to_string()))
            .expect("send truncated");
        pei_tx.send_blocking(Ok(jazzy_pei)).expect("send jazzy");
        pei_tx
            .send_blocking(Err("post-recovery bad sample".to_string()))
            .expect("send post-recovery");
        drop(pei_tx);
        drop(dds_tx);

        let deadline = Instant::now() + Duration::from_secs(10);
        let (nodes, _participants, decode_failures, _decoded, closed_early) =
            smol::block_on(collect_live_streams(dds_rx, pei_rx, deadline));

        assert!(closed_early, "dds_rx closed before deadline");
        assert_eq!(
            decode_failures, 3,
            "total_failures is monotonic across recovery"
        );
        assert!(
            logs_contain("ros_discovery_info decoding recovered"),
            "FailureRegimeLatch must report recovery after a valid sample"
        );
        assert!(
            logs_contain("post-recovery bad sample"),
            "FailureRegimeLatch must re-arm loud warning after recovery"
        );
        let fqns: Vec<String> = nodes.iter().map(|n| n.fully_qualified_name()).collect();
        assert_eq!(fqns, vec!["/humble_talker", "/robot/jazzy_listener"]);
    }

    /// Records (level, message) of every event from this crate.
    #[derive(Clone, Default)]
    struct LevelCapture(std::sync::Arc<std::sync::Mutex<Vec<(tracing::Level, String)>>>);

    struct MessageVisitor(String);
    impl tracing::field::Visit for MessageVisitor {
        fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
            if field.name() == "message" {
                self.0 = format!("{value:?}");
            }
        }
    }

    impl tracing::Subscriber for LevelCapture {
        fn enabled(&self, _metadata: &tracing::Metadata<'_>) -> bool {
            true
        }
        // Other tests install global subscribers that can disable debug
        // callsites; always record so the level check does not depend on
        // test order.
        fn register_callsite(
            &self,
            _metadata: &'static tracing::Metadata<'static>,
        ) -> tracing::subscriber::Interest {
            tracing::subscriber::Interest::always()
        }
        fn max_level_hint(&self) -> Option<tracing::level_filters::LevelFilter> {
            Some(tracing::level_filters::LevelFilter::TRACE)
        }
        fn new_span(&self, _span: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _span: &tracing::span::Id, _values: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _span: &tracing::span::Id, _follows: &tracing::span::Id) {}
        fn event(&self, event: &tracing::Event<'_>) {
            let mut visitor = MessageVisitor(String::new());
            event.record(&mut visitor);
            self.0
                .lock()
                .unwrap()
                .push((*event.metadata().level(), visitor.0));
        }
        fn enter(&self, _span: &tracing::span::Id) {}
        fn exit(&self, _span: &tracing::span::Id) {}
    }

    /// Consecutive malformed ros_discovery_info samples after the first loud
    /// one are logged at debug, never at warn or info, so a sustained stream
    /// of bad samples cannot flood the log.
    #[test]
    fn consecutive_malformed_pei_samples_stay_at_debug_level() {
        // tracing callsite interest and the process max-level hint are global.
        // Other tests in this binary install subscribers concurrently and can
        // drop debug events, so capture in a child process that runs only this
        // test.
        const CHILD: &str = "CERULION_DDS_LEVEL_CAPTURE_CHILD";
        if std::env::var_os(CHILD).is_none() {
            let exe = std::env::current_exe().expect("current test binary");
            let output = std::process::Command::new(exe)
                .args([
                    "--exact",
                    "discovery::tests::consecutive_malformed_pei_samples_stay_at_debug_level",
                    "--nocapture",
                    "--test-threads=1",
                ])
                .env(CHILD, "1")
                .output()
                .expect("spawn isolated level capture");
            let stdout = String::from_utf8_lossy(&output.stdout);
            let stderr = String::from_utf8_lossy(&output.stderr);
            // The child prints its completion marker before libtest writes "ok",
            // so the test name and "ok" are on separate lines.
            let ran_this_test = stdout.contains(
                "test discovery::tests::consecutive_malformed_pei_samples_stay_at_debug_level ...",
            ) && stdout.lines().any(|line| line.trim() == "ok");
            let exactly_one_passed = stdout.contains("test result: ok. 1 passed; 0 failed");
            let finished = stdout.contains("level capture child finished");
            assert!(
                output.status.success() && ran_this_test && exactly_one_passed && finished,
                "isolated level capture must run exactly this test and pass, status {}:
{}{}",
                output.status,
                stdout,
                stderr
            );
            return;
        }
        let capture = LevelCapture::default();
        let events = capture.0.clone();
        let (dds_tx, dds_rx) = async_channel::unbounded::<DomainParticipantStatusEvent>();
        let (pei_tx, pei_rx) = async_channel::unbounded::<Result<DecodedPei, String>>();
        for n in 0..4 {
            pei_tx
                .send_blocking(Err(format!("malformed sample {n}")))
                .expect("send malformed");
        }
        drop(pei_tx);
        drop(dds_tx);
        let deadline = Instant::now() + Duration::from_secs(10);
        let (_nodes, _parts, decode_failures, _decoded, _closed) =
            tracing::subscriber::with_default(capture, || {
                smol::block_on(collect_live_streams(dds_rx, pei_rx, deadline))
            });
        assert_eq!(decode_failures, 4);

        let events = events.lock().unwrap().clone();
        let rejected: Vec<&(tracing::Level, String)> = events
            .iter()
            .filter(|(_, msg)| msg.contains("rejected ros_discovery_info sample"))
            .collect();
        let suppressed: Vec<&&(tracing::Level, String)> = rejected
            .iter()
            .filter(|(_, msg)| msg.contains("(suppressed)"))
            .collect();
        assert!(
            suppressed.len() >= 2,
            "at least two consecutive malformed samples must be suppressed, got {events:?}"
        );
        for (level, msg) in &suppressed {
            assert_eq!(
                *level,
                tracing::Level::DEBUG,
                "suppressed malformed sample must log at debug, got {level} for {msg}"
            );
        }
        let loud = rejected
            .iter()
            .filter(|(level, msg)| *level == tracing::Level::WARN && !msg.contains("(suppressed)"))
            .count();
        assert_eq!(
            loud, 1,
            "only the first malformed sample of a run is warned, got {events:?}"
        );
        println!("level capture child finished");
    }

    /// Only a deserialization error is a ros_discovery_info decode failure;
    /// poisoned, internal and unknown-key reader errors are not.
    #[test]
    fn only_deserialization_read_errors_count_as_decode_failures() {
        use ros2_client::ros2::ReadError;
        assert!(super::pei_read_error_is_decode_failure(
            &ReadError::Deserialization {
                reason: "bad cdr".to_string()
            }
        ));
        assert!(!super::pei_read_error_is_decode_failure(
            &ReadError::Poisoned {
                reason: "thread panicked".to_string()
            }
        ));
        assert!(!super::pei_read_error_is_decode_failure(
            &ReadError::Internal {
                reason: "bug".to_string()
            }
        ));
        assert!(!super::pei_read_error_is_decode_failure(
            &ReadError::UnknownKey {
                details: "dispose".to_string()
            }
        ));
    }

    /// A valid ros_discovery_info sample with an empty node list still counts
    /// as a decoded sample, so callers can tell it apart from no sample.
    #[test]
    fn valid_empty_node_pei_counts_as_decoded_sample() {
        use crate::pei_cdr::GidWidth;
        let empty_pei = DecodedPei {
            participant_prefix: [0x33; 12],
            nodes: Vec::new(),
            gid_width: GidWidth::Bytes24,
        };
        let dds_stream = futures::stream::empty::<DomainParticipantStatusEvent>();
        let pei_stream = futures::stream::iter([Ok(empty_pei)]);
        let deadline = Instant::now() + Duration::from_secs(30);
        let (nodes, _parts, decode_failures, decoded_samples, _closed) =
            smol::block_on(collect_live_streams(dds_stream, pei_stream, deadline));
        assert!(nodes.is_empty());
        assert_eq!(decode_failures, 0);
        assert_eq!(
            decoded_samples, 1,
            "an empty-node PEI is still a decoded sample"
        );

        let none = futures::stream::iter(Vec::<Result<DecodedPei, String>>::new());
        let (_n, _p, _f, decoded_none, _c) = smol::block_on(collect_live_streams(
            futures::stream::empty::<DomainParticipantStatusEvent>(),
            none,
            deadline,
        ));
        assert_eq!(decoded_none, 0, "no sample means no decoded sample");
    }
}
