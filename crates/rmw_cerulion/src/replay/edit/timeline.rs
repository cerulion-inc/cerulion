use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

use super::super::log::{EntityId, EntityKind, LoadedLog, OutputKind, Record, TakeKind, TakeRec};
use super::graph::GraphStateAtK;
use super::report::{Fingerprint, OutputHistory};
use crate::ffi::RMW_RET_OK;

#[derive(Clone, Copy, Debug, Default, Eq, Ord, PartialEq, PartialOrd)]
pub(super) struct Pos {
    pub k: u64,
    pub sub: u32,
}

impl Pos {
    pub(super) fn recorded(k: u64) -> Self {
        Self { k, sub: 0 }
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub(super) struct Endpoint {
    pub owner: String,
    pub kind: EntityKind,
    pub topic: String,
}

impl Ord for Endpoint {
    fn cmp(&self, other: &Self) -> Ordering {
        (&self.owner, self.kind as u8, &self.topic).cmp(&(
            &other.owner,
            other.kind as u8,
            &other.topic,
        ))
    }
}

impl PartialOrd for Endpoint {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Endpoint {
    pub(super) fn label(&self) -> String {
        format!("{} {}:{}", self.owner, self.kind.prefix(), self.topic)
    }
}

pub(super) enum Event {
    Boundary(Vec<String>),
    Input(TakeRec),
    Feed(super::feed::FeedFrame),
}

pub(super) struct Request {
    pub fingerprint: Fingerprint,
    pub response: Pos,
}

pub(super) struct Timeline {
    pub events: BTreeMap<Pos, Event>,
    pub recorded_ks: Vec<u64>,
    pub endpoints: BTreeMap<Endpoint, EntityId>,
    pub by_id: BTreeMap<EntityId, Endpoint>,
    pub expected_inputs: BTreeSet<EntityId>,
    pub nodes: BTreeSet<String>,
    pub graph: GraphStateAtK,
    pub requests: BTreeMap<(EntityId, i64), Request>,
    pub outputs: OutputHistory,
    pub client_guids: BTreeMap<[u8; 16], EntityId>,
    pub unmapped_local_client_topics: BTreeSet<String>,
    pub split_clock: bool,
    pub has_shared_wait_set: bool,
    /// Canonical namespace -> recorded normalized tf2 listener FQNs in that namespace.
    pub recorded_tf2_by_ns: BTreeMap<String, Vec<String>>,
    /// Recorded normalized tf2 listener FQN -> set of `(EntityKind, topic)` endpoints.
    pub tf2_signatures: BTreeMap<String, BTreeSet<(EntityKind, String)>>,
}

impl Timeline {
    pub(super) fn from_log(log: LoadedLog) -> Result<Self, String> {
        let has_shared_wait_set =
            super::super::log::LaneMap::from_records(&log.records).has_shared();
        let mut nodes = BTreeSet::new();
        let mut recorded_tf2_by_ns: BTreeMap<String, Vec<String>> = BTreeMap::new();
        let mut tf2_signatures: BTreeMap<String, BTreeSet<(EntityKind, String)>> = BTreeMap::new();
        let mut owner_names: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        let mut normalizer = super::super::node_name::NodeNormalizer::default();
        let mut endpoints = BTreeMap::new();
        let mut by_id = BTreeMap::new();
        let mut graph_guards = BTreeMap::new();
        let tagged_guards = log.records.iter().any(|rec| {
            matches!(rec,
            Record::Entity(e) if e.kind == EntityKind::Guard && e.topic.starts_with('/'))
        });
        let mut last_node = None;
        for rec in &log.records {
            let preceding_node = last_node.take();
            match rec {
                Record::Node {
                    name, namespace, ..
                } => {
                    let (canon_name, fqn) = normalizer.register_node(name, namespace);
                    nodes.insert(fqn.clone());
                    if super::super::node_name::is_normalized_tf2_listener_leaf(&canon_name) {
                        let ns =
                            super::super::node_name::canonical_namespace(namespace).to_string();
                        recorded_tf2_by_ns.entry(ns).or_default().push(fqn.clone());
                        tf2_signatures.entry(fqn.clone()).or_default();
                    }
                    owner_names
                        .entry(canon_name)
                        .or_default()
                        .insert(fqn.clone());
                    last_node = Some(fqn);
                }
                Record::Entity(e) if e.kind == EntityKind::Guard => {
                    if tagged_guards {
                        let topic = normalizer.resolve_fqn(&e.topic);
                        if nodes.contains(&topic) {
                            graph_guards.insert(e.id, topic);
                        }
                    } else if let Some(node) = preceding_node {
                        graph_guards.insert(e.id, node);
                    }
                }
                Record::Entity(e) => {
                    let resolved = normalizer.resolve_recorded_owner(&e.node);
                    let owner = if nodes.contains(&resolved) {
                        resolved
                    } else if let Some(names) =
                        owner_names.get(&resolved).filter(|set| set.len() == 1)
                    {
                        names.first().expect("one owner").clone()
                    } else {
                        return Err(format!(
                            "cannot resolve the recorded owner of endpoint {}",
                            e.name
                        ));
                    };
                    let key = Endpoint {
                        owner: owner.clone(),
                        kind: e.kind,
                        topic: e.topic.clone(),
                    };
                    if let Some(sig) = tf2_signatures.get_mut(&owner) {
                        sig.insert((e.kind, e.topic.clone()));
                    }
                    if endpoints.insert(key.clone(), e.id).is_some()
                        || by_id.insert(e.id, key.clone()).is_some()
                    {
                        return Err(format!("ambiguous recorded endpoint {}", key.label()));
                    }
                }
                Record::NotReplayable { reason, .. } => return Err(reason.clone()),
                _ => {}
            }
        }

        let clock_ids: BTreeSet<_> = by_id
            .iter()
            .filter_map(|(&id, e)| {
                (e.kind == EntityKind::Subscription && e.topic == "/clock").then_some(id)
            })
            .collect();
        let mut clock_threads = BTreeSet::new();
        let mut other_threads = BTreeSet::new();
        let mut graph = GraphStateAtK::default();
        let mut events = BTreeMap::new();
        let mut sent = BTreeMap::<EntityId, (u32, Vec<Option<Fingerprint>>)>::new();
        let mut explicit_sent = BTreeMap::<(EntityId, i64), Option<Fingerprint>>::new();
        let mut unordered_requests = BTreeSet::new();
        let mut responses = Vec::new();
        let mut client_guids = BTreeMap::new();
        let mut expected_inputs = BTreeSet::new();
        let mut outputs: OutputHistory = endpoints
            .keys()
            .filter(|e| e.kind == EntityKind::Publisher)
            .map(|e| (e.clone(), Vec::new()))
            .collect();
        for rec in log.records {
            let pos = Pos::recorded(rec.k());
            let event = match rec {
                Record::Wait(w) => {
                    if w.attached.iter().any(|id| clock_ids.contains(id)) {
                        clock_threads.insert(w.thread);
                    } else {
                        other_threads.insert(w.thread);
                    }
                    let ready = w
                        .ready
                        .iter()
                        .filter_map(|id| graph_guards.get(id).cloned())
                        .collect();
                    Event::Boundary(ready)
                }
                Record::Take(t) if t.taken && t.ret == RMW_RET_OK => {
                    if !by_id.contains_key(&t.entity) {
                        return Err(format!(
                            "delivery at {} refers to an undeclared endpoint",
                            t.k
                        ));
                    }
                    expected_inputs.insert(t.entity);
                    if t.kind == TakeKind::Response {
                        responses.push((t.entity, t.seq, pos));
                        if client_guids
                            .insert(t.guid, t.entity)
                            .is_some_and(|other| other != t.entity)
                        {
                            return Err("a recorded client GUID names several endpoints".into());
                        }
                    }
                    Event::Input(t)
                }
                Record::ClientGuid { k, id, guid } => {
                    if !by_id.get(&id).is_some_and(|e| e.kind == EntityKind::Client) {
                        return Err(format!("client GUID at {k} refers to an undeclared client"));
                    }
                    if client_guids
                        .insert(guid, id)
                        .is_some_and(|other| other != id)
                    {
                        return Err("a recorded client GUID names several endpoints".into());
                    }
                    continue;
                }
                Record::Graph(g) => {
                    graph.insert(g);
                    continue;
                }
                Record::RequestSeq {
                    entity,
                    seq,
                    has_payload,
                    len,
                    hash,
                    ..
                } => {
                    explicit_sent.insert(
                        (entity, seq),
                        has_payload.then_some(Fingerprint { hash, len }),
                    );
                    continue;
                }
                Record::Output(o) if o.ret == RMW_RET_OK => {
                    let fingerprint = o.has_payload.then_some(Fingerprint {
                        hash: o.hash,
                        len: o.len,
                    });
                    match o.kind {
                        OutputKind::Request => {
                            let (thread, requests) = sent
                                .entry(o.entity)
                                .or_insert_with(|| (o.thread, Vec::new()));
                            if *thread != o.thread {
                                unordered_requests.insert(o.entity);
                            }
                            requests.push(fingerprint);
                        }
                        OutputKind::Publish => {
                            if let (Some(endpoint), Some(fp)) = (by_id.get(&o.entity), fingerprint)
                            {
                                outputs.entry(endpoint.clone()).or_default().push(fp);
                            }
                        }
                        OutputKind::Response => {}
                    }
                    continue;
                }
                _ => continue,
            };
            if events.insert(pos, event).is_some() {
                return Err(format!("multiple delivery boundaries at {}", pos.k));
            }
        }
        let mut requests = BTreeMap::new();
        for (id, seq, response) in responses {
            let fingerprint = if let Some(&fp) = explicit_sent.get(&(id, seq)) {
                fp
            } else if unordered_requests.contains(&id) {
                None
            } else {
                let index = seq.checked_sub(1).and_then(|n| usize::try_from(n).ok());
                index.and_then(|i| sent.get(&id)?.1.get(i).copied().flatten())
            };
            if let Some(fingerprint) = fingerprint {
                if requests
                    .insert(
                        (id, seq),
                        Request {
                            fingerprint,
                            response,
                        },
                    )
                    .is_some()
                {
                    return Err(format!("multiple recorded responses to request {seq}"));
                }
            }
        }
        let mapped_clients: BTreeSet<EntityId> = client_guids.values().copied().collect();
        let unmapped_local_client_topics: BTreeSet<String> = sent
            .keys()
            .filter(|id| !mapped_clients.contains(id))
            .filter_map(|id| by_id.get(id))
            .filter(|e| e.kind == EntityKind::Client)
            .map(|e| e.topic.clone())
            .collect();
        let split_clock = clock_threads
            .iter()
            .any(|c| other_threads.iter().any(|t| t != c));
        let recorded_ks: Vec<u64> = events.keys().map(|pos| pos.k).collect();
        Ok(Self {
            events,
            recorded_ks,
            endpoints,
            by_id,
            expected_inputs,
            nodes,
            graph,
            requests,
            outputs,
            client_guids,
            unmapped_local_client_topics,
            split_clock,
            has_shared_wait_set,
            recorded_tf2_by_ns,
            tf2_signatures,
        })
    }

    pub(super) fn graph_ceiling(&self, cursor_k: u64) -> u64 {
        let next = self.recorded_ks.partition_point(|&k| k <= cursor_k);
        self.recorded_ks
            .get(next)
            .map_or(u64::MAX, |&k| k.saturating_sub(1))
    }

    pub(super) fn is_clock(&self, take: &TakeRec) -> bool {
        self.by_id
            .get(&take.entity)
            .is_some_and(|e| e.topic == "/clock" && e.kind == EntityKind::Subscription)
    }
}

#[derive(Default)]
pub(super) struct Mailbox(VecDeque<TakeRec>);

impl Mailbox {
    const CAPACITY: usize = 64;

    pub(super) fn is_full(&self) -> bool {
        self.0.len() >= Self::CAPACITY
    }

    pub(super) fn push(&mut self, take: TakeRec) -> bool {
        let full = self.0.len() == Self::CAPACITY;
        if full {
            self.0.pop_front();
        }
        self.0.push_back(take);
        full
    }

    pub(super) fn take(&mut self, kind: TakeKind) -> Option<TakeRec> {
        if self.0.front()?.kind != kind {
            return None;
        }
        self.0.pop_front()
    }

    pub(super) fn is_ready(&self) -> bool {
        !self.0.is_empty()
    }

    pub(super) fn discard(&mut self) -> usize {
        let count = self.0.len();
        self.0.clear();
        count
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::replay::log::{EntityRec, GraphQuery, GraphRec, LogEnding, ProcessHeader, WaitRec};

    fn dummy_header() -> ProcessHeader {
        ProcessHeader {
            format: crate::replay::log::RECORD_VERSION,
            cmdline: vec!["/bin/node".into()],
            ros_distro: "humble".into(),
            built_for: "humble".into(),
            library_digest: "digest".into(),
            executable_digest: "01".into(),
            era: "humble".into(),
            codec: "packed-le-v1".into(),
            pid: 1,
        }
    }

    #[test]
    fn timeline_resolves_same_named_nodes_in_distinct_namespaces_and_scopes_graph_ceiling() {
        let log = LoadedLog {
            header: dummy_header(),
            ending: LogEnding::Complete,
            records: vec![
                Record::Node {
                    k: 1,
                    name: "camera".into(),
                    namespace: "/front".into(),
                },
                Record::Node {
                    k: 2,
                    name: "camera".into(),
                    namespace: "/rear".into(),
                },
                Record::Entity(EntityRec {
                    k: 3,
                    id: 0,
                    kind: EntityKind::Publisher,
                    name: "pub:/front/image#0".into(),
                    topic: "/front/image".into(),
                    node: "/front/camera".into(),
                }),
                Record::Entity(EntityRec {
                    k: 4,
                    id: 1,
                    kind: EntityKind::Publisher,
                    name: "pub:/rear/image#0".into(),
                    topic: "/rear/image".into(),
                    node: "/rear/camera".into(),
                }),
                Record::Graph(GraphRec {
                    k: 5,
                    thread: 0,
                    query: GraphQuery::ServerIsAvailable,
                    name: "/add".into(),
                    ret: 0,
                    answer: 0,
                }),
                Record::Wait(WaitRec {
                    k: 10,
                    thread: 0,
                    ret: 0,
                    timeout_ns: -1,
                    attached: vec![],
                    ready: vec![],
                }),
                Record::Graph(GraphRec {
                    k: 12,
                    thread: 0,
                    query: GraphQuery::ServerIsAvailable,
                    name: "/add".into(),
                    ret: 0,
                    answer: 1,
                }),
                Record::Wait(WaitRec {
                    k: 15,
                    thread: 0,
                    ret: 0,
                    timeout_ns: -1,
                    attached: vec![],
                    ready: vec![],
                }),
                Record::Graph(GraphRec {
                    k: 18,
                    thread: 0,
                    query: GraphQuery::ServerIsAvailable,
                    name: "/add".into(),
                    ret: 0,
                    answer: 0,
                }),
            ],
        };
        let tl = Timeline::from_log(log).expect("distinct namespaces must resolve");
        assert!(tl.endpoints.contains_key(&Endpoint {
            owner: "/front/camera".into(),
            kind: EntityKind::Publisher,
            topic: "/front/image".into(),
        }));
        assert!(tl.endpoints.contains_key(&Endpoint {
            owner: "/rear/camera".into(),
            kind: EntityKind::Publisher,
            topic: "/rear/image".into(),
        }));
        // Startup cursor 0 sees startup query k=5, not k=12 from wait k=10.
        assert_eq!(
            tl.graph
                .at(tl.graph_ceiling(0), GraphQuery::ServerIsAvailable, "/add"),
            Some((0, 0))
        );
        // After wait k=10, callback query k=12 is visible, but k=18 after wait k=15 is not.
        assert_eq!(
            tl.graph
                .at(tl.graph_ceiling(10), GraphQuery::ServerIsAvailable, "/add"),
            Some((0, 1))
        );
        // After wait k=15, k=18 is visible.
        assert_eq!(
            tl.graph
                .at(tl.graph_ceiling(15), GraphQuery::ServerIsAvailable, "/add"),
            Some((0, 0))
        );
    }

    #[test]
    fn timeline_maps_client_guid_without_response_take_and_flags_legacy_unmapped_clients() {
        use crate::replay::log::OutputRec;
        let guid = [0x42; 16];
        let base_records = || {
            vec![
                Record::Node {
                    k: 1,
                    name: "rpc".into(),
                    namespace: "/cell".into(),
                },
                Record::Entity(EntityRec {
                    k: 2,
                    id: 0,
                    kind: EntityKind::Service,
                    name: "srv:/sum#0".into(),
                    topic: "/sum".into(),
                    node: "/cell/rpc".into(),
                }),
                Record::Entity(EntityRec {
                    k: 3,
                    id: 1,
                    kind: EntityKind::Client,
                    name: "cli:/sum#0".into(),
                    topic: "/sum".into(),
                    node: "/cell/rpc".into(),
                }),
                Record::Output(OutputRec {
                    k: 5,
                    thread: 0,
                    entity: 1,
                    kind: OutputKind::Request,
                    ret: RMW_RET_OK,
                    has_payload: true,
                    len: 8,
                    hash: 0x1234,
                }),
            ]
        };

        let mut with_guid = base_records();
        with_guid.insert(3, Record::ClientGuid { k: 4, id: 1, guid });
        let tl = Timeline::from_log(LoadedLog {
            header: dummy_header(),
            ending: LogEnding::Complete,
            records: with_guid,
        })
        .expect("recorded ClientGuid resolves without response take");
        assert_eq!(tl.client_guids.get(&guid), Some(&1));
        assert!(tl.unmapped_local_client_topics.is_empty());

        let legacy = Timeline::from_log(LoadedLog {
            header: dummy_header(),
            ending: LogEnding::Complete,
            records: base_records(),
        })
        .expect("legacy log loads");
        assert!(!legacy.client_guids.contains_key(&guid));
        assert!(legacy.unmapped_local_client_topics.contains("/sum"));

        let mut idle_client = base_records();
        idle_client.pop();
        let idle = Timeline::from_log(LoadedLog {
            header: dummy_header(),
            ending: LogEnding::Complete,
            records: idle_client,
        })
        .expect("idle legacy client loads");
        assert!(idle.unmapped_local_client_topics.is_empty());
    }

    #[test]
    fn shared_workers_sending_client_requests_match_responses_by_explicit_sequence_even_out_of_order(
    ) {
        use crate::replay::log::{OutputRec, TakeRec};
        let guid = [0x77; 16];
        let records = vec![
            Record::Node {
                k: 1,
                name: "bt_navigator".into(),
                namespace: "/".into(),
            },
            Record::Entity(EntityRec {
                k: 2,
                id: 1,
                kind: EntityKind::Client,
                name: "cli:/compute#0".into(),
                topic: "/compute".into(),
                node: "/bt_navigator".into(),
            }),
            Record::SharedWaitSet {
                k: 3,
                lane: 0,
                thread: 5,
            },
            // Worker 5 appends seq=2 BEFORE Worker 0 appends seq=1 (concurrent
            // sends on one client across shared wait-set worker threads).
            Record::Output(OutputRec {
                k: 10,
                thread: 5,
                entity: 1,
                kind: OutputKind::Request,
                ret: RMW_RET_OK,
                has_payload: true,
                len: 8,
                hash: 0x2222,
            }),
            Record::RequestSeq {
                k: 11,
                entity: 1,
                seq: 2,
                has_payload: true,
                len: 8,
                hash: 0x2222,
            },
            Record::Output(OutputRec {
                k: 12,
                thread: 0,
                entity: 1,
                kind: OutputKind::Request,
                ret: RMW_RET_OK,
                has_payload: true,
                len: 8,
                hash: 0x1111,
            }),
            Record::RequestSeq {
                k: 13,
                entity: 1,
                seq: 1,
                has_payload: true,
                len: 8,
                hash: 0x1111,
            },
            Record::Take(TakeRec {
                k: 20,
                thread: 0,
                entity: 1,
                kind: TakeKind::Response,
                ret: RMW_RET_OK,
                taken: true,
                seq: 1,
                source_ts: 0,
                received_ts: 0,
                guid,
                body: vec![1],
            }),
            Record::Take(TakeRec {
                k: 21,
                thread: 5,
                entity: 1,
                kind: TakeKind::Response,
                ret: RMW_RET_OK,
                taken: true,
                seq: 2,
                source_ts: 0,
                received_ts: 0,
                guid,
                body: vec![2],
            }),
        ];
        let tl = Timeline::from_log(LoadedLog {
            header: dummy_header(),
            ending: LogEnding::Complete,
            records,
        })
        .expect("multi-worker client log loads");
        let r1 = tl.requests.get(&(1, 1)).expect("seq 1 matched");
        assert_eq!((r1.fingerprint.hash, r1.fingerprint.len), (0x1111, 8));
        assert_eq!(r1.response, Pos::recorded(20));
        let r2 = tl.requests.get(&(1, 2)).expect("seq 2 matched");
        assert_eq!((r2.fingerprint.hash, r2.fingerprint.len), (0x2222, 8));
        assert_eq!(r2.response, Pos::recorded(21));
    }
}
