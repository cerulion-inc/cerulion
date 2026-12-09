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
    pub endpoints: BTreeMap<Endpoint, EntityId>,
    pub by_id: BTreeMap<EntityId, Endpoint>,
    pub expected_inputs: BTreeSet<EntityId>,
    pub nodes: BTreeSet<String>,
    pub graph: GraphStateAtK,
    pub requests: BTreeMap<(EntityId, i64), Request>,
    pub outputs: OutputHistory,
    pub client_guids: BTreeMap<[u8; 16], EntityId>,
    pub split_clock: bool,
}

impl Timeline {
    pub(super) fn from_log(log: LoadedLog) -> Result<Self, String> {
        let mut nodes = BTreeSet::new();
        let mut owner_names: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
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
                    let fqn = super::super::join_node(namespace, name);
                    nodes.insert(fqn.clone());
                    owner_names
                        .entry(name.clone())
                        .or_default()
                        .insert(fqn.clone());
                    last_node = Some(fqn);
                }
                Record::Entity(e) if e.kind == EntityKind::Guard => {
                    if tagged_guards {
                        if nodes.contains(&e.topic) {
                            graph_guards.insert(e.id, e.topic.clone());
                        }
                    } else if let Some(node) = preceding_node {
                        graph_guards.insert(e.id, node);
                    }
                }
                Record::Entity(e) => {
                    let owner = if nodes.contains(&e.node) {
                        e.node.clone()
                    } else if let Some(names) =
                        owner_names.get(&e.node).filter(|set| set.len() == 1)
                    {
                        names.first().expect("one owner").clone()
                    } else {
                        return Err(format!(
                            "cannot resolve the recorded owner of endpoint {}",
                            e.name
                        ));
                    };
                    let key = Endpoint {
                        owner,
                        kind: e.kind,
                        topic: e.topic.clone(),
                    };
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
                Record::Graph(g) => {
                    graph.insert(g);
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
            if unordered_requests.contains(&id) {
                continue;
            }
            let index = seq.checked_sub(1).and_then(|n| usize::try_from(n).ok());
            if let Some(fingerprint) =
                index.and_then(|i| sent.get(&id)?.1.get(i).copied().flatten())
            {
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
        let split_clock = clock_threads
            .iter()
            .any(|c| other_threads.iter().any(|t| t != c));
        Ok(Self {
            events,
            endpoints,
            by_id,
            expected_inputs,
            nodes,
            graph,
            requests,
            outputs,
            client_guids,
            split_clock,
        })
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
