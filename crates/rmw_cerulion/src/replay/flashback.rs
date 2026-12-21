use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use serde::Serialize;

use super::log::{
    AnchorRec, EntityId, EntityKind, GraphQuery, GraphRec, LoadedLog, OutputKind, Record, TakeKind,
    TakeRec, WaitRec,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ResumeTarget {
    RosTime(i64),
    Anchor(usize),
}

#[derive(Clone, Copy, Debug)]
pub(super) struct ResumeRequest {
    pub target: ResumeTarget,
    pub preroll_ns: i64,
}

pub(crate) fn seconds_ns(value: &str) -> Option<i64> {
    let digits = value.strip_prefix('-').unwrap_or(value);
    let (sec, frac) = digits.split_once('.').unwrap_or((digits, ""));
    if sec.is_empty()
        || !sec.bytes().all(|b| b.is_ascii_digit())
        || frac.len() > 9
        || !frac.bytes().all(|b| b.is_ascii_digit())
    {
        return None;
    }
    let ns = sec
        .parse::<i128>()
        .ok()?
        .checked_mul(1_000_000_000)?
        .checked_add(
            frac.bytes()
                .fold(0i128, |a, b| a * 10 + i128::from(b - b'0'))
                * 10i128.pow(9 - frac.len() as u32),
        )?;
    i64::try_from(if value.starts_with('-') { -ns } else { ns }).ok()
}

impl ResumeRequest {
    pub fn parse(at: &str, preroll: &str) -> Result<Self, ResumeRefusal> {
        let target = if let Some(index) = at.strip_prefix("anchor:") {
            if !index.bytes().all(|c| c.is_ascii_digit()) {
                return Err(ResumeRefusal::InvalidRequest);
            }
            ResumeTarget::Anchor(index.parse().map_err(|_| ResumeRefusal::InvalidRequest)?)
        } else {
            ResumeTarget::RosTime(seconds_ns(at).ok_or(ResumeRefusal::InvalidRequest)?)
        };
        Ok(Self {
            target,
            preroll_ns: seconds_ns(preroll)
                .filter(|n| *n >= 0)
                .ok_or(ResumeRefusal::InvalidRequest)?,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum ResumeMode {
    Preroll,
    StateHooks,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Phase {
    Construct,
    Prime,
    PreRoll,
    Open,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(tag = "grade", rename_all = "snake_case")]
pub(super) enum WarmupGrade {
    ConvergedIdentical { segments: usize, outputs: usize },
    Unconverged { first_mismatch_k: u64 },
    Unobserved,
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum ResumeRefusal {
    InvalidRequest,
    LogPredatesResume,
    NoClock,
    TargetOutsideLog,
    NoUsableAnchor,
    ClockBodyUnreadable,
    EntityCreatedInSkippedRange(String),
    StateChangedOutsideServices(String),
    ShapeDrift(String),
    RestoreFailed(String),
    TimerPhaseDrift(String),
    DrainDidNotSettle,
}

impl fmt::Display for ResumeRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}

pub(crate) fn clock_ns(body: &[u8]) -> Result<i64, ResumeRefusal> {
    let bytes: &[u8; 8] = body
        .try_into()
        .map_err(|_| ResumeRefusal::ClockBodyUnreadable)?;
    let sec = i32::from_le_bytes(bytes[..4].try_into().unwrap());
    let ns = u32::from_le_bytes(bytes[4..].try_into().unwrap());
    if ns >= 1_000_000_000 {
        return Err(ResumeRefusal::ClockBodyUnreadable);
    }
    Ok(i64::from(sec) * 1_000_000_000 + i64::from(ns))
}

#[derive(Debug)]
pub(super) struct FlashbackAnchorIndex<'a> {
    anchors: Vec<&'a AnchorRec>,
    clocks: Vec<(u64, i64, u64)>,
}

impl FlashbackAnchorIndex<'_> {
    fn time_window(&self, at: i64) -> Option<u64> {
        self.clocks
            .iter()
            .find(|(_, ns, _)| *ns >= at)
            .map(|(_, _, window)| *window)
    }
}

#[derive(Debug)]
pub(super) struct ResumePlan {
    pub mode: ResumeMode,
    pub ctor_k: u64,
    pub pre_k: u64,
    pub open_k: u64,
    pub verify_from_k: Option<u64>,
    pub anchor: Option<AnchorRec>,
    pub waiters: BTreeSet<u32>,
    pub client_next: BTreeMap<EntityId, i64>,
    pub waits: Vec<WaitRec>,
    pub takes: Vec<TakeRec>,
    event_ks: Vec<u64>,
    graph: Vec<GraphRec>,
}

impl ResumePlan {
    pub fn phase(&self, k: u64) -> Phase {
        if k < self.ctor_k {
            Phase::Construct
        } else if k < self.pre_k {
            Phase::Prime
        } else if k < self.open_k {
            Phase::PreRoll
        } else {
            Phase::Open
        }
    }

    pub fn next_graph_before_open(
        &self,
        k: u64,
        query: GraphQuery,
        name: &str,
        cursor: &mut usize,
    ) -> Option<(i32, u64)> {
        let next = self.event_ks.partition_point(|&ek| ek <= k);
        let start = next.checked_sub(1).map_or(0, |i| self.event_ks[i]);
        let ceiling = self
            .event_ks
            .get(next)
            .copied()
            .unwrap_or(self.open_k)
            .min(self.open_k);
        let end = self.graph.partition_point(|g| g.k < ceiling);
        let window_start = self.graph[..end].partition_point(|g| g.k < start);
        let pos = (*cursor).max(window_start).min(end);
        if let Some(rel) = self.graph[pos..end]
            .iter()
            .position(|g| g.query == query && g.name == name)
        {
            let idx = pos + rel;
            *cursor = idx + 1;
            let g = &self.graph[idx];
            return Some((g.ret, g.answer));
        }
        self.graph[..end]
            .iter()
            .rev()
            .find(|g| g.query == query && g.name == name)
            .map(|g| (g.ret, g.answer))
    }

    pub fn graph_cursor_after(&self, k: u64) -> usize {
        self.graph.partition_point(|g| g.k <= k)
    }

    #[cfg(test)]
    pub fn graph_before_open(&self, k: u64, query: GraphQuery, name: &str) -> Option<(i32, u64)> {
        let mut cursor = 0;
        self.next_graph_before_open(k, query, name, &mut cursor)
    }

    pub fn construction_graph(&self) -> super::gate::GraphAnswers {
        super::gate::GraphAnswers::new(
            &self.graph[..self.graph.partition_point(|g| g.k < self.ctor_k)],
        )
    }
}

pub(super) fn plan(log: &LoadedLog, request: ResumeRequest) -> Result<ResumePlan, ResumeRefusal> {
    if log.header.format < 2 {
        return Err(ResumeRefusal::LogPredatesResume);
    }
    let mut entities = BTreeMap::new();
    let mut metadata = BTreeMap::new();
    let mut previous_wait = BTreeMap::new();
    let mut window = BTreeMap::new();
    let mut nodes = Vec::new();
    let mut normalizer = super::node_name::NodeNormalizer::default();
    let lanes = super::log::LaneMap::from_records(&log.records);
    let all_waits: Vec<WaitRec> = log
        .records
        .iter()
        .filter_map(|r| match r {
            Record::Wait(w) => Some(w.clone()),
            _ => None,
        })
        .collect();
    let all_takes: Vec<TakeRec> = log
        .records
        .iter()
        .filter_map(|r| match r {
            Record::Take(t) => Some(t.clone()),
            _ => None,
        })
        .collect();
    let matched_waits = super::gate::match_takes_to_waits(&all_waits, &all_takes, &lanes);
    let mut ctor = None;
    let mut index = FlashbackAnchorIndex {
        anchors: Vec::new(),
        clocks: Vec::new(),
    };
    for r in &log.records {
        match r {
            Record::Node { k, name, namespace } => {
                let (_, fqn) = normalizer.register_node(name, namespace);
                nodes.push((*k, fqn));
            }
            Record::Entity(e) => {
                entities.insert(e.id, e);
            }
            Record::EntityMeta {
                id,
                durability,
                depth,
                thread,
                ..
            } => {
                metadata.insert(*id, (*durability, *depth, *thread));
            }
            Record::Wait(w) => {
                ctor.get_or_insert(w.k);
                previous_wait.insert(w.thread, w.k);
            }
            Record::Take(t) => {
                let w = matched_waits
                    .get(&t.k)
                    .copied()
                    .unwrap_or_else(|| *previous_wait.get(&t.thread).unwrap_or(&t.k));
                window.insert(t.k, w);
                if t.taken
                    && entities
                        .get(&t.entity)
                        .is_some_and(|e| e.topic == "/clock" && e.kind == EntityKind::Subscription)
                {
                    index.clocks.push((t.k, clock_ns(&t.body)?, w));
                }
            }
            Record::Anchor(a) => index.anchors.push(a),
            _ => {}
        }
    }
    let ctor = ctor.ok_or(ResumeRefusal::TargetOutsideLog)?;
    let last_wait = previous_wait.values().copied().max().unwrap_or(ctor);
    if entities
        .values()
        .any(|e| e.kind == EntityKind::Subscription && !metadata.contains_key(&e.id))
    {
        return Err(ResumeRefusal::LogPredatesResume);
    }
    let usable = |a: &&AnchorRec| {
        if a.in_flight_requests != 0 || a.states.is_empty() || last_wait <= a.k {
            return false;
        }
        let roster: Vec<String> = if !a.live_nodes.is_empty() {
            a.live_nodes
                .iter()
                .map(|n| normalizer.resolve_fqn(n))
                .collect()
        } else {
            nodes
                .iter()
                .take_while(|(k, _)| *k < a.k)
                .map(|(_, node)| node.clone())
                .collect()
        };
        let unique: BTreeSet<&str> = roster.iter().map(String::as_str).collect();
        if unique.len() != roster.len() {
            return false;
        }
        unique.iter().all(|node| {
            a.states
                .iter()
                .any(|s| normalizer.resolve_fqn(&s.node) == *node)
        })
    };
    let (open, anchor, pre, verify) =
        match request.target {
            ResumeTarget::Anchor(n) => {
                let a = index
                    .anchors
                    .get(n)
                    .copied()
                    .filter(usable)
                    .ok_or(ResumeRefusal::NoUsableAnchor)?;
                (a.k, Some(a), a.k, None)
            }
            ResumeTarget::RosTime(at) => {
                let Some(first) = index.clocks.first() else {
                    return Err(ResumeRefusal::NoClock);
                };
                if at < first.1 {
                    return Err(ResumeRefusal::TargetOutsideLog);
                }
                let open = index
                    .time_window(at)
                    .ok_or(ResumeRefusal::TargetOutsideLog)?;
                let a =
                    index.anchors.iter().copied().rev().find(|a| {
                        a.k <= open && a.ros_clock_ns.is_none_or(|ns| ns <= at) && usable(a)
                    });
                let pre = a.map_or_else(
                    || {
                        index
                            .time_window(at.saturating_sub(request.preroll_ns))
                            .unwrap_or(open)
                    },
                    |a| a.k,
                );
                let verify = a.is_none().then(|| {
                    index
                        .time_window(at.saturating_sub(request.preroll_ns / 2))
                        .unwrap_or(open)
                });
                (open, a, pre, verify)
            }
        };
    let mut plan = ResumePlan {
        mode: if anchor.is_some() {
            ResumeMode::StateHooks
        } else {
            ResumeMode::Preroll
        },
        ctor_k: ctor,
        pre_k: pre,
        open_k: open,
        verify_from_k: verify,
        anchor: anchor.map(|a| {
            let mut normalized = a.clone();
            for s in &mut normalized.states {
                s.node = normalizer.resolve_fqn(&s.node);
            }
            normalized.states.sort_by(|x, y| x.node.cmp(&y.node));
            normalized
        }),
        waiters: anchor.map_or_else(BTreeSet::new, |a| {
            if !a.waiters.is_empty() {
                a.waiters
                    .iter()
                    .copied()
                    .chain([a.thread])
                    .map(|t| lanes.lane_of(t))
                    .collect()
            } else {
                log.records
                    .iter()
                    .filter_map(|r| match r {
                        Record::Wait(w) if w.k < a.k => Some(w.thread),
                        _ => None,
                    })
                    .chain([a.thread])
                    .map(|t| lanes.lane_of(t))
                    .collect()
            }
        }),
        client_next: BTreeMap::new(),
        waits: Vec::new(),
        takes: Vec::new(),
        event_ks: Vec::new(),
        graph: Vec::new(),
    };
    let mut retained: BTreeMap<EntityId, u64> = metadata
        .iter()
        .filter(|(_, (d, _, _))| *d == crate::ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
        .map(|(id, (_, depth, _))| (*id, *depth))
        .collect();
    let pre_ros = anchor.and_then(|a| a.ros_clock_ns).or_else(|| {
        index
            .clocks
            .iter()
            .find(|(_, _, w)| *w == pre)
            .or_else(|| index.clocks.iter().rev().find(|(k, _, _)| *k < pre))
            .map(|(_, ns, _)| *ns)
    });
    let stamp = |t: &TakeRec| {
        if t.received_ts != 0 {
            t.received_ts
        } else {
            t.source_ts
        }
    };
    let pre_stamp = log.records.iter().rev().find_map(|r| match r {
        Record::Take(t) if t.taken && t.k < pre && stamp(t) != 0 => Some(stamp(t)),
        _ => None,
    });
    let mut pinned = BTreeSet::new();
    for r in log.records.iter().rev() {
        let Record::Take(t) = r else {
            continue;
        };
        let w = window[&t.k];
        if plan.phase(w) != Phase::Prime {
            continue;
        }
        if t.k >= pre {
            pinned.insert((w, t.entity));
            continue;
        }
        if !t.taken {
            continue;
        }
        let Some(e) = entities.get(&t.entity) else {
            return Err(ResumeRefusal::LogPredatesResume);
        };
        let depth = retained.get_mut(&e.id).is_some_and(|n| {
            if *n > 0 {
                *n -= 1;
                true
            } else {
                false
            }
        });
        let service = t.kind == TakeKind::Request
            && [
                "/set_parameters",
                "/set_parameters_atomically",
                "/change_state",
            ]
            .iter()
            .any(|s| e.topic.ends_with(s));
        let tf = e.kind == EntityKind::Subscription
            && e.topic == "/tf"
            && if let Some(end) = pre_ros {
                let i = index.clocks.partition_point(|(k, _, _)| *k <= t.k);
                i > 0 && (end.saturating_sub(10_000_000_000)..=end).contains(&index.clocks[i - 1].1)
            } else {
                pre_stamp.is_none_or(|end| {
                    (end.saturating_sub(10_000_000_000)..=end).contains(&stamp(t))
                })
            };
        if depth || service || tf {
            pinned.insert((w, e.id));
        }
    }
    let mut clocks = BTreeMap::new();
    for r in &log.records {
        let Record::Take(t) = r else {
            continue;
        };
        if t.k >= pre {
            break;
        }
        if pinned.contains(&(window[&t.k], t.entity)) {
            pinned.extend(clocks.values().copied());
        }
        if t.taken
            && entities
                .get(&t.entity)
                .is_some_and(|e| e.kind == EntityKind::Subscription && e.topic == "/clock")
        {
            clocks.insert(t.entity, (window[&t.k], t.entity));
        }
    }
    pinned.extend(clocks.into_values());
    let mut pinned_segment = BTreeMap::new();
    for r in &log.records {
        match r {
            Record::Wait(w) => {
                pinned_segment.insert(w.thread, false);
                if plan.phase(w.k) == Phase::Prime {
                    if pinned.range((w.k, 0)..=(w.k, u32::MAX)).next().is_none() {
                        continue;
                    }
                    let mut w = w.clone();
                    w.ready.retain(|id| {
                        pinned.contains(&(w.k, *id))
                            || entities
                                .get(id)
                                .is_some_and(|e| e.kind == EntityKind::Guard)
                    });
                    plan.waits.push(w);
                } else {
                    plan.waits.push(w.clone());
                }
            }
            Record::Take(t) => {
                let keep = pinned.contains(&(window[&t.k], t.entity));
                pinned_segment.insert(t.thread, keep);
                if keep || plan.phase(window[&t.k]) != Phase::Prime {
                    plan.takes.push(t.clone());
                }
            }
            Record::Entity(e) if plan.phase(e.k) == Phase::Prime => {
                let skipped_callback = metadata
                    .get(&e.id)
                    .is_none_or(|(_, _, t)| pinned_segment.get(t) == Some(&false));
                if skipped_callback {
                    return Err(ResumeRefusal::EntityCreatedInSkippedRange(e.name.clone()));
                }
            }
            Record::Output(o) if o.ret == 0 => {
                if o.kind == OutputKind::Request && o.k < pre {
                    *plan.client_next.entry(o.entity).or_insert(1) += 1;
                }
                if o.kind == OutputKind::Publish
                    && plan.phase(o.k) == Phase::Prime
                    && !pinned_segment.get(&o.thread).copied().unwrap_or(false)
                    && entities.get(&o.entity).is_some_and(|e| {
                        e.topic == "/parameter_events" || e.topic.ends_with("/transition_event")
                    })
                {
                    return Err(ResumeRefusal::StateChangedOutsideServices(
                        entities[&o.entity].topic.clone(),
                    ));
                }
            }
            Record::Graph(g) if g.k < open => plan.graph.push(g.clone()),
            _ => {}
        }
    }
    plan.event_ks = log
        .records
        .iter()
        .filter_map(|r| match r {
            Record::Wait(w) if w.k < open => Some(w.k),
            Record::Take(t) if t.k < open => Some(t.k),
            _ => None,
        })
        .collect();
    plan.event_ks.sort_unstable();
    plan.event_ks.dedup();
    Ok(plan)
}

pub(super) struct PrefixGate {
    pub gate: super::gate::Gate,
    pub units: usize,
}

impl PrefixGate {
    pub fn split(schedule: &mut super::gate::Schedule, k: u64) -> (Self, super::gate::Gate) {
        let units = schedule.units.partition_point(|u| u.key < k);
        let mut suffix = super::gate::Schedule {
            units: schedule.units.split_off(units),
            mutex_entities: schedule.mutex_entities.clone(),
            window_mutex_entities: schedule.window_mutex_entities.clone(),
            ..Default::default()
        };
        let prefix = Self {
            gate: super::gate::Gate::new(schedule),
            units,
        };
        let gate = super::gate::Gate::new(&suffix);
        schedule.units.append(&mut suffix.units);
        (prefix, gate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::replay::log::{EntityRec, GraphRec, LogEnding, NodeState, OutputRec, ProcessHeader};

    fn run(records: Vec<Record>) -> LoadedLog {
        LoadedLog {
            header: ProcessHeader {
                format: 2,
                cmdline: vec!["observer".into()],
                pid: 0,
                ros_distro: String::new(),
                built_for: String::new(),
                library_digest: String::new(),
                executable_digest: String::new(),
                codec: "packed-le-v1".into(),
                era: "humble".into(),
            },
            records,
            ending: LogEnding::Complete,
        }
    }
    fn entity(k: u64, id: u32, topic: &str, kind: EntityKind) -> Record {
        Record::Entity(EntityRec {
            k,
            id,
            kind,
            name: format!("{}:{topic}#0", kind.prefix()),
            topic: topic.into(),
            node: "observer".into(),
        })
    }
    fn meta(k: u64, id: u32, depth: u64) -> Record {
        Record::EntityMeta {
            k,
            id,
            thread: 0,
            durability: if depth > 0 { 1 } else { 2 },
            depth,
            schema_hash: 0,
            aux_schema_hash: 0,
        }
    }
    fn wait(k: u64, ids: &[u32]) -> Record {
        Record::Wait(WaitRec {
            k,
            thread: 0,
            ret: 0,
            timeout_ns: -1,
            attached: vec![1, 2, 3, 4, 5, 6, 7],
            ready: ids.into(),
        })
    }
    fn take(k: u64, id: u32, sec: i32, kind: TakeKind) -> Record {
        let mut body = sec.to_le_bytes().to_vec();
        body.extend(0u32.to_le_bytes());
        Record::Take(TakeRec {
            k,
            thread: 0,
            entity: id,
            kind,
            ret: 0,
            taken: true,
            seq: k as i64,
            source_ts: 0,
            received_ts: 0,
            guid: [0; 16],
            body,
        })
    }
    fn output(k: u64, id: u32) -> Record {
        Record::Output(OutputRec {
            k,
            thread: 0,
            entity: id,
            kind: OutputKind::Publish,
            ret: 0,
            has_payload: true,
            len: 8,
            hash: 0,
        })
    }
    fn graph(k: u64, answer: u64) -> Record {
        Record::Graph(GraphRec {
            k,
            thread: 0,
            query: GraphQuery::CountSubscribers,
            name: "/out".into(),
            ret: 0,
            answer,
        })
    }
    fn anchor(k: u64, flight: u32) -> Record {
        Record::Anchor(AnchorRec {
            k,
            thread: 0,
            waiters: vec![0],
            live_nodes: vec!["/observer".into()],
            ros_clock_ns: None,
            in_flight_requests: flight,
            states: vec![NodeState {
                node: "/observer".into(),
                blob: Vec::new(),
                timers: Vec::new(),
            }],
        })
    }
    fn request(at: &str, pre: &str) -> ResumeRequest {
        ResumeRequest::parse(at, pre).unwrap()
    }

    #[test]
    fn prime_retains_qos_service_tf_and_clock_windows_with_original_guards() {
        use EntityKind::{Guard, Service, Subscription as S};
        use TakeKind::{Message as M, Request as R};
        let log = run(vec![
            entity(1, 1, "/clock", S),
            meta(2, 1, 0),
            entity(3, 2, "/latched", S),
            meta(4, 2, 2),
            entity(5, 3, "/tf", S),
            meta(6, 3, 0),
            entity(7, 4, "/n/change_state", Service),
            entity(8, 5, "/ignored", S),
            meta(9, 5, 0),
            entity(10, 6, "", Guard),
            graph(11, 1),
            wait(12, &[1]),
            take(13, 1, 1, M),
            wait(14, &[2, 3]),
            take(15, 2, 1, M),
            take(16, 3, 1, M),
            wait(17, &[1]),
            take(18, 1, 25, M),
            wait(19, &[4, 5, 6]),
            take(20, 4, 1, R),
            entity(21, 7, "/new", S),
            meta(22, 7, 0),
            take(23, 5, 0, M),
            graph(24, 2),
            wait(25, &[2, 3, 6]),
            take(26, 2, 2, M),
            take(27, 2, 3, M),
            take(28, 2, 4, M),
            take(29, 3, 25, M),
            wait(30, &[1]),
            take(31, 1, 30, M),
            wait(32, &[5]),
            take(33, 5, 8, M),
            wait(34, &[1]),
            take(35, 1, 31, M),
            graph(36, 3),
        ]);
        let p = plan(&log, request("31", "1")).unwrap();
        assert_eq!(
            (p.ctor_k, p.pre_k, p.open_k, p.verify_from_k),
            (12, 30, 34, Some(34))
        );
        assert_eq!(
            p.waits
                .iter()
                .map(|w| (w.k, w.ready.clone()))
                .collect::<Vec<_>>(),
            vec![
                (17, vec![1]),
                (19, vec![4, 6]),
                (25, vec![2, 3, 6]),
                (30, vec![1]),
                (32, vec![5]),
                (34, vec![1])
            ]
        );
        assert_eq!(
            p.takes.iter().map(|t| t.k).collect::<Vec<_>>(),
            [18, 20, 26, 27, 28, 29, 31, 33, 35]
        );
        assert_eq!(
            p.graph_before_open(19, GraphQuery::CountSubscribers, "/out"),
            Some((0, 1))
        );
        assert_eq!(
            p.graph_before_open(33, GraphQuery::CountSubscribers, "/out"),
            Some((0, 2))
        );
        assert_eq!(
            p.graph_before_open(99, GraphQuery::CountSubscribers, "/out"),
            Some((0, 2))
        );
    }

    #[test]
    fn preroll_keeps_a_delivery_whose_other_executor_wait_returned_during_prime() {
        use EntityKind::Subscription as S;
        use TakeKind::Message as M;
        let Record::Wait(mut other_wait) = wait(7, &[2]) else {
            unreachable!()
        };
        other_wait.thread = 1;
        let Record::Take(mut other_take) = take(10, 2, 17, M) else {
            unreachable!()
        };
        other_take.thread = 1;
        let log = run(vec![
            entity(1, 1, "/clock", S),
            meta(2, 1, 0),
            entity(3, 2, "/in", S),
            meta(4, 2, 0),
            wait(5, &[1]),
            take(6, 1, 1, M),
            Record::Wait(other_wait),
            wait(8, &[1]),
            take(9, 1, 8, M),
            Record::Take(other_take),
            wait(11, &[1]),
            take(12, 1, 10, M),
        ]);
        let p = plan(&log, request("10", "2")).unwrap();
        assert_eq!((p.pre_k, p.open_k), (8, 11));
        assert_eq!(
            p.waits.iter().map(|w| w.k).collect::<Vec<_>>(),
            [5, 7, 8, 11]
        );
        assert_eq!(
            p.takes.iter().map(|t| t.k).collect::<Vec<_>>(),
            [6, 9, 10, 12]
        );
    }

    #[test]
    fn a_clock_jump_excludes_old_tf_and_client_seeds_count_only_committed_requests() {
        use EntityKind::{Client, Subscription as S};
        use TakeKind::Message as M;
        let send = |k, ret| {
            Record::Output(OutputRec {
                k,
                thread: 0,
                entity: 3,
                kind: OutputKind::Request,
                ret,
                has_payload: true,
                len: 0,
                hash: 0,
            })
        };
        let mut log = run(vec![
            entity(1, 1, "/clock", S),
            meta(2, 1, 0),
            entity(3, 2, "/tf", S),
            meta(4, 2, 0),
            entity(5, 3, "/service", Client),
            wait(6, &[1]),
            take(7, 1, 1, M),
            wait(8, &[2]),
            take(9, 2, 0, M),
            send(10, 0),
            send(11, 1),
            send(12, 0),
            wait(13, &[1]),
            take(14, 1, 90, M),
            wait(15, &[1]),
            take(16, 1, 100, M),
        ]);
        let p = plan(&log, request("100", "10")).unwrap();
        assert!(p.takes.iter().all(|t| t.entity != 2));
        assert_eq!(p.client_next.get(&3), Some(&3));
        log.records.remove(3);
        assert_eq!(
            plan(&log, request("100", "10")).unwrap_err(),
            ResumeRefusal::LogPredatesResume
        );
    }

    #[test]
    fn state_changes_in_the_same_wait_but_after_an_unpinned_take_are_refused() {
        use EntityKind::{Publisher, Service, Subscription as S};
        use TakeKind::{Message as M, Request as R};
        let mut log = run(vec![
            entity(1, 1, "/clock", S),
            meta(2, 1, 0),
            entity(3, 2, "/n/set_parameters_atomically", Service),
            entity(4, 3, "/in", S),
            meta(5, 3, 0),
            entity(6, 4, "/parameter_events", Publisher),
            wait(7, &[2, 3]),
            take(8, 2, 0, R),
            output(9, 4),
            take(10, 3, 0, M),
            wait(15, &[1]),
            take(16, 1, 4, M),
        ]);
        assert!(plan(&log, request("4", "0")).is_ok());
        log.records.insert(10, output(11, 4));
        assert!(matches!(
            plan(&log, request("4", "0")),
            Err(ResumeRefusal::StateChangedOutsideServices(_))
        ));
        log.records[10] = entity(11, 9, "/late", Publisher);
        assert!(matches!(
            plan(&log, request("4", "0")),
            Err(ResumeRefusal::EntityCreatedInSkippedRange(_))
        ));
    }

    #[test]
    fn numbered_anchors_do_not_renumber_busy_anchors_and_need_no_clock() {
        let mut log = run(vec![anchor(1, 0), wait(2, &[]), anchor(3, 1), wait(4, &[])]);
        assert_eq!(
            plan(&log, request("anchor:0", "15")).unwrap().mode,
            ResumeMode::StateHooks
        );
        assert_eq!(
            plan(&log, request("anchor:1", "15")).unwrap_err(),
            ResumeRefusal::NoUsableAnchor
        );
        assert_eq!(
            plan(&log, request("anchor:2", "15")).unwrap_err(),
            ResumeRefusal::NoUsableAnchor
        );
        assert_eq!(
            plan(&log, request("1", "15")).unwrap_err(),
            ResumeRefusal::NoClock
        );
        log.header.format = 1;
        assert_eq!(
            plan(&log, request("anchor:0", "15")).unwrap_err(),
            ResumeRefusal::LogPredatesResume
        );
    }

    #[test]
    fn ros_target_uses_the_latest_settled_anchor_or_falls_back_to_preroll() {
        let mut log = run(vec![
            entity(1, 1, "/clock", EntityKind::Subscription),
            meta(2, 1, 0),
            anchor(3, 0),
            wait(4, &[1]),
            take(5, 1, 1, TakeKind::Message),
            anchor(6, 1),
            wait(7, &[1]),
            take(8, 1, 2, TakeKind::Message),
        ]);
        assert_eq!(plan(&log, request("2", "1")).unwrap().pre_k, 3);
        log.records.remove(2);
        assert_eq!(
            plan(&log, request("2", "1")).unwrap().mode,
            ResumeMode::Preroll
        );
        for t in ["0", "3"] {
            assert_eq!(
                plan(&log, request(t, "1")).unwrap_err(),
                ResumeRefusal::TargetOutsideLog
            );
        }
        if let Some(Record::Take(t)) = log.records.last_mut() {
            t.body.clear();
        }
        assert_eq!(
            plan(&log, request("2", "1")).unwrap_err(),
            ResumeRefusal::ClockBodyUnreadable
        );
    }

    #[test]
    fn clock_is_signed_seconds_and_unsigned_subseconds_in_packed_little_endian() {
        assert_eq!(
            clock_ns(&[255, 255, 255, 255, 1, 0, 0, 0]),
            Ok(-999_999_999)
        );
        assert_eq!(clock_ns(&[0; 7]), Err(ResumeRefusal::ClockBodyUnreadable));
        assert_eq!(
            clock_ns(&[0, 0, 0, 0, 0, 202, 154, 59]),
            Err(ResumeRefusal::ClockBodyUnreadable)
        );
        assert_eq!(seconds_ns("-0.000000001"), Some(-1));
        for text in ["inf", "nan", "0.0000000001", "9223372037", "1e6"] {
            assert_eq!(seconds_ns(text), None);
        }
        for (at, preroll) in [
            ("anchor:", "1"),
            ("anchor:x", "1"),
            ("nan", "1"),
            ("1", "-1"),
            ("1", "nan"),
        ] {
            assert_eq!(
                ResumeRequest::parse(at, preroll).unwrap_err(),
                ResumeRefusal::InvalidRequest,
                "expected InvalidRequest for ({at}, {preroll})"
            );
        }
    }

    #[test]
    fn anchor_roster_tracks_live_waiters_live_nodes_and_refuses_duplicate_node_names() {
        let mut setup_wait = match wait(4, &[]) {
            Record::Wait(w) => w,
            _ => unreachable!(),
        };
        setup_wait.thread = 1;
        let log = run(vec![
            Record::Node {
                k: 1,
                name: "setup".into(),
                namespace: "/".into(),
            },
            Record::Node {
                k: 2,
                name: "main".into(),
                namespace: "/".into(),
            },
            Record::Wait(setup_wait),
            wait(5, &[]),
            Record::Anchor(AnchorRec {
                k: 6,
                thread: 0,
                waiters: vec![0],
                live_nodes: vec!["/main".into()],
                ros_clock_ns: None,
                in_flight_requests: 0,
                states: vec![NodeState {
                    node: "/main".into(),
                    blob: vec![7],
                    timers: Vec::new(),
                }],
            }),
            wait(7, &[]),
        ]);
        let p = plan(&log, request("anchor:0", "0")).expect("exited thread and destroyed node");
        assert_eq!(p.waiters, BTreeSet::from([0]));

        let dup = run(vec![
            Record::Node {
                k: 1,
                name: "worker".into(),
                namespace: "/".into(),
            },
            Record::Node {
                k: 2,
                name: "worker".into(),
                namespace: "/".into(),
            },
            wait(3, &[]),
            Record::Anchor(AnchorRec {
                k: 4,
                thread: 0,
                waiters: vec![0],
                live_nodes: vec!["/worker".into(), "/worker".into()],
                ros_clock_ns: None,
                in_flight_requests: 0,
                states: vec![NodeState {
                    node: "/worker".into(),
                    blob: vec![1],
                    timers: Vec::new(),
                }],
            }),
            wait(5, &[]),
        ]);
        assert_eq!(
            plan(&dup, request("anchor:0", "0")).unwrap_err(),
            ResumeRefusal::NoUsableAnchor
        );
    }

    #[test]
    fn startup_thread_entity_creation_after_other_executor_wait_is_allowed_and_graph_order_preserved(
    ) {
        use EntityKind::Subscription as S;
        use TakeKind::Message as M;
        let log = run(vec![
            entity(1, 1, "/clock", S),
            meta(2, 1, 0),
            wait(3, &[1]),
            take(4, 1, 1, M),
            // Thread 1 never waited: concurrent startup entity creation.
            entity(5, 2, "/late_startup", S),
            Record::EntityMeta {
                k: 6,
                id: 2,
                thread: 1,
                durability: 2,
                depth: 0,
                schema_hash: 0,
                aux_schema_hash: 0,
            },
            wait(7, &[1]),
            take(8, 1, 20, M),
            graph(9, 0),
            graph(10, 1),
            wait(11, &[2]),
            take(12, 2, 0, M),
            graph(13, 9),
            wait(14, &[1]),
            take(15, 1, 25, M),
        ]);
        let p = plan(&log, request("25", "5")).expect("concurrent startup thread allowed");
        let mut cursor = 0;
        assert_eq!(
            p.next_graph_before_open(8, GraphQuery::CountSubscribers, "/out", &mut cursor),
            Some((0, 0))
        );
        assert_eq!(
            p.next_graph_before_open(8, GraphQuery::CountSubscribers, "/out", &mut cursor),
            Some((0, 1))
        );
        assert_eq!(
            p.next_graph_before_open(8, GraphQuery::CountSubscribers, "/out", &mut cursor),
            Some((0, 1))
        );
    }

    #[test]
    fn extra_startup_graph_query_keeps_latest_construction_answer_instead_of_rewinding() {
        use EntityKind::Subscription as S;
        use TakeKind::Message as M;
        let log = run(vec![
            entity(1, 1, "/clock", S),
            meta(2, 1, 0),
            graph(3, 0),
            graph(4, 1),
            wait(5, &[1]),
            take(6, 1, 10, M),
            graph(7, 2),
            wait(8, &[1]),
            take(9, 1, 20, M),
            wait(10, &[1]),
            take(11, 1, 25, M),
        ]);
        let p = plan(&log, request("25", "5")).expect("plan succeeds");
        let mut ctor = p.construction_graph();
        let mut cursor = 0usize;

        let first = ctor
            .next(GraphQuery::CountSubscribers, "/out")
            .expect("first construction answer");
        assert_eq!(first.answer, 0);
        cursor = cursor.max(p.graph_cursor_after(first.k));

        let second = ctor
            .next(GraphQuery::CountSubscribers, "/out")
            .expect("second construction answer");
        assert_eq!(second.answer, 1);
        cursor = cursor.max(p.graph_cursor_after(second.k));
        assert!(ctor.next(GraphQuery::CountSubscribers, "/out").is_none());

        assert_eq!(
            p.next_graph_before_open(second.k, GraphQuery::CountSubscribers, "/out", &mut cursor),
            Some((0, 1))
        );
        assert_eq!(
            p.next_graph_before_open(6, GraphQuery::CountSubscribers, "/out", &mut cursor),
            Some((0, 2))
        );
        assert_eq!(
            p.next_graph_before_open(6, GraphQuery::CountSubscribers, "/out", &mut cursor),
            Some((0, 2))
        );
    }

    #[test]
    fn tf2_listener_state_anchors_plan_and_normalize_across_new_and_legacy_logs() {
        use super::super::log::NodeState;
        use EntityKind::Subscription as S;
        use TakeKind::Message as M;
        let mk_anchor = |k, node_name: &str, live_name: &str| {
            Record::Anchor(AnchorRec {
                k,
                thread: 0,
                waiters: vec![0],
                live_nodes: vec!["/planner_server".into(), live_name.into()],
                ros_clock_ns: Some(10_000_000_000),
                in_flight_requests: 0,
                states: vec![
                    NodeState {
                        node: "/planner_server".into(),
                        blob: vec![1],
                        timers: vec![],
                    },
                    NodeState {
                        node: node_name.into(),
                        blob: vec![2],
                        timers: vec![],
                    },
                ],
            })
        };
        // New log: canonical node name in Record::Node AND AnchorRec.states.
        let new_log = run(vec![
            Record::Node {
                k: 1,
                name: "planner_server".into(),
                namespace: "/".into(),
            },
            Record::Node {
                k: 2,
                name: "transform_listener_impl.0".into(),
                namespace: "/".into(),
            },
            entity(3, 1, "/clock", S),
            meta(4, 1, 0),
            wait(5, &[1]),
            take(6, 1, 10, M),
            mk_anchor(
                7,
                "/transform_listener_impl.0",
                "/transform_listener_impl.0",
            ),
            wait(8, &[1]),
            take(9, 1, 20, M),
        ]);
        let p_new = plan(&new_log, request("anchor:0", "0")).expect("canonical tf2 anchor usable");
        let a_new = p_new.anchor.expect("anchor");
        let names_new: Vec<&str> = a_new.states.iter().map(|s| s.node.as_str()).collect();
        assert_eq!(
            names_new,
            vec!["/planner_server", "/transform_listener_impl.0"]
        );

        // Legacy log: raw hex pointer in Record::Node, live_nodes, and states.
        let legacy_log = run(vec![
            Record::Node {
                k: 1,
                name: "planner_server".into(),
                namespace: "/".into(),
            },
            Record::Node {
                k: 2,
                name: "transform_listener_impl_555556a4a180".into(),
                namespace: "/".into(),
            },
            entity(3, 1, "/clock", S),
            meta(4, 1, 0),
            wait(5, &[1]),
            take(6, 1, 10, M),
            mk_anchor(
                7,
                "/transform_listener_impl_555556a4a180",
                "/transform_listener_impl_555556a4a180",
            ),
            wait(8, &[1]),
            take(9, 1, 20, M),
        ]);
        let p_legacy =
            plan(&legacy_log, request("anchor:0", "0")).expect("legacy tf2 anchor usable");
        let a_legacy = p_legacy.anchor.expect("anchor");
        let names_legacy: Vec<&str> = a_legacy.states.iter().map(|s| s.node.as_str()).collect();
        assert_eq!(
            names_legacy,
            vec!["/planner_server", "/transform_listener_impl.0"]
        );
    }

    #[test]
    fn shared_lane_resume_primes_retained_delivery_taken_by_sibling_before_its_first_wait() {
        use EntityKind::Subscription as S;
        use TakeKind::Message as M;
        const CLOCK: EntityId = 1;
        const RETAINED: EntityId = 2;
        const OTHER: EntityId = 3;
        let clock_body = |sec: i32| {
            let mut b = sec.to_le_bytes().to_vec();
            b.extend(0u32.to_le_bytes());
            b
        };
        let log = run(vec![
            entity(1, CLOCK, "/clock", S),
            meta(2, CLOCK, 0),
            entity(3, RETAINED, "/map", S),
            Record::EntityMeta {
                k: 4,
                id: RETAINED,
                thread: 0,
                durability: crate::ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
                depth: 1,
                schema_hash: 0,
                aux_schema_hash: 0,
            },
            entity(5, OTHER, "/in", S),
            meta(6, OTHER, 0),
            // Clock at t=1s on thread 2.
            Record::Wait(WaitRec {
                k: 10,
                thread: 2,
                ret: 0,
                timeout_ns: 0,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            }),
            Record::Take(TakeRec {
                k: 11,
                thread: 2,
                entity: CLOCK,
                kind: M,
                ret: 0,
                taken: true,
                seq: 1,
                source_ts: 0,
                received_ts: 0,
                guid: [0; 16],
                body: clock_body(1),
            }),
            // Worker 0 waits on shared wait set and sees BOTH [OTHER, RETAINED] ready.
            Record::Wait(WaitRec {
                k: 12,
                thread: 0,
                ret: 0,
                timeout_ns: 0,
                attached: vec![OTHER, RETAINED],
                ready: vec![OTHER, RETAINED],
            }),
            // Worker 0 takes OTHER.
            Record::Take(TakeRec {
                k: 13,
                thread: 0,
                entity: OTHER,
                kind: M,
                ret: 0,
                taken: true,
                seq: 1,
                source_ts: 0,
                received_ts: 0,
                guid: [0; 16],
                body: vec![1],
            }),
            // Worker 5 takes leftover RETAINED BEFORE Worker 5's first rmw_wait!
            Record::Take(TakeRec {
                k: 14,
                thread: 5,
                entity: RETAINED,
                kind: M,
                ret: 0,
                taken: true,
                seq: 1,
                source_ts: 0,
                received_ts: 0,
                guid: [0; 16],
                body: vec![9, 9],
            }),
            // Worker 5 now joins the shared wait set (lane 0).
            Record::SharedWaitSet {
                k: 15,
                lane: 0,
                thread: 5,
            },
            Record::Wait(WaitRec {
                k: 16,
                thread: 5,
                ret: 0,
                timeout_ns: 0,
                attached: vec![OTHER, RETAINED],
                ready: vec![],
            }),
            // Later clock tick at t=20s (resume target).
            Record::Wait(WaitRec {
                k: 20,
                thread: 2,
                ret: 0,
                timeout_ns: 0,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            }),
            Record::Take(TakeRec {
                k: 21,
                thread: 2,
                entity: CLOCK,
                kind: M,
                ret: 0,
                taken: true,
                seq: 2,
                source_ts: 0,
                received_ts: 0,
                guid: [0; 16],
                body: clock_body(20),
            }),
        ]);
        let p = plan(&log, request("20", "0")).expect("shared-lane preroll plan succeeds");
        let prime_wait = p
            .waits
            .iter()
            .find(|w| w.k == 12)
            .expect("serving wait k=12 must be preserved for retained sibling delivery");
        assert!(
            prime_wait.ready.contains(&RETAINED),
            "serving wait k=12 must keep RETAINED ready: {:?}",
            prime_wait.ready
        );
        assert!(
            p.takes.iter().any(|t| t.k == 14 && t.entity == RETAINED),
            "retained sibling take k=14 must be kept in plan.takes"
        );
    }
}
