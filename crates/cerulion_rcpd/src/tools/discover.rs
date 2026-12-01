// SPDX-License-Identifier: AGPL-3.0-only

use super::{arm, *};
use crate::discovery::{
    Admission, Breach, BreachKind, Discovery, DiscoveryRefusal, EvidenceView, JointFrame,
    JointReading, PoseSnapshot, ProbeOutcome, ProbeRequest, Rigid3, STALE_AFTER_NS,
};
use crate::journal::{ArmDispatch, ArmLane, DISCOVERY_POSES, DRIVER_FRESHNESS};
use crate::manifest::DiscoveryPosesConfig;
use cerulion_rcp::{
    Command, IndexMap, JointTarget, MotionState, Observation, Outcome, OutcomeKind, PoseFrame,
};
use serde::Deserialize;

pub(crate) const DISCOVER_BODY: &str = "discover_body";
pub(crate) const PROBE_JOINT: &str = "probe_joint";
const POLL: Duration = Duration::from_millis(10);
const STALE: Duration = Duration::from_nanos(STALE_AFTER_NS);
const REPORT_LIMIT_MS: u64 = 10_000;

type Settled = (JointFrame, Option<PoseSnapshot>);
type Cursor = (Instant, u64, u64);
type Target = (String, f64, f64);

#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
struct ReportArgs {
    window_ms: u64,
    evidence: EvidenceView,
    draft: bool,
}

impl Default for ReportArgs {
    fn default() -> Self {
        Self {
            window_ms: 0,
            evidence: EvidenceView::All,
            draft: true,
        }
    }
}

fn tool(name: &'static str, description: &'static str, schema: Value, safety: SafetyClass) -> Tool {
    Tool::new(
        name,
        description,
        Arc::new(schema.as_object().expect("object schema").clone()),
    )
    .annotate(safety_annotations(safety))
}

pub(super) fn state_tool() -> Tool {
    tool(
        arm::STATE,
        "Read the newest driver observation and e-stop status.",
        json!({"type":"object","additionalProperties":false}),
        SafetyClass::Read,
    )
}

pub(super) fn report_tool() -> Tool {
    tool(
        DISCOVER_BODY,
        "Read observed body evidence and optional draft artifacts. Local only.",
        json!({
            "type":"object", "additionalProperties":false, "properties": {
                "window_ms":{"type":"integer","minimum":0,"maximum":REPORT_LIMIT_MS,"default":0},
                "evidence":{"type":"string","enum":["all","passive"],"default":"all"},
                "draft":{"type":"boolean","default":true}
            }
        }),
        SafetyClass::Read,
    )
}

pub(super) fn probe_tool() -> Tool {
    tool(
        PROBE_JOINT,
        "Probe one joint inside the configured cage and restore its starting position. Local only.",
        json!({
            "type":"object", "additionalProperties":false, "required":["joint","delta"],
            "properties":{"joint":{"type":"string"},"delta":{"type":"number"},"speed":{"type":"number"}}
        }),
        SafetyClass::Reversible,
    )
}

pub(super) struct DiscoveryHost {
    ledger: Discovery,
    poses: Option<DiscoveryPosesConfig>,
    probing: bool,
    cursor: Mutex<PumpCursor>,
}

#[derive(Default)]
struct PumpCursor {
    frame: Option<Cursor>,
    last_malformed: Option<Instant>,
}

impl DiscoveryHost {
    pub(super) fn new(config: DiscoveryConfig) -> Self {
        Self {
            ledger: Discovery::new(config.settings()),
            probing: config.probing_enabled(),
            poses: config.poses,
            cursor: Mutex::default(),
        }
    }

    pub(super) fn probing_enabled(&self) -> bool {
        self.probing
    }

    fn pump(&self, journal: &Journal, watch_after: Option<Instant>) -> Batch {
        let mut cursor = self.cursor.lock().unwrap_or_else(PoisonError::into_inner);
        let after = watch_after.or_else(|| cursor.frame.map(|key| key.0));
        let pose = self
            .poses
            .as_ref()
            .and_then(|config| pose_sample(journal, config));
        let history = journal.driver_history(false).unwrap_or_default();
        let count = history.len();
        let mut latest_valid = false;
        let frames: Vec<_> = history
            .into_iter()
            .enumerate()
            .filter_map(|(i, (text, arrived))| {
                let Ok(observation) = Observation::parse(&text) else {
                    cursor.last_malformed = cursor.last_malformed.max(Some(arrived));
                    return None;
                };
                latest_valid |= i + 1 == count;
                Some(DriverSample::new(observation, arrived))
            })
            .collect();
        let start = cursor
            .frame
            .and_then(|key| frames.iter().rposition(|f| f.key() == key))
            .map_or(0, |i| i + 1);
        let pose_index = pose.as_ref().and_then(|(pose, _)| {
            frames
                .iter()
                .enumerate()
                .skip(start)
                .filter(|(_, sample)| pose.matches(&sample.frame))
                .min_by_key(|(_, sample)| pose.observed_at_ns.abs_diff(sample.frame.observed_at_ns))
                .map(|(i, _)| i)
        });
        for (i, sample) in frames.iter().enumerate().skip(start) {
            let matched = pose
                .as_ref()
                .filter(|_| pose_index == Some(i))
                .map(|(pose, _)| pose);
            self.ledger.observe(&sample.frame, matched);
        }
        if let Some(last) = frames.last() {
            cursor.frame = Some(last.key());
        }
        Batch {
            frames,
            pose,
            latest_valid,
            had_malformed_new: cursor
                .last_malformed
                .is_some_and(|arrived| after.is_none_or(|after| arrived > after)),
        }
    }
}

#[derive(Clone)]
struct DriverSample {
    observation: Observation,
    frame: JointFrame,
    arrived: Instant,
}

impl DriverSample {
    fn new(observation: Observation, arrived: Instant) -> Self {
        let frame = JointFrame {
            seq: observation.seq,
            observed_at_ns: observation.observed_at_ns,
            idle_or_holding: matches!(observation.motion, MotionState::Idle | MotionState::Holding),
            has_active_operation: observation.operation.is_some(),
            stop_latched: observation.stop.latched,
            stop_generation: observation.stop.generation,
            joints: observation
                .joints
                .iter()
                .map(|(name, sample)| {
                    (
                        name.clone(),
                        JointReading {
                            position: sample.position,
                            velocity: sample.velocity,
                            effort: sample.effort,
                        },
                    )
                })
                .collect(),
        };
        Self {
            observation,
            frame,
            arrived,
        }
    }

    fn key(&self) -> Cursor {
        (self.arrived, self.frame.seq, self.frame.observed_at_ns)
    }
}

struct Batch {
    frames: Vec<DriverSample>,
    pose: Option<(PoseSnapshot, Instant)>,
    latest_valid: bool,
    had_malformed_new: bool,
}

impl Batch {
    fn latest(&self) -> Option<&DriverSample> {
        self.frames.last().filter(|_| self.latest_valid)
    }
}

fn pose_sample(
    journal: &Journal,
    config: &DiscoveryPosesConfig,
) -> Option<(PoseSnapshot, Instant)> {
    let (text, arrived) = journal.state_sample(DISCOVERY_POSES, false).ok()??;
    if arrived.elapsed() >= STALE {
        return None;
    }
    let frame = PoseFrame::parse(&text).ok()?;
    let snapshot = PoseSnapshot {
        observed_at_ns: frame.observed_at_ns,
        seq: frame.seq,
        frame: frame.frame,
        bodies: frame
            .bodies
            .into_iter()
            .map(|(name, pose)| {
                let q = pose.canonical_orientation();
                let p = pose.position;
                (
                    name,
                    Rigid3 {
                        p: [p.x, p.y, p.z],
                        q: [q.w, q.x, q.y, q.z],
                    },
                )
            })
            .collect(),
    };
    let snapshot = match &config.base {
        Some(base) => snapshot.relative_to(base)?,
        None => snapshot,
    };
    Some((snapshot, arrived))
}

struct DiscoveryCall<'a> {
    host: &'a ToolHost,
    name: &'static str,
    digest: String,
}

impl DiscoveryCall<'_> {
    fn record(&self, outcome: ReceiptOutcome) -> Option<Receipt> {
        self.host.record(self.name, &self.digest, outcome)
    }

    fn ok(&self, value: Value) -> CallToolResult {
        let receipt = self.record(ReceiptOutcome::Ok);
        receipted_read(value, receipt.as_ref())
    }

    fn deny(&self, fault: Fault) -> CallToolResult {
        let receipt = self.record(ReceiptOutcome::Denied);
        refusal(fault.code, &fault.reason, receipt.as_ref(), Value::Null)
    }
}

struct Fault {
    code: &'static str,
    reason: String,
}

impl Fault {
    fn new(code: &'static str, reason: impl Into<String>) -> Self {
        Self {
            code,
            reason: reason.into(),
        }
    }
}

impl From<DiscoveryRefusal> for Fault {
    fn from(refusal: DiscoveryRefusal) -> Self {
        use DiscoveryRefusal::*;
        let code = match refusal {
            Busy => "busy",
            NotIdle | NotStill | OldObservation => "not_settled",
            StopLatched => "estopped",
            UnknownJoint => "unknown_joint",
            Quarantined => "joint_quarantined",
            BudgetExhausted => "probe_budget_exhausted",
            DeclaredLimits => "out_of_limits",
            InvalidDelta | MissingCage | UnitMismatch | InvalidSettings | StepExceeded
            | SpeedExceeded | TravelExceeded | TooShort => "out_of_cage",
            WrongSession => "session_ended",
        };
        Self::new(code, refusal.to_string())
    }
}

fn local_only() -> Fault {
    Fault::new(
        "local_only",
        "body discovery is only available to local callers",
    )
}

impl ToolHost {
    fn discovery_call(&self, name: &'static str, args: &Value) -> DiscoveryCall<'_> {
        DiscoveryCall {
            host: self,
            name,
            digest: args_digest(args),
        }
    }

    fn discovery_clear_policy(&self) -> &'static str {
        match self.estop_clear {
            EstopClear::Agent => "agent",
            EstopClear::Operator => "operator",
        }
    }

    pub(super) fn discovery_state(&self, args: JsonObject) -> CallToolResult {
        let args = Value::Object(args);
        let call = self.discovery_call(arm::STATE, &args);
        if !args.as_object().is_some_and(JsonObject::is_empty) {
            return call.deny(Fault::new("invalid_args", "state takes no arguments"));
        }
        let mut state = match self.driver_observation(crate::caller::remote().is_some()) {
            Ok(Some((frame, _))) => json!(frame),
            Ok(None) => {
                return call.deny(Fault::new(
                    "source_stale",
                    "no driver observation has arrived",
                ))
            }
            Err(reason) => return call.deny(Fault::new("local_only", reason)),
        };
        state["estopped"] = self.estopped().into();
        state["estop_clear_policy"] = self.discovery_clear_policy().into();
        call.ok(state)
    }

    pub(super) async fn discover_body(
        &self,
        discovery: &DiscoveryHost,
        args: JsonObject,
    ) -> CallToolResult {
        let args = Value::Object(args);
        let call = self.discovery_call(DISCOVER_BODY, &args);
        if crate::caller::remote().is_some() {
            return call.deny(local_only());
        }
        let args = match serde_json::from_value::<ReportArgs>(args) {
            Ok(args) if args.window_ms <= REPORT_LIMIT_MS => args,
            Ok(_) => {
                return call.deny(Fault::new(
                    "invalid_args",
                    "window_ms must lie in 0..=10000",
                ))
            }
            Err(error) => return call.deny(Fault::new("invalid_args", error.to_string())),
        };
        let deadline = tokio::time::Instant::now() + Duration::from_millis(args.window_ms);
        loop {
            discovery.pump(&self.journal, None);
            let now = tokio::time::Instant::now();
            if now >= deadline {
                break;
            }
            tokio::time::sleep_until((now + POLL).min(deadline)).await;
        }
        let declared = self.body().map(BodyView::discovery_reference);
        let report = discovery.ledger.report(
            declared.as_ref(),
            args.evidence,
            args.draft,
            self.estopped(),
            self.discovery_clear_policy(),
        );
        call.ok(report)
    }

    pub(super) async fn probe_joint(
        &self,
        args: JsonObject,
        grips: &arm::GripSession,
        cancel: Option<Cancel>,
    ) -> CallToolResult {
        let args = Value::Object(args);
        let call = self.discovery_call(PROBE_JOINT, &args);
        if crate::caller::remote().is_some() {
            return call.deny(local_only());
        }
        if args.get("speed").is_some_and(Value::is_null) {
            return call.deny(Fault::new(
                "invalid_args",
                "speed must be a number when set",
            ));
        }
        let request = match serde_json::from_value::<ProbeRequest>(args) {
            Ok(request) => request,
            Err(error) => return call.deny(Fault::new("invalid_args", error.to_string())),
        };
        let discovery = self.discovery.as_ref().expect("enabled discovery tool");
        let Ok(_serial) = self.call_lock.try_lock() else {
            return call.deny(Fault::new("busy", "a motion or clear is in flight"));
        };
        let fence = self.stops.hold_fence();
        let generation = self.stops.stop_generation.load(Ordering::SeqCst);
        let engages = self.stops.engages.load(Ordering::SeqCst);
        if let Err(fault) = self.probe_gate(fence, generation, cancel.as_ref()) {
            return call.deny(fault);
        }
        let batch = discovery.pump(&self.journal, None);
        let Some(start) = batch
            .latest()
            .filter(|s| s.arrived.elapsed() < DRIVER_FRESHNESS)
        else {
            return call.deny(Fault::new(
                "not_settled",
                "no fresh driver observation has arrived",
            ));
        };
        if start.frame.stop_latched || start.frame.stop_generation != generation {
            return call.deny(Fault::new(
                "estopped",
                "the driver stop is engaged or its generation changed",
            ));
        }
        if start.arrived.elapsed() >= STALE {
            return call.deny(Fault::new(
                "not_settled",
                "the driver observation stream is stale",
            ));
        }
        let declared = self.body().map(BodyView::discovery_reference);
        let history: Vec<_> = batch
            .frames
            .iter()
            .filter(|s| s.arrived.elapsed() < STALE)
            .map(|s| s.frame.clone())
            .collect();
        let pose = batch.pose.as_ref().map(|(pose, _)| pose);
        let admission = match discovery.ledger.admit_with_pose(
            &request,
            declared.as_ref(),
            &start.frame,
            &history,
            pose,
        ) {
            Ok(admission) => admission,
            Err(error) => return call.deny(error.into()),
        };
        let mut run = Probe {
            call,
            discovery,
            grips,
            generation,
            engages,
            fence,
            watch: Watch::new(start),
            answered: Vec::with_capacity(2),
        };
        run.execute(admission, start, cancel).await
    }

    fn probe_gate(
        &self,
        fence: u64,
        generation: u64,
        cancel: Option<&Cancel>,
    ) -> Result<(), Fault> {
        if self.shutting_down.load(Ordering::SeqCst) {
            return Err(Fault::new("session_ended", "the MCP session is ending"));
        }
        if cancel.is_some_and(Cancel::is_cancelled) {
            return Err(Fault::new(
                "cancelled",
                "the client cancelled before dispatch",
            ));
        }
        if self.estopped() || generation != self.stops.stop_generation.load(Ordering::SeqCst) {
            return Err(Fault::new(
                "estopped",
                "the e-stop is engaged or its generation changed",
            ));
        }
        if self.stops.hold_fence() != fence {
            return Err(Fault::new("preempted", "a hold preempted the probe"));
        }
        Ok(())
    }
}

struct Watch {
    key: Cursor,
    last: JointFrame,
    advanced: Instant,
}

impl Watch {
    fn new(start: &DriverSample) -> Self {
        Self {
            key: start.key(),
            last: start.frame.clone(),
            advanced: start.arrived,
        }
    }

    fn check(&mut self, batch: &Batch, admission: &Admission) -> Result<(), LegFailure> {
        let unseen = batch
            .frames
            .iter()
            .rposition(|s| s.key() == self.key)
            .map_or(0, |i| i + 1);
        for sample in batch.frames.iter().skip(unseen) {
            let frame = &sample.frame;
            let before = self.last.seq;
            let gap = frame.seq > before.saturating_add(1);
            let duration = sample.arrived.saturating_duration_since(self.advanced);
            let stale = interval_ns(duration).max(
                frame
                    .observed_at_ns
                    .saturating_sub(self.last.observed_at_ns),
            );
            let silent = if gap {
                stale.max(STALE_AFTER_NS)
            } else {
                stale
            };
            if let Some(breach) = admission.watch(frame, before, silent) {
                return Err(LegFailure::Breach(breach));
            }
            self.key = sample.key();
            if frame.seq > before && frame.observed_at_ns > self.last.observed_at_ns {
                self.advanced = sample.arrived;
            }
            self.last = frame.clone();
        }
        if let Some(breach) = admission.watch(
            &self.last,
            self.last.seq,
            interval_ns(self.advanced.elapsed()),
        ) {
            return Err(LegFailure::Breach(breach));
        }
        Ok(())
    }
}

fn interval_ns(duration: Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}

enum LegFailure {
    NotSent(Fault),
    Rejected(Fault),
    Interrupted(Fault),
    Unknown(Fault),
    Breach(Breach),
}

struct Probe<'a> {
    call: DiscoveryCall<'a>,
    discovery: &'a DiscoveryHost,
    grips: &'a arm::GripSession,
    generation: u64,
    engages: u64,
    fence: u64,
    watch: Watch,
    // Shutdown must see the probe even between its two commands.
    answered: Vec<arm::Answered<'a>>,
}

impl Probe<'_> {
    async fn execute(
        &mut self,
        admission: Admission,
        initial: &DriverSample,
        cancel: Option<Cancel>,
    ) -> CallToolResult {
        let mut out = None;
        let mut back = None;
        let mut displaced = false;
        let result = async {
            let end = self
                .leg(&admission, admission.outbound_target(), initial, cancel)
                .await?;
            displaced = true;
            let (sample, captured) = self.settle(&admission, initial, end).await?;
            out = Some(captured);
            // A dropped caller must not leave the joint displaced.
            let end = self
                .leg(&admission, admission.return_target(), &sample, None)
                .await?;
            back = Some(self.settle(&admission, &sample, end).await?.1);
            Ok::<(), LegFailure>(())
        }
        .await;
        let (outcome, error) = match result {
            Ok(()) => (ProbeOutcome::Restored, None),
            Err(LegFailure::Breach(breach)) => {
                self.stop("probe cage breached").await;
                (
                    ProbeOutcome::AbortedEstopped { breach },
                    Some(Fault::new("probe_breach", "the probe breached its cage")),
                )
            }
            Err(LegFailure::NotSent(fault) | LegFailure::Rejected(fault)) if !displaced => (
                ProbeOutcome::Unpublished {
                    reason: fault.reason.clone(),
                },
                Some(fault),
            ),
            Err(failure) => {
                let fault = match failure {
                    LegFailure::Unknown(fault) | LegFailure::NotSent(fault) => {
                        if !matches!(fault.code, "estopped" | "preempted") {
                            self.stop("probe restoration could not be established")
                                .await;
                        }
                        fault
                    }
                    LegFailure::Interrupted(fault) | LegFailure::Rejected(fault) => {
                        let host = self.call.host;
                        if !host.estopped() {
                            match fault.code {
                                "session_ended" | "driver_rejected" => {
                                    self.stop("probe restoration could not be established")
                                        .await;
                                }
                                "preempted" if host.stops.hold_fence() == self.fence => {
                                    self.stop(if displaced {
                                        "probe return preempted"
                                    } else {
                                        "probe outbound preempted"
                                    })
                                    .await;
                                }
                                _ => {}
                            }
                        }
                        fault
                    }
                    LegFailure::Breach(_) => unreachable!(),
                };
                (
                    ProbeOutcome::NotRestored {
                        reason: fault.reason.clone(),
                        residual: f64::NAN,
                    },
                    Some(fault),
                )
            }
        };
        if matches!(
            outcome,
            ProbeOutcome::AbortedEstopped { .. } | ProbeOutcome::NotRestored { .. }
        ) {
            self.discovery.pump(&self.call.host.journal, None);
        }
        let record = match self.discovery.ledger.record(admission, outcome, out, back) {
            Ok(record) => record,
            Err(error) => return self.call.deny(error.into()),
        };
        let (tag, error) = match &record.outcome {
            ProbeOutcome::Restored => ("restored", None),
            ProbeOutcome::Unpublished { .. } => ("unpublished", error),
            ProbeOutcome::AbortedEstopped { .. } => ("aborted_estopped", error),
            ProbeOutcome::NotRestored { reason, .. } => {
                if error.is_none() {
                    self.stop("probe restoration could not be established")
                        .await;
                }
                (
                    "not_restored",
                    error.or_else(|| Some(Fault::new("not_restored", reason.clone()))),
                )
            }
        };
        let receipt = self.call.record(match &error {
            None => ReceiptOutcome::Ok,
            Some(_) if tag == "unpublished" => ReceiptOutcome::Denied,
            Some(fault) => ReceiptOutcome::Error(fault.code.into()),
        });
        let (used, remaining) = self.discovery.ledger.probe_counts();
        let mut value = json!({
            "outcome":tag, "joint":record.joint, "anchor_c0":record.anchor_c0, "delta":record.delta,
            "speed":record.speed, "is_seat_leg":record.is_seat_leg, "coupled":record.coupled,
            "moved_bodies":record.moved_bodies, "effort_change_max":record.effort_change_max,
            "residual":record.residual, "breach":record.breach, "probes_used":used,
            "probes_remaining":remaining, "receipt":receipt.as_ref().map(receipt_json)
        });
        let error = if receipt.is_none() && error.is_none() {
            self.stop("probe result could not be receipted").await;
            Some(Fault::new(
                "receipt_failed",
                "the probe result could not be receipted",
            ))
        } else {
            error
        };
        if let Some(fault) = error {
            value["error"] = json!({"code":fault.code,"message":fault.reason});
            CallToolResult::error(vec![ContentBlock::text(value.to_string())])
        } else {
            with_receipt(
                CallToolResult::success(vec![ContentBlock::text(value.to_string())]),
                receipt.as_ref(),
            )
        }
    }

    fn queue(
        &mut self,
        admission: &Admission,
        targets: &IndexMap<String, JointTarget>,
        start: &DriverSample,
        cancel: Option<Cancel>,
    ) -> Result<(u64, ArmDispatch), LegFailure> {
        let host = self.call.host;
        host.probe_gate(self.fence, self.generation, cancel.as_ref())
            .map_err(LegFailure::NotSent)?;
        let timeout = arm::move_deadline(targets, &start.observation)
            .map_err(|(code, message)| LegFailure::NotSent(Fault::new(code, message)))?;
        let id = host.next_call_id();
        let frame = arm::command_frame(
            id,
            Command::MoveJoints {
                targets: targets.clone(),
                stop_generation: self.generation,
            },
        )
        .map_err(|reason| LegFailure::NotSent(Fault::new("invalid_args", reason)))?;
        if frame.len() > MAX_CALL_JSON_BYTES {
            return Err(LegFailure::NotSent(Fault::new(
                "invalid_args",
                "the command frame exceeds the journal limit",
            )));
        }
        self.call.record(ReceiptOutcome::Intent).ok_or_else(|| {
            LegFailure::NotSent(Fault::new(
                "receipt_failed",
                "the probe intent could not be receipted",
            ))
        })?;
        let batch = self.observe(admission)?;
        let sample = batch
            .latest()
            .filter(|s| {
                s.arrived.elapsed() < STALE
                    && s.frame.idle_or_holding
                    && !s.frame.has_active_operation
            })
            .ok_or_else(|| {
                LegFailure::NotSent(Fault::new(
                    "not_settled",
                    "no fresh settled observation at probe dispatch",
                ))
            })?;
        let _io = host.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
        host.probe_gate(self.fence, self.generation, cancel.as_ref())
            .map_err(LegFailure::NotSent)?;
        host.moves().insert(
            id,
            arm::InFlight {
                caller: crate::caller::current(),
                tool: PROBE_JOINT.to_owned(),
                digest: self.call.digest.clone(),
                stage: arm::Stage::Queued,
            },
        );
        let lane = ArmLane::Move {
            arrived: sample.arrived,
            stops: host.stops.clone(),
            fence: self.fence,
        };
        Ok((
            id,
            host.journal
                .submit_arm(id, frame, timeout, lane, Vec::new(), cancel),
        ))
    }

    async fn leg(
        &mut self,
        admission: &Admission,
        target: Target,
        start: &DriverSample,
        cancel: Option<Cancel>,
    ) -> Result<u64, LegFailure> {
        let (joint, position, speed) = target;
        let targets = IndexMap::from([(joint, JointTarget { position, speed })]);
        let (id, mut dispatch) = self.queue(admission, &targets, start, cancel)?;
        let published = dispatch.published().await;
        if let Some(body) = self.call.host.arm_body().filter(|_| published) {
            arm::end_addressed_grippers(self.grips, body, &targets, self.generation, self.engages);
        }
        if let Some(entry) = self.call.host.moves().get_mut(&id).filter(|_| published) {
            entry.stage = arm::Stage::Dispatched;
        }
        let answer = if published {
            self.await_outcome(admission, dispatch).await
        } else {
            dispatch.answer().await.map_err(|error| {
                LegFailure::NotSent(Fault::new(journal_class(&error), error.to_string()))
            })
        };
        let tracked = self
            .call
            .host
            .moves()
            .get_mut(&id)
            .map(|entry| entry.stage = arm::Stage::Answered)
            .is_some();
        if !tracked {
            return Err(LegFailure::Interrupted(Fault::new(
                "session_ended",
                "the MCP session ended during the probe",
            )));
        }
        self.answered.push(arm::Answered {
            host: self.call.host,
            id,
        });
        let outcome = answer.and_then(|value| {
            Outcome::parse(&value.to_string())
                .map_err(|error| LegFailure::Unknown(Fault::new("unknown", error.to_string())))
        });
        let result = outcome.and_then(|outcome| {
            let reason = outcome
                .reason
                .unwrap_or_else(|| "the driver did not complete the probe leg".into());
            match outcome.outcome {
                OutcomeKind::Completed
                    if !outcome.stop.latched && outcome.stop.generation == self.generation =>
                {
                    Ok(outcome.observation_seq)
                }
                OutcomeKind::Completed => Err(LegFailure::Unknown(Fault::new(
                    "unknown",
                    "the stop generation changed during the probe",
                ))),
                OutcomeKind::Preempted => {
                    Err(LegFailure::Interrupted(Fault::new("preempted", reason)))
                }
                OutcomeKind::Rejected => {
                    Err(LegFailure::Rejected(Fault::new("driver_rejected", reason)))
                }
                OutcomeKind::Unknown => Err(LegFailure::Unknown(Fault::new("unknown", reason))),
            }
        });
        let outcome = match &result {
            Ok(_) => ReceiptOutcome::Ok,
            Err(LegFailure::Breach(_)) => return result,
            Err(LegFailure::NotSent(_)) => ReceiptOutcome::Denied,
            Err(
                LegFailure::Interrupted(fault)
                | LegFailure::Rejected(fault)
                | LegFailure::Unknown(fault),
            ) => ReceiptOutcome::Error(fault.code.into()),
        };
        if self.call.record(outcome).is_none() && published {
            return Err(LegFailure::Unknown(Fault::new(
                "receipt_failed",
                "the probe leg could not be receipted",
            )));
        }
        result
    }

    async fn await_outcome(
        &mut self,
        admission: &Admission,
        dispatch: ArmDispatch,
    ) -> Result<Value, LegFailure> {
        let answer = dispatch.answer();
        tokio::pin!(answer);
        let mut tick = tokio::time::interval(POLL);
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            tokio::select! {
                biased;
                _ = tick.tick() => { self.observe(admission)?; }
                answer = &mut answer => {
                    self.observe(admission)?;
                    return answer.map_err(|error| LegFailure::Unknown(Fault::new("unknown", error.to_string())));
                }
            }
        }
    }

    fn observe(&mut self, admission: &Admission) -> Result<Batch, LegFailure> {
        let batch = self
            .discovery
            .pump(&self.call.host.journal, Some(self.watch.key.0));
        if batch.had_malformed_new {
            let breach = Breach {
                kind: BreachKind::Stale,
                joint: admission.joint().to_owned(),
                value: 0.0,
                limit: STALE_AFTER_NS as f64,
                observation_seq: self.watch.last.seq,
            };
            admission.note_breach(&breach);
            return Err(LegFailure::Breach(breach));
        }
        self.watch.check(&batch, admission)?;
        Ok(batch)
    }

    async fn settle(
        &mut self,
        admission: &Admission,
        start: &DriverSample,
        outcome_seq: u64,
    ) -> Result<(DriverSample, Settled), LegFailure> {
        let settle = Duration::from_millis(self.discovery.ledger.settings().probe.settle_ms);
        let deadline = tokio::time::Instant::now() + settle;
        loop {
            let batch = self.observe(admission)?;
            self.call
                .host
                .probe_gate(self.fence, self.generation, None)
                .map_err(LegFailure::Interrupted)?;
            let now = tokio::time::Instant::now();
            let settled = |sample: &DriverSample| {
                let joint = &sample.frame;
                joint.seq > start.frame.seq
                    && joint.seq >= outcome_seq
                    && joint.observed_at_ns > start.frame.observed_at_ns
                    && sample.arrived.elapsed() < STALE
                    && joint.idle_or_holding
                    && !joint.has_active_operation
                    && joint.joints.get(admission.joint()).is_some_and(|reading| {
                        reading.velocity.abs() <= admission.unit().stillness().1
                    })
            };
            if let Some(sample) = batch.latest().filter(|sample| settled(sample)) {
                if let Some((pose, arrived)) = &batch.pose {
                    if *arrived >= start.arrived {
                        if let Some(matched) = batch.frames.iter().rev().find(|candidate| {
                            settled(candidate)
                                && pose.observed_at_ns >= candidate.frame.observed_at_ns
                                && pose.matches(&candidate.frame)
                        }) {
                            return Ok((
                                sample.clone(),
                                (matched.frame.clone(), Some(pose.clone())),
                            ));
                        }
                    }
                }
                if self.discovery.poses.is_none() || now >= deadline {
                    return Ok((sample.clone(), (sample.frame.clone(), None)));
                }
            }
            if now >= deadline {
                return Err(LegFailure::Unknown(Fault::new(
                    "not_settled",
                    "no observation established the end of the probe leg",
                )));
            }
            tokio::time::sleep_until((now + POLL).min(deadline)).await;
        }
    }

    async fn stop(&self, reason: &'static str) {
        let args = JsonObject::from_iter([("reason".into(), reason.into())]);
        self.call.host.estop(&args).await;
    }
}
