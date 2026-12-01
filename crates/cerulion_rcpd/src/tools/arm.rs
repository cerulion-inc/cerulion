// SPDX-License-Identifier: AGPL-3.0-only
//! The arm's driver-backed MCP tools.

use super::*;
use crate::journal::{ArmLane, Cancel, DRIVER_FRESHNESS as FRESH, DRIVER_OBSERVATION};
use cerulion_rcp::{
    Command, CommandFrame, IndexMap, JointTarget, Observation, Outcome, OutcomeKind,
};
use serde::Deserialize;

mod grip;
pub(crate) use grip::GripSession;
mod gripper;
mod plan;
pub(crate) use plan::motion;
mod stop;
#[cfg(test)]
mod tests;

pub(super) const GRASP: &str = "grasp";
pub(super) const RELEASE: &str = "release";
pub(crate) const MOVE_TIP: &str = "move_tip";
pub(crate) const MOVE: &str = "move_joints";
pub(crate) const HOLD: &str = "hold";
pub(crate) const STATE: &str = "state";

pub(super) fn end_addressed_grippers(
    grips: &GripSession,
    body: &BodyView,
    targets: &IndexMap<String, JointTarget>,
    generation: u64,
    engages: u64,
) {
    grips.end_addressed(
        &grip::addressed_grippers(body, targets),
        None,
        generation,
        engages,
    );
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Targets {
    targets: IndexMap<String, JointTarget>,
}

pub(super) fn catalog(body: &BodyView, driver: bool) -> impl Iterator<Item = Tool> {
    let empty = json!({"type":"object","additionalProperties":false});
    let targets = json!({"type":"object","additionalProperties":false,"required":["targets"],
        "properties":{"targets":{"type":"object","minProperties":1,"additionalProperties":false,
            "properties":body.target_schema()}}});
    let mut state = if driver {
        "Read the newest driver observation, the daemon's estopped flag, and estop_clear_policy."
    } else {
        "Read the newest driver observation."
    }
    .to_owned();
    if body.tip_names().len() != 0 {
        state.push_str(" Each measured tip has a position (x, y, z metres) and an approach direction in the root frame named by describe_robot.");
    }
    let has_grippers = body.gripper_names().len() != 0;
    [
        (STATE, state, empty.clone(), SafetyClass::Read),
        (
            MOVE,
            "Move one or more joints within their position and speed limits.".to_owned(),
            targets,
            SafetyClass::Reversible,
        ),
        (
            HOLD,
            "Preempt the current move and hold the measured pose.".to_owned(),
            empty,
            SafetyClass::Reversible,
        ),
    ]
    .into_iter()
    .chain(plan::catalog(body))
    .map(move |(name, mut description, schema, class)| {
        if has_grippers {
            match name {
                GRASP => description.push_str(" After holding=true, check grip in state and each carry result. Slipping means the jaw has moved more than 3% of its full stroke toward closed since grasp."),
                RELEASE => description.push_str(" After opening, gripper_position is the measured jaw position and holding is false when the jaw is open; null means unconfirmed."),
                STATE => description.push_str(" The grip object reports each active gripper. A null slipping or holding value needs a fresh joint reading."),
                _ => description.push_str(" While carrying, check grip for each active gripper group."),
            }
            description.push_str(" If slipping is true, set the object down where it is safe and grasp it again.");
        }
        Tool::new(
            name,
            description,
            Arc::new(schema.as_object().unwrap().clone()),
        )
        .annotate(safety_annotations(class))
    })
}

/// A move the daemon still answers for: queued, or dispatched and not yet
/// answered.
pub(super) struct InFlight {
    pub(super) caller: String,
    pub(super) tool: String,
    pub(super) digest: String,
    pub(super) stage: Stage,
}

/// Where a tracked move is. Until it is `Answered`, [`ToolHost::end_session`]
/// may claim it; once `Answered`, its own task owns its stop and terminal
/// receipt and removes the entry when they are written.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Stage {
    Queued,
    Dispatched,
    Answered,
}

/// Removes an answered move's entry once its task is done with it, on every
/// exit.
pub(super) struct Answered<'a> {
    pub(super) host: &'a ToolHost,
    pub(super) id: u64,
}

impl Drop for Answered<'_> {
    fn drop(&mut self) {
        self.host.moves().remove(&self.id);
    }
}

/// How long a session end waits for queued moves to be published or dropped.
const SESSION_SETTLE: Duration = Duration::from_millis(100);

/// How long a session end waits for an answered move's task to write its
/// stop and terminal receipt: its e-stop's wait and a second more.
const SESSION_FINISH: Duration = ESTOP_TIMEOUT.saturating_add(Duration::from_secs(1));

/// How long a session end waits for the driver to acknowledge its e-stop.
const SESSION_STOP_WAIT: Duration = Duration::from_secs(1);

/// The `reason` of the e-stop a session end engages.
const SESSION_STOP_REASON: &str = "the MCP session ended during a move";

/// Whether `value` holds a JSON array anywhere.
fn holds_array(value: &Value) -> bool {
    match value {
        Value::Array(_) => true,
        Value::Object(map) => map.values().any(holds_array),
        _ => false,
    }
}

/// Seconds added to the slowest joint's travel time before a silent move is unknown.
const MOVE_SLACK_SECS: f64 = 3.0;

/// The outcome deadline of a move from `observation`: the greatest absolute
/// target distance divided by its requested speed, plus [`MOVE_SLACK_SECS`].
pub(super) fn move_deadline(
    targets: &IndexMap<String, JointTarget>,
    observation: &Observation,
) -> Result<Duration, (&'static str, &'static str)> {
    let mut travel = 0.0_f64;
    for (name, target) in targets {
        let measured = observation.joints.get(name).ok_or((
            "source_stale",
            "the driver has not observed a targeted joint",
        ))?;
        travel = travel.max((target.position - measured.position).abs() / target.speed);
    }
    Duration::try_from_secs_f64(travel + MOVE_SLACK_SECS)
        .ok()
        .filter(|d| Instant::now().checked_add(*d).is_some())
        .ok_or((
            "out_of_limits",
            "the requested travel time cannot be represented",
        ))
}

pub(super) fn command_frame(call_id: u64, command: Command) -> Result<String, String> {
    let mut frame = CommandFrame { call_id, command }
        .to_json()
        .map_err(|e| e.to_string())?;
    if let Some(caller) = crate::caller::remote() {
        frame.pop();
        frame.push_str(",\"caller\":");
        frame.push_str(&json!(caller).to_string());
        frame.push('}');
    }
    Ok(frame)
}

#[derive(Default)]
struct Progress {
    total: usize,
    dispatched: usize,
    completed: usize,
}

struct MoveLane<'a> {
    body: &'a BodyView,
    generation: u64,
    engages: u64,
    path_fence: Option<u64>,
    cancel: Option<Cancel>,
}
struct MoveSegment<'a> {
    targets: IndexMap<String, JointTarget>,
    observation: &'a Observation,
    arrived: Instant,
    gripper: Option<&'a str>,
}

struct Call<'a> {
    host: &'a ToolHost,
    grips: &'a GripSession,
    name: &'a str,
    digest: String,
    progress: Option<Progress>,
}

impl Call<'_> {
    fn progress_fields(&self, mut value: Value) -> Value {
        if let Some(p) = &self.progress {
            value["waypoints_completed"] = p.completed.into();
            value["waypoints_dispatched"] = p.dispatched.into();
            if p.total != 0 {
                value["waypoints_total"] = p.total.into();
            }
        }
        value
    }

    fn deny(&self, code: &str, message: &str) -> CallToolResult {
        self.deny_with(code, message, Value::Null)
    }

    fn deny_with(&self, code: &str, message: &str, extra: Value) -> CallToolResult {
        // Only the daemon latch is cleared by estop_clear; a driver stop that
        // is out of step with an open latch gets no clear advice.
        let guidance = if code == "estopped"
            && matches!(self.name, MOVE | HOLD | MOVE_TIP | GRASP | RELEASE)
            && self.host.journal.has_driver()
            && self.host.estopped()
        {
            let clear = match self.host.estop_clear {
                EstopClear::Agent => "This robot lets the agent clear it. Call estop_clear when the workspace is safe.",
                EstopClear::Operator => "Only the operator can clear it on this robot.",
            };
            Some(format!(
                "{message}. Every daemon session starts with the e-stop engaged. {clear}"
            ))
        } else if matches!(self.name, MOVE_TIP | GRASP | RELEASE) {
            Some(format!("{message}{}", plan::next_step(code)))
        } else {
            None
        };
        let receipt = self
            .host
            .record(self.name, &self.digest, ReceiptOutcome::Denied);
        refusal(
            code,
            guidance.as_deref().unwrap_or(message),
            receipt.as_ref(),
            self.progress_fields(if code == "local_only" {
                extra
            } else {
                self.with_current_grip(extra)
            }),
        )
    }

    fn scope(
        &self,
    ) -> Result<Vec<cerulion_core::transport::egress_scope::RemoteTopicLease>, CallToolResult> {
        if crate::caller::remote().is_none() {
            return Ok(Vec::new());
        }
        self.host
            .journal
            .remote_scope()
            .map_err(|error| self.deny("local_only", &error.to_string()))
    }

    fn fresh_driver_observation(&self) -> Result<(Observation, Instant), CallToolResult> {
        self.host
            .driver_observation(crate::caller::remote().is_some())
            .map_err(|reason| self.deny("local_only", &reason))?
            .filter(|(_, arrived)| arrived.elapsed() < FRESH)
            .ok_or_else(|| self.dispatch_failure(JournalError::SourceStale))
    }

    async fn path_observation(
        &self,
        after: Option<(u64, u64)>,
        fence: u64,
        generation: u64,
        cancel: Option<&Cancel>,
    ) -> Result<(Observation, Instant), CallToolResult> {
        let until = tokio::time::Instant::now() + FRESH;
        loop {
            self.check_cancel(cancel)?;
            if self.host.estopped() {
                return Err(self.dispatch_failure(JournalError::Estopped));
            }
            if self.host.stops.hold_fence() != fence {
                return Err(self.fenced(self.host.next_call_id()));
            }
            let sample = self
                .host
                .driver_observation(crate::caller::remote().is_some())
                .map_err(|m| self.deny("local_only", &m))?;
            if let Some(current) = sample.filter(|(_, arrival)| arrival.elapsed() < FRESH) {
                if current.0.stop.latched || current.0.stop.generation != generation {
                    return Err(self.deny(
                        "estopped",
                        "the driver stop is engaged or its generation changed",
                    ));
                }
                if after.is_none_or(|(outcome, previous)| {
                    current.0.seq >= outcome && current.0.seq > previous
                }) {
                    return Ok(current);
                }
            }
            if after.is_none() || tokio::time::Instant::now() >= until {
                return Err(self.dispatch_failure(JournalError::SourceStale));
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// Deny an arm command with the same error used by the journal gate.
    fn dispatch_failure(&self, error: JournalError) -> CallToolResult {
        self.deny(journal_class(&error), &error.to_string())
    }

    /// The terminal answer of a move a `hold` fenced before it was
    /// published: `preempted` by `hold`, receipted `error:preempted`.
    fn fenced(&self, id: u64) -> CallToolResult {
        let receipt = self.host.record(
            self.name,
            &self.digest,
            ReceiptOutcome::Error("preempted".into()),
        );
        let result = json!({
            "operation_id": id,
            "outcome": "preempted",
            "reason": HOLD,
            "receipt": receipt.map(|r| json!({"seq":r.seq,"hash":r.entry_hash})),
        });
        CallToolResult::success(vec![ContentBlock::text(
            self.progress_fields(self.with_current_grip(result))
                .to_string(),
        )])
    }

    fn check_shutdown(&self) -> Result<(), CallToolResult> {
        if self.host.shutting_down.load(Ordering::SeqCst) {
            return Err(self.deny("session_ended", "the daemon is shutting down"));
        }
        Ok(())
    }

    /// Deny the command when its MCP request was cancelled before it was
    /// queued.
    fn check_cancel(&self, cancel: Option<&Cancel>) -> Result<(), CallToolResult> {
        match cancel {
            Some(cancel) if cancel.is_cancelled() => {
                Err(self.dispatch_failure(JournalError::Cancelled))
            }
            _ => Ok(()),
        }
    }

    fn intent(&self) -> Result<Receipt, CallToolResult> {
        self.host
            .record(self.name, &self.digest, ReceiptOutcome::Intent)
            .ok_or_else(|| {
                refusal(
                    "receipt_failed",
                    if matches!(self.name, MOVE_TIP | GRASP | RELEASE) {
                        "The call was not published. Repair the receipt log before retrying."
                    } else {
                        "the call was not published: its receipt could not be written"
                    },
                    None,
                    self.progress_fields(self.with_current_grip(Value::Null)),
                )
            })
    }

    fn terminal(&self, id: u64, outcome: Result<Outcome, String>) -> (CallToolResult, bool) {
        self.terminal_with(id, outcome, JsonObject::new())
    }

    fn record_terminal(&self, outcome: &Result<Outcome, String>) -> Option<Receipt> {
        let stage = match outcome {
            Ok(frame) if frame.outcome == OutcomeKind::Completed => ReceiptOutcome::Ok,
            // The receipt stage is the outcome's wire name.
            Ok(frame) => {
                ReceiptOutcome::Error(json!(frame.outcome).as_str().unwrap_or("unknown").into())
            }
            Err(_) => ReceiptOutcome::Error("unknown".into()),
        };
        self.host.record(self.name, &self.digest, stage)
    }

    /// [`Self::terminal`] with `extra` fields added to the result.
    fn terminal_with(
        &self,
        id: u64,
        outcome: Result<Outcome, String>,
        extra: JsonObject,
    ) -> (CallToolResult, bool) {
        let (fields, receipted) = self.terminal_fields(id, outcome, extra);
        (motion_result(fields), receipted)
    }

    fn terminal_fields(
        &self,
        id: u64,
        outcome: Result<Outcome, String>,
        extra: JsonObject,
    ) -> (JsonObject, bool) {
        let receipt = self.record_terminal(&outcome);
        let receipted = receipt.is_some();
        let outcome = if receipted {
            outcome
        } else {
            Err("the terminal receipt could not be written".into())
        };
        let mut result = match outcome {
            Ok(frame) => {
                let mut fields = json!(frame).as_object().unwrap().clone();
                fields.remove("call_id");
                if frame.outcome == OutcomeKind::Unknown {
                    fields.insert("may_have_executed".into(), true.into());
                }
                fields
            }
            Err(reason) => JsonObject::from_iter([
                ("outcome".into(), "unknown".into()),
                ("may_have_executed".into(), true.into()),
                ("reason".into(), reason.into()),
            ]),
        };
        result.extend(extra);
        result.insert("operation_id".into(), id.into());
        result.insert(
            "receipt".into(),
            json!(receipt.map(|r| json!({"seq":r.seq,"hash":r.entry_hash}))),
        );
        (result, receipted)
    }
}

fn motion_result(fields: JsonObject) -> CallToolResult {
    CallToolResult::success(vec![ContentBlock::text(Value::Object(fields).to_string())])
}

impl ToolHost {
    /// The newest driver observation; a `remote` read needs the capture-time
    /// scope and a current lease on its topic.
    pub(super) fn driver_observation(
        &self,
        remote: bool,
    ) -> Result<Option<(Observation, Instant)>, String> {
        let sample = if remote {
            self.journal.remote_sample(DRIVER_OBSERVATION)
        } else {
            self.journal.state_sample(DRIVER_OBSERVATION, false)
        };
        sample.map(|sample| {
            sample.and_then(|(text, arrived)| {
                Observation::parse(&text).ok().map(|frame| (frame, arrived))
            })
        })
    }

    pub(super) async fn arm_call(
        &self,
        body: &Arc<BodyView>,
        grips: &GripSession,
        name: &str,
        args: JsonObject,
        cancel: Option<Cancel>,
    ) -> CallToolResult {
        let mut call = Call {
            progress: (name == MOVE_TIP).then(Progress::default),
            host: self,
            grips,
            name,
            digest: args_digest(&Value::Object(args.clone())),
        };
        let answer: Result<CallToolResult, CallToolResult> = async {
            match name {
                STATE if args.is_empty() => {
                    let (observation, arrived) = self
                        .driver_observation(crate::caller::remote().is_some())
                        .map_err(|reason| call.deny("local_only", &reason))?
                        .ok_or_else(|| {
                            call.deny("source_stale", "no driver observation has arrived")
                        })?;
                    let tips = body
                        .observed_tips(&observation)
                        .map_err(|message| call.deny("source_stale", message))?;
                    let mut state = json!(observation);
                    let groups =
                        call.grip_at((arrived.elapsed() < FRESH).then_some(&observation), None);
                    if !groups.is_empty() {
                        state["grip"] = groups.into();
                    }
                    if body.tip_names().len() != 0 {
                        state["tips"] = tips;
                    }
                    state["estopped"] = self.estopped().into();
                    state["estop_clear_policy"] = match self.estop_clear {
                        EstopClear::Agent => "agent",
                        EstopClear::Operator => "operator",
                    }
                    .into();
                    let receipt = self.record(STATE, &call.digest, ReceiptOutcome::Ok);
                    Ok(receipted_read(state, receipt.as_ref()))
                }
                HOLD if args.is_empty() => self.arm_hold(&call, cancel).await,
                MOVE | MOVE_TIP | GRASP | RELEASE => {
                    self.arm_move(body, &mut call, args, cancel).await
                }
                _ => Err(call.deny("invalid_args", "the tool takes no arguments")),
            }
        }
        .await;
        answer.unwrap_or_else(|error| error)
    }

    async fn arm_move(
        &self,
        body: &Arc<BodyView>,
        call: &mut Call<'_>,
        args: JsonObject,
        cancel: Option<Cancel>,
    ) -> Result<CallToolResult, CallToolResult> {
        let path_fence = (call.name == MOVE_TIP).then(|| self.stops.hold_fence());
        let request = plan::Request::parse(body, call, args)?;
        call.check_shutdown()?;
        let _serial = self.call_lock.lock().await;
        call.check_cancel(cancel.as_ref())?;
        call.check_shutdown()?;
        if self.estopped() {
            let message = if self.journal.has_driver() {
                "the e-stop is engaged"
            } else {
                "the e-stop is engaged; call estop_clear"
            };
            return Err(call.deny("estopped", message));
        }
        let (observation, arrived) = call.fresh_driver_observation()?;
        let generation = self.stops.stop_generation.load(Ordering::SeqCst);
        let engages = self.stops.engages.load(Ordering::SeqCst);
        if observation.stop.latched || observation.stop.generation != generation {
            return Err(call.deny(
                "estopped",
                "the driver stop is engaged or its generation changed",
            ));
        }
        let plan::PlannedMove {
            steps,
            extra,
            gripper,
        } = request
            .resolve(body, call, &observation, cancel.as_ref())
            .await?;
        let count = steps.len();
        if let Some(progress) = call.progress.as_mut() {
            progress.total = count;
        }
        let lane = MoveLane {
            body,
            generation,
            engages,
            path_fence,
            cancel,
        };
        let mut current = (observation, arrived);
        if let Some(fence) = path_fence {
            current = call
                .path_observation(None, fence, generation, lane.cancel.as_ref())
                .await?;
        }
        for i in 0..count {
            let targets = steps
                .targets(i, body, &current.0)
                .map_err(|(c, m)| call.deny(c, m))?;
            let last = i + 1 == count;
            let segment = MoveSegment {
                targets,
                observation: &current.0,
                arrived: current.1,
                gripper: gripper.as_deref(),
            };
            let (mut fields, seq) = self.dispatch_move(call, &lane, segment).await?;
            if let (Some(fence), Some(seq)) = (path_fence, seq) {
                current = call
                    .path_observation(
                        Some((seq, current.0.seq)),
                        fence,
                        generation,
                        lane.cancel.as_ref(),
                    )
                    .await?;
                steps
                    .check_arrival(i, body, &current.0)
                    .map_err(|(c, m)| call.deny(c, m))?;
                call.progress.as_mut().expect("tip path progress").completed += 1;
                if last {
                    call.add_grip_after(&mut fields, seq, engages, None).await;
                }
            }
            if last || seq.is_none() {
                fields.extend(extra);
                let result = call.progress_fields(Value::Object(fields));
                return Ok(CallToolResult::success(vec![ContentBlock::text(
                    result.to_string(),
                )]));
            }
        }
        unreachable!("a move contains at least one target")
    }

    async fn dispatch_move(
        &self,
        call: &mut Call<'_>,
        lane: &MoveLane<'_>,
        segment: MoveSegment<'_>,
    ) -> Result<(JsonObject, Option<u64>), CallToolResult> {
        let MoveSegment {
            targets,
            observation,
            arrived,
            gripper,
        } = segment;
        let (body, generation, engages) = (lane.body, lane.generation, lane.engages);
        let timeout = move_deadline(&targets, observation)
            .map_err(|(code, message)| call.deny(code, message))?;
        let addressed = grip::addressed_grippers(body, &targets);
        let scope = call.scope()?;
        let id = self.next_call_id();
        let frame = command_frame(
            id,
            Command::MoveJoints {
                targets,
                stop_generation: generation,
            },
        )
        .map_err(|reason| call.deny("invalid_args", &reason))?;
        if frame.len() > MAX_CALL_JSON_BYTES {
            return Err(call.deny(
                "invalid_args",
                "the command frame exceeds the journal limit",
            ));
        }
        let _intent = call.intent()?;
        let (mut dispatch, fence) = {
            // Single commands take their fence at this queue boundary. A path
            // keeps its original fence so a hold cannot restart it halfway.
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            if self.shutting_down.load(Ordering::SeqCst) {
                drop(_io);
                call.check_shutdown()?;
            }
            let fence = lane.path_fence.unwrap_or_else(|| self.stops.hold_fence());
            let command_lane = ArmLane::Move {
                arrived,
                stops: self.stops.clone(),
                fence,
            };
            self.moves().insert(
                id,
                InFlight {
                    caller: crate::caller::current(),
                    tool: call.name.to_owned(),
                    digest: call.digest.clone(),
                    stage: Stage::Queued,
                },
            );
            (
                self.journal.submit_arm(
                    id,
                    frame,
                    timeout,
                    command_lane,
                    scope,
                    lane.cancel.clone(),
                ),
                fence,
            )
        };
        let published = dispatch.published().await;
        if let Some(p) = call.progress.as_mut().filter(|_| published) {
            p.dispatched += 1;
        }
        let release = gripper.filter(|_| call.name == RELEASE);
        let settled = if published {
            call.grips
                .end_addressed(&addressed, release, generation, engages)
        } else {
            None
        };
        if let Some(entry) = self.moves().get_mut(&id).filter(|_| published) {
            entry.stage = Stage::Dispatched;
        }
        let answer = dispatch.answer().await;
        let tracked = self
            .moves()
            .get_mut(&id)
            .map(|entry| entry.stage = Stage::Answered)
            .is_some();
        if !tracked {
            // The session ended first: `end_session` engaged the e-stop and
            // recorded this move `unknown`. No client reads this answer.
            return Err(refusal(
                "session_ended",
                "the MCP session ended before the move was answered",
                None,
                call.progress_fields(Value::Null),
            ));
        }
        let _answered = Answered { host: self, id };
        let answer = match answer {
            Ok(value) => Outcome::parse(&value.to_string()).map_err(|e| e.to_string()),
            Err(JournalError::Timeout { .. }) => {
                Err("the driver did not answer before the move deadline".into())
            }
            // Nothing was published, so nothing moved and no stop is owed.
            Err(JournalError::Fenced) => return Err(call.fenced(id)),
            Err(error) if published => Err(error.to_string()),
            Err(error) => return Err(call.dispatch_failure(error)),
        };
        let certain = answer
            .as_ref()
            .is_ok_and(|frame| frame.outcome != OutcomeKind::Unknown);
        let stop = JsonObject::from_iter([("reason".into(), "move outcome unknown".into())]);
        if !certain {
            self.estop(&stop).await;
        }
        let outcome_seq = answer.as_ref().map_or(0, |o| o.observation_seq);
        let path_stop_changed = lane.path_fence.is_some()
            && answer.as_ref().is_ok_and(|o| {
                o.outcome == OutcomeKind::Completed
                    && (o.stop.latched || o.stop.generation != generation)
            });
        let completed = answer
            .as_ref()
            .ok()
            .filter(|a| a.outcome == OutcomeKind::Completed)
            .map(|a| (a.observation_seq, a.stop.generation));
        let (mut fields, receipted) = call.terminal_fields(id, answer, JsonObject::new());
        if certain && !receipted {
            self.estop(&stop).await;
        }
        if path_stop_changed && receipted {
            return Err(call.deny(
                "estopped",
                "the driver stop is engaged or its generation changed",
            ));
        }
        if let Some(name) = gripper.filter(|_| call.name == GRASP) {
            let grip = body.gripper(name).0;
            let measured = if let Some((seq, generation)) = completed.filter(|_| receipted) {
                let reading = self.settled_grip(grip, seq, generation, fence).await;
                if let Some((true, position, seq)) = reading {
                    call.grips
                        .start(name.to_owned(), grip, position, seq, generation, engages);
                }
                reading
            } else {
                None
            };
            fields.insert(
                "holding".into(),
                json!(measured.map(|(holding, _, _)| holding)),
            );
            fields.insert(
                "gripper_position".into(),
                json!(measured.map(|(_, p, _)| p)),
            );
            if measured.is_none() {
                fields.insert(
                    "holding_detail".into(),
                    "Grip was not confirmed. Read state and look before moving the hand.".into(),
                );
            }
        }
        let complete_seq = completed.filter(|_| receipted).map(|(seq, _)| seq);
        if call.name != GRASP && (lane.path_fence.is_none() || complete_seq.is_none()) {
            let released = release.map(|name| grip::Released {
                name,
                jaw: body.gripper(name).0,
                settled,
                before: observation.seq,
                generation,
                completed: receipted
                    && completed.is_some_and(|(seq, g)| g == generation && seq > observation.seq),
            });
            call.add_grip_after(&mut fields, outcome_seq, engages, released)
                .await;
        }
        Ok((fields, complete_seq))
    }

    pub(super) fn moves(
        &self,
    ) -> std::sync::MutexGuard<'_, std::collections::BTreeMap<u64, InFlight>> {
        self.moves.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Fail closed at the end of the session the daemon exits with. Queued
    /// moves get [`SESSION_SETTLE`] to be published or dropped, and answered
    /// ones [`SESSION_FINISH`] for their task to write its stop and receipt.
    /// Then, when a move is still queued or dispatched and unanswered, or an
    /// answered one's task is not done, engage the e-stop (waiting at most
    /// [`SESSION_STOP_WAIT`] for the driver) and record each unanswered move
    /// `error:unknown`. With no move in flight, return at once. A move the
    /// driver answers as its session ends can still be stopped and recorded
    /// `unknown`: that edge fails closed.
    pub(crate) async fn end_session(&self) {
        {
            // Queue admission and shutdown must agree on which moves to drain.
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            self.shutting_down.store(true, Ordering::SeqCst);
        }
        let start = Instant::now();
        loop {
            let (queued, answered) = self.moves().values().fold((false, false), |seen, m| {
                (
                    seen.0 || m.stage == Stage::Queued,
                    seen.1 || m.stage == Stage::Answered,
                )
            });
            let settled = !queued || start.elapsed() >= SESSION_SETTLE;
            let finished = !answered || start.elapsed() >= SESSION_FINISH;
            if settled && finished {
                break;
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        let (claimed, unfinished) = {
            let mut moves = self.moves();
            let unanswered: Vec<u64> = moves
                .iter()
                .filter(|(_, m)| m.stage != Stage::Answered)
                .map(|(id, _)| *id)
                .collect();
            let claimed: Vec<InFlight> = unanswered
                .iter()
                .filter_map(|id| moves.remove(id))
                .collect();
            (claimed, !moves.is_empty())
        };
        if claimed.is_empty() && !unfinished {
            return;
        }
        tracing::error!(
            moves = claimed.len(),
            "the MCP session ended during a move; engaging the e-stop"
        );
        self.begin_estop();
        self.driver_estop(SESSION_STOP_REASON.into(), SESSION_STOP_WAIT)
            .await;
        for move_call in claimed {
            self.receipts.record(
                &move_call.caller,
                &move_call.tool,
                &move_call.digest,
                ReceiptOutcome::Error("unknown".into()),
            );
        }
    }

    async fn arm_hold(
        &self,
        call: &Call<'_>,
        cancel: Option<Cancel>,
    ) -> Result<CallToolResult, CallToolResult> {
        let engages = self.stops.engages.load(Ordering::SeqCst);
        call.check_cancel(cancel.as_ref())?;
        let scope = call.scope()?;
        let id = self.next_call_id();
        let mut dispatch = (|| {
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            if self.estopped() {
                return Err(("estopped", "the e-stop is engaged"));
            }
            if !self.journal.has_driver() {
                return Err(("source_stale", "no driver is configured"));
            }
            let stop_generation = self.stops.stop_generation.load(Ordering::SeqCst);
            let frame = command_frame(id, Command::Hold { stop_generation })
                .expect("a hold generation can be serialized");
            self.stops.queue_hold();
            Ok(self
                .journal
                .submit_arm(id, frame, ESTOP_TIMEOUT, ArmLane::Hold, scope, cancel))
        })()
        .map_err(|(code, message)| call.deny(code, message))?;
        let published = dispatch.published().await;
        if published {
            self.record(HOLD, &call.digest, ReceiptOutcome::Intent);
        }
        let answer = match dispatch.answer().await {
            Ok(value) => Outcome::parse(&value.to_string()).map_err(|e| e.to_string()),
            Err(error) if published => Err(error.to_string()),
            Err(error) => return Err(call.dispatch_failure(error)),
        };
        let seq = answer.as_ref().map_or(0, |o| o.observation_seq);
        let (mut fields, _) = call.terminal_fields(id, answer, JsonObject::new());
        call.add_grip_after(&mut fields, seq, engages, None).await;
        Ok(motion_result(fields))
    }
}

/// A cancelled or dropped MCP request cancels admission, but leaves a
/// dispatched command with its outcome waiter and fail-closed deadline.
pub(super) struct CancelOnDrop {
    dropped: Arc<AtomicBool>,
    cancel: Cancel,
}

impl CancelOnDrop {
    /// rmcp keeps a handler running after `notifications/cancelled`, so the
    /// client's cancellation is read as well as the request's drop, both at
    /// the moment of the check.
    pub(super) fn new(client_cancelled: impl Fn() -> bool + Send + Sync + 'static) -> Self {
        let dropped = Arc::new(AtomicBool::new(false));
        let flag = dropped.clone();
        let cancel = Cancel::new(move || flag.load(Ordering::SeqCst) || client_cancelled());
        Self { dropped, cancel }
    }

    pub(super) fn cancel(&self) -> Cancel {
        self.cancel.clone()
    }
}

impl Drop for CancelOnDrop {
    fn drop(&mut self) {
        self.dropped.store(true, Ordering::SeqCst);
    }
}
