// SPDX-License-Identifier: AGPL-3.0-only
//! Convert arm requests into limited joint targets from one observation.
use super::*;
use crate::body::kinematics::inverse::{PlanError, TipGoal, TipSegment, MAX_TIP_SPEED};

pub(crate) fn motion(body: &BodyView, name: &str) -> bool {
    matches!(name, MOVE | HOLD)
        || (name == MOVE_TIP && body.tip_names().len() != 0)
        || (matches!(name, GRASP | RELEASE) && body.gripper_names().len() != 0)
}

fn selection(
    names: impl ExactSizeIterator<Item = impl AsRef<str>>,
    field: &str,
    required: &mut Vec<String>,
) -> Value {
    if names.len() > 1 {
        required.push(field.into());
    }
    json!({"type":"string","enum":names.map(|n|n.as_ref().to_owned()).collect::<Vec<_>>()})
}

pub(super) fn catalog(body: &BodyView) -> Vec<(&'static str, String, Value, SafetyClass)> {
    let mut tools = vec![];
    if motion(body, MOVE_TIP) {
        let coord = json!({"type":"number"});
        let vector = json!({"type":"object","required":["x","y","z"],"additionalProperties":false,
            "properties":{"x":coord,"y":coord,"z":coord}});
        let mut required = vec!["position".into(), "speed".into()];
        let tip = selection(body.tip_names(), "tip", &mut required);
        tools.push((MOVE_TIP,concat!(
            "Move the tip in a straight line to position {x,y,z} in metres in the root frame from describe_robot. ",
            "Omit approach to keep the observed direction. To aim the hand, give any finite nonzero approach {x,y,z}; tip.target.approach reports its unit direction. ",
            "Each waypoint must be within 5 degrees of its interpolated direction. Jaw roll may change by at most 10 degrees from the observation. ",
            "To turn the jaws, use move_joints on the arm's roll joint, if it has one. ",
            "Speed is the maximum tip speed in m/s (0 < speed <= 0.25). Select tip by group if several exist. ",
            "The whole path is checked first, with waypoints at most 4 mm and 2 degrees apart. To back away after release, check that both open jaws clear the object, then move straight up first. The solver does not check collisions. ",
            "The result gives the planned pose, errors and changes in degrees (approach_change_deg and roll_change_deg). ",
            "Read state for the measured pose. waypoints_dispatched and waypoints_completed count progress. An unreachable path sends no motion; tip.failed_waypoint locates the failure. ",
            "Use tip.nearest_reachable_position as the next position if it is clear and suitable; keep the same approach or leave it omitted. ",
            "If it is null, read the refusal for the next step. The diagnostic planned pose may miss the requested direction.",
        ).into(),
        json!({"type":"object","additionalProperties":false,"required":required,"properties":{"position":vector,"approach":vector,"tip":tip,"speed":{"type":"number","exclusiveMinimum":0,"maximum":MAX_TIP_SPEED}}}),SafetyClass::Reversible));
    }
    if motion(body, GRASP) {
        let mut required = Vec::new();
        let names = selection(body.gripper_names(), "gripper", &mut required);
        let units = body
            .gripper_names()
            .map(|n| format!("{n}: {}", body.gripper(n).1))
            .collect::<Vec<_>>()
            .join(", ");
        let mut speed = json!({"type":"number","exclusiveMinimum":0});
        if body.gripper_names().len() == 1 {
            if let Some(max) = body.gripper(body.gripper_names().next().unwrap()).2 {
                speed["maximum"] = json!(max);
            }
        }
        let schema = json!({"type":"object","additionalProperties":false,"required":required,"properties":{"gripper":names,"speed":speed}});
        for (name,action) in [
            (GRASP,"Close to the declared closed positions. On completion, holding=true means the mean opening exceeds 5% of the stroke and suggests contact. holding=false means no such obstruction; null means unconfirmed."),
            (RELEASE,"Open to the declared open positions. Before moving straight up, check that neither open jaw is under a rim or overhang."),
        ] {
            tools.push((name,format!("{action} Select the gripper group if more than one is declared. Optional speed ({units}) defaults to 10% of the lowest URDF speed maximum. Coupled grippers report total opening travel and joint_positions."),schema.clone(),SafetyClass::Reversible));
        }
    }
    tools
}

fn select<'a>(
    mut names: impl ExactSizeIterator<Item = &'a str>,
    selected: Option<&str>,
) -> Option<&'a str> {
    match selected {
        Some(s) => names.find(|&n| n == s),
        None if names.len() == 1 => names.next(),
        None => None,
    }
}

pub(super) fn next_step(code: &str) -> &'static str {
    match code {
        "body_unconfirmed" | "body_mismatch" | "limits_missing" => {
            " Check describe_robot and restore the confirmed Body and its limits."
        }
        "source_stale" => " Wait for fresh joints in state, then retry.",
        "local_only" => " Use the local MCP connection.",
        "out_of_limits" => " Choose a target and speed within the Body limits.",
        "estopped" => " Read state and have the operator check the driver's stop before retrying.",
        "publish_failed" | "journal_stopped" => {
            " Restore the driver connection, read state and retry."
        }
        "cancelled" => " Submit a new request when ready.",
        _ => "",
    }
}

fn admit(
    body: &BodyView,
    call: &Call<'_>,
    targets: IndexMap<String, JointTarget>,
) -> Result<IndexMap<String, JointTarget>, CallToolResult> {
    body.judge(&targets)
        .map_err(|(code, message)| call.deny(code, message))?;
    Ok(targets)
}

pub(super) fn gripper_targets(
    body: &BodyView,
    name: &str,
    close: bool,
    speed: Option<f64>,
) -> Result<IndexMap<String, JointTarget>, (&'static str, &'static str)> {
    let (g, _, max) = body.gripper(name);
    let max = max.ok_or((
        "limits_missing",
        "Supply a positive URDF velocity limit for this gripper.",
    ))?;
    let speed = speed.unwrap_or(max * gripper::DEFAULT_SPEED_FRACTION);
    Ok(g.joints()
        .iter()
        .map(|finger| {
            let position = if close { finger.closed } else { finger.open };
            let target_speed = speed * body.mimic_speed_scale(&finger.joint);
            (
                finger.joint.clone(),
                JointTarget {
                    position,
                    speed: target_speed,
                },
            )
        })
        .collect())
}

pub(super) enum Steps {
    Joints(IndexMap<String, JointTarget>),
    Tip {
        group: String,
        path: Vec<TipSegment>,
    },
}
impl Steps {
    pub fn len(&self) -> usize {
        match self {
            Self::Joints(_) => 1,
            Self::Tip { path, .. } => path.len(),
        }
    }
    pub fn targets(
        &self,
        i: usize,
        body: &BodyView,
        obs: &Observation,
    ) -> Result<IndexMap<String, JointTarget>, (&'static str, &'static str)> {
        match self {
            Self::Joints(t) => Ok(t.clone()),
            Self::Tip { group, path } => path[i].dispatch_targets(body, group, obs),
        }
    }

    pub fn check_arrival(
        &self,
        i: usize,
        body: &BodyView,
        obs: &Observation,
    ) -> Result<(), (&'static str, &'static str)> {
        match self {
            Self::Joints(_) => Ok(()),
            Self::Tip { group, path } => path[i].check_arrival(body, group, obs),
        }
    }
}
pub(super) struct PlannedMove {
    pub steps: Steps,
    pub extra: JsonObject,
    pub gripper: Option<String>,
}

pub(super) enum Request {
    Joints(PlannedMove),
    Tip(String, TipGoal),
}
impl Request {
    pub(super) fn parse(
        body: &BodyView,
        call: &Call<'_>,
        args: JsonObject,
    ) -> Result<Self, CallToolResult> {
        let args = Value::Object(args);
        // Serde also accepts structs as arrays of positional fields.
        let object = (!holds_array(&args))
            .then_some(args)
            .filter(|a| !a.as_object().unwrap().values().any(Value::is_null));
        if call.name == MOVE {
            let t: Targets = object
                .and_then(|a| serde_json::from_value(a).ok())
                .filter(|t: &Targets| {
                    !t.targets.is_empty()
                        && t.targets
                            .values()
                            .all(|t| t.position.is_finite() && t.speed.is_finite())
                })
                .ok_or_else(|| {
                    call.deny(
                        "invalid_args",
                        "supply at least one joint target with a finite position and speed",
                    )
                })?;
            return Ok(Self::Joints(PlannedMove {
                steps: Steps::Joints(admit(body, call, t.targets)?),
                extra: JsonObject::new(),
                gripper: None,
            }));
        }
        if matches!(call.name, GRASP | RELEASE) {
            let args:gripper::Args = object.and_then(|a| serde_json::from_value(a).ok()).ok_or_else(||call.deny("invalid_args","Pass an optional gripper group and an optional positive speed in that joint's speed units."))?;
            let name = select(body.gripper_names(), args.gripper.as_deref()).ok_or_else(|| {
                call.deny(
                    "invalid_args",
                    "Choose one gripper group from describe_robot.",
                )
            })?;
            body.motion_ready().map_err(|(c, m)| call.deny(c, m))?;
            let targets = gripper_targets(body, name, call.name == GRASP, args.speed)
                .map_err(|(c, m)| call.deny(c, m))?;
            let targets = admit(body, call, targets)?;
            return Ok(Self::Joints(PlannedMove {
                steps: Steps::Joints(targets),
                extra: JsonObject::from_iter([("gripper".into(), json!(name))]),
                gripper: Some(name.to_owned()),
            }));
        }
        let t: TipGoal = object.and_then(|a| serde_json::from_value(a).ok())
            .filter(TipGoal::valid).ok_or_else(|| {
                call.deny("invalid_args", "Supply a finite position {x,y,z} in metres, speed in (0, 0.25] m/s and optionally a finite nonzero approach {x,y,z}.")
            })?;
        let group = select(body.tip_names(), t.tip.as_deref())
            .ok_or_else(|| call.deny("invalid_args", "Choose one tip group from describe_robot."))?
            .to_owned();
        body.motion_ready().map_err(|(c, m)| call.deny(c, m))?;
        Ok(Self::Tip(group, t))
    }
    pub(super) async fn resolve(
        self,
        body: &Arc<BodyView>,
        call: &Call<'_>,
        obs: &Observation,
        cancel: Option<&Cancel>,
    ) -> Result<PlannedMove, CallToolResult> {
        match self {
            Self::Joints(t) => Ok(t),
            Self::Tip(group, t) => {
                let planning_body = Arc::clone(body);
                let start = obs.clone();
                let cancelled = cancel.cloned();
                let worker = tokio::task::spawn_blocking(move || {
                    let path = planning_body.straight_tip(&group, &t, &start, || {
                        cancelled.as_ref().is_some_and(Cancel::is_cancelled)
                    });
                    (path, group, t)
                });
                let (path, group, t) = planned(worker.await).map_err(|(c, m)| call.deny(c, m))?;
                call.check_cancel(cancel)?;
                let (segments, report) = match path {
                    Ok(plan) => plan,
                    Err(PlanError::Refuse(code, message)) => return Err(call.deny(code, message)),
                    Err(PlanError::Unreachable(report)) => {
                        return Err(
                            unreachable_reply(body, call, group, t, obs, report, cancel).await
                        );
                    }
                };
                Ok(PlannedMove {
                    steps: Steps::Tip {
                        group,
                        path: segments,
                    },
                    extra: JsonObject::from_iter([("tip".into(), report)]),
                    gripper: None,
                })
            }
        }
    }
}

fn planned<T>(
    result: Result<T, tokio::task::JoinError>,
) -> Result<T, (&'static str, &'static str)> {
    result.map_err(|error| {
        tracing::error!(%error,"Straight tip planning stopped");
        (
            "planning_failed",
            "No motion sent. Straight path planning stopped; read state and retry.",
        )
    })
}

async fn unreachable_reply(
    body: &Arc<BodyView>,
    call: &Call<'_>,
    group: String,
    goal: TipGoal,
    obs: &Observation,
    mut report: Value,
    cancel: Option<&Cancel>,
) -> CallToolResult {
    if let Err(reply) = call.check_cancel(cancel) {
        return reply;
    }
    let body = Arc::clone(body);
    let observation = obs.clone();
    let cancelled = cancel.cloned();
    // Keep the bounded search off the executor that handles stop and hold.
    let search = tokio::task::spawn_blocking(move || {
        body.nearest_reachable_position(&group, goal, &observation, || {
            cancelled.as_ref().is_some_and(Cancel::is_cancelled)
        })
    })
    .await;
    if let Err(reply) = call.check_cancel(cancel) {
        return reply;
    }
    let (position, guidance) = retry_advice(search);
    report["nearest_reachable_position"] = position;
    let failed = &report["failed_waypoint"];
    let index = &failed["index"];
    let total = &failed["total"];
    call.deny_with(
        "unreachable",
        &format!(
            "No motion sent. The straight path fails at waypoint {index} of {total}. {guidance} To turn the jaws, use move_joints on the arm's roll joint, if it has one."
        ),
        json!({"tip":report}),
    )
}

fn retry_advice(search: Result<Option<Value>, tokio::task::JoinError>) -> (Value, &'static str) {
    match search {
        Ok(Some(p)) => (p, "If the waypoint is clear and suitable, retry move_tip with tip.nearest_reachable_position as position. Keep the same approach or leave it omitted."),
        Ok(None) => (Value::Null, "The search found no nearby position within the direction and jaw roll limits. Choose another clear waypoint."),
        Err(error) => {
            tracing::error!(%error, "Nearby tip position search stopped");
            (Value::Null, "The nearby position search stopped before it finished. Read state and retry.")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn an_interrupted_planner_never_returns_a_partial_path() {
        // docs/rcp.md:891-895. Only a complete plan can enter the move lane.
        let worker = tokio::spawn(std::future::pending::<()>());
        worker.abort();
        assert_eq!(
            planned(worker.await),
            Err((
                "planning_failed",
                "No motion sent. Straight path planning stopped; read state and retry."
            ))
        );
    }

    #[tokio::test]
    async fn interrupted_search_reports_no_position_and_asks_for_a_fresh_state() {
        // docs/rcp.md:901-907. An interrupted search cannot establish that
        // no point on the grid would fit.
        let search = tokio::spawn(std::future::pending());
        search.abort();
        let (position, advice) = retry_advice(search.await);
        assert!(position.is_null());
        assert!(advice.contains("stopped before it finished"));
        assert!(advice.contains("Read state and retry"));
    }
}
