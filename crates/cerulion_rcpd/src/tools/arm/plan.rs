// SPDX-License-Identifier: AGPL-3.0-only
//! Convert arm requests into limited joint targets from one observation.
use super::*;
use crate::body::kinematics::inverse::{PlanError, TipGoal, MAX_TIP_SPEED};

pub(crate) fn motion(body: &BodyView, name: &str) -> bool {
    matches!(name, MOVE | HOLD) || (name == MOVE_TIP && body.tip_names().len() != 0)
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
        tools.push((MOVE_TIP,"Move the hand to position {x,y,z} in metres in the root frame from describe_robot. Optional approach {x,y,z} is the unit direction the tool points in that frame; omit to allow any direction. Speed is the maximum tip speed in m/s (0 < speed <= 0.25). Select tip by group if several exist. The hand follows a joint-space path, not a straight line. Use clear waypoints above objects. The result gives the planned pose and errors; read state for the measured pose. An unreachable goal sends no motion and returns the closest pose found.".into(),
        json!({"type":"object","additionalProperties":false,"required":required,"properties":{"position":vector,"approach":vector,"tip":tip,"speed":{"type":"number","exclusiveMinimum":0,"maximum":MAX_TIP_SPEED}}}),SafetyClass::Reversible));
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

pub(super) enum Request {
    Joints(IndexMap<String, JointTarget>),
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
            return Ok(Self::Joints(admit(body, call, t.targets)?));
        }
        let t: TipGoal = object.and_then(|a| serde_json::from_value(a).ok())
            .filter(TipGoal::valid).ok_or_else(|| {
                call.deny("invalid_args", "Supply a finite position {x,y,z} in metres, speed in (0, 0.25] m/s and optionally a unit approach {x,y,z}.")
            })?;
        let group = select(body.tip_names(), t.tip.as_deref())
            .ok_or_else(|| call.deny("invalid_args", "Choose one tip group from describe_robot."))?
            .to_owned();
        body.motion_ready().map_err(|(c, m)| call.deny(c, m))?;
        Ok(Self::Tip(group, t))
    }
    pub(super) fn resolve(
        self,
        body: &BodyView,
        call: &Call<'_>,
        obs: &Observation,
    ) -> Result<(IndexMap<String, JointTarget>, JsonObject), CallToolResult> {
        match self {
            Self::Joints(t) => Ok((t, JsonObject::new())),
            Self::Tip(group, t) => {
                let (targets, report) = body.solve_tip(&group, &t, obs).map_err(|error| match error {
                    PlanError::Refuse(code, message) => call.deny(code, message),
                    PlanError::Unreachable(report) => call.deny_with(
                        "unreachable",
                        "No motion sent. Choose a closer point or relax the approach direction, then retry.",
                        json!({"tip":report}),
                    ),
                })?;
                Ok((
                    admit(body, call, targets)?,
                    JsonObject::from_iter([("tip".into(), report)]),
                ))
            }
        }
    }
}
