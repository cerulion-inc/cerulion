use super::{
    delivery_flag_token, CliError, CliResult, DeliveryRequest, OsString, Ros2NativeVerb,
    DELIVERY_FLAG_USAGE_PREFIX, RECORD_DELIVERIES_FLAG, REPLAY_DELIVERIES_FLAG,
};

pub(super) const ANCHOR: &str = "--anchor-every";
pub(super) const AT: &str = "--resume-at";
pub(super) const PREROLL: &str = "--preroll";

fn usage(message: impl std::fmt::Display) -> CliError {
    CliError::Validation(format!("{DELIVERY_FLAG_USAGE_PREFIX} {message}"))
}

pub(crate) fn seconds(value: &str) -> Option<i64> {
    let digits = value.strip_prefix('-').unwrap_or(value);
    let (whole, frac) = digits.split_once('.').unwrap_or((digits, ""));
    if whole.is_empty()
        || !whole
            .bytes()
            .chain(frac.bytes())
            .all(|b| b.is_ascii_digit())
        || frac.len() > 9
    {
        return None;
    }
    let mut ns = format!("{whole}{frac}");
    ns.extend(std::iter::repeat_n('0', 9 - frac.len()));
    if value.starts_with('-') {
        ns.insert(0, '-');
    }
    ns.parse().ok()
}

#[derive(Default)]
pub(super) struct Options {
    anchor: Option<OsString>,
    at: Option<OsString>,
    preroll: Option<OsString>,
}

impl Options {
    pub fn set(&mut self, verb: Ros2NativeVerb, flag: &str, value: OsString) -> CliResult<()> {
        if value.is_empty() {
            return Err(usage(format!("{flag} needs a value")));
        }
        if verb == Ros2NativeVerb::Launch {
            return Err(usage(format!("{flag} requires cerulion ros2 run")));
        }
        let v = value.to_str().unwrap_or("");
        let (slot, valid) = match flag {
            ANCHOR => (&mut self.anchor, seconds(v).is_some_and(|n| n > 0)),
            PREROLL => (&mut self.preroll, seconds(v).is_some_and(|n| n >= 0)),
            _ => (
                &mut self.at,
                seconds(v).is_some()
                    || v.strip_prefix("anchor:").is_some_and(|n| {
                        n.bytes().all(|b| b.is_ascii_digit()) && n.parse::<usize>().is_ok()
                    }),
            ),
        };
        if !valid {
            return Err(usage(format!("invalid {flag} value")));
        }
        if slot.replace(value).is_some() {
            return Err(usage(format!("{flag} can be given only once")));
        }
        Ok(())
    }

    pub fn bind(
        self,
        request: Option<DeliveryRequest>,
        rest: &[OsString],
    ) -> CliResult<Option<DeliveryRequest>> {
        let Self {
            anchor,
            at,
            preroll,
        } = self;
        if request.is_some() {
            if let Some((flag, _)) = rest
                .iter()
                .filter_map(|s| delivery_flag_token(s))
                .find(|(f, _)| matches!(*f, ANCHOR | AT | PREROLL))
            {
                return Err(usage(format!("{flag} must precede the ROS arguments")));
            }
        }
        if anchor.is_some() && !matches!(request, Some(DeliveryRequest::Record(_))) {
            return Err(usage(format!("{ANCHOR} requires {RECORD_DELIVERIES_FLAG}")));
        }
        if (at.is_some() || preroll.is_some())
            && matches!(request, Some(DeliveryRequest::Edit { .. }))
        {
            return Err(usage(format!(
                "{AT} and {PREROLL} cannot be combined with --edit"
            )));
        }
        if (at.is_some() || preroll.is_some())
            && !matches!(request, Some(DeliveryRequest::Replay(_)))
        {
            return Err(usage(format!(
                "{AT} and {PREROLL} require {REPLAY_DELIVERIES_FLAG}"
            )));
        }
        if preroll.is_some() && at.is_none() {
            return Err(usage(format!("{PREROLL} requires {AT}")));
        }
        let request = match (request, anchor, at) {
            (Some(DeliveryRequest::Record(dir)), Some(every), _) => {
                Some(DeliveryRequest::RecordAnchors { dir, every })
            }
            (Some(DeliveryRequest::Replay(log)), _, Some(at)) => {
                Some(DeliveryRequest::Resume { log, at, preroll })
            }
            (r, _, _) => r,
        };
        Ok(request)
    }
}

pub(super) fn stage(request: DeliveryRequest, env: &mut Vec<(String, OsString)>) {
    match request {
        DeliveryRequest::RecordAnchors { every, .. } => {
            env.push(("CERULION_RMW_ANCHOR_EVERY".into(), every))
        }
        DeliveryRequest::Resume { at, preroll, .. } => {
            env.push(("CERULION_RMW_RESUME_AT".into(), at));
            if let Some(s) = preroll {
                env.push(("CERULION_RMW_RESUME_PREROLL".into(), s));
            }
        }
        _ => {}
    }
}
