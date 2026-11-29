// SPDX-License-Identifier: AGPL-3.0-only
//! The arm's driver-backed MCP tools.

use super::*;
use crate::journal::{ArmLane, DRIVER_FRESHNESS as FRESH, DRIVER_OBSERVATION};
use cerulion_rcp::{Command, CommandFrame, Observation, Outcome, OutcomeKind};

mod stop;

pub(crate) const HOLD: &str = "hold";
pub(crate) const STATE: &str = "state";

pub(super) fn catalog() -> impl Iterator<Item = Tool> {
    let empty = json!({"type":"object","additionalProperties":false});
    [
        (
            STATE,
            "Read the newest driver observation.",
            empty.clone(),
            SafetyClass::Read,
        ),
        (
            HOLD,
            "Preempt the current move and hold the measured pose.",
            empty,
            SafetyClass::Reversible,
        ),
    ]
    .into_iter()
    .map(|(name, description, schema, class)| {
        Tool::new(
            name,
            description,
            Arc::new(schema.as_object().unwrap().clone()),
        )
        .annotate(safety_annotations(class))
    })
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

struct Call<'a> {
    host: &'a ToolHost,
    name: &'a str,
    digest: String,
}

impl Call<'_> {
    fn deny(&self, code: &str, message: &str) -> CallToolResult {
        let receipt = self
            .host
            .record(self.name, &self.digest, ReceiptOutcome::Denied);
        refusal(code, message, receipt.as_ref(), Value::Null)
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

    /// Deny a command the journal answered without publishing it.
    fn dispatch_failure(&self, error: JournalError) -> CallToolResult {
        self.deny(journal_class(&error), &error.to_string())
    }

    fn intent(&self) -> Result<Receipt, CallToolResult> {
        self.host
            .record(self.name, &self.digest, ReceiptOutcome::Intent)
            .ok_or_else(|| {
                refusal(
                    "receipt_failed",
                    "the call was not published: its receipt could not be written",
                    None,
                    Value::Null,
                )
            })
    }

    fn terminal(&self, id: u64, outcome: Result<Outcome, String>) -> (CallToolResult, bool) {
        let stage = match &outcome {
            Ok(frame) if frame.outcome == OutcomeKind::Completed => ReceiptOutcome::Ok,
            // The receipt stage is the outcome's wire name.
            Ok(frame) => {
                ReceiptOutcome::Error(json!(frame.outcome).as_str().unwrap_or("unknown").into())
            }
            Err(_) => ReceiptOutcome::Error("unknown".into()),
        };
        let receipt = self.host.record(self.name, &self.digest, stage);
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
        result.insert("operation_id".into(), id.into());
        result.insert(
            "receipt".into(),
            json!(receipt.map(|r| json!({"seq":r.seq,"hash":r.entry_hash}))),
        );
        (
            CallToolResult::success(vec![ContentBlock::text(Value::Object(result).to_string())]),
            receipted,
        )
    }
}

impl ToolHost {
    pub(super) fn driver_observation(
        &self,
        remote: bool,
    ) -> Result<Option<(Observation, Instant)>, String> {
        self.journal
            .state_sample(DRIVER_OBSERVATION, remote)
            .map(|sample| {
                sample.and_then(|(text, arrived)| {
                    Observation::parse(&text).ok().map(|frame| (frame, arrived))
                })
            })
    }

    pub(super) async fn arm_call(
        &self,
        name: &str,
        args: JsonObject,
        cancelled: Option<Arc<AtomicBool>>,
    ) -> CallToolResult {
        let call = Call {
            host: self,
            name,
            digest: args_digest(&Value::Object(args.clone())),
        };
        let answer: Result<CallToolResult, CallToolResult> = async {
            match name {
                STATE if args.is_empty() => {
                    let observation = self
                        .driver_observation(crate::caller::remote().is_some())
                        .map_err(|reason| call.deny("local_only", &reason))?
                        .ok_or_else(|| {
                            call.deny("source_stale", "no driver observation has arrived")
                        })?
                        .0;
                    let receipt = self.record(STATE, &call.digest, ReceiptOutcome::Ok);
                    Ok(receipted_read(json!(observation), receipt.as_ref()))
                }
                HOLD if args.is_empty() => self.arm_hold(&call, cancelled).await,
                _ => Err(call.deny("invalid_args", "the tool takes no arguments")),
            }
        }
        .await;
        answer.unwrap_or_else(|error| error)
    }

    async fn arm_hold(
        &self,
        call: &Call<'_>,
        cancelled: Option<Arc<AtomicBool>>,
    ) -> Result<CallToolResult, CallToolResult> {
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
            let stop_generation = self.stop_generation.load(Ordering::SeqCst);
            let frame = command_frame(id, Command::Hold { stop_generation })
                .expect("a hold generation can be serialized");
            Ok(self
                .journal
                .submit_arm(id, frame, ESTOP_TIMEOUT, ArmLane::Hold, scope, cancelled))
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
        Ok(call.terminal(id, answer).0)
    }
}

/// A cancelled or dropped MCP request cancels admission, but leaves a
/// dispatched command with its outcome waiter and fail-closed deadline.
pub(super) struct CancelOnDrop {
    cancelled: Arc<AtomicBool>,
    watch: tokio::task::JoinHandle<()>,
}

impl CancelOnDrop {
    /// rmcp keeps a handler running after `notifications/cancelled`, so the
    /// client's cancellation is watched as well as the request's drop.
    pub(super) fn watch(
        cancelled: Arc<AtomicBool>,
        client_cancelled: impl std::future::Future<Output = ()> + Send + 'static,
    ) -> Self {
        let flag = cancelled.clone();
        let watch = tokio::spawn(async move {
            client_cancelled.await;
            flag.store(true, Ordering::SeqCst);
        });
        Self { cancelled, watch }
    }
}

impl Drop for CancelOnDrop {
    fn drop(&mut self) {
        self.cancelled.store(true, Ordering::SeqCst);
        self.watch.abort();
    }
}
