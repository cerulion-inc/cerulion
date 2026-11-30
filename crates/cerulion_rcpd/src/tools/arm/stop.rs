// SPDX-License-Identifier: AGPL-3.0-only

use super::*;

impl ToolHost {
    /// A driver `estop` that waits up to `wait` for the driver's answer.
    pub(in crate::tools) async fn driver_estop(
        &self,
        reason: String,
        wait: Duration,
    ) -> CallToolResult {
        let digest = args_digest(&json!({ "reason": reason }));
        let call = Call {
            host: self,
            name: ESTOP_TOOL,
            digest,
        };
        let id = self.next_call_id();
        let (mut dispatch, generation) = {
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            self.latch.store(true, Ordering::SeqCst);
            let observed = self
                .driver_observation(false)
                .ok()
                .flatten()
                .map_or(0, |(observation, _)| observation.stop.generation);
            let generation = self
                .stops
                .stop_generation
                .load(Ordering::SeqCst)
                .max(observed)
                .saturating_add(1);
            self.stops
                .stop_generation
                .store(generation, Ordering::SeqCst);
            let frame = command_frame(
                id,
                Command::Estop {
                    reason,
                    stop_generation: Some(generation),
                },
            )
            .expect("an e-stop reason and generation can be serialized");
            let dispatch =
                self.journal
                    .submit_arm(id, frame, wait, ArmLane::Stop, Vec::new(), None);
            self.stops
                .driver_stops_queued
                .fetch_add(1, Ordering::SeqCst);
            (dispatch, generation)
        };
        if dispatch.published().await {
            self.record(ESTOP_TOOL, &call.digest, ReceiptOutcome::Intent);
        }
        let answer = dispatch
            .answer()
            .await
            .map_err(|error| error.to_string())
            .and_then(|value| {
                Outcome::parse(&value.to_string()).map_err(|error| error.to_string())
            });
        let answer = answer.and_then(|outcome| {
            if outcome.outcome != OutcomeKind::Completed
                || !outcome.stop.latched
                || outcome.stop.generation < generation
            {
                return Err("the driver did not acknowledge a latched stop".into());
            }
            self.stops
                .stop_generation
                .fetch_max(outcome.stop.generation, Ordering::SeqCst);
            Ok(outcome)
        });
        // The operations plane reads `estopped` to know the daemon's latch
        // closed, which `begin_estop` did before this call could wait.
        let extra = JsonObject::from_iter([
            ("estopped".into(), true.into()),
            ("graph_acknowledged".into(), answer.is_ok().into()),
        ]);
        call.terminal_with(id, answer, extra).0
    }

    pub(in crate::tools) async fn driver_clear(
        &self,
        reason: String,
        digest: String,
        cancel: Option<Cancel>,
    ) -> CallToolResult {
        let call = Call {
            host: self,
            name: ESTOP_CLEAR_TOOL,
            digest,
        };
        let answer: Result<CallToolResult, CallToolResult> = async {
            call.check_shutdown()?;
            let seen = self.stops.engages.load(Ordering::SeqCst);
            let _serial = self.call_lock.lock().await;
            call.check_cancel(cancel.as_ref())?;
            call.check_shutdown()?;
            let (observation, arrived) = self
                .driver_observation(crate::caller::remote().is_some())
                .map_err(|reason| call.deny("local_only", &reason))?
                .filter(|(_, arrived)| arrived.elapsed() < FRESH)
                .ok_or_else(|| {
                    call.deny(
                        "source_stale",
                        "no driver observation received in the last second",
                    )
                })?;
            let scope = call.scope()?;
            let id = self.next_call_id();
            let generation = observation.stop.generation;
            let overtaken = || self.stops.overtake(seen, generation);
            let refuse_overtaken = || call.deny("estop_overtaken", "a newer stop is pending");
            if overtaken() {
                return Err(refuse_overtaken());
            }
            if !observation.stop.latched {
                if self.estopped() {
                    return Err(call.deny(
                        "estopped",
                        "call estop to synchronize the driver's stop before clearing",
                    ));
                }
                let receipt = self.record(ESTOP_CLEAR_TOOL, &call.digest, ReceiptOutcome::Ok);
                return Ok(receipted_read(
                    json!({"estopped":false,"was_estopped":false}),
                    receipt.as_ref(),
                ));
            }
            let frame = command_frame(
                id,
                Command::EstopClear {
                    reason,
                    stop_generation: generation,
                },
            )
            .expect("a clear reason and generation can be serialized");
            let _intent = call.intent()?;
            let dispatch = {
                let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
                (!self.shutting_down.load(Ordering::SeqCst) && !overtaken()).then(|| {
                    self.latch.store(true, Ordering::SeqCst);
                    // The journal checks the same snapshot again when it takes
                    // the clear, so a stop queued behind it wins.
                    let lane = ArmLane::Clear {
                        arrived,
                        stops: self.stops.clone(),
                        seen,
                        generation,
                    };
                    self.journal
                        .submit_arm(id, frame, ESTOP_TIMEOUT, lane, scope, cancel)
                })
            };
            let mut dispatch = dispatch
                .ok_or_else(|| call.check_shutdown().err().unwrap_or_else(refuse_overtaken))?;
            let published = dispatch.published().await;
            let answer = match dispatch.answer().await {
                Ok(value) => Outcome::parse(&value.to_string()).map_err(|error| error.to_string()),
                Err(error) if published => Err(error.to_string()),
                Err(error) => return Err(call.dispatch_failure(error)),
            };
            if overtaken() {
                return Err(refuse_overtaken());
            }
            let acknowledged = answer.as_ref().is_ok_and(|outcome| {
                outcome.outcome == OutcomeKind::Completed
                    && !outcome.stop.latched
                    && outcome.stop.generation == generation
            });
            let answer = answer.and_then(|outcome| {
                if !acknowledged && outcome.outcome == OutcomeKind::Completed {
                    return Err("the driver did not acknowledge the cleared generation".into());
                }
                Ok(outcome)
            });
            let (result, receipted) = call.terminal(id, answer);
            let opened = {
                let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
                if acknowledged && receipted && !overtaken() {
                    self.stops
                        .stop_generation
                        .store(generation, Ordering::SeqCst);
                    self.latch.store(false, Ordering::SeqCst);
                    if overtaken() {
                        self.latch.store(true, Ordering::SeqCst);
                    }
                }
                !overtaken()
            };
            if !opened {
                return Err(refuse_overtaken());
            }
            Ok(result)
        }
        .await;
        answer.unwrap_or_else(|error| error)
    }
}
