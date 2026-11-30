// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use crate::journal::ArmDispatch;

const CLEAR_OBSERVATION_WAIT: Duration = Duration::from_millis(250);
const CLEAR_OBSERVATION_POLL: Duration = Duration::from_millis(5);

const SYNC_STOP_REASON: &str = "synchronize the e-stop before clearing";

struct PendingStop {
    generation: u64,
    dispatch: ArmDispatch,
}

impl ToolHost {
    /// Queue a stop under `latch_io` so a later stop has a newer generation.
    fn queue_driver_stop(
        &self,
        id: u64,
        reason: String,
        observed: u64,
        wait: Duration,
    ) -> PendingStop {
        let generation = self
            .stops
            .stop_generation
            .load(Ordering::SeqCst)
            .max(observed)
            .saturating_add(1);
        self.stops
            .stop_generation
            .fetch_max(generation, Ordering::SeqCst);
        let frame = command_frame(
            id,
            Command::Estop {
                reason,
                stop_generation: Some(generation),
            },
        )
        .expect("an e-stop reason and generation can be serialized");
        let dispatch = self
            .journal
            .submit_arm(id, frame, wait, ArmLane::Stop, Vec::new(), None);
        PendingStop {
            generation,
            dispatch,
        }
    }

    async fn driver_stop_answer(
        &self,
        call: &Call<'_>,
        PendingStop {
            generation,
            mut dispatch,
        }: PendingStop,
    ) -> (Result<Outcome, String>, bool) {
        let intent = dispatch.published().await
            && self
                .record(ESTOP_TOOL, &call.digest, ReceiptOutcome::Intent)
                .is_some();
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
        (answer, intent)
    }

    /// A driver `estop` that waits up to `wait` for the driver's answer.
    pub(in crate::tools) async fn driver_estop(
        &self,
        reason: String,
        wait: Duration,
    ) -> CallToolResult {
        let digest = args_digest(&json!({ "reason": reason }));
        let call = Call {
            progress: None,
            host: self,
            grips: &self.grips,
            name: ESTOP_TOOL,
            digest,
        };
        let id = self.next_call_id();
        let stop = {
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            self.latch.store(true, Ordering::SeqCst);
            let observed = self
                .driver_observation(false)
                .ok()
                .flatten()
                .map_or(0, |(observation, _)| observation.stop.generation);
            let stop = self.queue_driver_stop(id, reason, observed, wait);
            self.stops
                .driver_stops_queued
                .fetch_add(1, Ordering::SeqCst);
            stop
        };
        let (answer, _) = self.driver_stop_answer(&call, stop).await;
        // The operations plane reads `estopped` to know the daemon's latch
        // closed, which `begin_estop` did before this call could wait.
        let extra = JsonObject::from_iter([
            ("estopped".into(), true.into()),
            ("graph_acknowledged".into(), answer.is_ok().into()),
        ]);
        call.terminal_with(id, answer, extra).0
    }

    async fn synchronize_driver_stop(
        &self,
        clear: &Call<'_>,
        seen: u64,
        observed: u64,
    ) -> Result<u64, CallToolResult> {
        let call = Call {
            progress: None,
            host: self,
            grips: &self.grips,
            name: ESTOP_TOOL,
            digest: args_digest(&json!({ "reason": SYNC_STOP_REASON })),
        };
        let stop = {
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            // The daemon is already latched. Keep the clear's original
            // engage fence so a separate stop still overtakes it.
            (!self.stops.overtake(seen, observed)).then(|| {
                self.queue_driver_stop(
                    self.next_call_id(),
                    SYNC_STOP_REASON.into(),
                    observed,
                    ESTOP_TIMEOUT,
                )
            })
        }
        .ok_or_else(|| clear.dispatch_failure(JournalError::Overtaken))?;
        let generation = stop.generation;
        let (answer, intent) = self.driver_stop_answer(&call, stop).await;
        let terminal = call.record_terminal(&answer);
        if self.stops.overtake(seen, generation) {
            return Err(clear.dispatch_failure(JournalError::Overtaken));
        }
        if let Err(reason) = answer {
            return Err(clear.deny(
                "estop_sync_failed",
                &format!(
                    "the e-stop stays engaged: could not synchronize the driver stop: {reason}"
                ),
            ));
        }
        if !intent || terminal.is_none() {
            return Err(clear.deny(
                "receipt_failed",
                "the e-stop stays engaged: the synchronization stop could not be receipted",
            ));
        }
        Ok(generation)
    }

    async fn wait_for_latched_generation(
        &self,
        call: &Call<'_>,
        seen: u64,
        generation: u64,
        cancel: Option<&Cancel>,
    ) -> Result<Instant, CallToolResult> {
        tokio::time::timeout(CLEAR_OBSERVATION_WAIT, async {
            loop {
                call.check_cancel(cancel)?;
                if self.stops.overtake(seen, generation) {
                    return Err(call.dispatch_failure(JournalError::Overtaken));
                }
                let (observation, arrived) = call.fresh_driver_observation()?;
                if observation.stop.generation > generation {
                    return Err(call.dispatch_failure(JournalError::Overtaken));
                }
                if observation.stop.generation == generation && observation.stop.latched {
                    return Ok(arrived);
                }
                tokio::time::sleep(CLEAR_OBSERVATION_POLL).await;
            }
        })
        .await
        .unwrap_or_else(|_| {
            call.check_cancel(cancel)?;
            if self.stops.overtake(seen, generation) {
                return Err(call.dispatch_failure(JournalError::Overtaken));
            }
            let (latest, _) = call.fresh_driver_observation()?;
            if latest.stop.generation > generation {
                return Err(call.dispatch_failure(JournalError::Overtaken));
            }
            Err(call.deny(
                "source_stale",
                "no fresh observation of the latched stop generation",
            ))
        })
    }

    pub(in crate::tools) async fn driver_clear(
        &self,
        reason: String,
        digest: String,
        cancel: Option<Cancel>,
    ) -> CallToolResult {
        let call = Call {
            progress: None,
            host: self,
            grips: &self.grips,
            name: ESTOP_CLEAR_TOOL,
            digest,
        };
        let answer: Result<CallToolResult, CallToolResult> = async {
            call.check_shutdown()?;
            let seen = self.stops.engages.load(Ordering::SeqCst);
            let _serial = self.call_lock.lock().await;
            call.check_cancel(cancel.as_ref())?;
            call.check_shutdown()?;
            let (observation, mut arrived) = call.fresh_driver_observation()?;
            let scope = call.scope()?;
            let mut generation = observation.stop.generation;
            let refuse_overtaken = || call.dispatch_failure(JournalError::Overtaken);
            let sent = self.stops.stop_generation.load(Ordering::SeqCst);
            if self.stops.overtake(seen, generation.max(sent)) {
                return Err(refuse_overtaken());
            }
            if generation < sent {
                // The outcome and the observations travel on different topics.
                // A lagging observation cannot tell us that a newer stop won.
                arrived = self
                    .wait_for_latched_generation(&call, seen, sent, cancel.as_ref())
                    .await?;
                generation = sent;
            } else if !observation.stop.latched {
                if !self.estopped() {
                    let receipt = self.record(ESTOP_CLEAR_TOOL, &call.digest, ReceiptOutcome::Ok);
                    return Ok(receipted_read(
                        json!({"estopped":false,"was_estopped":false}),
                        receipt.as_ref(),
                    ));
                }
                call.check_cancel(cancel.as_ref())?;
                generation = self
                    .synchronize_driver_stop(&call, seen, generation)
                    .await?;
                call.check_cancel(cancel.as_ref())?;
                let (latest, fresh_arrival) = call.fresh_driver_observation()?;
                if latest.stop.generation > generation {
                    return Err(refuse_overtaken());
                }
                arrived = fresh_arrival;
            }
            let overtaken = || self.stops.overtake(seen, generation);
            let id = self.next_call_id();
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
