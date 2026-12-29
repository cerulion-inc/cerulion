// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use crate::journal::DriverStop;

/// How often an already-open clear decodes a replaced observation before it
/// gives up.
const DECODE_ATTEMPTS: usize = 8;

/// Why an already-open clear was not committed.
enum Uncommitted {
    Overtaken,
    Stale,
    Cancelled,
    LocalOnly(String),
    Replaced,
}

impl ToolHost {
    pub(in crate::tools) async fn driver_estop(
        &self,
        reason: String,
        remote_gen: Option<crate::caller::EstopGeneration>,
    ) -> CallToolResult {
        let digest = args_digest(&json!({ "reason": reason }));
        let call = Call {
            host: self,
            name: ESTOP_TOOL,
            digest,
        };
        let id = self.next_call_id();
        // Decoded here so that no observation is decoded under `latch_io`.
        let earlier = self.journal.decode_driver_stop();
        let queued = {
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            if let Some(generation) = remote_gen {
                let state = self
                    .remote_gen
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                if state.epoch == generation.epoch && generation.seq <= state.cleared_through_seq {
                    // `admit_estop` already bumped `engages`; balance
                    // `driver_stops_queued` so later clears are not overtaken
                    // forever by this skipped frame.
                    self.stops
                        .driver_stops_queued
                        .fetch_add(1, Ordering::SeqCst);
                    drop(state);
                    None
                } else {
                    drop(state);
                    Some(())
                }
            } else {
                Some(())
            }
            .map(|()| {
                self.require_local_clear_if_unreadable();
                self.latch.store(true, Ordering::SeqCst);
                let observed = match self.journal.driver_stop(false) {
                    Ok(DriverStop::Decoded(stop, _)) => Some(stop),
                    Ok(DriverStop::Undecoded) => earlier,
                    _ => None,
                }
                .map_or(0, |stop| stop.generation);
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
                let dispatch = self.journal.submit_arm(
                    id,
                    frame,
                    ESTOP_TIMEOUT,
                    ArmLane::Stop,
                    Vec::new(),
                    None,
                );
                self.stops
                    .driver_stops_queued
                    .fetch_add(1, Ordering::SeqCst);
                (dispatch, generation)
            })
        };
        let Some((mut dispatch, generation)) = queued else {
            return self.superseded_estop_refusal(&call.digest);
        };
        if dispatch.published().await {
            self.record(ESTOP_TOOL, &call.digest, ReceiptOutcome::Intent);
        }
        let answer = dispatch
            .answer()
            .await
            .map_err(|error| error.to_string())
            .and_then(|value| Outcome::parse(&value).map_err(|error| error.to_string()));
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
        // closed, which `admit_estop` did before this call could wait.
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
        seen: Option<u64>,
    ) -> CallToolResult {
        let call = Call {
            host: self,
            name: ESTOP_CLEAR_TOOL,
            digest,
        };
        let answer: Result<CallToolResult, CallToolResult> = async {
            let seen = seen.unwrap_or_else(|| self.stops.engages.load(Ordering::SeqCst));
            let _serial = self.call_lock.lock().await;
            let remote_gen = crate::caller::estop_gen();
            let remote_clear = remote_call_in_scope();
            let answered = if remote_clear {
                0
            } else {
                self.needs_local_clear.load(Ordering::SeqCst)
            };
            call.check_cancel(cancel.as_ref())?;
            let held = || remote_clear && self.needs_local_clear.load(Ordering::SeqCst) != 0;
            let refuse_overtaken = || {
                let message = if held() {
                    ESTOP_HELD_MESSAGE
                } else {
                    "a newer stop is pending"
                };
                call.deny("estop_overtaken", message)
            };
            let gen_overtaken_locked = |state: &RemoteEstopEpoch| {
                remote_gen.is_some_and(|generation| {
                    state.epoch == generation.epoch && state.max_engage_seq > generation.seq
                })
            };
            let early_overtaken = || {
                let state = self
                    .remote_gen
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                self.stops.engages.load(Ordering::SeqCst) != seen
                    || held()
                    || gen_overtaken_locked(&state)
            };
            if early_overtaken() {
                return Err(refuse_overtaken());
            }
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
            let overtaken_locked = |state: &RemoteEstopEpoch| {
                self.stops.overtake(seen, generation) || held() || gen_overtaken_locked(state)
            };
            let overtaken = || {
                let state = self
                    .remote_gen
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                overtaken_locked(&state)
            };
            let commit_gen_locked = |state: &mut RemoteEstopEpoch| {
                if let Some(generation) = remote_gen {
                    if state.epoch != generation.epoch {
                        *state = RemoteEstopEpoch {
                            epoch: generation.epoch,
                            max_engage_seq: 0,
                            cleared_through_seq: generation.seq,
                        };
                    } else {
                        state.cleared_through_seq = state.cleared_through_seq.max(generation.seq);
                    }
                }
            };
            let reset_hold_if_answered = || {
                if answered != 0 {
                    let _ = self.needs_local_clear.compare_exchange(
                        answered,
                        0,
                        Ordering::SeqCst,
                        Ordering::SeqCst,
                    );
                }
            };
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
                // The intent is durable before the clear advances the
                // generation or resets the hold. The outcome is recorded
                // after that decision, so a refused clear is never `ok`.
                let intent = self
                    .record(ESTOP_CLEAR_TOOL, &call.digest, ReceiptOutcome::Intent)
                    .ok_or_else(|| {
                        refusal(
                            "receipt_failed",
                            "the clear was not applied: its receipt could not be written",
                            None,
                            Value::Null,
                        )
                    })?;
                // The observation may have aged or changed while the intent
                // was written. Remote admission is rechecked here, outside
                // `latch_io`, and so is the decoding. Inside it only the
                // decoded stop state of the newest frame is read.
                let remote = crate::caller::remote().is_some();
                if remote {
                    self.journal
                        .remote_sample(DRIVER_OBSERVATION)
                        .map_err(|reason| call.deny("local_only", &reason))?;
                }
                let mut attempts = 0;
                let committed = loop {
                    self.journal.decode_driver_stop();
                    attempts += 1;
                    let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
                    let latest = match self.journal.driver_stop(remote) {
                        Ok(DriverStop::Decoded(stop, arrived)) if arrived.elapsed() < FRESH => {
                            Ok(stop)
                        }
                        Ok(DriverStop::Undecoded) if attempts < DECODE_ATTEMPTS => {
                            Err(Uncommitted::Replaced)
                        }
                        Ok(_) => Err(Uncommitted::Stale),
                        Err(reason) => Err(Uncommitted::LocalOnly(reason)),
                    };
                    let mut state = self
                        .remote_gen
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner);
                    let decided = if overtaken_locked(&state) || self.estopped() {
                        Err(Uncommitted::Overtaken)
                    } else if cancel.as_ref().is_some_and(Cancel::is_cancelled) {
                        Err(Uncommitted::Cancelled)
                    } else {
                        latest.and_then(|latest| {
                            if latest.latched || latest.generation != generation {
                                return Err(Uncommitted::Overtaken);
                            }
                            commit_gen_locked(&mut state);
                            Ok(())
                        })
                    };
                    if !matches!(decided, Err(Uncommitted::Replaced)) {
                        break decided;
                    }
                };
                committed.map_err(|why| match why {
                    Uncommitted::Overtaken => refuse_overtaken(),
                    Uncommitted::Stale | Uncommitted::Replaced => {
                        call.dispatch_failure(JournalError::SourceStale)
                    }
                    Uncommitted::Cancelled => call.dispatch_failure(JournalError::Cancelled),
                    Uncommitted::LocalOnly(reason) => call.deny("local_only", &reason),
                })?;
                reset_hold_if_answered();
                // The clear has taken effect, so a failed `ok` is only logged.
                let receipt = self.record(ESTOP_CLEAR_TOOL, &call.digest, ReceiptOutcome::Ok);
                return Ok(receipted_read(
                    json!({"estopped":false,"was_estopped":false}),
                    Some(receipt.as_ref().unwrap_or(&intent)),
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
                (!overtaken()).then(|| {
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
            let mut dispatch = dispatch.ok_or_else(refuse_overtaken)?;
            let published = dispatch.published().await;
            let answer = match dispatch.answer().await {
                Ok(raw) => Outcome::parse(&raw).map_err(|error| error.to_string()),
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
            let (result, receipted) = call.terminal_with_fn(id, answer, |receipted| {
                JsonObject::from_iter([("estopped".into(), (!(acknowledged && receipted)).into())])
            });
            let (opened, committed) = {
                let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
                let mut state = self
                    .remote_gen
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                if overtaken_locked(&state) {
                    (false, false)
                } else if acknowledged && receipted {
                    self.stops
                        .stop_generation
                        .store(generation, Ordering::SeqCst);
                    self.latch.store(false, Ordering::SeqCst);
                    // Re-read `engages` and `needs_local_clear` after opening
                    // the latch, since both are updated lock-free by
                    // `admit_estop`.
                    if overtaken_locked(&state) {
                        self.latch.store(true, Ordering::SeqCst);
                        (false, false)
                    } else {
                        commit_gen_locked(&mut state);
                        (true, true)
                    }
                } else {
                    (true, false)
                }
            };
            if !opened {
                return Err(refuse_overtaken());
            }
            if committed {
                reset_hold_if_answered();
            }
            Ok(result)
        }
        .await;
        answer.unwrap_or_else(|error| error)
    }
}
