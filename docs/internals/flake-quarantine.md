# Flake quarantine

Known flaky tests in this repository, and the rule for rerunning them. A test is a known
flake when it has failed on code that did not change it, and the failure is tracked until
it is fixed. This file is a list and a policy. It does not skip, ignore or retry any test:
CI runs every test exactly as before.

## Rule: a known flake gets at most one rerun per pull request

- A failure counts as the known flake only when the failing test is listed below and its
  failure message matches that row's symptom. A failure in a listed test with a different
  message is not the known flake.
- When a CI job fails only on listed tests, and every such failure matches its row's
  symptom, rerun the failed jobs once. If the rerun is green, treat the failure as the
  known flake and say so on the pull request, quoting the matching message.
- If a failure does not match its row's symptom, or the rerun fails again, it is a real
  failure. Do not rerun it again. Find the cause.
- A failure on a test that is not listed is not covered by this rule. Find the cause
  before rerunning.
- Never widen a timeout, loosen an assertion or mark a test ignored to get past a flake.
  The fix belongs in the test or the code, tracked with the entry below.

## Quarantine list

Remove an entry when its fix lands on `main` and the test has stayed green through
repeated runs. A row whose symptom says no failure text is recorded matches nothing, so
its failures are real failures until the row records the text.

| test | where | symptom |
|---|---|---|
| `shared_wait_set_multithreaded_executor_replays_identically_detects_divergence_and_edits` | `crates/rmw_cerulion/tests/rmw_replay_mt_xproc_test.rs` (rmw distro lanes, and `Period park (x86_64 Linux, tests)`) | On the rmw distro lanes and on the Period park (x86_64 Linux, tests) lane, now and then, the child `child_mt_rmw_process` panics with `all 8 messages must be processed`, `left: 7`, `right: 8`, and the log shows `replay DIVERGED` for `/out_b` with `outputs reordered across concurrent shared wait-set callbacks (output 3 of 4 recorded, 3 replayed)`. The parent then fails with `mt_shared_ws: status=...`, `expected success=true`. Seen on Galactic, Jazzy, Humble, Foxy and Lyrical runs. |
| `an_idle_wait_set_climbs_the_ladder_and_stops_burning_wakeups` | `crates/rmw_cerulion/tests/rmw_wait_event_test.rs` | On macOS CI the idle wait set fails with `an idle wait set must back off (got 0 backoffs)`, for example `blocks=25 block_backoffs=0`. |
| `a_one_kilohertz_node_with_a_slow_tick_stays_on_its_grid` | `crates/cerulion_core/tests/exact_deadline_grid_latency_test.rs` | Fails on every run while the machine is under CPU contention, on `main` as well. The file runs only in release builds, which PR CI does not run. No failure text is recorded, so no failure matches this row yet. |
| `after_a_slow_step_the_wait_is_the_time_left_not_a_period` | `crates/cerulion_core/tests/exact_deadline_grid_latency_test.rs` | A runner stall or late park wake after a tick pushes wall time past the next grid slot, and the 1 ms poll floor trips the check. The message is `the wait after a 300µs step that fired is 1ms: a whole period or more`. |
| `shared_endpoint_regressions::shared_endpoint_operation_errors_preserve_canonical_and_observer_delivery` | `crates/cerulion_netd/tests/wan_plane_iroh_test/shared_endpoint_regressions.rs` | Now and then the reserved control-plane namespace query does not return the expected refusal. The failure is `assertion failed: plane.query_schema("producer", "/__cerulion", Duration::from_millis(500)).unwrap_err().contains("is in Cerulion's reserved control-plane namespace")`. Seen on Ubuntu and on a macOS merge queue run. A failure in this test's reader or delivery checks is a different symptom. |
| `device_cert_renewal::tests::online_share_grant_auto_renews_inside_half_life_window_and_backs_off_on_error` | `crates/cerulion_cli_engine/src/device_cert_renewal.rs` | On macOS, fails now and then when another test forks while the store lock is held: ``assertion `left == right` failed``, `left: PeerRenewing`, `right: NotDue`. |
| `bootstrap_first_frame_deadline_closes_one_byte_staller_and_frees_permit` | `crates/cerulion_remoted/tests/estop_starvation_test.rs` | On Linux, the close check failed with ``assertion `left == right` failed: every 1-byte staller must close on the short first-frame deadline``, `left: None`, `right: Some([111, 112, 115, 32, 98, 111, 111, 116, 115, 116, 114, 97, 112, 32, 102, 105, 114, 115, 116, 45, 102, 114, 97, 109, 101, 32, 100, 101, 97, 100, 108, 105, 110, 101])`. A separate Linux run panicked while dialing the staller wave that fills the 64 unpaired slots: `aborted by peer: the server refused to accept a new connection`. |
| `a_paused_run_steps_no_node_and_resumes_without_skipping_or_bursting` | `crates/cerulion_core/tests/pause_runtime_iox2_test.rs` | Failed once on macOS when the runner stretched the nominal 400 ms window: `the run clock continues from the frozen value instead of jumping by the pause: it advanced 804113792 ns across a 400 ms window after a 1 s hold`. |
| `publish_on_manager_honors_wait_subscribers_for_late_subscriber` | `crates/cerulion_remoted/src/act_verbs.rs` | A remote publish that waits for a late subscriber failed once in the iroh remoted job. No failure text is recorded, so no failure matches this row yet. |
| `owner_pair::controller::transition::serving_transition_restores_canonical_and_observer_pins_on_the_same_subscribers` | `crates/cerulion_netd/tests/wan_plane_iroh_test/owner_pair_transition.rs` | On a macOS merge queue run, the parent failed with `actual-child fixture failed`, and the child `actual_child_fixture` failed `assert_eq!(desk.daemon.active_demand_count(), 2)` with `left: 0`, `right: 2`. The log shows `outbound reader pin restoration failed` with `error=outbound shared operation deadline expired`, for both the canonical and the observer reader. |

## Adding an entry

Add a row with the test name, its file and the distinctive failure text seen in CI.
Track the fix outside this repository and link it from there, not from this file.
