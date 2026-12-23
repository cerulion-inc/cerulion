# Flake quarantine

Known flaky tests in this repository, and the rule for rerunning them. A test is a known
flake when it has failed on code that did not change it, and the failure is tracked until
it is fixed. This file is a list and a policy. It does not skip, ignore or retry any test:
CI runs every test exactly as before.

## Rule: a known flake gets at most one rerun per pull request

- When a CI job fails only on a test listed below, rerun the failed jobs once. If the
  rerun is green, treat the failure as the known flake and say so on the pull request.
- If the rerun fails again on the same test, stop rerunning. Treat it as a real failure
  until someone shows otherwise.
- A failure on a test that is not listed is not covered by this rule. Find the cause
  before rerunning.
- Never widen a timeout, loosen an assertion or mark a test ignored to get past a flake.
  The fix belongs in the test or the code, tracked with the entry below.

## Quarantine list

Remove an entry when its fix lands on `main` and the test has stayed green through
repeated runs.

| test | where | symptom |
|---|---|---|
| `shared_wait_set_multithreaded_executor_replays_identically_detects_divergence_and_edits` | `crates/rmw_cerulion/tests/rmw_replay_mt_xproc_test.rs` | On the rmw distro lanes, now and then, the replay processes 7 of 8 messages and reports `/out_b` diverged (output 3 of 4 recorded, 3 replayed). Seen on Galactic, Jazzy, Humble, Foxy and Lyrical runs. |
| `an_idle_wait_set_climbs_the_ladder_and_stops_burning_wakeups` | `crates/rmw_cerulion/tests/rmw_wait_event_test.rs` | On macOS CI an idle wait set reports blocks with no backoffs (for example `blocks=25 block_backoffs=0`), where a local run climbs the ladder. |
| `a_one_kilohertz_node_with_a_slow_tick_stays_on_its_grid` | `crates/cerulion_core/tests/exact_deadline_grid_latency_test.rs` | Fails on every run while the machine is under CPU contention, on `main` as well. |
| `after_a_slow_step_the_wait_is_the_time_left_not_a_period` | `crates/cerulion_core/tests/exact_deadline_grid_latency_test.rs` | A runner stall or late park wake after a tick pushes wall time past the next grid slot, and the 1 ms poll floor trips `wait < PERIOD`. |
| `shared_endpoint_regressions::shared_endpoint_operation_errors_preserve_canonical_and_observer_delivery` | `crates/cerulion_netd/tests/wan_plane_iroh_test/shared_endpoint_regressions.rs` | Now and then the reserved control-plane namespace query does not return the expected refusal text within its 500 ms deadline. Seen on Ubuntu and on a macOS merge queue run. |
| `device_cert_renewal::tests::online_share_grant_auto_renews_inside_half_life_window_and_backs_off_on_error` | `crates/cerulion_cli_engine/src/device_cert_renewal.rs` | On macOS, fails now and then with `PeerRenewing` when another test forks while the store lock is held. |
| `bootstrap_first_frame_deadline_closes_one_byte_staller_and_frees_permit` and `stalled_refused_and_skeleton_connections_share_the_unpaired_cap` | `crates/cerulion_remoted/tests/estop_starvation_test.rs` | A robot refuses a connection while the test fills all 64 unpaired slots, because concurrent loopback dials pass the per-source pending limit. |
| `a_clock_that_follows_the_wall_excludes_the_paused_time` | `crates/cerulion_core/tests/pause_runtime_iox2_test.rs` | The clock check failed once on a macOS runner. |
| `a_repeatable_publish_still_waits_for_a_late_subscriber_and_stamps_its_send` | `crates/cerulion_remoted/src/act_verbs.rs` | A remote publish that waits for a late subscriber fails now and then. |
| `owner_pair::controller::transition::serving_transition_restores_canonical_and_observer_pins_on_the_same_subscribers` | `crates/cerulion_netd/tests/wan_plane_iroh_test/owner_pair_transition.rs` | On a macOS merge queue run, restoring the outbound reader pins failed with `outbound shared operation deadline expired`, for both the canonical and the observer reader. |

## Adding an entry

Add a row with the test name, its file and the symptom seen in CI. Track the fix outside
this repository and link it from there, not from this file.
