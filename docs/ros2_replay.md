# Replay a ROS 2 process

`rmw_cerulion` can record what one ROS 2 process consumed, in the order it consumed it, and later replay that process alone against the recording. By default, a full verification replay runs the original process from the beginning, feeds it every message, service request and response and `/clock` tick it got live in the same order, and writes a verdict (`identical`, or the first node, topic and window whose outputs differ although its inputs matched). Use `--edit` to change parameters or topology and record new outputs, or `--resume-at` to compare a rebuilt node from a mid-run point.

This is the debugging loop it is for: a node misbehaved once in a run you cannot reproduce. Record the run, then replay the node by itself, as often as you like, under a debugger or with extra logging. The replay never waits for wall time: on the test probe, 20 s of ROS time replays in about a second, Python start-up included.

## Recording

Record every ROS 2 process a verb starts:

```bash
cerulion ros2 run --record-deliveries ./logs my_pkg my_node --ros-args -p use_sim_time:=true
cerulion ros2 launch --record-deliveries ./logs my_robot bringup.launch.py
```

Each process writes `./logs/<exe>-<pid>.rdl.mcap` (for a Python node, `<exe>` is the script's name). An existing file is never overwritten: process ids repeat across containers, so a second process with the same name and pid writes `<exe>-<pid>.1.rdl.mcap`, and so on. Delivery flags precede the package and executable. With `run`, add `--anchor-every <SEC>` to set the interval for registered state hooks. The same recording is on for any process started with the variable set, whatever launched it:

```bash
CERULION_RMW_DELIVERY_LOG=./logs RMW_IMPLEMENTATION=rmw_cerulion ros2 run my_pkg my_node
```

Topic recording (`cerulion bag record`) can run at the same time. The two record different things: a bag records the frames on topics, a delivery log records what one process took from them, in its order.

## What recording costs

With neither variable set, each rmw call pays one check. While recording, each take copies its payload into the log and each output is hashed byte by byte (64-bit FNV-1a) on the calling thread, so the cost grows with message size. Round trip on one Linux host (ROS 2 Humble, rclcpp ping-pong over `rmw_cerulion` shared memory, 100 Hz, 2,000 samples per size). The not-recording column is the build before recording support, the median of 4 to 7 runs; with recording support built in and off, p10 matches it within 0.4 µs at every size. The recording columns are the median of 2 runs:

| payload | p50 not recording | p50 recording | p99 recording |
|---|---|---|---|
| 64 B | 14 µs | 16 µs | 57 µs |
| 16 KiB | 16 µs | 48 µs | 0.55 ms |
| 64 KiB | 21 µs | 148 µs | 1.2 ms |
| 1 MiB | 166 µs | 3.0 ms | 4.4 ms |

The log also grows by every payload taken. Record a process whose large topics run at a few Hz; a 1 MiB topic at camera rate spends most of a 30 Hz frame on recording. Hashing a sample of each large payload, or a faster hash, and moving the body copy off the calling thread are the planned ways to cut this.

Under `use_sim_time`, rclcpp takes `/clock` on its own thread. While recording, a `/clock` update and another thread's timer check are kept apart, each waiting at most 5 ms for the other (see C1). On the rclcpp test probe, with `/clock` at 2 kHz for 5 s, the recorder waited 2 to 10 times per process, 34 to 394 µs in all. The count and the total are logged when the log closes. Without this wait, 1 of 10 replays of that probe diverged.

## Replaying

A replay runs on a private shared-memory namespace of its own (`cer_resim_<slot>_`, from the 256-slot pool shared with `cerulion bag play --resim`). The replayed process still executes its real publish and service-call paths so every output is serialized and hashed against the recording, but its iceoryx2 topics and services stay inside that private namespace: live `cerulion graph run`, `cerulion node run`, `cerulion ros2 run`, `cerulion ros2 launch`, `cerulion ros2 attach`, `cerulion-netd`, `cerulion-remoted`, `cerulion-vizd`, and `cerulion topic echo` on the same machine never see its frames, service requests, or graph entries, and two concurrent replays claim distinct slots so they do not see each other either.

The private shared-memory namespace isolates rmw traffic only. The replayed process's own I/O outside the rmw still runs: a driver that writes to a serial port, a CAN bus, or a socket sends whatever it computes from the recorded inputs to that device, and replay runs faster than wall time. Verification keeps running after its log is used up until you stop it. Replay a node that touches hardware or external sockets only where those devices are disconnected or safe to drive.

Replay one recorded process, alone, with the same command it was recorded with:

```bash
cerulion ros2 run --replay-deliveries ./logs/my_node-4242.rdl.mcap my_pkg my_node --ros-args -p use_sim_time:=true
```

or set `CERULION_RMW_REPLAY=<log>` in the environment of that one process, however you start it, together with `RMW_IMPLEMENTATION=rmw_cerulion` as in the recording command above: only `rmw_cerulion` reads the variable, so a process started on another rmw ignores it and runs live on that rmw's own network. `cerulion ros2 launch` has no replay flag, because a replay is one process: replay each process a launch recorded with its own `cerulion ros2 run`, passing the arguments the launch gave it. A different command line is refused, and the refusal prints the recorded command line next to this process's. When the replay starts, `<log>.verdict.json` says `running`; the real verdict replaces it once the log is used up, so stop the process after the file no longer says `running` (Ctrl-C). A replay that crashes or is killed leaves `running`, never an earlier replay's verdict; a replay that cannot write the file (a read-only directory, a full disk) or cannot claim a private namespace slot is refused at `rmw_init`. Nothing else needs to run: no talker, no clock, no robot.

## Replay with edits

Use `--edit` to change parameters, add or remove nodes in the same process, or change which subscriptions the process takes from. This example tests a different parameter value and saves the new outputs:

```bash
cerulion ros2 run --replay-deliveries ./logs/my_node-4242.rdl.mcap --edit \
  --input-bag ./companion.mcap --record-out ./edited.mcap \
  my_pkg my_node --ros-args -p gain:=2.0
```

Give the replay flags before the package and executable. `--input-bag` and `--record-out` are optional and require `--edit`. Use `--verify` to select strict verification explicitly; it cannot be combined with `--edit`, and `--edit` cannot be combined with `--resume-at` or `--preroll`. `ros2 launch` accepts recording only. To start the edited process directly, set `RMW_IMPLEMENTATION=rmw_cerulion`, `CERULION_RMW_REPLAY=<log>` and `CERULION_RMW_REPLAY_MODE=edit`. Set `CERULION_RMW_REPLAY_INPUT_BAG` and `CERULION_RMW_REPLAY_RECORD_OUT` for the optional paths. The CLI refuses ambient replay settings that conflict with its flags.

Keep the executable, or Python interpreter and script, the same. The recording format, ROS distribution and rmw build era must match. Rebuilding the process or library is allowed; the report includes the recorded and running library digests. A log marked not replayable is still refused.

Nodes match by fully qualified name. Endpoints match by owning node, kind and resolved name. An ambiguous match is refused. Older logs identify owners by short name, so they cannot distinguish two owners with the same short name unless their declarations disambiguate the endpoint. Each subscription sees its own recorded sequence in order. An early take returns nothing, and deliveries to a removed endpoint are counted and dropped. A client gets a recorded response only for a live request with the matching sequence and body fingerprint. Serialized takes are unsupported.

The companion bag feeds added subscriptions only. It must be finalized and use the current wire header and a compatible schema. Replay aligns frames between shared `/clock` samples by their sequence, source stamp and body. With no shared clock samples, it needs overlapping, monotone source stamps. The bag's MCAP timestamps do not determine delivery order. An added subscription without an accepted source receives no data. A transient local subscription can receive the latest retained sample when it joins.

Edit replay writes `<log>.edit.json` with its status, provenance, deviations, alignment rule and counts of matching, changed, extra and missing outputs per publisher. It does not write a verification verdict. `--record-out` creates a new MCAP file and refuses to replace any existing file. Output frames use the source stamp of the stimulus. Outputs before any stimulus use stamp zero. Runs with the same output sequence and payloads produce the same bag bytes.

Once the timeline ends and the executor returns from its last callback, edit replay drains or drops pending inputs, finalizes the output bag, writes the report and requests normal shutdown. Each `/clock` update gives the executor a turn to check ROS time timers, including the last update. As in verification, a callback that holds a turn for more than 5 s while another executor thread waits trips the watchdog, writes `refused`, and requests shutdown. Under `cerulion ros2 run --edit`, the CLI supervises the child process group, exits `0` when the report finishes with `complete`, exits `1` when the report finishes with `refused` or `capture_failed`, and otherwise returns the child exit code (or `128 + signal`) or fails if shutdown exceeds the 5 s grace period. Check the report for skipped inputs, early shutdown or capture failure before using the bag.

## Replay an edited graph

Use `cerulion ros2 resim` when an unchanged downstream process must consume an edited process's new output. Record the boundary topics in a Cerulion MCAP and record deliveries in each ROS process during the same run. Keep the original deliveries and bag together. Change the parameters in the workspace graph, then run:

```bash
cerulion ros2 resim pipeline --replay-deliveries recording-index.yaml \
  --input-bag inputs.mcap --record-out edited.mcap --schedule rederive
```

The command reads `graphs/pipeline.yaml`. The recording index names the ROS process IDs from that graph. Paths in the index are relative to the index file:

```yaml
version: 1
ros_logs:
  perception: perception.rdl.mcap
  planner: planner.rdl.mcap
```

Each ROS entry must name one installed package executable. A launch file does not identify an individual process. Keep the executable or Python script and the ROS distribution compatible with the recording. Record topic schemas as well as message bytes. Replay refuses ambiguous writers, missing boundary frames, and deliveries that cannot be attributed to a recorded publish.

Choose a schedule explicitly. With `pinned`, a subscriber consumes the edited emission for its original delivery slot. A missing emission leaves that slot empty. Extra emissions go into the output bag. With `rederive`, extra emissions also trigger downstream callbacks. Both modes use one private transport namespace for the graph. Replay grants an epoch's `/clock` deliveries, then `/tf_static` and `/tf`, then data. The executor that took a granted message must finish its callback and enter the same wait set again. Replay refuses a shared clock or TF executor when it cannot establish callback order. It also refuses finite executor waits and guards that a clock callback triggers on another wait set: either can run application timers that RMW cannot identify or order.

The output file must be new. `edited.mcap.edit.json` reports the first difference, changed, missing, extra or reordered outputs, and which downstream deliveries completed. A process exit or a callback that fails to return stops the graph. Read the process and topic in the error before retrying. Use a new output name for each run.

For a graph cut, pass `--resume-at <ROS_SECONDS>`. The coordinator checks each participant's recorded state or observed pre-roll before it releases an edited delivery. The output bag contains only suffix emissions. A process-local `anchor:N` cannot identify a graph cut.

A graph query inside a recorded callback receives that callback's recorded answers, in call order. A new callback without a recorded query answer cannot infer discovery state from the private replay namespace. Replay stops and names the query.

A native participant needs one unthrottled FIFO input trigger, fixed-size schemas, and a rank trace from startup. Use `graph run --record` to retain the input frames, writer identity and each callback's output counts. A callback may publish several times on one port. Replay refuses emissions on multiple ports in the same native callback because the recording does not order them. A native suffix verifies its historical pre-roll before it opens the edited graph.

## Resuming after a code edit

To compare a rebuilt node from a point in a recording, give ROS time in seconds or a zero-based anchor number:

```bash
cerulion ros2 run --record-deliveries ./logs --anchor-every 10 my_pkg my_node
cerulion ros2 run --replay-deliveries ./logs/my_node-4242.rdl.mcap --resume-at 42.5 --preroll 15 my_pkg my_node
cerulion ros2 run --replay-deliveries ./logs/my_node-4242.rdl.mcap --resume-at anchor:2 my_pkg my_node
```

Resume requires a format 2 delivery log. Full replay also reads format 1. Keep the executable name, ROS arguments, ROS distro, bindings era and payload codec the same. The executable and rmw library may be rebuilt or moved. The verdict's `resume` object identifies both builds, the resume mode and the original order key where output comparison opens. An `identical` verdict with this object applies only to that suffix.

**Without state hooks**, the node starts normally. Before pre-roll the rmw serves retained subscription history up to the provisioned depth, parameter and lifecycle requests, recent `/tf`, and the clock ticks those deliveries depend on. It retains ready guards in the same waits so executor wait sets can be rebuilt. The full input stream resumes for the pre-roll (15 seconds by default). The trailing half is the verification window. A match needs at least one comparable published or sent payload; a quiet window cannot establish convergence. Increase `--preroll` if the window is too short for the node's state to settle. A ROS target opens at the wait for the first recorded clock tick at or above that time. An unreadable clock, a target outside the recording or a skipped callback that created an entity or published a state change can prevent resume.

**With state hooks**, the recorder can capture an anchor at a blocking wait when all known executor threads are inside `rmw_wait`. The first eligible wait captures, then the interval defaults to 10 seconds. It uses consumed ROS time when available and elapsed time otherwise. Every node present at the anchor must have saved state for that anchor to be usable. Outstanding service requests disqualify it. A ROS target uses the latest usable anchor before its opening wait; otherwise it uses pre-roll. An explicit anchor needs no `/clock` and refuses if unavailable. Anchor numbers include unusable anchors.

Register after creating the ROS node. Use its fully qualified name. Capture all state needed by future callbacks in portable bytes. Include every field, type and structural count in its shape, including nested types. Timer callbacks report each timer's period and time until its next firing, both in nanoseconds, in a stable order. The rmw lets ready timers drain, checks **all** shapes before invoking any restore, passes each node its saved payload and timer phases, then reads the timers back. A ninth consecutive zero-time wait, a changed shape or a timer that does not match refuses the suffix. Restore and capture callbacks must not spin an executor, send messages or change hook registrations.

- C++17: include [cerulion_ros2_state.hpp](../crates/rmw_cerulion/include/cerulion_ros2_state.hpp). Keep a `cerulion_ros2_state::Registration` alive with the node and destroy it before its context or callbacks go away. Pass a version 1 `StateHooks` table. Capture and timer callbacks return their required count for a null destination, then fill the provided buffer and return the count written. Return a negative count on failure. The restore callback returns true on success. With rclcpp, `timer_phase(timer, phase)` reads a timer for the timer callback. On systems with a separate dynamic loader library, link the application with `-ldl`.
- Python: add the directory containing [cerulion_ros2_state.py](../crates/rmw_cerulion/python/cerulion_ros2_state.py) to your import path. `Registration(node, shape, capture, restore, timers)` takes a callable returning bytes, a callable accepting `(bytes, phases)` and returning success, and an optional callable returning `(period_ns, until_next_ns)` pairs. Use a context manager or call `close()` before destroying the node. For example, `StateShape.of("Counter").field("total", StateShape.of("i64").finish()).finish()` describes one signed 64-bit field.

Both helpers look up the already loaded rmw library. They require no Cerulion link or preload. Registration stays inactive when the process uses Fast DDS or Cyclone DDS without Cerulion.

## The verdict

| `verdict` | meaning |
|---|---|
| `identical` | every compared output matches and the scheduled deliveries were replayed. With a `resume` object, this comparison covers the suffix starting at `open_k`. |
| `warmup_unconverged` | at least one verification segment differed; `resume.warmup.first_mismatch_k` names the earliest one, even if the suffix matched |
| `warmup_unobserved` | no comparable payload was observed in the verification window |
| `diverged` | the `culprit` names the first segment whose inputs matched and whose behaviour differs: `node`, `topic`, `window` (the recorded `rmw_wait` it follows), `delivery` (deliveries the thread had taken by then), `what` (`outputs differ`, or a recorded delivery the replay never took) and `output_index` |
| `input_mismatch` | the replayed process asked for an input in an order the recording does not have (`input_mismatch.what` says which); later differences are inherited, never named as the culprit |
| `log_exhausted_early` | the replay used up a log that did not close cleanly (the recorded process was killed, or the recorder hit a write error) and matched up to there (see "Files") |
| `replay_stopped_early` | the process exited before it was served every recorded window; `takes_not_replayed` counts the recorded deliveries it never took |
| `watchdog` | a callback held the replay for 5 s without progress, waiting on another thread the replay cannot run (see the conditions below), or the last callback never returned to `rmw_wait`; `watchdog.entity` and `node` name it. Another thread of the process that waits in `rmw_wait` reports it, so a process with one executor thread whose callback never returns leaves `running` |
| `refused` | the process is not replayable; `refused` says why and `refused_at` says when: `start` (at `rmw_init` or node creation, before the node ran), `run` (the replay stopped serving when it saw the cause) or `end` (the process ran to the end, and some of its outputs could not be compared) |
| `running` | the replay has started and has not written its verdict yet; a replay that crashed or was killed leaves this |

A divergence is also printed on stderr when the verdict is written, for example:

```
rmw_cerulion replay DIVERGED: process `python3 mixer.py --ros-args -p use_sim_time:=true`, node 'mixer', topic /out: window 79 (after delivery index 30) inputs matched, outputs differ (output 0 of 1 recorded, 1 replayed). Verdict: ./logs/mixer-4242.rdl.mcap.verdict.json
```

Outputs are compared as a 64-bit FNV-1a hash of each payload, one segment at a time: the outputs a thread makes between two rmw events (a wait return or a take). Timer callbacks are invisible to the rmw, so two timers that fire back to back share one segment and the culprit is named down to the segment, not the timer. `/rosout` is recorded but never compared: rcl stamps every log line with the wall clock. Nor are the outputs a thread makes before its first rmw event, while the node is being constructed: they cannot depend on a delivery, and rclpy's construction-time `/parameter_events` message carries a wall-clock stamp because `use_sim_time` takes effect only after it. The verdict counts both (`outputs_excluded`, `outputs_before_first_event`). The message header's wall-clock timestamp is never part of the comparison either.

## When a replay is exact

Replay reproduces the recorded run when all of these hold for the process:

1. **C1** Every thread that runs callbacks is a single-threaded executor thread that calls `rmw_wait`. Several single-threaded executors on several threads are fine: the replay serves their windows and takes in the recorded order and lets one thread run at a time. That includes rclcpp's clock thread, which takes `/clock` on its own executor when `use_sim_time` is set: while recording, a `/clock` update and another thread's timer check are kept apart (each waits at most 5 ms for the other), so the recorded order is one the replay can serve.
2. **C2** No node logic reads the wall or steady clock. Use ROS time (`use_sim_time`, with `/clock` recorded); a wall timer (`create_wall_timer`) or a `time.time_ns()` read can diverge, and when it changes an output the verdict names it; a wall-clock read that changes no output in the recorded span replays as `identical`.
3. **C3** Random numbers are seeded or absent.
4. **C4** No callback blocks on work another thread owns. If one does, the watchdog names it. The watchdog also fires, after 5 s, when the thread of the last recorded callback leaves its executor without calling `rmw_wait` again (for example after `spin_until_future_complete`) and the process stays up while another executor thread still waits; that verdict is `watchdog` although the outputs matched. A callback that blocks forever in a process with one executor thread is not named: the verdict stays `running`.
5. **C5** No input reaches the node outside the rmw: no sockets, devices, files it reads during the run, or shared memory of its own.
6. **C6** Full replay uses the same binaries, parameters and distro. The explicit resume mode above allows a different build and scopes its verdict to a suffix.

The rmw checks what it can and refuses the rest by name. Each refusal reads `ros2 process <command> (nodes <names>): <cause>, not replayable (<detail>)` where a cause applies. At `rmw_init`, before the node runs, a replay refuses:

- a log recorded by a different process: another command line, another `ROS_DISTRO`, or another build of `librmw_cerulion.so` (its file digest is in the log). The refusal names the field.
- a log marked not replayable while it was recorded, under the cause the recording found (the two below).
- `CERULION_RMW_DELIVERY_LOG` and `CERULION_RMW_REPLAY` both set.
- no private replay namespace slot is free (all 256 `cer_resim_` slots are held or cannot be reclaimed), or this process's Cerulion transport was already initialized on another namespace.

While recording, the rmw marks the log not replayable on:

- a multi-threaded executor (cause `MultiThreadedExecutor`). An rclcpp `MultiThreadedExecutor` shows as two threads waiting on one wait set, an rclpy one as takes from a pool thread that never waits. The rclcpp mark needs a second executor thread to reach `rmw_wait`: with callbacks that finish in microseconds, the thread that just ran one takes the executor's wait mutex again first, the second thread never waits, and the recording carries no mark (that run executed as a single thread). Such a log replays.
- a serialized take (cause `serialized take`; `rmw_take_serialized_message`, used by rosbag2's recorder and rclpy's `raw=True` subscriptions): the log records decoded takes only.

During the replay, the rmw refuses:

- a multi-threaded executor the recording did not show: `rmw_wait` fails with the `MultiThreadedExecutor` refusal.
- a node the recording did not create at that point (at `rmw_create_node`).
- a thread outside every executor that publishes (cause `publishing thread outside every executor`): a plain thread that never calls `rmw_wait` is not ordered by the replay, so its outputs cannot be compared. Outputs it makes before any thread waits are construction time; after that, the verdict is `refused`, naming the topic of its first output, and counts them (`outputs_unordered`), including outputs made after the log is used up (the verdict file is rewritten when the process exits). A thread that publishes while constructing a node, after another thread already waits, and never waits itself (a node constructed on the main thread and spun on another thread, under `use_sim_time`) is refused the same way, although its outputs were construction time.

Five graph queries are answered from the recording: `count_publishers`, `count_subscribers`, `service_server_is_available` and the two matched-endpoint counts. Every other graph query (`rmw_get_node_names`, `rmw_get_topic_names_and_types`, the endpoint info queries and the rest) is answered live during a replay, from a graph in which only the replayed process runs. A replayed process neither lists its endpoints for other processes nor reads theirs, so `rmw_get_topic_names_and_types` returns its own topics only; a recording process lists them live. A node whose behaviour depends on those answers does not meet C5. The recorded answers to one query on one name are served in the order the process asked them, across all its threads; the executor threads ask in the recorded order, because the replay runs one callback at a time, but a thread outside every executor that asks while they run can receive an answer another thread was recorded getting.

Service servers and clients are replayed like subscriptions: requests and responses are served from the log, and every response or request the process sends is compared, except one sent before the process's first rmw event, which is construction time like any other output (the stock `add_two_ints_client` sends its one request that way). A client matches a response to its request by the sequence number `rmw_cerulion` mints, per client, counting from 1 at the client's creation, so a replay that sends the recorded requests gets the recorded numbers. Tested on Humble with an rclpy client and server and with the stock `demo_nodes_cpp` `add_two_ints_server` and `add_two_ints_client`, each replayed alone.

## What is never claimed

- That a node is deterministic. A verdict of `identical` proves that this recording replays; a race that did not fire while recording stays hidden.
- That any ROS 2 process replays. Only processes that meet C1 to C6 do; the others are named where the rmw can see them, and otherwise diverge.
- That a process with more than one ROS context replays. The verdict is written at the first `rmw_shutdown`, so a context shut down while another keeps running ends the comparison there.
- That a launch file replays as a whole. Single-process replay consumes its own delivery log. Use `ros2 resim` with individually named graph executables for coupled processes.
- That replay covers `EventsExecutor`, rclcpp intra-process communication or loaned takes. A replay turns loans off (rclcpp then takes by copy, the same message).
- That every distro is runtime-tested. The single-process tests run on ROS 2 Humble with rclpy nodes, the stock `demo_nodes_cpp` executables and rclcpp nodes on ROS time. The graph replay tests run on Humble and Jazzy. Foxy and Lyrical also compile the RMW.
- That two replays write byte-identical verdict files in every field. `guards_not_triggered_live` counts recorded-ready guard conditions with no live trigger when served; the last windows carry the shutdown guards the recording's Ctrl-C triggered, so the count can differ by one between replays of an rclcpp log.

## Files

The log is an MCAP file written by Cerulion's bag writer, with four channels: `rdl/process` (the process header first, then node and entity declarations, subscription metadata, any state anchors, a `not_replayable` mark and the trailer), `rdl/waits`, `rdl/deliveries` (takes with their payload bodies, graph answers) and `rdl/outputs` (output hashes). A cleanly closed log also carries an `rdl/process.json` attachment. Records reach the file a 1 MiB chunk at a time (and at every `rmw_shutdown`), so a process killed with SIGKILL loses at most its last unflushed chunk; a file torn inside a chunk is read up to its last whole record. The cut can fall between any two records, for example between a take and the outputs of its callback. So in the replay of such a log, each thread's last surviving segment is compared only as far as the log goes (its recorded outputs must be the first ones replayed, and the rest are counted as `outputs_past_log_end`), a take past a thread's last recorded take is served as not taken and a graph query past the recorded answers is answered live (both counted as `inputs_past_log_end`). If everything before the cut matched, the verdict is `log_exhausted_early`. The internals (serving units, the token, the oracle) are in `docs/internals/rmw.md`, section "Delivery log and replay gate".
