# Robot Context Protocol (`cerulion-rcpd`)

Experimental: `cerulion-rcpd` is not in any release; build it from source. The simulated robot of
[Try it in simulation](#try-it-in-simulation) needs no source build when `cerulion` comes from a release package,
which installs the harness beside it; the release's `cerulion` runs it from there.

`cerulion-rcpd` is an MCP server that lets an agent read the live state of a
robot running Cerulion and call the tools its manifest declares. It identifies
itself as `cerulion-rcp`. Every tool call is written to a hash-chained receipt
log, a mutating call before it reaches the robot. Every call that passes the
checks is published into the graph as a frame on a topic, so a recorded run
holds every call that reached the robot; refused calls are in the receipt log
only.
[`examples/aspire_arm`](../examples/aspire_arm/README.md) is a simulated arm an
agent drives this way, with a recording that replays with no agent. Its demo
script expects an [ASPIRE](https://github.com/NVlabs/ASPIRE) embodiment that is
not yet published; the plant and the replay run from this repository alone.

Runs started with `--local`, `--network off` or `CERULION_NETWORK=off` keep their graph, state and tool journal local. Remote requests are refused before reaching those topics; configured external eye requests also respect this scope. Cached private state stays local after its producer exits. Remote graph topic diagnostics require an eligible live producer; local observations retain history. Local tool calls remain available. Emergency-stop operations remain available independently of network scope.

## Try it in simulation

The README's [harness trial](../README.md#try-the-harness) runs this simulated robot by commands, and its [quickstart](../README.md#quickstart) runs it from one coding-agent prompt.

`cerulion rcp --sim` serves the tools of the [Cerulion harness](harness.md) with a simulated robot on your
machine, to any MCP client. It needs no robot, and with a release package no source build: every release package
installs the harness folder beside `cerulion`, which finds it there with no clone and no setting. A `cerulion` installed with `cargo install` has no harness beside it: clone this repository at the tag of its version (`git clone --depth 1 --branch v<version> https://github.com/cerulion-inc/cerulion`, with the version `cerulion --version` prints) and set `CERULION_HARNESS_DIR` to the clone's `harness/` folder, or, for one installed from a checkout (`cargo install --path`), to that checkout's `harness/`. Sign in once, start it,
and add it to your client:

```bash
cerulion login                                   # once, on this machine
cerulion rcp --sim --http 127.0.0.1:8765         # leave it running
claude mcp add --transport http cerulion-sim http://127.0.0.1:8765/mcp
```

Then ask your model for a task, for example "With cerulion-sim, put the bowl on the plate." Each MCP connection gets its own
episode of the simulated robot. Without `--http` the server speaks MCP over stdio, the way `cerulion rcp <robot>`
does. `--task NAME` sets the robot up for another task: `bowl-on-plate` (the default), `open-drawer` or
`soup-in-basket`. The first run installs the simulator and the benchmark scenes once, which takes minutes, with
its progress on stderr.

`cerulion rcp bench --model YOUR_MODEL` reruns a start state twice against your own model endpoint, once with
the harness and once without, and prints the benchmark's verdict for each: one of the published benchmark with
`--cell`, otherwise one the harness was developed on. `cerulion rcp bench --verify` checks every file of the
harness's measured code against the provenance ledger that ties it to the code the benchmark measured. See
[the harness guide](harness.md) for both, and `docs/user-api.md` for every flag.

Experimental: in this release the harness's tools drive a simulated robot only.

## Run a sim workspace (RCP 2, experimental)

Under `CERULION_RCP=2`, `cerulion rcp --sim --workspace <dir>` starts a simulated robot workspace and serves MCP from `cerulion-rcpd` in one command:

```bash
CERULION_RCP=2 cerulion rcp --sim --workspace examples/rcp_so101
CERULION_RCP=2 CERULION_RCP_TOKEN=... cerulion rcp --sim --workspace examples/rcp_so101 --http 127.0.0.1:8765
```

`CERULION_RCP` is read once at launch: unset or `1` selects RCP 1 (the default), `2` selects RCP 2, and any other value (empty included) refuses with one line naming the allowed values. Under RCP 1, `cerulion rcp --sim` keeps starting the harness and `--workspace` refuses with one line naming `CERULION_RCP=2`. Under RCP 2, `cerulion rcp --sim` without `--workspace` refuses instead of starting the RCP 1 harness.

The launcher requires `<dir>/rcp.yaml`, reads only its `graph:` key (`graphs/<name>.yaml`, leaving all other manifest checks to `cerulion-rcpd`), and supervises two child processes by PID:

1. `cerulion graph run <name> --local --record` with working directory `<dir>`, `CERULION_RCP=2`, stdin connected to null, and both stdout and stderr routed to stderr so stdout carries only MCP messages. `--local` keeps the simulated graph on this machine (no network gateway or `cerulion-netd`); local MCP reads over stdio and loopback `--http` stay available.
2. Once the graph's run manifest (`run.json`) reports bring-up complete (bounded 60 s wait; on timeout the launcher stops the graph and exits 1 naming the wait), `cerulion-rcpd --manifest <dir>/rcp.yaml` (plus `--http ADDR` when given, keeping `cerulion-rcpd`'s `CERULION_RCP_TOKEN` requirement), with working directory `<dir>`, inherited stdio and `CERULION_RCP=2`.

`cerulion-rcpd` is located from `CERULION_RCPD_BIN` when set (a relative override is anchored to the caller's working directory before spawning), otherwise beside the `cerulion` binary. Build it from source with `cargo build -p cerulion_rcpd`.

When `cerulion-rcpd` exits, or on `SIGINT`/`SIGTERM`, the CLI stops the graph child gracefully (`SIGINT`, waiting for worker drain and recording finalization before `SIGKILL` to its process group), and exits with `cerulion-rcpd`'s exit code unless `cerulion-rcpd` exited 0 and the graph stopped non-zero or was killed, in which case it prints one line and exits 1. The recorder and the worker processes of the graph run in process groups of their own, so if the graph has to be killed they can keep running; stop them by their process ids. If the graph child exits first, the CLI stops `cerulion-rcpd` and exits non-zero with one line.

## Run it

```bash
cerulion-rcpd --manifest rcp.yaml            # stdio (the default)
cerulion-rcpd --manifest rcp.yaml --stdio
CERULION_RCP_TOKEN=... cerulion-rcpd --manifest rcp.yaml --http   # 127.0.0.1:7801
CERULION_RCP_TOKEN=... cerulion-rcpd --manifest rcp.yaml --http 127.0.0.1:7900
cerulion-rcpd --manifest rcp.yaml --receipts /var/log/rcp/receipts.jsonl
cerulion-rcpd --verify-receipts /var/log/rcp/receipts.jsonl   # 0: chain intact, 1: missing, empty or broken
cerulion-rcpd --verify-bag run.mcap --manifest rcp.yaml       # 0: every Jev answer has its receipt
cerulion-rcpd jev status --manifest rcp.yaml                  # also: jev on, jev off
```

`--receipts` defaults to `.cerulion/rcp/receipts.jsonl` beside the manifest.
One daemon owns a receipt log at a time: a second daemon pointed at the same
log refuses to start.

In stdio mode stdout carries only the MCP stream; every log line goes to
stderr (`RUST_LOG` sets the level, default `info`).

Streamable HTTP is served at `/mcp`. Every request must carry
`Authorization: Bearer <token>` matching `CERULION_RCP_TOKEN`, or it is
answered `401`. Without the variable `--http` refuses to start. The default
address is loopback; binding any other address logs a warning, and only
`localhost`, `127.0.0.1` and `::1` are accepted as the `Host` header. A
request may carry `x-cerulion-caller: <caller>` (1 to 200 characters from
`[A-Za-z0-9:._@/-]`); a tool call it carries is receipted under that caller
instead of `rcp-agent`, and a repeated or malformed value fails the call.

## RCP version switch

`CERULION_RCP` selects which protocol behaviour `cerulion-rcpd` serves, read
once at launch:

- unset or `1` selects RCP 1, the default;
- `2` selects RCP 2, which is experimental and incomplete;
- any other value, including the empty string, refuses to start with one
  stderr line naming the allowed values and the given value, and exits with
  status 2 before opening the manifest, the transport or the receipt lock.

At launch `cerulion-rcpd` logs the resolved RCP number at `info` level
(`rcp = 1` or `rcp = 2`) and reports it in the MCP `initialize` result under
`capabilities.experimental["cerulion.rcp"]` as `{"number": 1}` or
`{"number": 2}`.

Under RCP 2, `cerulion-rcpd` starts stopped on every start: after taking
`<receipts>.lock`, it creates `<receipts>.estop` when absent (holding the
fixed note `rcp 2 start`, not a reason) and leaves an existing file untouched.
Calling `estop_clear` under `limits.estop_clear: agent` opens only the
in-memory latch and never deletes `<receipts>.estop`, so every restart and any
later RCP 1 launch on the same receipt log starts with the e-stop engaged. Deleting `<receipts>.estop`
clears only RCP 1 and never releases RCP 2. Under RCP 2,
`limits.estop_clear: operator` refuses to start with one stderr line and exit
status 2 before opening the transport or the receipt lock (operator mode needs
the Operator clear verb, which is not built yet; `limits.estop_clear: agent`
works). Under RCP 1, behaviour is unchanged.

## The manifest

```yaml
robot: go2              # optional
graph: graphs/go2.yaml  # optional, relative to this file
journal:                # optional; these are the defaults
  calls_topic: /rcp/calls
  results_topic: /rcp/results
state:                  # optional
  - name: arm
    topic: /arm/state
limits:                 # optional; these are the defaults
  estop_clear: agent    # agent | operator
  irreversible: allow   # allow | refuse
tools:                  # optional
  - name: arm.step
    description: Advance the arm one control period toward a joint target.
    safety_class: reversible    # read | reversible | irreversible
    timeout_ms: 2000            # optional, 1..=60000, default 2000
    input_schema:
      type: object
      properties:
        q_target: { type: array, items: { type: number }, minItems: 6, maxItems: 6 }
        gripper: { type: number, minimum: 0, maximum: 1 }
      required: [q_target, gripper]
```

`robot` names the robot in every document. Without it the graph's `prefix`
is used, and without a graph the host name. `graph` is the graph YAML whose
nodes `robot://graph` lists. Unknown keys are refused.

`input_schema` takes a subset of JSON Schema: an object root with
`properties`, `required` and `additionalProperties` (default `false`), and
properties of type `number` or `integer` (`minimum`, `maximum`), `string`
(`maxLength`), `boolean`, or an `array` of one of those (`minItems`,
`maxItems`); any of them may carry a `description`. A keyword outside that
list, or one used on a type it does not apply to, is refused when the manifest
loads, so a schema never states a constraint the daemon skips. An `integer` is
any number without a fractional part. Tool and state names are 1 to 128
characters from `[A-Za-z0-9_.-]`, and the calls, results and state topics must
all differ.

`limits` holds two switches:

| Key | Values | Effect |
|---|---|---|
| `estop_clear` | `agent` (default), `operator` | `agent`: the built-in `estop_clear` tool is listed and clears the e-stop. `operator`: under RCP 1, `estop_clear` is not listed, a call to it is refused (`estop_clear_disabled`), and only deleting the latch file and restarting the daemon clears the e-stop; under RCP 2, `operator` refuses to start (see [RCP version switch](#rcp-version-switch)). |
| `irreversible` | `allow` (default), `refuse` | `allow`: a tool whose `safety_class` is `irreversible` is served. `refuse`: the manifest fails to load, naming the first such tool, and the daemon exits with status 1. |

## Safety classes

| `safety_class` | Intent receipt | While e-stopped | `tools/list` annotations |
|---|---|---|---|
| `read` | no | runs | `readOnlyHint: true`, `destructiveHint: false` |
| `reversible` | yes | refused | `readOnlyHint: false`, `destructiveHint: false` |
| `irreversible` | yes | refused | `readOnlyHint: false`, `destructiveHint: true` |

Every manifest tool also carries `openWorldHint: false`, and its listed
description ends with `(safety class: <class>)`. Every result of a manifest
tool call after the name lookup, success or refusal, carries
`"safety_class"`. `estop` and `estop_clear` are listed with
`idempotentHint: true` and `openWorldHint: false`; `estop_clear` also
carries `destructiveHint: true`. Receipt lines
record the tool name as `verb`; the class of a verb is the one its manifest
declares.

## Tools

`tools/list` returns the manifest's tools in the order the manifest declares
them, then the built-in `estop`, then, under `limits.estop_clear: agent`, the
built-in `estop_clear`. RCP 2 may add [the Body tool](#the-body-rcp-2-experimental)
and [the discovery tools](#body-discovery-experimental).
Manifest calls run these steps in order:

1. A name the manifest does not declare is refused (`not_in_manifest`) and
   receipted `denied`. A name outside the tool name rule (1 to 128
   characters from `[A-Za-z0-9_.-]`) is receipted under the verb
   `<invalid-tool-name>`.
2. The arguments are checked against `input_schema` (`invalid_args`,
   receipted `error:invalid_args`); the error message names the argument
   that failed, in double quotes.
3. A call whose frame would exceed 63 KiB is refused (`args_too_large`).
4. While the e-stop is engaged a `reversible` or `irreversible` tool is
   refused (`estopped`) and receipted `denied`; the message says how the
   latch clears: with `estop_clear` under `limits.estop_clear: agent`, by an
   operator under `operator`, where it does not name `estop_clear`. `read`
   tools skip this step.
5. A `reversible` or `irreversible` tool appends an `intent` receipt and
   syncs it to disk.
6. The call is published on `journal.calls_topic` as one `std_msgs/String`
   frame, `{"call_id": N, "tool": "...", "args": {...}}`, and the daemon waits
   up to `timeout_ms` for a frame on `journal.results_topic` whose JSON carries
   the same `call_id`. Every frame on the results topic is read in order;
   frames that answer no pending call are dropped. On `timeout` the error
   carries `"may_have_executed": true`: the call was published and the graph
   may still act on it.
7. An `ok` or `error:<class>` receipt closes the call.

A successful call returns one text block,
`{"call_id": N, "receipt": {"seq", "hash", "prev"}, "result": <the graph's answer>, "safety_class": "..."}`.
`N` is an integer below 2^53, so a JSON number holds it exactly.
A refused call returns `isError: true` with
`{"error": {"code", "message"}, "receipt": ...}`. Calls other than `estop`
are handled one at a time, in the order they arrive.

## E-stop

With an RCP 2 arm driver, see [Arm driver tools](#arm-driver-tools) for
the startup latch, stop generations and acknowledgement rules.

`estop` takes an optional `reason` (cut to 200 characters). It closes the
latch before anything else, without waiting for a call in flight; publishes
its own frame, `{"call_id": N, "tool": "estop", "args": {"reason": ...}}`,
ahead of anything queued; and returns `estopped: true`, `graph_acknowledged`
saying whether the graph answered, `call_id` (its frame's), `receipt` (its
`intent` receipt, `{"seq", "hash", "prev"}`, `null` when it could not be
written) and `result` (the graph's answer, `null` when none came). Its
`intent` receipt is closed by `ok` when the graph answered, otherwise by
`error:graph_unacknowledged`. Its description in `tools/list` names
`estop_clear` under `limits.estop_clear: agent`; under `operator` it says an
operator clears the latch and does not name `estop_clear`. While the latch is
closed, `reversible` and `irreversible` calls are refused, including one
already accepted but not yet published. A `reversible` or `irreversible`
call whose MCP request is cancelled before it is published is never
published. The latch is also written to `<receipts>.estop`, a file holding
the `reason` of the `estop` that wrote it (cut to 200 characters), then a
newline (under RCP 2, the start file holds a fixed note, not a reason; see
[RCP version switch](#rcp-version-switch)), and a daemon that starts and finds
that file starts with the latch closed (so does one that cannot tell whether
the file exists).

`estop_clear` takes the same optional `reason` (at most 200 characters; any
other argument is refused as `invalid_args`, receipted
`error:invalid_args`). It waits behind a call in flight, then:

1. refuses with `estop_overtaken`, receipted `error:estop_overtaken` with
   nothing changed, when an `estop` was called after the clear was
   requested (the refusal carries `estopped`, the state of the latch);
   otherwise appends an `intent` receipt and syncs it to disk;
2. under RCP 1, deletes `<receipts>.estop` and opens the latch (a file that
   cannot be deleted leaves the latch closed and returns `clear_failed`,
   receipted `error:clear_failed`); under RCP 2, opens only the in-memory
   latch without deleting `<receipts>.estop` (see
   [RCP version switch](#rcp-version-switch));
3. when the latch was closed, publishes
   `{"call_id": N, "tool": "estop_clear", "args": {"reason": ...}}` on the
   calls topic, latch-gated like a motion call, and waits up to 2 s for the
   graph's answer; when it was open, publishes nothing;
4. appends `ok`; `error:graph_unacknowledged` when no answer came; or
   `error:estop_overtaken` when an `estop` closed the latch after step 2 and
   before the frame was published, which returns the `estop_overtaken` error
   (carrying `estopped`, the state of the latch) and leaves the `estop` frame
   as the graph's last.

It returns `estopped` (the latch after the clear), `was_estopped`,
`graph_acknowledged`, `receipt` (its `intent` receipt) and, when it
published its frame, that frame's `call_id` and the graph's answer as
`result` (both `null` when it published nothing); the latch stays open
whether or not the graph answered. A later `estop` closes the latch and writes
the file again.
`estop` closes the latch, then, inside a lock, closes it again, writes the
file and its `intent` receipt, and queues its frame ahead of everything else,
so a clear that follows it publishes after that frame; `estop_clear` writes
its `intent`, deletes the file (under RCP 1) and opens the latch inside the
same lock. The receipt log therefore
orders engages and clears as they took effect. An `estop` that lands while
a clear holds that lock closes the latch at once and publishes its frame
after the clear's receipt write. When `estop` cannot write the latch file or
its `intent` receipt, it logs the error after its frame is queued and the
lock is released, so writing that error line does not hold the frame. A
receipt `estop_clear` cannot write is logged after it releases the lock,
so that line does not hold an `estop` waiting for the lock. The error line
for a receipt that could not be written, from any tool call or eye answer,
is also written after the receipt log's lock is released; an `estop` takes
that lock before it queues its frame.

A latch-gated call (a motion call or `estop_clear`) whose MCP request was
already cancelled when the journal takes it from its queue is dropped, not
published. A
cancelled `estop_clear` that already opened the latch leaves it open without
an `estop_clear` frame on the calls topic.
Under RCP 1, deleting the file and restarting the daemon clears the e-stop
under either `limits.estop_clear` value (under RCP 2 it never releases the
latch; see [RCP version switch](#rcp-version-switch)).

## Receipts

Each receipt line records `seq`, `timestamp_ns`, `caller`, `verb`, the
SHA-256 of the canonical arguments, the `outcome`, `prev_hash` and
`entry_hash`. Changing, inserting, removing or reordering a line breaks the
chain, and so does cutting lines from the head or deleting a rotated file
between others; `--verify-receipts` reports each, reading the rotated files
(`<receipts>.1`, `.2`, ...) too. Lines cut from the END of the newest
file leave a shorter valid chain; compare the last hash it prints with a copy
kept elsewhere to detect that. The log rotates at 8 MiB and keeps four
rotated files.

The graph consumes the calls topic as an external input, so
`cerulion graph run --record` records every call, and
`cerulion bag play --resim all --verify` re-injects them and compares the
graph's answers with the recorded ones byte for byte.

## Resources

### `robot://graph`

One JSON document (`application/json`), refreshed at most once per second
and cached between refreshes:

| Field | Meaning |
|---|---|
| `version` | The document version, `1`. |
| `robot` | The robot identity. |
| `refreshed_at_ns` | The transport clock reading at the last refresh. |
| `runs.completeness` | `{"kind": "settled"}` when every live run answered, `incomplete` (with `live_writers` and `writers_heard`) when some did not, `unavailable` (with `error`) when the lookup failed. Only `settled` means the list is the whole answer. |
| `runs.records[]` | `run_id`, `graph_name`, `state` (`live` or `ending`), `supervisor_pid`, `run_started_at_ns`. |
| `nodes[]` | `node_id` and `node_type` from the graph YAML. `counters` is always `null` in this version. |
| `catalog` | The live topic catalog, in the same shape as the robot's LAN topic catalog: per topic its `producer_count` and `liveness`, whose `rate_estimate` carries an integral `millihertz` and `is_floor`. |
| `topics_error` | `null`, or the reason the topic listing failed; `catalog` is then empty and says nothing about which topics exist. |
| `monitors[]` | The topic monitor's row per topic: `state`, raised `conditions` (`stalled`, `silent`, `rate_deviation`), `baseline_mhz`, `observed_mhz` and `samples`. A topic is not judged during its first 5 seconds. |

Clients may subscribe to `robot://graph` (with `resources/subscribe` or
`subscriptions/listen`) and receive `notifications/resources/updated` after
each refresh.

### `robot://state/{name}`

One per `state` entry: the newest frame seen on that `std_msgs/String` topic,
as text. Reading one before any frame has arrived is an error.

## Jev, the gate's second eye

With an `eyes.jev` section, the daemon answers the graph's requests for a
second look at a wrist-camera frame with Jev, TypeSafe's System One model,
through OpenRouter by default. Jev reads; the graph's gate decides. Jev is a
cross-check that can only veto: a reading that disagrees with the gate's own
measurement refuses, a reading that agrees never passes a gate by itself,
and an absent Jev is never agreement.

When Jev is on, each look sends one still frame from the wrist camera, the
question set's text and the ask's numbers to the route: by default
OpenRouter, which passes them to TypeSafe in the US. No robot or user id is
in the request; the route sees the robot's network address and its key.
Nothing else from any camera leaves the robot for Jev, and a recording of
the frames and answers stays on the robot. TypeSafe lists where it
processes data at https://trust.typesafe.ai/subprocessors.

```yaml
eyes:
  jev:
    base_url: https://openrouter.ai/api/v1  # default; requests go to {base_url}/systemone
    model: typesafe/jev-1.14                # default; a pinned name, never an alias
    credential_file: keys/jev.key           # optional, relative to this file
    region: US                              # optional; picks the data notice
    frame_topic: /wrist/image               # sensor_msgs/CompressedImage, JPEG
    ask_topic: /rcp/eye/ask                 # default
    answer_topic: /rcp/eye/answer           # default
    timeout_ms: 1500                        # default and maximum
    question_sets:
      - name: press_gate
        state: Wrist camera frame from an arm in front of a coffee machine.
        numbers: [jaw_gap_mm]               # optional: the numbers an ask may carry
        questions:
          edge_visible: { type: noul, instructions: The rim's lower edge is visible in `frame`. }
          rim: { type: box, instructions: The chrome rim band in `frame`. }
        visible: { question: edge_visible, threshold: 0.7 }   # optional
```

A node asks with one `std_msgs/String` frame on the ask topic:
`{"ask_id": 7, "question_set": "press_gate", "frame": {"topic": "/wrist/image", "seq": 412}, "deadline_ms": 1500, "numbers": {"jaw_gap_mm": 3.5}}`.
`seq` is the wire sequence number of a frame on the frame topic; the daemon
keeps the newest 8 and waits up to 100 ms for one not yet seen. Each
publisher numbers its own frames, so an ask whose `seq` held frames from two
publishers carry (two cameras on the topic, or one that restarted) is
refused (`frame_ambiguous`) and neither frame is sent. The deadline
runs from the ask frame's wire timestamp when that stamp is at most 250 ms
behind the host's monotonic clock, and from when the daemon reads the ask
otherwise, so a run resumed after a pause, a graph on a virtual or external
time source and an ask mirrored from another machine keep their whole
deadline. It sends one
request carrying that frame unchanged, the set's text and the numbers, and
publishes one answer frame per ask on the answer topic with an `outcome`:
`ok`, or one of `disabled`, `no_credential`, `unavailable`, `timeout`,
`rate_limited`, `quota`, `throttled`, `refused`, `wrong_model`, `malformed`,
`not_visible` and `not_recorded`, each meaning Jev is absent. A reply the
daemon takes up at or after its deadline is receipted `late` and never
published, and the ask is answered `timeout`. The frame records
the questions, the state, the model asked and the model that answered, and
the SHA-256 of the image and of the request body; never the image bytes or
the key. Every answer frame carries `"provenance": "third_party"`, so a
training or labelling export can leave Jev's output out. A receipt
(`eye.jev`, caller `rcp-eye`) is written before each answer is published,
and an answer whose receipt cannot be written is not published.

A gate picks the answer frames for an ask by its `ask_id`, reads each with
`EyeAnswer::parse(answer, ask)`, passing the exact text of the ask frame it
published, and compares Jev's reading with its own through `Look::compare`,
which gives `Agree`, `Disagree` or `Absent(outcome)`. An answer frame whose
`ask_sha256` is not the SHA-256 of that text was given for another ask, such
as another frame under a reused `ask_id`, and reads as `not_recorded`.
A gate that holds the frame passes its JPEG bytes to
`EyeAnswer::for_image`: an `ok` answer whose `image_sha256` is not their
SHA-256 reads as `not_recorded`. `bag play` re-publishes a recording's
answer frames byte for byte, and ask ids and frame sequence numbers restart
with each run, so a recorded answer can carry a live gate's exact ask text
while naming another frame.

The daemon answers at most 20 asks at once and 10 a second after that,
whatever the outcome; an ask over that bound gets no answer and no receipt,
so the asking node's own deadline makes Jev absent; the first drop is
logged, and later ones are counted, in the log and in `jev status`.
The eye's receipts share the receipt log, and its lock, with the tools and
the e-stop.

Before any request the daemon refuses an ask that is not one of these shapes
(`malformed`), an image that is not a JPEG of at most 640 x 480 pixels and
200 KB with sides of at least 280 pixels (`refused`), a request over 4,000
estimated input tokens (`refused`), more than 2 requests in flight or more
than 5 looks a second after a burst of 10 (`throttled`), every request for
the `Retry-After` of a 429, at most 30 s, or 1 s when the header is missing
or gives a date (`rate_limited`), and, once the route reports a
spend limit reached, every request until 00:00 UTC (`quota`, logged once).

The key is read before every look from `CERULION_JEV_KEY_FILE`, else
`credential_file`, else `jev.key` beside the receipt log. The file holds one
per-robot key and must not be readable by group or others. Jev is on while a
key is on file and the switch is not off:

- `cerulion-rcpd jev off` stops requests with the next ask (`disabled`);
  `jev on` turns it back on; `jev status` prints on or off, the route, the
  model, today's asks, looks and asks dropped unanswered (UTC) and the last
  outcome. A restarted daemon goes on counting the day the status file
  records.
- The first time Jev is on, at start or before the first request of a run
  (a key placed while the daemon runs), the daemon logs one line saying that
  wrist frames leave the robot and how to turn Jev off. A region whose law
  requires more gets the line at every run (`clear`), or Jev off until
  `jev on` (`opt_in`).
- The ask and frame topics belong to the graph, which sets their depth when
  it creates them. The daemon opens each once it exists, trying every
  10 ms, and never creates it, so it can start before or after the graph.
  It creates the answer topic.
- An eye that cannot start (its answer topic cannot be created, or a topic
  name is not valid) is logged and the daemon serves its tools without it;
  an HTTPS client that cannot be built (no system root certificates)
  answers every look `unavailable`.

The answer topic has no producer inside the graph, so
`cerulion bag play --resim all` re-injects the recorded answer frames at
their recorded steps, whatever the re-executed graph asks, and makes no Jev
request itself. A gate that reads them with its own ask text sees an answer
given for another ask text as `not_recorded`, and `--resim all --verify`
reports a changed ask as a divergence on the ask topic. A resim runs on a
private shared-memory namespace a running daemon's eye never sees, so its
asks and wrist frames never reach the eye: they are neither answered nor
counted. Plain `bag play` publishes onto the topics the eye reads, from the
transport node `cerulion_bag_play`, and the eye tells a played recording by
that node: an ask from it gets no request, no answer and no receipt, with
Jev on or off, and a wrist frame from it is never held, whatever their wire
timestamps say. The eye drops an ask and a frame the same way when their
publisher's node name begins `cerulion_replay_`, or when that node cannot
be named. The first such ask is logged, later ones are counted, and
`jev status` reports them. A live graph whose own node name takes one of
those forms (a graph named `bag_play`, one whose name begins `replay_`, or
a multi-process graph named `replay`) reads as a replay, and the log names
the node.
`--verify-bag` checks that every answer in a recording has its receipt,
names an ask the recording holds and carries the SHA-256 of that ask's
text, and, where the recording holds the frame, that the image and request
digests recompute from it and the recorded model, state and questions; of
several recorded frames with that number, it uses the one whose SHA-256 the
answer records. Every `late` receipt for a request an answer in the
recording names must follow that request's `timeout` answer. The receipt
log is shared by every run, so a `late` receipt for a request no answer in
the recording names is another recording's and is left out.

## Reaching rcpd from a desk

`cerulion-remoted` serves the robot's rcpd to desks on its access list on the
`cerulion/rcp/1` plane. Run rcpd with `--http` on its default loopback address
and give it the token `cerulion-remoted` uses. At startup `cerulion-remoted`
creates `<state root>/remoted/rcp.token` when it is absent: one
`CERULION_RCP_TOKEN=<random token>` line, mode `0600`, owned by the user
`cerulion-remoted` runs as. When the file exists but is not a regular file,
or gives its group or others any permission (read, write or execute),
`cerulion-remoted` logs that at
error and serves on: its ops and wire planes work, and every rcp request is
answered with an error until the file is private (`chmod 600`). The file's
format is a systemd environment file, so an rcpd systemd unit can read it
with `EnvironmentFile=`, for example:

```ini
[Service]
EnvironmentFile=/var/lib/cerulion/remoted/rcp.token
ExecStart=/usr/bin/cerulion-rcpd --manifest /etc/cerulion/rcp.yaml --http
```

On the desk, `cerulion rcp <robot>` serves the robot's rcpd as a local stdio
MCP server. While the desk's network kill-switch is engaged
(`CERULION_NETWORK=off` or `--network off`) it is refused with exit 2 before
anything reaches the robot, and without a sign-in. The robot admits only a
desk on its access list and checks every message: `resources/*`,
`subscriptions/listen` and `tools/list` need the observe capability;
`tools/call` needs the teleop capability and the operator role, except that
any desk on the access list may call `estop`. The robot checks an Observe or
Act message's access again just before it sends the message to rcpd; an
`estop` is not checked again. It sends a `notifications/cancelled` to rcpd
after rcpd has taken the tool call it names, or once `--rcp-head-timeout-ms`
passes. Tool calls made this way are receipted under the desk's identity,
`iroh:<device key hex>/account:<account hex>`, and the journaled call frame
carries the same value as `"caller"`. `cerulion-remoted --rcp-addr` (a
loopback address) and `--rcp-token-file` change the address and the file.
The plane's bounds and timers are flags too: `--rcp-sessions-per-connection`,
`--rcp-connections-per-key`, `--rcp-in-flight`, `--rcp-estops-in-flight`,
`--rcp-session-buffer-bytes`, `--rcp-revoke-check-ms`, `--rcp-head-timeout-ms`
and `--rcp-drain-ms` (`cerulion-remoted --help` gives each default).

### One e-stop for the ops and rcp planes

The ops e-stop that `cerulion-remoted` holds is one latch for the ops act
verbs, the ops verb `restart` and the rcp plane. An `estop` call from a desk engages it before the
call reaches rcpd, then rcpd engages its own latch as for any `estop`. The
ops plane's `engage-estop` engages the same latch, then sends an `estop` to
rcpd until rcpd answers, so rcpd engages its own latch too. While the ops latch is engaged:

- every other tool call from a desk except `estop_clear` is refused before it
  reaches rcpd, with error `-32001` and the message `refused: the robot's
  e-stop is engaged`;
- `estop_clear` is refused too, with `refused: the robot's ops e-stop is
  engaged; it clears when cerulion-remoted restarts`;
- the ops act verbs `topic-publish` and `service-call` are refused;
- the ops verb `restart` is refused (`unavailable: the robot's e-stop is
  engaged, so restart is refused`) before it stops anything. It reads the
  latch again after its stop command and before its start command, and an
  engage in between means the start command does not run (`unavailable:
  the robot's e-stop was engaged during the restart, so the graph was not
  started again after its stop`). An engage after that second read
  leaves the started graph running, as an engage leaves any running graph
  running;
- `estop`, `tools/list`, the resources and the session messages still work.

Apart from these refusals and the calls rcpd's own latch refuses, an e-stop
gates no topic data: a graph's nodes and other local publishers can keep
publishing, and a graph's `ingress:` topics and the topics this machine
mirrors keep receiving from their producers, including a paired producer
over the remote plane and, under `CERULION_LAN_ACCESS=open`, LAN peers. Stop
those producers where they run.

The ops latch is read when a desk's message arrives and again on the open
connection to rcpd just before the plane sends it. A tool call already sent
to rcpd is stopped by rcpd's own latch, which closes on an `estop` (see
[E-stop](#e-stop)): rcpd refuses each mutating call it holds when the `estop`
reaches it and has not yet published, and the call it is running has already
reached the graph, which receives the e-stop frame next.

The `estop` that an ops `engage-estop` sends goes over the same loopback link
and token file, on an MCP session of its own, with the `reason` `the robot's
ops e-stop was engaged (engage-estop)`; rcpd receipts and journals it under
the engager's identity, `iroh:<device key hex>/account:<account hex>`, or
`iroh:<device key hex>` for a device bound to no account. `engage-estop`
answers without waiting for it, and the ops latch stays engaged whatever
happens to it. Each attempt waits for each response head for
`--rcp-head-timeout-ms` or 1 s, whichever is longer, and for each answer for
10 s after its head. The `estop` reaches rcpd once rcpd answers that its
latch closed: while rcpd is not reachable, the token file fails its check, or
rcpd answers with an error, `cerulion-remoted` sends it again, waiting 100 ms
after the first failure, twice as long after each further one and at most
2 s, on a new MCP session each time. It logs the first failure at warn with
its reason, and the 10th, 100th, 1000th failure and so on at warn with the
count, the others at debug, which a release build compiles out, and logs at
warn once rcpd's latch closes. One such delivery runs at a time, under the
identity of the first engager since rcpd last answered one: an `engage-estop`
while one runs starts none, since the one running keeps sending, and when that
`engage-estop` came after the attempt rcpd answers began, the delivery sends
the `estop` once more. A delivery that ends before rcpd answers logs at error.
One that ends after rcpd answered that its latch closed, while it deletes its
MCP session, logs nothing, unless an `engage-estop` came after the answered
attempt began: the `estop` it still owed that `engage-estop` was not sent, so
it logs that at error, and the next `engage-estop` sends it. These lines go
through the daemon's log queue, so a stderr that takes no more lines delays
no attempt (see
[`docs/remote_plane.md`](remote_plane.md#e-stop-does-not-wait-behind-another-session)).
When `cerulion-remoted` stops gracefully, on Ctrl-C or SIGTERM, a delivery in
the middle of an attempt first deletes the MCP session rcpd issued it, within
2 s, inside the 5 s the stop waits for the delivery's task. A stop the
hard-exit deadline or a second signal ends, a SIGKILL or a crash may end it
with no line and no `DELETE`. A `cerulion-netd` stop sends SIGTERM, and sends
SIGKILL only if `cerulion-remoted` has not exited within
`CERULION_REMOTED_HARD_EXIT_MS` plus 500 ms.

The ops latch holds while `cerulion-remoted` runs, and any exit of the daemon
clears it: a crash, a stop or restart of `cerulion-netd` (which stops
`cerulion-remoted` too) or a restart of the machine. After a crash,
`cerulion-netd` starts `cerulion-remoted` again, after a wait of at least
5 s, only while this machine still serves (a live export or
`CERULION_NETD_LISTEN`); when it no longer serves, `cerulion rcp` cannot reach
rcpd, so clear rcpd's latch locally (under RCP 1, delete `<receipts>.estop`
and restart rcpd; under either, call `estop_clear` from a local client under
`limits.estop_clear: agent`). No verb reads the latch back, so
while you need the e-stop engaged, engage it again after any reconnect or any
restart you did not make to clear it. To clear both latches, restart
`cerulion-remoted` on the robot, then clear rcpd's latch: `estop_clear` under
`limits.estop_clear: agent` (after restarting the MCP server in your MCP
client, since `cerulion rcp` exits when `cerulion-remoted` restarts), or,
under RCP 1, deleting `<receipts>.estop` and restarting rcpd. rcpd's latch
holds across rcpd restarts through that file. If rcpd cannot write the file, it logs an
error and its e-stop may not survive an rcpd restart: after one, engage the
e-stop again. While the ops
latch is clear, `estop_clear` reaches rcpd like any other tool call. Clients
that talk to rcpd directly, over stdio or its own HTTP listener, see only
rcpd's latch.

When rcpd restarts, it forgets every MCP session. The next request on a desk's
session is answered with error `-32603` (`rcpd lost this MCP session (it
restarted); restart this MCP server`). The robot then sends nothing more to
rcpd on that session and reads it on until the MCP client ends it, or for
`--rcp-drain-ms`: an `estop` still engages the ops e-stop and is answered
`-32603` with a message that says it did not reach rcpd and the ops e-stop is
engaged, every other request gets the same session-lost error, and
notifications are dropped. Restarting the MCP server in the MCP client opens a
new session; when the robot ends the session first, `cerulion rcp` exits with
status 1.

## The Body (RCP 2, experimental)

Start `cerulion-rcpd` with `CERULION_RCP=2` and set
`body: {card: body/robot-card.yaml, urdf: body/robot.urdf}` in the manifest.
Both paths are relative to the manifest. Omit `body` to use those paths if both exist (a symbolic link counts as present even when its target is missing).
If exactly one exists, startup refuses and names the missing file. Under RCP 1 the daemon rejects the key and ignores the default files.
The `jev` and `--verify-bag` commands do not read `CERULION_RCP`: they accept the key and never read the Body.
An unreadable or invalid Body stops startup with one line naming the file and reason.

MCP lists the `robot://body` resource and the read-only `describe_robot`
tool. Read the resource or call the tool with `{}` for identical JSON text,
even while e-stopped. The tool writes a read receipt, returns it in
`_meta.receipt`, and never publishes. Extra arguments return `invalid_args`.
A manifest cannot declare the same tool name with a Body. Read-only manifest
tools still work; mutating manifest calls are denied with `limits_missing`.
A manifest with a `driver` section cannot declare `tools` (see
[Arm driver tools](#arm-driver-tools)).

### Robot card v1

Group, tip and gripper map keys must be strings. Quote numeric names in YAML.
A fixed joint contributes its origin transform to a tip pose; its axis is
unused.

The YAML card requires `schema: rcp.card/1`, `identity` (`make`, `model`,
`serial`, `hardware_revision`, `firmware`), `embodiment`, `groups` (a map
from group names to case-sensitive joint names), and `sensors` (a list of
`{name, kind}` objects). Groups and sensors may be empty. Unknown or repeated
keys fail the load.

A camera may declare pinhole `intrinsics: {width, height, fx, fy, cx, cy}`
in pixels. Dimensions are positive integers, focal lengths are positive and
all values are finite. Integer coordinates address pixel centres: (0, 0) is
the top-left pixel. The centre of a 640 by 480 image is (319.5, 239.5).
Its optional `mount: {link, position, orientation}` is the pose of the optical
frame (x right, y down, z forward) in a named URDF link: translation [x,y,z]
in metres and a unit quaternion [w,x,y,z]. The link must belong to the tree
of the unique root. Only cameras can declare these fields.

An arm card may describe `tips` and `grippers`, both maps keyed by group.
A tip needs a URDF `link`, a finite `point: [x, y, z]` in metres and a
nonzero finite `approach: [x, y, z]` pointing along the tool, both in that
link's frame. Every joint in its group must lie on the chain from the unique
root to the link. A gripper names its group's only `joint` and its `open`
and `closed` positions in the joint's units, within its URDF limits.

### URDF and limits

Both sources must be regular files, up to 1 MiB each.
The URDF is UTF-8 XML with a `robot` root, at most 1024 nodes and 128 nested elements.
DTDs and custom XML entities are refused. Standard XML character escapes work.
Only the robot's direct `joint` children are declarations. Joint names must
be nonblank and unique. Fixed joints are omitted; revolute, continuous and
prismatic joints appear in URDF order. Other types and mimic joints are
unsupported. A joint can have at most one `limit` element.

Revolute and prismatic joints need both `lower` and `upper`, in that order
numerically. Zero is a valid position limit. Continuous joints have an
unbounded angle. All three kinds need `velocity` and `effort` greater than
zero. A missing attribute or nonpositive velocity or effort makes that
joint's limits incomplete (`limits_missing` for motion).
An invalid or non-finite number refuses the URDF and names the joint and
attribute.

Every group entry must name a non-fixed URDF joint, and every non-fixed
URDF joint must occur exactly once in the groups. A name, count or
membership difference prevents motion. You can still read the Body and
inspect each difference.

### Body JSON

| Field | Meaning |
|---|---|
| `schema` | `rcp.body/1`. |
| `identity`, `embodiment` | As declared by the card. |
| `signature` | `absent` for card v1. |
| `confirmation` | `status` is `confirmed_by_release` for a release-listed simulation and `unconfirmed` otherwise. The lowercase SHA-256 `fingerprint` covers the roles, paths and bytes of both Body sources, with the card first. |
| `frame` | URDF root link used for tip positions and directions. Null when no unique root is declared; a tip requires one. |
| `tips[]`, `grippers[]` | Each entry has its `group` and the fields declared in the card. Empty if none are declared. |
| `joints[]` | `name`, `group` (`null` when there is no unique membership), `kind`, `position`, `speed`, `effort`. Position has `lower`, `upper`, `unit`, or `unbounded: true` and `unit` for a continuous joint. Speed and effort each have `max` and `unit`. Missing bounds or maxima are `null`. Revolute and continuous units are `rad`, `rad/s`, `N*m`; prismatic units are `m`, `m/s`, `N`. |
| `limits` | `complete` is true when no joint has missing limit fields. `missing` lists `{joint, fields}` in URDF order, using the original URDF attribute names. Check `differences` separately. |
| `sensors[]` | `name` and `kind` from the card, in card order. A camera is `available` when `driver.cameras` maps its name to a topic. Each camera shows its `intrinsics` and `mount` (null when absent), and `depth` (true when a registered depth topic is configured). |
| `sources[]` | `role` (`robot_card` or `urdf`), `path` relative to the manifest, and `sha256` of the exact source bytes. |
| `differences[]` | A joint row has a `joint` and a `kind`: `card_joint_not_in_urdf` or `fixed_joint_in_card` with `group`; `urdf_joint_not_in_card`; or `multiple_group_memberships` with `groups`. Any joint row makes motion refuse with `body_mismatch`. A camera row has `kind` `camera_not_in_card` and a `camera` (a `driver.cameras` name the card does not list), has no `joint`, and does not block motion. Joint rows come first. |
| `unavailable` | Paths of identity fields with the literal value `unknown`, such as `identity.serial`. |

### Release-listed simulations

Under RCP 2, the daemon logs `plan=simulation` only when the workspace
matches a release-listed fixture and the loaded `body/robot.urdf` digest
matches the fetched URDF pin in `assets.lock`. Otherwise it logs `plan=real` and
the Body stays `unconfirmed`. The info log gives a `reason` for that choice.

The fixture digest covers `rcp.yaml`, its graph YAML, `body/robot-card.yaml`,
`assets.lock`, the graph's `nodes/<type>/` directories, `scene/`,
`sim/pyproject.toml` and `sim/uv.lock`. It skips each node crate's own
`target` build directory (directly under `nodes/<type>/`) and regular files
named `.DS_Store`. It hashes the remaining relative file paths and exact
bytes in sorted path order. Changing any of those files, adding an unlisted
node type, or changing the fetched URDF keeps the Body unconfirmed. Fixture
entries must be regular files or directories within the workspace; symbolic
links are ineligible.

A `__pycache__` directory anywhere in the hashed directories keeps the Body
unconfirmed (`reason` `python_bytecode`), because Python can load its cached
bytecode in place of the hashed source. The example runs Python with `-B`, so
it writes none. To clear a run that left some, delete the `__pycache__`
directories, for example with
`find nodes scene -name __pycache__ -type d -prune -exec rm -r {} +` in the
workspace.

The digest covers `assets.lock` but not the files it pins, which the simulation
loads from `assets/`. So a listed fixture is confirmed only when every file
that `assets.lock` pins is a regular file at `assets/<dest>/<path>`, with no
symbolic link on the way, whose SHA-256 matches its pin. A missing pinned file
keeps the Body unconfirmed with `reason` `asset_unavailable`, and an edited one
with `asset_changed`. A lock that pins more than 4096 files, or more than
256 MiB in total, is refused the same way (`asset_entry_limit`,
`asset_size_limit`). Files under `assets/` that the lock does not pin are not
checked.

### Arm driver tools

Under RCP 2, `driver` replaces `journal`; the manifest cannot set both.
Nor can it set `driver` and `tools`: the driver's command topic carries only
the arm commands below, so the daemon refuses to start with one line naming
both keys. `jev` and `--verify-bag` check the `driver` topics in place of the
journal topics, as the daemon does, without reading the Body.
`command_topic`, `outcome_topic` and `observation_topic` are distinct,
absolute `std_msgs/String` topics. The experimental `cameras` map reserves
absolute image topics by name. Camera names use the characters of tool
names. No driver or camera topic may repeat another one, a `state` topic or
an eye topic. Unknown `driver` keys are refused. A driver needs an arm Body
(a card with `embodiment: arm`): without one the daemon refuses to start,
because no limit check could apply to its commands. The one exception is
`discovery.allow_without_body` (see
[Discovery manifest section](#discovery-manifest-section)), which serves
only the discovery tools. RCP 1 rejects `driver`.

The optional `driver.depth` map binds a name in `driver.cameras` to an
absolute, distinct depth topic (at most 249 bytes). Each depth name must
identify exactly one camera on the card, with both intrinsics and mount.
An unknown name, missing calibration or repeated topic refuses startup.

When the card declares tips, the `tips` object in `state` gives each named group's measured `position`
(x, y, z in metres) and unit `approach` (x, y, z), in the Body's `frame`.
These use every joint on the chain, including joints outside the tip group.
A missing chain joint returns `source_stale`; wait for a full observation.

An arm Body adds `state {}`, `move_joints {targets}` and `hold {}`. `state`
reads the newest driver observation as JSON, even while stopped, or returns
`source_stale` if none has arrived. Alongside the driver's `stop`, it reports
the daemon's `estopped` flag (true while its latch is closed) and the manifest's
`estop_clear_policy` (`agent` or `operator`). The tool description names both
fields. A remote caller reads an observation
only when its producer admitted remote access when it was captured and its
topic admits remote access now; otherwise the call returns `local_only`,
receipted `denied`. Reads do not publish commands. `state` and `hold` take
no arguments: any argument, an array included, returns `invalid_args` and
publishes nothing. `estop` never refuses its arguments: a `reason` that is
not a string is sent as an empty one.

`move_joints` takes a nonempty `targets` object keyed by actuated joint name.
Each joint target is an object of exactly two finite numbers, `position` and
`speed` in the Body's units; an array in any argument returns
`invalid_args`. The first failed check returns `invalid_args`,
`unknown_joint`, `body_mismatch`, `body_unconfirmed`, `limits_missing`,
`out_of_limits`, `estopped` or `source_stale`, in that order. Position bounds
are inclusive and speed must be positive and at most the URDF maximum.
Each refusal is receipted `denied` and publishes no command. A move needs
every targeted joint in an observation received less than one second ago.
An `estopped` refusal of `move_joints` or `hold` while the daemon's latch is closed explains that the daemon starts
every session with the latch closed and says who can clear it; a refusal for an out-of-step driver stop does not. When the policy
is `agent`, the refusal and the `estop_clear` description tell the agent it can
clear the stop when the workspace is safe. The description also explains the
startup latch. An `operator` policy permits only the operator to clear the stop;
the RCP 2 binary refuses this policy until it can serve an operator clear.

A move writes an intent receipt before publishing. Its deadline is the
greatest absolute target distance divided by its requested speed, plus three
seconds. If the driver does not answer, answers `unknown`, or its answer
cannot be receipted, the result is `unknown` with `may_have_executed: true`,
and the daemon engages the e-stop. After dispatch, the deadline and receipt
still apply if the MCP client cancels its request; a move cancelled before
dispatch is not published. An answered command returns `operation_id`,
`outcome`, optional `reason`, `observation_seq`, optional `joints`, `stop`
and a terminal `receipt`. `estop` also returns `estopped: true` (the
daemon's latch is closed) and `graph_acknowledged` (whether the driver
acknowledged a latched stop of its generation), which the ops plane reads.

When the stdio MCP session ends or the HTTP daemon receives Ctrl-C,
the daemon refuses new moves and clears. If a move is queued or dispatched and
unanswered, the daemon engages the e-stop before it exits: it publishes
`estop`, waits at most one second for the driver to acknowledge it, then
records the move `error:unknown`. It first gives a queued move up to 100 ms
to be published or dropped, so that move can still reach the driver just
before the stop. A session that ends with no move in flight publishes
nothing.

`hold` and `estop` can reach the driver while a move waits for an outcome.
A `hold` fences every move queued before it: that move is not published and
returns `preempted` with reason `hold`, receipted `error:preempted`. A move
queued after the hold is published after it. `hold` is refused while
latched. Because both only reduce motion, they
publish first and write their intent receipt right after. A receipt that
cannot be written is logged as an error, and the published command stands.
An acknowledged stop's `motion` can be `stopping`; read `state` to see how
the joints settle. A `move_joints`, `hold` or `estop_clear` whose MCP
request is cancelled or dropped before it is published is never published
and is receipted `denied` (`cancelled`); `estop` always publishes. A command that was
published keeps waiting for its outcome and writes its receipts, cancelled
or not.

Under RCP 2 all four commands carry a stop generation. If an `estop`
names the generation already held by the SO-101 driver, the driver advances
it so a pending clear cannot release a different stop with the same number.
A saturated generation cannot be cleared.
`estop_clear` needs
a driver observation received less than one second ago; otherwise it returns
`source_stale` before publishing anything. When both stops are open, it
publishes nothing.
If the observation still shows a generation older than the daemon's stop,
the clear waits up to 250 ms for a fresh observation of that latched stop.
Without one it returns `source_stale` and publishes no clear. A newer stop
seen during the wait returns `estop_overtaken`.

If the driver reports an open stop while the daemon's latch is closed, as
at startup, one `estop_clear` call first sends and receipts an `estop` with
the reason `synchronize the e-stop before clearing`. It waits up to 2 s for
the driver to acknowledge that generation as latched. A missing or invalid
acknowledgement returns `estop_sync_failed`; a failed stop receipt returns
`receipt_failed`. After acknowledgement the clear still needs a fresh driver
observation. If it expired, the clear returns `source_stale`. A cancellation
after the synchronization stop was sent leaves that stop in effect, with
its normal receipts, and publishes no clear.

The clear uses the observed or synchronized stop generation and opens the
daemon's latch only after the driver acknowledges that generation as open
and the terminal receipt is durable. A newer stop, including one during
synchronization, overtakes the clear (`estop_overtaken`). If the newer stop
arrives before the clear is published, no clear is sent. The latch file stays
on disk.

### Cartesian tip motion

When the arm card declares a tip, `move_tip` follows a straight line from the observed tip position to the target.
Pass `position: {x, y, z}` in metres in the Body's root frame and `speed`
in m/s, greater than zero and at most 0.25. Omit `approach` to translate the
hand while keeping its observed direction and jaw roll. To aim the hand,
pass any finite nonzero `approach: {x, y, z}` in that frame. For example,
`{"x":0,"y":0,"z":-2}` points down. The result gives the unit direction in
`tip.target.approach`. A zero or non-finite vector gives `invalid_args`.
Use `move_joints` on a roll joint to turn the jaws. Specify `tip` by group when more than one is declared.

The tip advances in waypoints at most 4 mm apart. The approach turns along the
shortest arc from the observed to the requested direction, at most 2 degrees
per waypoint; an unchanged direction is held. Each joint solution starts from
the preceding waypoint. Every waypoint must fit the position within 5 mm,
the interpolated direction within 5 degrees, and the jaw roll within 10 degrees
of the originally observed hand.
The daemon checks the entire path before sending any motion. An `unreachable` refusal
names the first failed waypoint in `tip.failed_waypoint` (one-based index, total,
position and approach). `tip.planned` is the endpoint diagnostic; it can miss the direction.
If planning stops before it finishes, `planning_failed` sends no motion.

The refusal also gives `tip.nearest_reachable_position`:
a replacement `{x,y,z}` in the same frame, or `null` when no suggestion is available.
If it suits the task and the path is clear, retry `move_tip` with that position
and the same approach, leaving it omitted if it was omitted. For example, place an
object closer to the base while keeping it upright. The retry checks the current observation again.

The search samples a 1 cm grid: from the target up to 8 cm horizontally toward
the root's z axis without crossing it, and up to 8 cm above or below the
requested height. It tries the nearest grid points first by straight-line
distance. Ties prefer the smallest height change, then the higher point.
It returns the first point that meets the position, direction, jaw roll and
joint limits at the replacement endpoint from the original observation. A retry checks the whole straight path. If none passes, or the search
stops early, the refusal says which. Other positions may still be reachable.
Cancellation during planning stops the search before another waypoint or
retry candidate is checked. The daemon sends no arm command in this case.

Each segment uses the same driver command, receipts and deadline as `move_joints`.
The joint ramps use a common time budget set by the requested tip speed and joint
limits. A target at its observed position shares that budget because the driver
may start from a newer measurement. After each driver completion, including the
last, the daemon needs a fresh whole-chain reading at or after the outcome's
observation sequence. The measured tip must meet the position, direction and
jaw roll bounds for the waypoint. Missing feedback gives `source_stale` and an
off-path reading gives `path_deviation`. A hold, e-stop or cancellation stops
the remaining segments. A driver completion receipt records the command result.
`waypoints_dispatched` counts commands sent; `waypoints_completed` counts
waypoints confirmed by the measured tip. `waypoints_total` is the size of the
admitted plan. Choose a closer goal if it would require more than
4096 segments. To back away from an object you just released, move straight up first.
Check that both open jaws can clear the object before lifting. A jaw under a rim or overhang can catch it even when the tip moves straight up. The solver does not check collisions.

The result adds `tip`: `group`, `target`, `planned`, `position_error_m`,
`approach_error_deg` (null when omitted), `approach_change_deg` (turn) and
`roll_change_deg` (twist after aligning directions by the shortest turn).
Both changes are planned angles in degrees. Read `state` for the actual pose.

### Gripper actions

`grasp` closes a declared gripper towards its `closed` position. `release`
opens it to `open`. Specify `gripper` if more than one group is declared.
Optional `speed` is in the joint's Body speed unit (rad/s for a rotary joint,
m/s for a sliding joint); it defaults to 10% of that joint's URDF speed
maximum. Both tools use the same checks, driver command and receipts as
`move_joints`.

After a completed `grasp`, the daemon reads distinct observations for at
most one second. It needs 0.1 seconds of observed stillness: joint speed at
most 2% of its stroke per second and position drift at most 0.3% of its
stroke. `gripper_position` is the settled reading in the joint's units.
`holding` is true if the joint stopped more than 5% of the open-to-closed
span short of closed in the opening direction. This suggests contact; use
`look` to check what is held. False means no such obstruction was measured.
A preempted grasp does not establish a grip. If stillness cannot be verified
or a stop or hold intervenes, both readings are null. Inspect `state` and `look` before moving the hand.

After `grasp` reports `holding: true`, check `grip` in each `state`, `move_tip`,
`move_joints`, `hold` and `release` answer. It is keyed by active gripper group.
`position` is the latest joint reading and `settled_position` is the reading at
grasp, both in the joint's units. `change_fraction` is the distance from the
settled position towards closed divided by the full stroke; opening is negative.
`holding` uses the same more-than-5% gap as grasp. `slipping` is true when the
joint has closed by **more than 3%** of its stroke since grasp. At exactly 3% it
is false. If it is true, set the object down where it is safe and grasp it again.
This detects jaw movement; an object can also turn without moving the jaws.

A published `release` ends that grasp. Its answer uses the fresh joint reading after opening.
`gripper_position` gives the reading; `holding` is false at or within 5% of the
full stroke from open, or null if opening is incomplete or unconfirmed. The
final `grip` entry uses that reading to report slip from the grasp baseline,
even if the jaw falls short of open. A reading with `holding: false` is
reported once and ends tracking.
A new grasp replaces the old one only with a confirmed hold. A refused command
that never reaches the driver leaves the grasp alone. An e-stop forgets all
grasps, including after clearing it. The daemon keeps baselines only in memory
for the MCP session and caller that grasped; ending the session forgets them.
A published target for a jaw joint ends that grasp, even when another
session sends it through `move_joints`. Other jaws keep their baselines.
Motion replies wait up to one second for the observation named in the outcome.
If a fresh joint reading is missing, `position`, `change_fraction`, `holding` and
`slipping` are null. Read `state` again before moving. Private observations
are never included in a remote reply. With no active grasp, `grip` is absent.

For `move_tip`, `grasp` and `release`, clear advice applies only when the
daemon latch is closed. If it is open and the driver reports a different
stop state, read `state` and have the operator check the driver.

### Camera images

An arm Body under RCP 2 adds `look {camera}`. `look {"camera":"front"}`
reads the newest frame from the named `driver.cameras` topic, even while
e-stopped. It writes a read receipt and sends no command. An unknown camera
or bad arguments returns `invalid_args`. A configured camera that has sent
no valid frame returns `source_stale`.

The first MCP content block is JSON text with `camera`, `seq`,
`observed_at_ns`, `mime_type`, `width`, `height` and `sha256`. The second is
an MCP image carrying the unchanged encoded bytes (`image/png` for the
SO-101 cameras). A camera in `driver.depth` adds `"depth": true` to the
text block even when its first depth frame has not arrived. Its colour and
depth streams must have the calibrated dimensions. The depth topic carries
`sensor_msgs/CompressedImage` with `format: "16UC1; png compressed"`: a
16-bit greyscale PNG registered to the colour pixels from the same capture.
Samples give distance along optical z in millimetres; zero means no reading.

A colour frame is kept only when it is PNG or baseline or
progressive JPEG (SOF0 or SOF2) of at most 4 MiB, its header is valid, and
its bytes match its `format`: `png`, `jpeg`, `jpg`, `image/png`,
`image/jpeg`, or `<pixel format>; <png|jpeg|jpg> compressed [<pixel format>]`.
Any other frame is dropped and the last valid one stays. `look` returns that
last valid frame at any age; read `observed_at_ns` to judge how old it is.

A `driver.cameras` entry that the Robot card does not name appears in the
Body's `differences` as `camera_not_in_card`; it does not block motion. A
frame keeps the producer scope seen when it was captured: a remote caller
asking for a frame captured from an excluded or unavailable producer gets
`local_only`, and the call is receipted `denied`. A remote caller also needs
the camera's topic to admit remote access now: a frame captured in scope is
refused `local_only` while its topic is excluded or claimed by a local-only
producer.

A camera never stops the daemon from starting. An invalid `driver.cameras`
entry refuses (an empty name, or a topic that is not absolute or is longer
than 249 bytes), but a topic that cannot be subscribed (for example because
every subscriber slot is taken) leaves that camera empty (`look` returns
`source_stale`), logs a warning naming it, and is retried while the daemon
serves everything else. If the camera thread cannot start, every camera
stays empty. Each colour or depth topic is read at most eight frames per pass, so a camera
that publishes faster than the daemon reads it holds up neither the other
cameras nor a stop.

### Locating a point

With an RCP 2 arm, call `look` on a camera showing `depth: true`. Pick the
pixel at the centre of the object and call, for example,
`locate {"camera":"front","x":393,"y":232}`. Integer coordinates start at
the centre of the top-left pixel; x increases right, y down. The returned
`point: {x,y,z}` is the visible surface in metres in the named Body `frame`.
Use it with `move_tip`, choosing a clear waypoint and the desired grasp
height; it is not the object's centre or a collision-free path.

`camera` and `pixel: {x,y}` identify the requested ray. `depth_m` is the
median of the nonzero optical-axis depths in its 5 by 5 neighbourhood,
clipped at the image edge (mean of the middle pair for even counts).
The tool deprojects the requested pixel using the card's pinhole intrinsics,
then applies the optical mount and the URDF chain. `seq` and
`observed_at_ns` identify the depth frame, independent of the colour
sequence. Each call reads the newest depth frame; look again after motion.
A chain of only fixed links needs no driver observation. For a moving link,
the depth image and joint observation must carry the same source timestamp
from a shared clock, and both must have arrived less than one second ago.
Get a new image after the driver restarts or its source clock resets. The
matched observation must include every actuated chain joint and show each speed
below 0.02 rad/s (rotary) or 0.02 m/s (sliding). Other joints may be moving.
The daemon does not use a newer pose or interpolate a pose for the image.

`locate` writes a read receipt, sends no command and works while e-stopped.
Unknown or depthless cameras, out-of-range pixels and wrong arguments give
`invalid_args`. Missing or unreadable depth, or missing, old or unmatched
joint state, gives `source_stale`; wait for new frames. A depth PNG must be a single
image of at most 16 MiB decoded. `no_depth` means every sample in the
window was zero: choose another pixel or view. `camera_moving` means a
joint on the camera chain was still moving: let it settle, look and retry.
Remote calls need capture-time and current access to the depth topic and,
when used, the driver observation; otherwise they return `local_only`.

## Body discovery (experimental)

Body discovery reports what the driver shows about the robot and compares it
with the Body you declared. It gathers evidence in two layers. Layer 0 is
passive. The daemon reads joint observations and optional body poses, and
sends no command. Layer 1 is a probe. The daemon moves one joint a small,
bounded distance and returns it to its starting position.

Discovery never confirms a Body and never writes a file. A draft is text in
a tool result. A drafted URDF has no `<limit>` element, so every drafted
joint has incomplete limits. Review the draft and declare verified limits in
the Body files. Declared limits alone do not confirm a Body and do not
unlock motion. The daemon refuses `move_joints`, `move_tip`, `grasp`,
`release` and `hold` with `body_unconfirmed` unless the Body is confirmed,
and it confirms only a
[release-listed simulation](#release-listed-simulations). On a confirmed
Body, a joint with incomplete limits refuses motion with `limits_missing`.
See `confirmation` in [Body JSON](#body-json).

### Discovery manifest section

```yaml
discovery:                    # optional
  allow_without_body: false   # optional, default false
  poses:                      # optional
    topic: /arm/body_poses
    base: base_link           # optional
  probe:                      # optional; omit to keep discovery passive
    settle_ms: 250            # default
    max_probes: 64            # default
    joints:
      shoulder_pan: { unit: rad, max_step: 0.05, max_speed: 0.1, max_effort_delta: 2.0, max_travel: 0.1 }
    unit_defaults:
      metre: { max_step: 0.005, max_speed: 0.02, max_effort_delta: 5.0, max_travel: 0.01 }
```

`discovery` needs `CERULION_RCP=2` and a `driver` section. Without either,
the daemon refuses to start with one line that names the requirement. Omit
`discovery` to leave the RCP 2 tools and the Body unchanged. The daemon then
lists no discovery tool. Unknown keys are refused. A manifest with
`discovery` cannot declare a tool named `discover_body` or `probe_joint`.

| Key | Meaning |
|---|---|
| `allow_without_body` | `true` lets a `driver` start when the manifest has no Body. The daemon then lists `state`, `discover_body` and, with `probe`, `probe_joint`. It refuses `move_joints`, `move_tip`, `grasp`, `release` and `hold` with `body_unconfirmed`. The default `false` keeps the rule that a driver needs an arm Body. |
| `poses.topic` | Absolute `std_msgs/String` topic that carries [pose frames](#pose-frames). No journal, driver, camera, depth, state or eye topic may repeat it. Omit `poses` to discover from joint observations only. |
| `poses.base` | Name of one body in each pose frame. The daemon expresses every pose relative to that body and ignores a frame that lacks it. A frame whose `frame` already has that name is used unchanged. The name cannot be blank. To compare fitted axes with a declared Body, name the URDF root link. See [Pose frames](#pose-frames). |
| `probe` | Enables `probe_joint`. Without it the tool is not listed. |
| `probe.settle_ms` | Longest wait, in milliseconds, for a settled observation after each probe move. From 1 to 2000. Default 250. |
| `probe.max_probes` | Number of probes the daemon admits. The count restarts only when the daemon restarts. Default 64. |
| `probe.min_obs_periods` | Fewest 50 ms observation periods that the outbound move must last. From 5 to 100. Default 5. |
| `probe.joints` | Probe limits for one joint, keyed by joint name. Each entry needs `unit` (`rad` or `metre`) and the four limits in [Probe limits](#probe-limits). |
| `probe.unit_defaults` | Probe limits for every joint of one unit, keyed by `rad` or `metre`. Each entry has the four limits and no `unit` key. A default applies only to a joint whose declared Body entry has a speed maximum and, unless the joint is continuous, both position bounds. The daemon lowers the default to the declared range and speed. |

A joint with no entry in `probe.joints` and no usable default cannot be
probed.

### Probe limits

Each limit must be finite, greater than zero and at most its compiled
ceiling. `max_step` cannot exceed `max_travel`. Any other value refuses
startup with one line that names `discovery.probe` and the limit.

| Limit | `rad` ceiling | `metre` ceiling | Meaning |
|---|---|---|---|
| `max_step` | 0.15 | 0.015 | Largest `delta` of one probe, in rad or m. |
| `max_speed` | 0.25 | 0.05 | Largest probe speed, in rad/s or m/s. |
| `max_effort_delta` | 10.0 | 15.0 | Largest change in a joint's reported effort since the probe started. |
| `max_travel` | 0.30 | 0.03 | Largest distance from the first position that discovery recorded for the joint. |

`settle_ms` must be between 1 and 2000, and `min_obs_periods` between 5 and
100. `max_probes` can be at most 256. A value outside these ranges refuses
startup.

The daemon compares `max_effort_delta` with each driver observation as it
arrives. It is a trip threshold at the observation rate, not a torque limit
in the servo loop. Keep the driver's own torque limits active.

### Reading evidence with `discover_body`

`discover_body` is a read tool. It sends no command and writes a read
receipt. It works while e-stopped and without Body files. Only a local
caller can use it. A remote call returns `local_only` and is receipted
`denied`.

| Argument | Values | Meaning |
|---|---|---|
| `evidence` | `all` (default), `passive` | `passive` reports layer 0 evidence only. `all` adds the probe evidence. |
| `window_ms` | 0 to 10000, default 0 | Time to keep reading observations before the daemon builds the report. |
| `draft` | `true` (default), `false` | Whether the report carries a drafted Robot card and URDF. |

Any other argument returns `invalid_args`.

The daemon adds observations to the evidence only during a discovery call.
Between calls it keeps the newest 64 driver observations. To record a
motion, call `discover_body` with a `window_ms` that covers the motion. If
the driver's sequence number or source timestamp goes backwards, the daemon
clears the evidence and counts one more reset in `observations.resets`.
Quarantines and travel limits stay.

| Field | Meaning |
|---|---|
| `schema` | `rcp.discovery/1`. |
| `view` | The `evidence` argument. |
| `phase` | `state` is `idle`, or `probing` with the `joint` and `start_seq`. |
| `estopped`, `estop_clear_policy` | As in `state`. |
| `declared_status` | The `confirmation` status of the declared Body, or null without a Body. |
| `observations` | `count`, `first_seq`, `last_seq`, `gaps` (missed sequence numbers), `resets` and `epoch`. |
| `joints` | Keyed by observed joint name. Each entry has `stats` (`samples`, `min_position`, `max_position`, `last_position`, `speed_max`, `min_effort` and `max_effort`), `noise_std`, `session_origin_pos`, `anchor_c0`, `quarantined` (the breach, or null) and `screw` (the fitted joint axis with its `kind`, `axis`, `point` and fit residuals, or null). |
| `chain` | `parents` gives each joint's parent joint, null for a joint at the root. `ambiguous` lists joints whose parent is not resolved. `moved_bodies` lists the pose bodies each joint moves. |
| `differences[]` | See [Discovery differences](#discovery-differences). |
| `missing[]` | Comparisons that the daemon skipped. Each entry has `joint`, `fact` and `reason`. Poses in a frame other than the URDF root link give `fact` `declared_screw_comparison` and `reason` `pose_frame_differs_from_root`. |
| `probes` | `admitted`, `windows` and `records`. `records` is empty for `evidence: "passive"`. |
| `draft` | Null when `draft` is false. Otherwise `card`, `urdf`, `missing` and `observed_links`. |
| `comparison` | `passive_only` and `with_probes` each count `observed_joints`, `joints_with_excursions`, `pose_excursions`, `joints_with_kind`, `joints_with_axis`, `joints_with_resolved_parent` and `moved_bodies`. `delta` is `with_probes` minus `passive_only`. |

`comparison` is the same for both `evidence` values. Read `delta` to see
what the probes added to passive coverage.

Joint geometry needs pose frames. Without `poses`, the report gives joint
ranges and probe responses, fits no axis and drafts no URDF.

`draft.card` is a Robot card v1 with every identity field `unknown`,
`embodiment: arm`, one group named `arm` and no sensors. `draft.urdf` is
null until every observed joint has a fitted axis, a resolved parent and a
reference position. `draft.missing` names each gap, for example
`yaw: screw_unresolved`.

The URDF names its root link `discovery_root`. Each observed joint gets the
child link `discovery_link_<n>`, where `<n>` counts the joints from 0 with
each parent before its children. When a pose body is fixed to a joint's
link, the URDF adds the link `discovery_body_<n>` for that body and attaches
it with the fixed joint `discovery_mount_<n>`. If an observed joint already
has that joint name, the daemon appends `_` to it. `observed_links` maps
each such pose body to its `discovery_body_<n>` link.

### Probing one joint with `probe_joint`

`probe_joint` is listed only when the manifest sets `discovery.probe`. It is
a `reversible` tool for local callers. Pass `joint`, a nonzero `delta` in
the joint's unit and an optional `speed`, for example
`probe_joint {"joint":"shoulder_pan","delta":0.05}`.

The first probe of a joint records its observed position as the anchor
`c0`. Each probe of that joint moves to `c0 + delta`, waits for a settled
observation, and returns to exactly `c0`. Each move is one `move_joints`
driver command with its own intent receipt and outcome receipt. A request
cancelled after the outbound move is published still returns the joint.

The daemon admits a probe only when all of these conditions hold:

- The newest observation shows `idle` or `holding` with no active operation.
- The daemon latch and the driver stop are both open.
- No move, clear or other probe is in flight.
- Observations from the last 150 ms show every joint still.
- The joint has probe limits, and `delta`, `speed` and the target fit those
  limits and the declared limits.
- The joint is not quarantined and `max_probes` is not used up.

A refused probe sends no command and is receipted `denied`. The codes are
`local_only`, `invalid_args`, `busy`, `not_settled`, `estopped`,
`unknown_joint`, `joint_quarantined`, `probe_budget_exhausted`,
`out_of_limits`, `out_of_cage`, `cancelled`, `preempted`, `session_ended`,
`receipt_failed`, `source_stale`, `publish_failed` and `journal_stopped`.
`receipt_failed` means that the daemon could not write the intent receipt.
`source_stale`, `publish_failed` and `journal_stopped` mean that the journal
did not publish the outbound move.

Without `speed`, the daemon uses the speed limit, or a slower speed that
makes the outbound move last `min_obs_periods` observation periods. A faster
`speed` returns `out_of_cage`.

During both moves the daemon checks every observation against the probe
cage, which is the set of bounds in the next table. Any breach engages
`estop` at once with the reason
`probe cage breached`. The daemon sends no return move and no other move. It
quarantines the probed joint and the joint that breached. A quarantined
joint refuses probes (`joint_quarantined`) until the daemon restarts.

| Breach `kind` | Trips when |
|---|---|
| `effort_delta` | A joint's effort differs from its reading at admission by more than its `max_effort_delta`. A joint without probe limits uses the probed joint's value. |
| `box_exceeded` | The probed joint is more than 1.5 times `delta` from `c0`, or outside its travel limit or declared limits. Another joint is more than its own `max_step` from its rest position, or more than 0.002 if it has no probe limits. |
| `overspeed` | A joint moves faster than twice the probe speed. For a joint of the other unit the bound is twice its own `max_speed`. The bound is never below 0.05, and it is 0.05 for a joint without probe limits. |
| `stale` | No new observation arrives for 150 ms, an observation frame fails to parse, a sequence number is skipped or goes backwards, the stop state changes, or a joint is missing, new or not finite. |

A bystander joint is any joint other than the probed joint. When a Body is
loaded, the declared URDF position limits also clip the position bounds of
each bystander that the Body declares. A bystander that leaves its declared
range breaches with `box_exceeded`. A bystander that moves inside its own
bounds does not breach. The result lists that joint in `coupled` with `ratio`, its
displacement divided by the probed joint's displacement, and still keeps the
probed joint's own axis evidence.

| `outcome` | Meaning |
|---|---|
| `restored` | Both moves completed and a fresh reading shows the joint within 0.002 rad or 0.0002 m of `c0`. |
| `not_restored` | The outbound move was published and the daemon could not confirm the return to `c0`. It engages `estop`, unless an e-stop or an external hold already stopped the motion. |
| `aborted_estopped` | A breach stopped the probe. `breach` gives `kind`, `joint`, `value`, `limit` and `observation_seq`. The error code is `probe_breach`. |
| `unpublished` | Nothing moved. The outbound move never reached the driver, or the driver rejected it before the joint left `c0`. The call is receipted `denied`. |

The result also gives `joint`, `anchor_c0`, `delta`, `speed`,
`is_seat_leg`, `coupled`, `moved_bodies`, `effort_change_max`, `residual`,
`probes_used`, `probes_remaining` and `receipt`. `residual` is signed. It is
the measured position after the return minus `anchor_c0`, or null when no
fresh reading exists.

Every outcome except `restored` is an MCP error and adds
`error: {code, message}`. A `restored` probe whose final receipt cannot be
written also returns an error, with the code `receipt_failed`, and engages
`estop`.

A probe of a gripper joint ends the `grip` tracking of any grasp on that
gripper. See [Gripper actions](#gripper-actions).

`is_seat_leg` is true until one probe of that joint is restored. Such a
probe only sets the anchor. It adds no geometry and no `unresponsive` or
`command_sign_flipped` row. Probe the joint again to add evidence.

### Pose frames

A pose source publishes one JSON object per `std_msgs/String` message on
`discovery.poses.topic`:

```json
{"seq":7,"observed_at_ns":350000000,"frame":"world","bodies":{"upper_arm":{"position":{"x":0.1,"y":0.0,"z":0.3},"orientation":{"w":1.0,"x":0.0,"y":0.0,"z":0.0}}}}
```

The frame holds only JSON objects. An array anywhere refuses the frame, so
`position` is `{x, y, z}` in metres and `orientation` is the quaternion
`{w, x, y, z}`. Unknown keys, a repeated body name, a blank `frame` and a
non-finite number also refuse the frame. The norm of each quaternion must be
within `1e-3` of 1. The daemon ignores a refused frame.

The daemon pairs a pose frame with the joint observation nearest in
`observed_at_ns`, and only when the two differ by less than 150 ms. Stamp
pose frames with the same source clock as the driver observations. A pose
frame that arrived 150 ms ago or earlier is not used.

The daemon compares fitted axes with a declared Body only in the frame of
the URDF root link. `poses.base` must name that link. When `poses.base` is
omitted, the `frame` of each pose frame must name it. If the names differ,
the daemon skips the `axis_sign_flipped`, `axis_drift` and `anchor_offset`
rows, because an axis in another frame would show drift that the robot does
not have. The report then lists the joint in `missing[]` with the reason
`pose_frame_differs_from_root`.

### Discovery differences

Each row of `differences[]` has a `kind`. Rows about probes appear only for
`evidence: "all"`. Rows that compare against the declaration need a declared
Body, and the geometry rows also need pose frames. The `axis_sign_flipped`,
`axis_drift` and `anchor_offset` rows also need those poses in the frame of
the URDF root link. See [Pose frames](#pose-frames).

| `kind` | Other fields | Reported when |
|---|---|---|
| `observed_joint_not_in_body` | `joint` | The driver reports a joint that the Body does not declare. |
| `body_joint_not_observed` | `joint` | The Body declares a joint that no observation carries. |
| `observed_outside_limits` | `joint`, `observed_min`, `observed_max`, `declared_min`, `declared_max` | An observed position is below the declared lower limit or above the declared upper limit. |
| `kind_mismatch` | `joint`, `observed`, `declared` | The fitted joint kind differs from the declared kind. An observed `revolute` matches a declared `continuous`. |
| `axis_sign_flipped` | `joint`, `angle_deg` | The fitted axis and the declared axis differ by more than 165 degrees. |
| `axis_drift` | `joint`, `angle_deg` | The two axes differ by more than 10 degrees and at most 165 degrees. |
| `anchor_offset` | `joint`, `offset_m` | A point on the fitted rotation axis is more than 0.005 m from the declared axis line. |
| `chain_order_mismatch` | `joint`, `observed_parent`, `declared_parent` | The observed parent joint differs from the declared parent joint, and both parents are resolved. |
| `coupled_joints` | `joint`, `follower`, `ratio` | A probe of `joint` also moved `follower` inside the follower's bounds. |
| `command_sign_flipped` | `joint`, `command_delta`, `observed_delta` | A restored probe moved the joint opposite to the command. |
| `unresponsive` | `joint`, `command_delta`, `observed_delta` | A restored probe moved the joint by at most 0.002 rad or 0.0002 m, or by at most 10% of the command if that is smaller. |
| `return_drift` | `joint`, `residual` | After the return the joint is more than 0.002 rad or 0.0002 m from `c0`. `residual` is the signed value from the probe result. |
| `identity_unverified` | none | Always. Discovery cannot read the make, model or serial of the robot. |
