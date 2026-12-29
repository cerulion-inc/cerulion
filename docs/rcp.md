# Robot Context Protocol (`cerulion-rcpd`)

Experimental: `cerulion-rcpd` ships in the GitHub Release archives, the Debian/APT package and the Homebrew formula beside `cerulion`, so it needs no source build when installed from a release package (earlier releases predate it). The simulated robot of
[Try it in simulation](#try-it-in-simulation) also needs no source build when `cerulion` comes from a release package,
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

With an RCP 2 arm driver, `hold` and `estop` are published before their
receipt is written (see [Arm driver tools](#arm-driver-tools)).

Runs started with `--local`, `--network off` or `CERULION_NETWORK=off` keep their graph, state and tool journal local. Remote requests are refused before reaching those topics; configured external eye requests also respect this scope. Cached private state stays local after its producer exits. Remote graph topic diagnostics require an eligible live producer; local observations retain history. Local tool calls remain available. Emergency-stop operations remain available independently of network scope.

With an RCP 2 arm driver, only `estop` is independent of network scope;
a remote `estop_clear` respects it (see [Arm driver tools](#arm-driver-tools)).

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
instead of `rcp-agent`, and a repeated or malformed value fails the call,
except `estop`, which still runs with the caller `http:unknown` on its
receipts and its frame.

### From Python

For a Python release listed on PyPI, run `pip install cerulion` with Python
3.10 or later. Set `CERULION_RCP_TOKEN` in the client environment to the same
value as on the server:

```python
import os
from cerulion.rcp import RcpClient

with RcpClient(
    "http://127.0.0.1:7801/mcp",
    token=os.environ["CERULION_RCP_TOKEN"],
) as robot:
    tools = robot.list_tools()
```

See the [Python RCP client reference](python.md#remote-control-over-rcp-cerulionrcp)
for session and tool methods.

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

Under RCP 2 a `driver` section can replace `journal` (see
[Arm driver tools](#arm-driver-tools)).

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
built-in `estop_clear`. RCP 2 may add [the Body tool](#the-body-rcp-2-experimental) and
[arm driver tools](#arm-driver-tools).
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

This section describes RCP 1 and RCP 2 without a `driver`. Under RCP 2 the
`args` of every `estop` and `estop_clear` frame also carry
`stop_generation`, as in
`{"call_id": N, "tool": "estop", "args": {"reason": ..., "stop_generation": G}}`.
With a `driver`, [Arm driver tools](#arm-driver-tools) replaces this section's frames,
results, receipts and ordering: `estop` publishes before its receipt, and
`estop_clear` opens the latch only after the driver acknowledges the clear.
The paragraph below on a repeated or malformed `x-cerulion-estop-gen` header
still applies, except that a local clear the driver does not acknowledge
does not lift the refusal either.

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

An `estop` with a repeated or malformed `x-cerulion-estop-gen` header (the
generation `cerulion-remoted` orders e-stop calls by) still closes the latch.
Every `estop_clear` that carries that header or names a caller, including
each clear forwarded by `cerulion-remoted` and each one from a non-loopback
address, is then refused with `estop_overtaken`. To lift that refusal, clear
the e-stop with an `estop_clear` that carries neither header, over stdio or
from a loopback address. A local clear that is refused, including
one overtaken by a newer `estop`, does not lift it. Restarting the daemon also
lifts it.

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
call reaches rcpd, then rcpd engages its own latch as for any `estop`; if the
desk's stream cannot confirm that rcpd received the `estop`, `cerulion-remoted` starts
the retrying ops delivery to rcpd under the same engager generation and with the
`reason` of the same `estop` whose identity the delivery uses (when several
`estop` calls share one delivery, that is the `estop` that started it; sanitized
and bounded to 200 characters, or the default ops reason when absent or not a
string). That fallback delivers the `estop` at
least once: when `cerulion-remoted` cannot confirm that rcpd received it, it sends
the `estop` again with the same generation, so the graph may see the same stop
twice, and a newer `clear-estop` still fences that repeat. The
ops plane's `engage-estop` engages the same latch, then sends an `estop` to
rcpd until rcpd answers, so rcpd engages its own latch too. While the ops latch is engaged:

- every other tool call from a desk except `estop_clear` is refused before it
  reaches rcpd, with error `-32001` and the message `refused: the robot's
  e-stop is engaged`;
- `estop_clear` is refused too, with `refused: the robot's ops e-stop is
  engaged; clear it with the clear-estop ops verb`;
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
connection to rcpd just before the plane sends it. Immediately before sending
each Act `tools/call` to rcpd, `cerulion-remoted` evaluates the robot's active
control lease against its monotonic clock and attaches send-time lease headers:
when the calling desk holds the active lease, it attaches
`x-cerulion-lease-id`, `x-cerulion-fencing-token`, and
`x-cerulion-lease-remaining-ms`; when no lease is held in default mode, it
attaches `x-cerulion-lease-clear-gen`; when another desk holds an active lease
(or strict `require_lease` mode has no active holder), it attaches
`x-cerulion-lease-blocked`. `cerulion-rcpd` enforces these headers using the
manifest's authoritative safety class: read-only manifest tools (`SafetyClass::Read`)
and Observe calls (`tools/list`, resources) remain permitted, while mutating
tools check e-stop first and then refuse blocked callers (`lease_held` or
`lease_required`), stale fencing tokens or stale clear generations
(`stale_fencing_token`), and calls queued behind `call_lock` past
`x-cerulion-lease-remaining-ms` (`lease_expired`) before writing an `intent`
receipt, recording active fencing tokens in the hash-chained audit log. A tool
call already sent to rcpd is stopped by rcpd's own latch, which closes on an
`estop` (see [E-stop](#e-stop)): rcpd refuses each mutating call it holds when
the `estop` reaches it and has not yet published, and the call it is running
has already reached the graph, which receives the e-stop frame next.

The arm driver tool `hold` does not check these lease headers (see
[Arm driver tools](#arm-driver-tools)).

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

The ops latch persists to `<state_root>/remoted/estop.latch` (mode `0600`,
written atomically with file and parent directory sync), so it holds across
`cerulion-remoted` restarts, crashes, `cerulion-netd` restarts and machine
reboots. If `estop.latch` is present at startup but corrupt, truncated,
unreadable, oversized or not a regular file, `cerulion-remoted` logs a warning
and starts with the e-stop engaged (fail closed), and syncs that engaged state
to rcpd. To clear the ops latch, an operator or owner from a non-cloud device
calls the `clear-estop` ops verb: `cerulion-remoted` writes an intent receipt,
removes `estop.latch` and syncs its parent directory before clearing memory,
cancels any pre-clear `estop` retries, and sends `estop_clear` to rcpd. If
removing or syncing `estop.latch` fails, the e-stop stays engaged. If rcpd runs
under `limits.estop_clear: operator`, rcpd refuses `estop_clear` and its own
latch must still be cleared locally by deleting `<receipts>.estop` and
restarting rcpd (under RCP 1; deleting the file never releases RCP 2). rcpd's latch holds across rcpd restarts through that file. If
rcpd cannot write the file, it logs an error and its e-stop may not survive an
rcpd restart: after one, engage the e-stop again. While the ops latch is clear,
`estop_clear` reaches rcpd like any other tool call. Clients that talk to rcpd
directly, over stdio or its own HTTP listener, see only rcpd's latch.

When rcpd restarts, it forgets every MCP session. The next request on a desk's
session is answered with error `-32603` (`rcpd lost this MCP session (it
restarted); restart this MCP server`), or if that request is an `estop`, with
error `-32603` saying it did not reach rcpd on this stream, the ops e-stop is
engaged, and delivery to rcpd is pending while `cerulion-remoted` starts the
retrying ops delivery. The robot then sends nothing more to rcpd on that
session and reads it on until the MCP client ends it, or for
`--rcp-drain-ms`: any later `estop` still engages the ops e-stop, starts the
retrying ops delivery, and is answered `-32603` saying delivery to rcpd is
pending, every other request gets the same session-lost error, and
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

The YAML card requires `schema: rcp.card/1`, `identity` (`make`, `model`,
`serial`, `hardware_revision`, `firmware`), `embodiment`, `groups` (a map
from group names to case-sensitive joint names), and `sensors` (a list of
`{name, kind}` objects). Groups and sensors may be empty. Unknown or repeated
keys fail the load.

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
| `joints[]` | `name`, `group` (`null` when there is no unique membership), `kind`, `position`, `speed`, `effort`. Position has `lower`, `upper`, `unit`, or `unbounded: true` and `unit` for a continuous joint. Speed and effort each have `max` and `unit`. Missing bounds or maxima are `null`. Revolute and continuous units are `rad`, `rad/s`, `N*m`; prismatic units are `m`, `m/s`, `N`. |
| `limits` | `complete` is true when no joint has missing limit fields. `missing` lists `{joint, fields}` in URDF order, using the original URDF attribute names. Check `differences` separately. |
| `sensors[]` | `name` and `kind` from the card, in card order. `available` is false. |
| `sources[]` | `role` (`robot_card` or `urdf`), `path` relative to the manifest, and `sha256` of the exact source bytes. |
| `differences[]` | Each row has a `joint` and a `kind`: `card_joint_not_in_urdf` or `fixed_joint_in_card` with `group`; `urdf_joint_not_in_card`; or `multiple_group_memberships` with `groups`. |
| `unavailable` | Paths of identity fields with the literal value `unknown`, such as `identity.serial`. |

### Release-listed simulations

Under RCP 2, the daemon logs `plan=simulation` only when the workspace
matches a release-listed fixture and the loaded `body/robot.urdf` digest
matches the fetched URDF pin in `assets.lock`. Otherwise it logs `plan=real` and
the Body stays `unconfirmed`. The info log gives a `reason` for that choice.

The fixture digest covers `rcp.yaml`, its graph YAML, `body/robot-card.yaml`,
`assets.lock`, the workspace `Cargo.toml` and `Cargo.lock`, the graph's
`nodes/<type>/` directories, `scene/`, `sim/pyproject.toml` and `sim/uv.lock`.
It also covers every file under `.cargo/` and `sim/.python-version` when they
are present, so an added `.cargo/config` changes the digest too.
Path dependencies outside the workspace, such as the repository crates the
node manifests name, are not part of the fixture digest.
A missing workspace `Cargo.toml` or `Cargo.lock` keeps the Body unconfirmed.
It skips each node crate's own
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

The fetcher also copies each mesh the URDF names beside `body/robot.urdf`,
at the same path relative to the copy. Each of those copies must be a regular
file, with no symbolic link on the way, whose SHA-256 matches the pin of the
file it was copied from. A missing, edited or replaced copy keeps the Body
unconfirmed (`asset_unavailable` or `asset_changed`).

The digest covers `assets.lock` but not the files it pins, which the simulation
loads from `assets/`. So a listed fixture is confirmed only when every file
that `assets.lock` pins is a regular file at `assets/<dest>/<path>`, with no
symbolic link on the way, whose SHA-256 matches its pin. A missing pinned file
keeps the Body unconfirmed with `reason` `asset_unavailable`, and an edited one
with `asset_changed`. A lock that pins more than 4096 files, or more than
256 MiB in total, is refused the same way (`asset_entry_limit`,
`asset_size_limit`). Files under `assets/` that the lock does not pin are not
checked.

The URDF and `assets.lock` are read once for these checks. The mesh copies
that are required, and the location of the fetched URDF, come from the bytes
that were hashed or checked against their pins, not from a later read.

Confirmation covers the workspace files at startup. It does not inspect the
running graph or the built node libraries. Rebuild the nodes from the
unmodified sources, and do not run other processes on the simulation's topics.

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
because no limit check could apply to its commands. RCP 1 rejects `driver`.

An arm Body with a `driver` adds `state {}` and `hold {}`; without a `driver`
they are neither listed nor served. `state` reads the newest driver
observation as JSON, even while stopped, or returns `source_stale` if none
has arrived. A remote caller reads an observation only when its producer
admitted remote access when it was captured and its topic admits remote
access now; otherwise the call returns `local_only`, receipted `denied`.
Reads do not publish commands. `state` and `hold` take no arguments: any
argument, an array included, returns `invalid_args` and publishes nothing.
`estop` never refuses its arguments: a `reason` that is not a string is
sent as an empty one. An answered command returns `operation_id`,
`outcome`, optional `reason`, `observation_seq`, `stop` and a terminal
`receipt`. An answered driver command returns `isError: false` even when the driver
rejects it, so callers must read `outcome` and, for `estop_clear`,
`estopped`. An answered clear succeeded only when `outcome` is `"completed"`
and `estopped` is false. If neither the daemon nor the driver is latched,
`estop_clear` publishes nothing and returns `estopped: false` and
`was_estopped: false` with no `outcome`.
`estop` also returns `estopped: true` (the daemon's latch is closed) and
`graph_acknowledged` (whether the driver acknowledged a latched stop of its
generation), which the ops plane reads. `estop_clear` also returns `estopped:
false` only when the daemon's latch was opened and `estopped: true` otherwise,
which the ops plane reads. Remote e-stop generation ordering and the local-clear
hold after an unreadable generation header apply to the driver path as well.

`hold` and `estop` never wait behind another call. `hold` is refused while
latched. Because both only reduce motion, they publish first and write their
intent receipt right after. A receipt that cannot be written is logged as an
error, and the published command stands. An acknowledged stop's `motion` can
be `stopping`; read `state` to see how the joints settle. A `hold` or
`estop_clear` whose MCP request is cancelled or dropped before it is
published is never published and is receipted `denied` (`cancelled`);
`estop` always publishes. A command that was published keeps waiting for
its outcome and writes its receipts, cancelled or not.

Under RCP 2 `hold`, `estop` and `estop_clear` carry a stop generation. With a driver, call
`estop` if its stop is open while the daemon's is closed, such as at startup.
`estop_clear` needs a driver observation received less than one second ago;
otherwise it returns `source_stale` and publishes nothing. The daemon measures
an observation's age from when it last polled that topic before receiving it,
so a frame that sat in the queue during a stall counts as old and retained
history published before the daemon subscribed does not count as fresh; drivers
must keep publishing observations while latched. It uses the
observed stop generation and opens the daemon's latch only after the driver
acknowledges that generation and the terminal receipt is durable. A newer
stop wins, even one that engages while the clear waits to be published: that
clear returns `estop_overtaken` and publishes nothing. The latch file stays
on disk. Remote `hold` and `estop_clear` calls respect network scope
(`local_only` when excluded), while `estop` remains available independently
of network scope.

With a driver, a refused `estop_clear` such as `estop_overtaken` or
`source_stale` is receipted `denied` and its error carries no `estopped`
field. A published clear is receipted `ok` or `error:<outcome>`, and any
outcome other than an acknowledged clear leaves the latch closed. When
neither side is latched, `estop_clear` writes an `intent` receipt before it
takes effect; if that receipt cannot be written, it returns
`receipt_failed` and changes nothing. Before committing, it waits up to 250 ms
for observations already received to be decoded (refusing with
`source_stale` if they are not) and reads the observation again: a stale one is refused as `source_stale`, a request
cancelled meanwhile as `cancelled`, and a newer stop or a changed driver
stop state as `estop_overtaken`. It then writes
`ok`, or `denied` for a refusal. An `ok` that cannot be written is logged as
an error, the clear stands, and the result carries the `intent` receipt.
A driver `estop` does not rewrite
`<receipts>.estop`, which RCP 2 creates at startup. The daemon parses each
outcome frame exactly as published, so a repeated key makes it `unknown`.

`hold` stays lease-free in `cerulion-rcpd` because it only stops motion: the
daemon does not check control leases or fencing tokens on `hold`, while still
enforcing its e-stop latch and remote network scope (`local_only` when
excluded). Over `cerulion-remoted`, `hold` is classified as `Act`, so
`cerulion-remoted` enforces `Act` access scope and the ops e-stop latch while
forwarding lease headers rather than refusing on lease state.

On a driver's observation and outcome topics, `cerulion-rcpd` accepts frames
only from live, named publishers and drops frames from `cerulion_bag_play`,
any node whose name begins with `cerulion_replay_`, any unnamed publisher, or
a publisher the daemon had not identified before it departed. The driver must
therefore run under a named node that is none of those forms.

On the command side, plain `cerulion bag play` refuses to play any
`std_msgs/String` channel in which a recorded frame is a JSON object with
top-level `tool` and `args` keys, whatever the topic is named, and plays the
other channels. To replay such a recording, use
`cerulion bag play <BAG> --resim all`, which re-executes the graph on a
private shared-memory namespace (see
[Recorded RCP command channels](bag.md#recorded-rcp-command-channels-are-refused-by-name)).

Run the driver and `cerulion-rcpd` as the same OS user: by default, the
transport's shared-memory and metadata files are accessible only to the
user that created them, so processes of two unprivileged users cannot share
a topic. The filter does not compare user ids, but when the daemon lacks
permission to inspect a publisher's node, it logs a warning and drops that
publisher's frames, so no observation or outcome from it is used.

The `cerulion_rcp` codec refuses any malformed command frame, a malformed
`estop` included, and does not enforce a driver's fault response. A driver
must therefore advance its stop generation, latch its stop, halt, and fence
clears in the same batch on any command frame it cannot read, so a clear
already in flight for an earlier generation cannot release the fault latch.
`examples/rcp_so101/nodes/so101_driver` advances its stop generation, freezes
to its last measured pose, fences clears in the same batch (`estop_overtaken`),
preempts any active move with reason `command_unreadable`, and rejects the
command with `command_unreadable` when an unambiguous `call_id` can still be
read from a JSON object.
