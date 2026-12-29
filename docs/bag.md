# `cerulion bag`: bag as a data source

Record topics into a bag; play one back onto shared memory as if a robot were
publishing it.

```bash
# On the robot:
cerulion bag record -a -o session.mcap

# On your desk, after copying the file over:
cerulion bag info session.mcap      # what's in it
cerulion bag play session.mcap --loop
cerulion viz                        # …and the shell sees a live robot
```

The point of `play` is to be a **robot substitute**. When the robot is down, or
you are working on the desk-side shell (`topic list`/`echo`/`hz`, `cerulion
viz`, Studio) and don't want a robot in the loop at all, a bag playing onto
local shared memory is indistinguishable from a robot publishing.

---

## Playback vs re-simulation: two modes of one verb

`bag play` republishes the recorded frames; `bag play --resim all` re-executes
the recorded graph. Both modes are `bag play` and `--resim` is the switch: there
is no separate replay verb, and typing `replay` after `cerulion` is an
unrecognized subcommand.

| | `bag play <BAG>` | `bag play <BAG> --resim all` |
|---|---|---|
| What it does | Re-PUBLISHES the recorded frames | RE-EXECUTES the bagged graph's cdylibs |
| Produced topics | Replayed verbatim from the bag | RECOMPUTED by the nodes |
| Speed | Wall-paced from the bag's timeline | As fast as possible, no pacing knob |
| Purpose | DRIVE consumers with realistic data | RE-RUN your current code against real inputs |
| Needs the workspace? | No | Yes: it loads the cdylibs |
| Who sees its frames | Anything attached to local shared memory | Nothing outside the resim: it runs on a private shared-memory namespace |

The private namespace covers Cerulion topic frames only: a re-executed node
that drives hardware or another network directly (for example a node that
opens a robot's own command channel in `init`) still does so during a resim,
so run a resim of such a node only where its devices are safe to drive or
disconnected.

Re-simulation re-injects only the recorded inputs and recomputes everything
else. The recorded inputs are the external-source topics and the outputs of
`external` (driver) nodes: a resim never calls a driver's `external_source()`,
so the driver has no device to read, and the bag feeds its recorded frames to
the nodes that read them. The driver still fires on its recorded wakes, so a
driver whose tick writes its outputs without a device publishes them:
`--record-out` holds those frames, and the verdict does not compare them,
except on a shared topic whose frames the replay cannot attribute to their
writers (see below). Of a free-run recording (the multi-process default) at
`trace_format` 8 or later, whose reads name their frames, a `--verify` resim
feeds every such read; a resim without `--verify`, or of an older free-run
recording, feeds the nodes that ran in another process or executor unit than
the driver and warns that it does not feed the rest. A lockstep recording
(`CERULION_EXECUTION_MODE=lockstep`, or `--single-process --record` of a graph
that is one executor unit) is not supported for a graph with a driver: its
resim does not fire the driver or feed the nodes that read it, so a warning
names the drivers and the topics they write and `--verify` reports a schedule
divergence at the driver's first recorded fire (exit 6); record such a graph
with the multi-process default. Re-simulating a `ros2 attach` bag on a desk with
no DDS robot produces **no output**: its `dds_bridge` node is a driver with no
DDS inputs. Use plain playback to view an attached ROS 2 recording without the
robot.
Re-simulation is also unpaced: its loop never reads the wall clock, which is
what makes it deterministic: a replay matches the live run. Together those two properties mean
`--resim` cannot drive a viewer. To watch a resim's output with `cerulion viz` or
`cerulion topic echo`, run with `--record-out FILE` and then play it back with
`cerulion bag play FILE`.

### `--resim` is NEUTRAL; `--verify` is the verdict

A bare `--resim all` re-executes and reports what happened. It makes **no
claim** about whether the result matches the recording (divergence is the
product, not a failure), so a completed re-execution always exits **0**.

The line between the two flag classes: a flag that shapes what EXECUTES
(`--duration`, `--strict-state`, `--allow-param-change`, `--verifier-record-budget`) or PRODUCES (`--record-out`) works in both
modes; a flag that shapes the VERDICT (`--report`, `--tolerance`) needs `--verify`, and so
does `--feed-index-budget`, which bounds the frame index only a verifying run builds.

`--verify` adds the byte-comparison and its stable exit contract: 0 = identical,
1 = data violation, 2 = bag I/O or not-replay-grade, 3 = node cdylib load error
or a node that panicked, 4 = tolerance-YAML validation error, 5 = internal, 6 =
structural trace divergence.

A pass ends the verdict with one line naming the bag, the ticks it re-executed
and the topics it credited:

```
replay PASS: <bag> (<N> tick(s) replayed, <P>/<M> topic(s) matched byte-for-byte and were credited)
```

`<M>` counts the topics the re-executed nodes publish. A driver's outputs are
recorded inputs and are not compared: the nodes that read them are fed the
recorded frames, and those nodes' own topics are. A recording records, for
every node, whether it was an `external` (driver) node (the `node_external`
key, see "The replay contract a bag declares" below), and a resim judges
drivers by that record. The build you replay must declare the same drivers:
when it declares `external` a node the recording ran as an ordinary node, or
does not declare `external` a node the recording ran as a driver, the resim
refuses with exit 2 before it runs a step, with or without `--verify`, and
names each such node and the way it changed. Re-record the bag with the
current workspace, or check out the recording-era node sources. A bag recorded
before this record existed carries none, so its drivers are the nodes the
build you replay declares `external`, and a warning says so: such a build can
take a node's outputs out of the comparison that the recording ran as an
ordinary node. A driver topic still fails the run when the bag lost its frames: a record-health
stamp that counts lost frames on it makes it a `record-side-tap-loss`
violation, counted in `<M>` (exit 1), and a replay that feeds reads by their
recorded identity (see "Read identity" below) refuses a recorded read of a
frame the bag does not hold (exit 2, `read_identity_frame_missing`).

The verdict states what it left out, on a pass and a failure alike, with one
`NOTE:` line for each of: the topics only drivers write, naming the driver
nodes; the `multi_publisher_topics` topics a driver shares with other nodes
that were compared over the other writers' frames; those compared over every
recorded frame (below); the driver topics this resim did not feed to the nodes that
read them; the driver topics no node reads; and, on a `0/0` tally, that no
topic was compared. For the `v4l2_camera` example the first one reads:

```
NOTE: 1 topic(s) only external (driver) nodes write are recorded inputs and were NOT compared (driver nodes, as the recording declares them: v4l2_camera): /v4l2_camera/v4l2_camera/image
```

On a bag recorded before the driver record existed, the parenthetical reads
`as the replayed build declares them`.

With `--report` the JSON carries the same lists under `driver_inputs`, as
`nodes`, `input_topics`, `shared_topics`, `unattributed_topics`,
`unfed_topics` and `unread_topics` (absent for a graph with no driver), and
`declared_by` says where `nodes` came from: `recording`, or `replayed_build`
for a bag recorded before the driver record existed.
`unattributed_topics` holds the shared topics compared over every recorded
frame, the driver's included (below). A resim without `--verify` prints the same
`NOTE:` lines under its `re-executed <N> step(s), <M> produced topic(s)` line,
and when everything it compared matched, its observation says that the
driver frames those lines leave out were not compared.

A graph whose produced topics are all driver outputs, such as a capture-only
graph, has nothing to re-compute: its `--verify` passes with `0/0`, and a
warning and a verdict NOTE say that no topic was compared. A driver topic no
node reads is neither fed nor compared, and a warning and a verdict NOTE name
it. On a `multi_publisher_topics` topic a driver shares with other nodes, the
other writers' frames are compared and the driver's are not, when the replay
attributes every recorded frame of the topic to its writer, which needs a bag
that labels each frame with its writer, a wire header on every frame, and at
most `--verifier-record-budget` recorded frames (3000000 by default), on the
`multi_publisher_topics` topics one process or executor unit writes. Each
writer is then compared in the process or executor unit that runs it, so a
topic whose writers run in several of them is compared over every frame of
its other writers, and the driver's frames, those its replayed ticks publish
and those a resim feeds from the bag to a node that reads the topic, are
compared nowhere. Otherwise the replay cannot say which frames are the
driver's, and a warning names the cause: a `--verify` that feeds a node's
reads of the topic from a bag that labels no writer refuses with exit 2
(`read_identity_frames_unattributed`) when the topic's reads name more than
one writer, and otherwise the topic is compared over every recorded frame, the
driver's included, the way the next paragraph describes for a process or
executor unit that cannot attribute the frames. A driver's frames are among
those compared only where the driver runs beside another writer of the topic,
its replayed frames, or where one that runs another writer feeds the driver's
recorded frames from the bag to its nodes. In a replay that does not feed reads
by their recorded identity, those fed frames are counted where it is the only
one that runs a writer of the topic other than a driver, or where the bag
labels each frame with its writer and every frame carries a wire header; where
the count leaves the driver's recorded frames out, the topic fails (exit 1). A
replay that feeds reads by their recorded identity, a `--verify` of a free-run
recording at trace format 8 or later, hands the frames a process feeds to its
nodes on a feed of their own, not on the topic, so they are never counted, and
the topic fails (exit 1) wherever the driver does not run beside another
writer of it. Where a driver's frames and another writer's are published in
one process or executor unit, one stream cannot tell their sequences apart, so
the replay stops (exit 5) once a frame skips a sequence the recording holds,
and otherwise the topic fails (exit 1). Its verdict `NOTE:` line says the topic
was compared over every recorded frame, and `driver_inputs.unattributed_topics`
names it.

A `multi_publisher_topics` topic whose writers run in several processes or
executor units is compared in every one of them that runs a writer of the
topic other than a driver. When the replay attributes every recorded frame of
the topic to its writer, which needs a bag that labels each frame with its
writer, a wire header on every frame, and at most `--verifier-record-budget`
recorded frames (3000000 by default) on the `multi_publisher_topics` topics one
process or executor unit writes, each writer is compared in the process or executor
unit that runs it, and a byte mismatch names it (below). The frames a process
or executor unit then feeds from the bag to its nodes that read the topic, the
recorded frames of the writers that run elsewhere, are left out of the
comparison, so a node that reads only some of them, such as one that reads the
latest value on a slower period, does not stop the replay. Otherwise a
`--verify` that feeds a node's reads of the topic from a bag that labels no
writer refuses with exit 2 (`read_identity_frames_unattributed`) when the
topic's reads name more than one writer, and a process or executor unit that
runs a writer of the topic other than a driver and cannot attribute the frames
compares the frames published on the topic there as one stream, and a byte
mismatch there names no writer. When it is the only one whose writers
published frames of the topic, and it fed none of the topic's recorded frames
to its nodes, its stream is compared with every recorded frame of the topic. Otherwise the
frames such processes or executor units published are counted together
against every recorded frame of the topic that no attributed writer holds,
and, once, so are the recorded frames of a driver none of them runs that any
process or executor unit feeds from the bag to its nodes, when the bag labels
each frame with its writer, every frame carries a wire header, and the replay
does not feed reads by their recorded identity. A replay that feeds them hands
those frames to its nodes off the topic and counts none, so the topic fails
(exit 1) there.
One of them that, in a replay that does not feed reads by their recorded
identity, feeds its nodes the other writers' recorded frames compares its
stream, the frames it feeds included, with every recorded frame of the topic.
One whose stream holds its own writers' frames alone, beside another that
published frames of the topic, is not compared, since no recorded stream lines
up with it: when nothing else on the topic fails, the topic is DECLINED,
counted as checked and not credited, and
`declined_frame_comparisons` names it with the cause
`split_topic_frames_unattributed`, the ranks of those processes or executor
units, and the byte mismatch their stream reads against every recorded frame.
Where one stream holds the frames of two writers, it cannot tell their
sequences apart, so the replay stops (exit 5) once a frame skips a sequence
the recording holds, and otherwise a frame published in another order than
recorded fails the topic (exit 1).

Data violations (exit 1) print a block instead, also printed beside an exit-3
node failure or an exit-6 schedule divergence report: a header naming the bag,
the tally, one line per violation with its topic, its class and what was
measured, and the count of topics passed at the end:

```
FRAME-CONTENT DIVERGENCE: <bag>
  <N> tick(s) replayed; <P>/<M> topic(s) matched and were credited; <V> violation(s):
  - <topic> [<class>]: <detail>
  Topics passed: <P>/<M>
```

The class is one of `missing-topic`, `extra-topic`, `missing-messages`,
`extra-messages`, `byte-mismatch`, `record-side-tap-loss` and
`tolerance-exceeded`. A `tolerance-exceeded` detail names the field, the metric
and the worst frame:

```
field '<field>' exceeded the <metric> tolerance on '<topic>': worst value <x> vs threshold <t> (worst at frame <k>)
```

For the set and list metrics the worst value is `1` against a threshold of `0`.
When the worst frame has no finite value, `worst value <x>` reads
`numeric overflow computing <metric>` or
`worst frame structurally incomparable (length mismatch / NaN / ragged bbox / decode failure)`
instead.

A `byte-mismatch` detail names the topic's first differing frame and what
differs in it, then the size of both frames. On a `multi_publisher_topics` topic
whose frames both runs attribute to their writers, each writer's stream is
compared on its own, `<i>` counts that writer's frames, and the topic is
followed by `from writer <node>/<output>`. The common form names a
field and both values:

```
frame <i> on '<topic>' differs at <field>: recorded <value>, replayed <value> (recorded <n> B, replayed <m> B)
```

`<field>` is the field's path in the message (`linear.x`, `ranges[12]`,
`poses[2].position.x`) and the values are spelled the way `cerulion topic echo`
prints them: `0.3`, `-0.0`, `.nan`, `.inf`, `-.inf`, integers in exact decimal,
strings double quoted. The first differing value in the schema's declaration
order (the order `topic echo` prints) is named, and when other values of the
frame differ too the line adds `; <k> more value(s) differ` before the sizes.
For a `geometry_msgs/Vector3` whose `x` changed from 0.3 to 0.25:

```
  - /obstacle_avoidance/safety_controller/linear_velocity [byte-mismatch]: frame 99 on '/obstacle_avoidance/safety_controller/linear_velocity' differs at x: recorded 0.3, replayed 0.25 (recorded 64 B, replayed 64 B)
```

Four other forms cover the rest:

- `differs in the wire header at <field>: recorded <value>, replayed <value>`
  when the frame header's `offset_table_offset`, `offset_table_count`,
  `sequence`, `timestamp_ns` (printed with ` ns`) or `step_tag` (printed as
  `rank <r> step <s>`, `rank <r>, no step` or `untagged`) differs. A header field
  is named ahead of every message value: a different sequence, timestamp or step
  usually means the two frames are not twins (a frame was lost or added before
  this one), and the message values that differ as well are counted in
  `<k> more value(s) differ`. `total_size` follows the payload length, which the
  sizes at the end already show, so it is named only when nothing else differs.
- `differs in the wire header at schema_hash: recorded 0x<hash>, replayed 0x<hash>; fields not compared, the frames carry different schemas`.
- `differs at byte <o>, in <region>; every field value is equal` when every value
  matches and only the framing differs. `<region>` is `the fixed-section
  padding`, `the offset table`, `the framing of <field>`, `unused bytes between
  variable fields` or `bytes past the last field`.
- `differs at byte <o>, not decoded because <reason>` when the fields cannot be
  decoded: the frame is shorter than the 40-byte wire header, no schema in this
  workspace or the built-in set has its schema hash, it does not decode as its
  schema (the decoder's own error follows), or the `--tolerance` decoder refused
  it (`the --tolerance decoder refused the <recorded|replayed> frame: <error>`).

A string longer than 64 characters prints 64 characters of each side, starting
16 before the first difference, and the field is followed by `from char <d>`.
Two values whose text is the same (two NaNs with different payload bits, a
`bool` byte 1 and a byte 2) are each followed by their wire bits in hex, such as
`.nan (0x7ff8000000000001)`, and a `bool` byte other than 0 or 1 always is: it
reads as true, so it prints as `true (0x02)`. A string that is not valid UTF-8
prints `not valid UTF-8 (<n> B)`; when neither side is valid UTF-8 and both have
one length, the field is followed by `, byte <k> of its bytes` and each side's
value is its byte there (`recorded 0xff, replayed 0xfe`). A `string_fixed` whose
text is equal but whose bytes differ after the NUL that ends it prints the same
text twice, followed by `(bytes differ past the NUL at field byte <k>)`. An
array whose two sides differ in length is named first with both lengths
(`recorded 360 element(s), replayed 361 element(s)`), and an array whose bytes
are not in the canonical element framing, or whose element schema the schema set
does not have, is compared byte by byte (`differs at <field>, byte 12 of its opaque bytes`,
or `recorded 84 opaque byte(s), replayed 96 opaque byte(s)`). When one side has
no bytes to compare with the other's, the line prints `the zero value` for a
side that is an empty nested message and `a value of another shape` for a side
that is not. A field that `--tolerance` judges by a metric is never named in a
byte mismatch. The frames are decoded with the schemas `topic echo` uses: the
built-in set, then the workspace's `.msg` store and its `schemas/*.yaml`.

When the verifier left a topic out of the full comparison, the PASS line and
the block's first tally add
`; <K> DECLINED (<J> of them matched under the fallback, not credited)` after
"credited" (the closing `Topics passed` line does not), and a declined topic is
not counted in `<P>` even when it matched.

One refusal worth knowing by name: a bag (or graph file) whose declared `name:`
iceoryx2 cannot represent (longer than 128 bytes, or carrying any non-ASCII
character; an accent or an emoji is refused even though it is valid UTF-8) is
a typed refusal, never a panic. The message names the identity, the constraint
it broke (with both numbers on the length arm), and the remedy: rename the
graph, or the bag, and re-run. On a resim this is the **exit-2**
not-replay-grade arm (the recording's own declaration is what cannot run); on
a single-process `graph run` or `graph profile` it is a loud startup refusal
(a multi-process run sanitizes its worker names and proceeds). The 128-byte
cap counts the prefix too: the identity's own budget is 112 bytes on a resim
(`cerulion_replay_{identity}`).

"Neutral" scopes exactly those two *comparison* outcomes (1 and 6). It does not
soften failure to re-execute: an unreadable bag, a cdylib that will not load, a
candidate that panicked and an internal error keep their loud codes in both
modes.

**A multi-process recording's shutdown tail, per mode.** A multi-process run's
frame stream and its per-rank trace rings are cut independently at shutdown, so
what a resim does with the frames past the last boundary a stream carries is
decided by WHICH stream bounds a rank, and that is what the bag's `coordination`
stamp sets (the table under *The `coordination` contract* below). The default and
the opt-out are therefore stated apart. Single-rank bags are unchanged under
both: their frames and trace are written by one thread from one batch, so a tail
frame there really is corruption.

*Under the free-run default*, each rank's OWN recorded boundary stream bounds its
own pass, and a peer cannot out-run the authoritative stream because there is
none. A pass is driven from one `BoundaryCursor` over the pass's own rank
(`PassBoundaries::Rank`, whose doc says why: pulling rank 0's targets for rank
1's runtime is the cross-clock arithmetic the coordination stamp exists to
forbid), and the tolerated window's upper bound is that rank's own last recorded
step (`RaggedTailContext::from_summaries`, its `CoordinationMode::FreeRun` arm).
Nothing is excluded from the comparison as a peer tail, and nothing is derived to
exclude it with: the derived covered range and the peer-owned topic set it
forgives are both built ONLY for a multi-rank lockstep bag, and the resolver says
so in its own words, that single-rank and free-run bags keep no derived range. A
produced frame stamped past its own rank's last boundary keeps the refusal, and
on a FINALIZED continuous recording it cannot arise: a rank banks step *k*'s
boundary into its own trace ring before any fire of step *k* publishes, and the
recorder drains those rings only after the batch's tap frames were consumed, so
the ring cut is strictly later than the tap cut in every batch.

*Under the `CERULION_EXECUTION_MODE=lockstep` opt-out*, rank 0's boundary stream
is the one authoritative clock and every rank is driven to rank 0's last step
(`PassBoundaries::Lockstep` pulls rank 0's boundary and advances every peer's
cursor index-locked; `from_summaries` gives every rank rank 0's last step). So a
rank that outlives rank 0 can commit a final step's frames past the last boundary
the authoritative stream carries: routinely one step at SIGINT, and unboundedly
many when a survivor outlives a dead rank 0 under `--peer-loss continue`. Those
trailing frames are IN the bag and readable; a resim excludes them from what it
re-executes and from the verify comparison (its authoritative clock ends at rank
0's last boundary, so they could match nothing and be re-produced by nothing),
and the verdict reports the derived covered range plus a per-topic count rather
than excluding them silently. The tolerance is scoped to topics a PEER rank
produces: only a peer can legitimately out-run the authoritative stream, so a
rank-0-produced frame past rank 0's own last boundary is still refused (on a
healthy recording that shape cannot occur; seeing it means the bag was edited or
the recorder misbehaved). A frame that matches no boundary INSIDE the range is
likewise still refused as a corrupt recording (the tolerance is the peer tail,
never the body).

**The mirror shape, a final step boundary with no fires behind it, is
tolerated too.** A worker banks each step's boundary record BEFORE
running that step's fires, so a worker that exits in between leaves a trailing
boundary the recording cannot explain: the resim runs that step (the boundary
stream is its clock) and re-fires the node, against a recording that shows
nothing there. Because a boundary for step *k+1* is itself proof that step *k*
completed, only the LAST recorded step is ever ambiguous, and only when it
banked no fires, so a resim tolerates re-fires (and the frames they produce)
in that ONE step, for that rank, and nowhere else. A step proven quiet by a
later boundary is still compared at full strength, as is a final step that
recorded SOME of its fires. Both cases are reported by name, and the note for
this one says the final recorded step banked its boundary with no fires behind
it, then names the two readings without choosing between them:

> either the step ran and fired nothing, or the worker shut down between the
> step boundary and the step's fires — the recording cannot tell which

The note reports both readings because the rule reads the recording, not the
intent. It also appears on a perfectly healthy bag: a rank whose slowest
node fires every other step ends its stream on a naturally quiet step, which is
indistinguishable from a cut worker, because only a LATER boundary can prove a
step completed and the final step has none. The cost is the same under either
reading, and the note states it: an over-fire in that one
step, for that one rank, is not caught.

### `--tolerance`: relaxing the comparison per field

`--verify` is byte-exact unless a tolerance document says otherwise. The
document names topics, and inside each topic the fields to judge by a metric;
everything it does not cover stays byte-exact.

```yaml
# tolerance.yaml
default_metric:          # optional; omitted means bit_exact
  kind: bit_exact
topics:
  /percepmin/detector/detections:
    fields:
      boxes:
        kind: bbox_iou
        min_iou: 0.5
      scores:
        kind: max_abs
        threshold: 0.05
      class_ids:
        kind: set_equal
```

```
cerulion bag play "$BAG" --resim all --verify --tolerance tolerance.yaml
```

| `kind` | Parameter | Passes when |
|---|---|---|
| `bit_exact` | none | the bytes are identical (the default) |
| `max_abs` | `threshold` (`>= 0`) | every element is within `threshold` of its recorded value |
| `max_rel` | `threshold` (`>= 0`) | every element's absolute difference, divided by the larger of its recorded value's magnitude and `1e-12`, is within `threshold` |
| `rmse` | `threshold` (`>= 0`) | the root mean square error over the field is within `threshold` |
| `bbox_iou` | `min_iou` (in `[0, 1]`) | the boxes (a flattened `[x, y, w, h]` `float64[]`) pair one to one with the recorded boxes, in any order, with every pair at or above `min_iou` intersection over union, and no box has zero or negative width or height |
| `set_equal` | none | the same set of values, in any order |
| `set_subset` | none | the recorded set is a subset of the replayed set |
| `ordered_list_equal` | none | the same values in the same positions |

Each field's metric resolves in this order: its own `fields:` entry, then a
topic-wide `metric:` (a key beside that topic's `fields:`, taking the same
`kind` and parameter), then the document's `default_metric:`. A topic-wide
`metric:` therefore covers every field of that topic, and a non-`bit_exact`
`default_metric` covers every field of every other topic, except a topic whose
schema the workspace cannot resolve, which stays byte-exact under the default (a
non-`bit_exact` topic-wide `metric:` on such a topic is an exit-4 error). A
field that resolves to `bit_exact` stays byte-exact, and so does every topic the
document does not name while `default_metric` is `bit_exact` (the default), so a
drifting sibling field is still caught. A NaN or infinity in a field under any
metric other than `bit_exact` never passes, whatever the threshold. A field past
its bound is an exit-1 `tolerance-exceeded` violation. A document in which every
metric resolves to `bit_exact` has no effect, and the run warns that it has
none.

The document is validated strictly before any node loads, and every failure is
exit 4: an unreadable file, an unknown or misspelled key at any level, a missing
or out-of-range parameter, a topic the bag's graph does not carry or a field its
schema does not have (with a suggestion when one is close), a `fields:` entry on
a topic whose schema the workspace cannot resolve, and a non-`bit_exact` metric
on a field that cannot be decoded field by field, whether named directly or
covered by a topic-wide or default metric (`max_rel` and `rmse` on a 64-bit
integer field are refused the same way, as they would lose precision).
[`examples/perception/tolerance.yaml`](../examples/perception/tolerance.yaml) is
the document behind the perception regression example.

---

## `cerulion bag play`

```
cerulion bag play <BAG> [-r|--rate N] [--loop] [--topics TOPIC]...
                        [-s|--start-offset S] [-u|--duration D]
cerulion bag play <BAG> --resim all [--verify] [-u|--duration D] [--strict-state]
                                    [--allow-param-change] [--record-out PATH]
                                    [--report PATH] [--tolerance PATH]
                                    [--feed-index-budget BYTES]
                                    [--verifier-record-budget COUNT]
```

The two lines are the two modes, and their flags do **not** mix: every illegal
combination is refused by name with the reason, never silently ignored.

| Flag | Mode | Meaning |
|---|---|---|
| `-r`, `--rate N` | playback | Playback rate multiplier. `1.0` = the recorded pace (default), `2.0` = twice as fast, `0.5` = half speed. Must be finite and `> 0`. |
| `--loop` | playback | Restart at the beginning when the bag ends, until interrupted. |
| `--topics TOPIC` | playback | Play only these topics (repeatable). A name the bag does not carry is a loud error listing what it does. |
| `-s`, `--start-offset S` | playback | Skip the first `S` SECONDS of BAG TIME (fractional accepted). Per CHANNEL, measured from that channel's own first frame: wire stamps in different channels are different producers' clocks, so there is no one bag-wide `t0` to seek against. Re-applied on every `--loop` pass. Refused under `--resim` by name: a resim re-executes from the anchor the recording carries, not from an arbitrary offset into it. |
| `--resim <NODES\|all>` | n/a | RE-EXECUTE the bag's graph instead of republishing its frames. `all` re-executes every node; a node subset is not supported and is refused by name rather than widened to `all`. |
| `--verify` | resim | Byte-compare every re-executed frame against the recording and apply the 0 to 6 exit contract. Without it, the run claims nothing and exits 0. |
| `-u`, `--duration D` | both | Cover only the first `D` SECONDS of BAG TIME (fractional accepted). Playback stops republishing a channel once it has advanced that far through its OWN timeline, and it stays stopped for the rest of the pass, because the one way a later frame reads as back inside the window is a stamp that went BACKWARDS, which is a producer RESTART (the epoch reset) rather than a new window; a resim stops re-executing a rank once a recorded boundary reaches the run's bag-time ORIGIN plus `D`. The window is half-open on BOTH halves (ONE rule, `replay_rank::beyond_duration_bound`), so `--duration 0` covers nothing and a bound EXACTLY equal to a frame's (or a boundary's) own bag-time elapsed EXCLUDES it. (One rule for both halves matters: if playback excluded at `> D` while a resim excluded at `>= D`, `bag play --duration 0` would republish each channel's first frame while `bag play --resim all --duration 0` executed nothing.) Legal in both resim modes: it bounds the RUN, not the comparison. **The bound is in TIME, not in steps**: a per-rank resim has k step axes and no shared step number, while a bound in TIME has a shared ORIGIN: `replay_rank::run_epoch_ns`, the MINIMUM first-boundary target across the ranks. That is what makes `D` mean one thing for the whole run; it does NOT make the run rank-uniform. Under free-run each rank's clock starts at its own live-loop entry, so the ranks share an origin rather than an epoch value, `D` names one wall interval measured from that origin rather than each rank's own first `D` seconds, and a rank that entered later loses more of its OWN tail. Expect per-rank `ticks_replayed` under a bound to differ (see `rank_execution` in the report). `--max-ticks` is not accepted: it is clap's unknown-argument error (exit 2), never a silently accepted no-op. |
| `--strict-state` | resim | Refuse the re-execution unless EVERY executed node's state was restored. Inert on a bag that begins at step 0: nothing is restored there. Legal in both resim modes: it is a PRECONDITION on the run, not a claim about the recording, so a neutral resim honours it too (its refusal is the exit-2 not-replay-grade arm, which neutral mode never swallows). |
| `--allow-param-change` | resim | On a bag that begins MID-RUN, resume on the param values in force even where they differ from the ones the recording names. A param is not node state, so a restore never writes one; without this flag each difference refuses the run with exit 2, one line per param naming the node, the param, the recorded value and the current value. Inert on a bag that begins at step 0. Legal in both resim modes. |
| `--record-out PATH` | resim | Write the re-executed frames to a new bag at `PATH`: one channel per graph-produced topic holding every frame the re-executed graph published, as the full wire frame stamped with the sequence and timestamp in its own header (a frame shorter than the header is written whole with sequence and timestamp 0, as the recorder does). Each channel's schema hash is the one the re-executed graph publishes: the current workspace's when it resolves, otherwise the input channel's when it was recorded under this build's hash recipe (or under the earlier one, mapped to the current hash as `bag play --resim` serves it), otherwise the hash in the topic's first frame. Provisioning is copied from the input bag's channel. Its schema name and fixed wire size are copied too when the input channel's hash, under this build's recipe, is the label; otherwise (a schema changed since recording, a legacy recipe, a node added since the recording) the channel takes the current workspace's schema name, else the input's, else `unknown`, and a fixed wire size of 0. A frame whose header names a different schema hash than its channel fails the run, so the output never mislabels a frame; a channel waiting for its first frame to learn its hash, whose first frame has no header, is labelled 0 and holds to it (a headerless frame on a channel already labelled is written under that label). The recorded external inputs a resim injects are not copied, including those re-published on a topic that another rank's graph also writes: they are unchanged and already in the input bag. A custom-type schema catalog in the input bag is carried over, pruned to the schema hashes the output's channels carry (a channel mapped from the earlier recipe is bound under its current hash, so its definition is carried; a legacy recipe's hash that no definition reproduces is not bound, so it brings no definition). The output carries no scheduler trace, so it is a recording to read or index, not a bag `--resim` can re-execute. `PATH` must not exist: an existing file (the input bag included) is refused with exit 2 and never overwritten. The file is created only after the bag's whole-run checks, so a bag they refuse leaves no file, and that refusal is reported ahead of a `PATH` that cannot be created. A run that stops after the file is created removes the partial file; if it cannot, a warning says a partial file is left at the `--record-out` path, for you to delete. Legal in both resim modes: it shapes what the run produces, not the comparison. With `--report`, the JSON gains a `record_out` field naming the written path (absent without the flag). `--record-out` and `--report` may not name the same file, however each is spelled (`out.mcap` and `./out.mcap`, or a symlink to it). A bag that cannot be finished fails a run that would otherwise exit 0 with exit 5 and removes the file. |
| `--report PATH` | resim + `--verify` | Persist the machine-readable verdict JSON. Needs `--verify`: its `passed` / `violations` fields ARE the verdict a bare `--resim` declines to make. Beside the verdict it carries the per-rank REPORT-ONLY arrays, none of which move the exit code: `rank_execution` (one entry per pass: steps executed, first/last step, and whether the `--duration` bound is what stopped it; the per-rank breakdown `ticks_replayed` sums away), `injection_anomalies` (a bag-fed topic whose injected stream differed from the recording's: a sequence the plan did not name, a schedule that over-named the stream, or recorded frames a steered schedule left unaccounted for), and `replay_input_shortfalls` (a node whose trace-driven burst asked for the next recorded frame and got nothing, so it fired on its held head). Read all three before attributing a byte mismatch to the candidate: each says the replay's INPUT differed first. A `byte-mismatch` violation's `class` keeps `index`, `first_diff_byte_offset`, `recorded_len` and `replayed_len` and adds `difference`, one object with the keys `kind` (`field`, `header`, `schema_hash`, `layout` or `undecoded`), `path`, `recorded`, `replayed`, `field_byte`, `field_char`, `byte_offset`, `region` (`fixed_section_padding`, `offset_table`, `field_framing`, `unused_variable_bytes` or `trailing_bytes`), `reason` (`recorded_frame_too_short`, `replayed_frame_too_short`, `unknown_schema_hash`, `recorded_frame_undecodable` or `replayed_frame_undecodable`, the last two whichever decoder refused the frame) and `more`. `more` is an integer, 0 where nothing else is counted (always on `schema_hash`, `layout` and `undecoded`); any other key the kind does not use is `null`. `path` is the field's path for `field`, the wire-header field for `header` and `schema_hash`, and the framed field for `layout` in `field_framing`. `recorded` and `replayed` are a JSON number or boolean where the value is one; a string value is the string itself, without quotes; anything else (`.nan`, a byte such as `0x4c`, a window of a long string) is the line's text. On `field`, `field_byte` is the byte `<k>` inside the field that the line names (`byte <k> of its opaque bytes`, `byte <k> of its bytes`, or `past the NUL at field byte <k>`, where `recorded` and `replayed` then carry the same text), and `field_char` is the `<d>` of `from char <d>`. `first_diff_byte_offset` is the first differing byte in byte order, so it can sit in another field than `path`, which follows declaration order. |
| `--tolerance PATH` | resim + `--verify` | Relax the byte-comparison per field. Needs `--verify`: there is no comparison to relax without it. |
| `--feed-index-budget BYTES` | resim + `--verify` | The bytes a fed replay's index of recorded frames is charged (default 1073741824, 1 GiB): 40 for each frame the replayed reads consume, the index's key and slot for it, and 40 for each producer label of the topics they consume, which the build reads to tell a topic's writers apart. The index holds only the frames the replayed reads consume, up to `--duration` when it is given; a replay that needs more is refused with exit 2 (`read_identity_feed_index_budget`), naming the bytes it needs, the budget and this flag. Needs `--verify`: only a verifying resim feeds reads by recorded identity (see "Read identity" below). |
| `--verifier-record-budget COUNT` | resim | The records a replay of a free-run recording holds in memory for each rank, one count for three structures separately (default 3000000; 3000000 reads take about 1 GiB): the rank's read log (a folded record of N reads counts N), the recorded frames with a wire header on the topics the rank consumes, and each pass's recorded schedule. A rank over it, where the replay feeds or gates its reads, is refused before step 1 with exit 2 over its reads or frames, naming the count, the budget and this flag; any other rank, and any pass over its schedule, runs with its re-derivation verdict stood down. `--duration` limits the read-log count to the steps inside the window. `0` is refused with exit 2. Legal with or without `--verify`. A lockstep recording is never refused or stood down by it (see "Read identity budget" below). |

Why the playback flags are refused under `--resim`: `--rate` has no wall pace to
multiply (a resim runs on the recording's own gating clock), `--loop` would not
re-execute the same starting state a second time, a resim's topic set follows
the nodes that execute rather than a filter, and `--start-offset` would need an
ANCHOR at an arbitrary instant (the graph state each worker held there), where
a resim re-executes from the anchor the recording carries. Anchors at an
arbitrary offset are not supported.

`--duration` is the one bound that crosses the line, because it answers a
question about the RUN rather than about the comparison: "how much of this
recording do I want to act on".

### What it guarantees

- **Byte-verbatim republication.** Every frame is published exactly as recorded,
  wire `sequence` and `timestamp_ns` included. A player that re-stamped frames
  would look healthy to a subscriber while lying about every timestamp a
  consumer reads.
- **Deterministic order.** Two plays of one bag publish byte-identical frames in
  an identical order: the bag's recorded (file) order, which is fixed by
  immutable bytes on disk.
- **Nothing dropped or reordered under lag.** If the machine can't keep up the
  schedule SLIPS; the frame still publishes, in order, and the slippage is
  reported at exit.
- **No per-frame allocation.** The frame path is `mmap slice → publish_raw →
  loaned SHM slot`: one memcpy (the bytes must cross from a file mapping into
  the SHM segment) and zero heap allocations in the loop.

### A recording made with the earlier schema hash

A recording made before hash recipe 4 stamps its frames with the schema hash of
the earlier recipe (its channel descriptor says `hash_recipe` 3), and a node
built with this release computes another hash for every type that holds a
variable-size nested type or a nested array. `bag play` publishes such a
channel's frames with the current hash of its type, so the node receives them.
The recording is not changed.

- **How the current hash is found.** A definition whose earlier hash is the
  recorded one is the definition the channel was recorded with, and its
  current hash is the answer. The built-in types and the definitions in the
  bag's own `__cerulion/schemas.json` are tried first, the recording's
  definition winning on a name both define; this machine's workspace
  `schemas/` folder and message store are tried only when they hold nothing
  for that hash, and only when the match is exact. The earlier hash leaves the
  layout of a variable nested type out, so a recording without the type's
  definition cannot show that the nested type is unchanged. A workspace
  definition is therefore used only when its current hash equals the recorded
  one, or when every nested type it folds is a built-in type. Otherwise the
  channel is played as recorded and the banner names it. A type that changed
  since the recording, with its definition in the recording, refuses the
  frames, which is the check working.
- **What is rewritten.** The first 8 bytes of each frame, the hash, on a copy
  reserved before the first frame. A type that kept its hash plays as it is,
  takes no part of that copy and is checked in place.
  A frame that does not carry its channel's recorded hash is not published
  and is counted as rejected in the summary.
- **What is refused.** A recorded hash that no definition reproduces, or that
  two definitions of one set reproduce with different current hashes, is not
  guessed. The banner names its topics, and `bag play` publishes their frames
  as recorded, so a node built with this release refuses them. Add the type to
  the workspace `schemas/` folder, or play the recording with the release that
  made it.

`bag play --resim` serves such a recording the same way,
from the in-memory copy described under "What a bag carries about its own
types", and the schema-drift check compares a rewritten channel by the hash it
is served with. `bag migrate` writes such a recording as a current one, with
the same mapping (see below).

### Topics already owned by a live producer are refused BY NAME

A topic's publisher slot is single-writer. If something is already publishing a
topic in the bag, the player refuses **that topic**, prints why, and plays the
rest:

```
REFUSED (not played):
  /imu: 1 publisher(s) are already publishing this topic on this machine — a bag
        player must not compete with a live producer for the same topic. …
```

Silence here would be the worst outcome: a viewer showing one topic and no
explanation for the missing one.

### Recorded RCP command channels are refused BY NAME

Plain `cerulion bag play` publishes directly into the live shared-memory
namespace. If a `std_msgs/String` channel (decided from its effective published
schema hash, including hash `0` placeholders, never from the recorded schema
name) carries any recorded RCP command envelope (a top-level JSON object with
`tool` and `args` keys), the player refuses the **entire channel** by name,
prints why, and plays the remaining channels:

```
REFUSED (not played):
  /arm/rcp/command: channel carries recorded RCP command frames; plain `cerulion bag play` refuses
        command channels so a recording cannot move a live robot driver or release its e-stop.
        Use `cerulion bag play <BAG> --resim all` to re-execute the recorded graph on a private
        shared-memory namespace (a node that drives hardware directly still does so during a
        resim, so devices must be safe to drive or disconnected).
```

Refusal applies to every frame on a flagged channel regardless of topic name,
whether a live producer or subscriber is currently attached, or whether
`--start-offset` / `--duration` excludes the command frame. `cerulion bag info
--json` also excludes refused RCP command channels from its
`play_recorded_messages` assessment. Use `cerulion bag play <BAG> --resim all`
to re-execute the recorded graph on a private shared-memory namespace, bearing
in mind that a node driving hardware directly still does so during a resim, so
devices must be safe to drive or disconnected.

### Timing

Recorded stamps come from the **producing process's clock**, and stamps from
different producers share no number line. So playback runs **one timeline per
CHANNEL**: each topic anchors on its own first frame and advances only by its
own deltas. No channel's stamp is ever compared to another's.

For a single-writer topic, one channel follows exactly one producer's clock: the
transport provisions graph topics with `max_publishers = 1` and refuses a
second, so one channel is one producing process. A `multi_publisher_topics`
channel carries several writers' clocks and uses the restart handling below.

- Every topic keeps **its own recorded rate**, whatever else is in the bag.
- All channels share one **run origin** (the wall instant the run's first frame
  was reached), and each carries its starting deficit IN FULL, so they never
  drift apart: inter-topic alignment stays accurate to the recorder's flush
  window.
- A channel within `CATCHUP_FREE_DELTAS` (16) of its own schedule publishes
  **immediately**. Ordinary write-batching deficits are bounded by the recorder's
  held budget (at most 7 frames), so they all fall inside this window and cost
  essentially no wall time. This matters more than it sounds: the player is
  single-threaded, so spacing every behind frame would be an *aggregate*
  throughput ceiling: beyond a handful of fast topics every channel falls
  permanently behind, and the playback wall grows with the topic count.
  With the free window in place the wall stays under a ceiling as topic count
  grows (the slow residual growth is the per-frame publish cost of a debug
  build, not the ceiling).

  Past that window, playback throughput depends on the workload: a bag that
  packs thousands of publishes into a few hundred milliseconds is bounded by
  raw publish throughput rather than by pacing.

  The free window has its own cost, in the other direction: the last ≤16 deltas
  of a deep backlog fall inside it and publish at loop speed rather than at the
  4x bound. So a handover's tail arrives in a short burst. That is bounded by
  construction (16 frames) and is the price of removing the aggregate ceiling.
- Only a channel behind by MORE than that window (a genuine handover backlog of
  hundreds of deltas) is rate-bounded, at **4x** its own recorded rate
  (`CATCHUP_FACTOR`), rather than dumping. A run reports how many channels
  fast-forwarded at some point: an observation about THAT RUN, never a claim
  about the recording.

  The 4x figure is a bound on reproducing a **recorded cadence**, not a universal
  publish-rate ceiling: it divides the channel's own inter-frame delta, so a
  channel whose consecutive stamps are identical has no spacing to divide and
  publishes as fast as the loop runs. That is faithful: the recording says those
  frames were simultaneous.
- A `multi_publisher_topics` channel genuinely mixes writers' clocks; its
  regressions re-anchor like a producer restart: bounded, and reported.

Backwards stamps *within* a channel are real producer restarts, and are reported
rather than hidden:

- A backwards step **re-anchors** that channel's schedule rather than
  accumulating phantom lag; the summary reports timeline restarts separately
  from machine lag.
- The run's first frame **anchors**: it is first by construction and can never
  be "late", so a healthy run reports zero slipped frames.
- A re-anchor resets the worst-slip accumulator, so the summary also reports a
  **wall overrun** (actual wall vs the recording's own duration), which nothing
  resets.
- A gap larger than `MAX_FRAME_GAP_NS` (5 s) plays as 5 s, so a recording pause
  doesn't stall playback for an hour.

**Slip without an overrun is STRUCTURAL, and the summary says so.** A recorder
writes each flush **grouped by topic** (not in global arrival order), so
publishing in recorded order legitimately reaches a later topic's frames past
their own target, bounded by the recorder's flush window. The run still
finishes on time. The discriminator is the wall overrun: slip **with** an
overrun is the machine failing to keep up and the summary advises lowering
`--rate`; slip **without** one is batch phase and the summary says no action is
needed.

A topic can therefore hold its recorded rate with **no wall overrun** while the
summary still reports slipped frames; those are the structural case above.

### Late joiners see only what follows

The player retains no late-joiner history. A viewer that attaches mid-run sees
what is published *after* it attaches; `--loop` gives it the next pass.

### Rejected frames and exit status

When `cerulion bag play` finishes with 0 frames published across all selected
topics and at least one frame rejected, it prints the summary table, prints an
error naming each topic with rejected frames and why, and exits **1**. For a
channel whose recorded schema hash is 0, the error
says the channel records schema hash 0, so no type was recorded for it, and the
frames failed wire validation against hash 0. Hash 0 does not say how it arose:
the bag may have been opened before the topic sent anything, or the publisher
may stamp hash 0 itself; for other rejections, it says the frames failed wire validation against
the channel's recorded schema hash. Frames that cannot be decoded as Cerulion wire
frames (too short for the header, an unparseable header, or `total_size`
different from the frame length) are reported as decode failures instead,
because their schema hash was never compared. One exception: on a channel
rewritten from an earlier schema hash, a frame whose header hash differs from
the recorded hash is refused before its size is checked, so it is reported as a
schema mismatch even if it is malformed. A topic with both schema hash
mismatches and undecodable frames lists each cause with its own frame count.
A mix of a fully rejected topic and empty
(0-frame) topics with nothing published still exits 1.

When at least one frame is published (partial rejection), `cerulion bag play`
keeps exit **0** and prints a `warning:` line in the summary naming any topic
where 0 frames were played and at least one was rejected, with the same reason.
`--topics` scopes the check to the selected topics.

### A non-finalized bag is refused

Playback needs the summary footer a clean recorder shutdown writes. A bag from a
KILLED recorder has none, so `bag play` refuses it loudly and names the reason;
`bag info` still reports what it can read.

---

## `cerulion bag record`

```
cerulion bag record [TOPIC]... [-a] [-e PATTERN] [-x PATTERN]
                    [-o PATH] [--duration SECS] [--schema-wait-ms MS]
                    [--run[=RUN]]
```

This is a **front-end over `cerulion bagd`**, Cerulion's production recorder,
not a second recorder. bagd already owns the listener-less data-only taps, the
`writev` MCAP writer, the backlog-aware drive loop, per-topic loss
accounting and the finalize-on-shutdown contract. This verb
derives a topic set, translates the shutdown flag and `--duration`, and renders
the summary.

### Local payload capture

`bag record` taps **this machine's** shared memory: no frame of any topic is
pulled across the network. Recording a robot's topics means running it **on the
robot** and transferring the file. A named topic that is not live here is
refused by name, with that instruction, never a silent network fallback that
would pull every frame of every topic across the wire.

Schema resolution is the one part that may use the network: when the local
schema corpus does not name a recorded channel's type, the recorder may ask
network peers for it within its budget. `CERULION_RECORD_SCHEMA_DEMAND_MS=0`
disables those lookups (see "Environment variables" in
[`docs/user-api.md`](user-api.md)).

**Mirrors are not local.** A `cerulion-netd` mirror of a remote
robot's topic IS a local `{topic}/data` service, so a raw service scan reports
it as local, which would let `bag record -a` on a desk running
`cerulion viz --robot go2` record that robot's stream into a bag labelled a
local capture. Auto-selection therefore folds mirrors out (via the same
`mirror_registry::partition_local_topics` predicate `cerulion topic list` and
vizd use). Naming one **explicitly** still records it (you asked for it), with
a loud note naming the origin robot; the capture is then of the mirror *as this
desk received it*, network loss included.

**Un-tappable topics degrade, they do not abort.** A topic whose subscriber
slots are exhausted, or whose producer exited since the scan, is EXCLUDED by
name and the rest still record (`ros2 bag record -a` behaves the same way). An
**explicitly named** topic that cannot be tapped is a hard failure instead:
silently omitting what you asked for would be worse. This narrows the window
rather than closing it: bagd's own attach is still all-or-nothing, so a producer
exiting between the preflight and that attach can still fail the run (see Known
limits).

### `ros2 bag record` parity

| ros2 | cerulion | Notes |
|---|---|---|
| `ros2 bag record <topics>` | same | |
| `-a` / `--all` | `-a` / `--all` | Topics that appear after recording starts are recorded too, from the moment the recorder attaches. Cerulion's internal channels (`__cerulion/*`, `/bagd/*`) and `cerulion-netd` MIRRORS of other robots' topics are never auto-selected. |
| `-e` / `--regex` | `-e` / `--regex` | The pattern is applied once, when recording starts. Topics that appear later are not added. |
| `-x` / `--exclude` | `-x` / `--exclude` | Narrows any selection, including an explicit list. |
| `-o` / `--output` | `-o` / `--out` | |
| `-b` / `--max-bag-size` | *(not mirrored)* | One recording is one file. Size-cap rotation is not supported: it would produce N sibling files with the coverage/health manifests in only the last one, so `bag info` on any earlier file would report a recorder that "never measured what else was live", false of a recording that measured it one file along. |
| `-d` / `--max-bag-duration` | *(not mirrored)* | Neither splitting flag is mirrored. `--duration` STOPS the recording; it does not split it. |
| `--storage` | *(not mirrored)* | Cerulion writes MCAP and nothing else. |
| `--compression-*` | `--compression none` (default) or `--compression zstd` | Controls MCAP chunk compression. Cerulion does not accept the ROS 2 flags. The reader enforces decompression limits for Zstd chunks and rejects other compression formats, including LZ4. |
| `--max-cache-size`, `--polling-interval`, `--no-discovery`, `--snapshot-mode`, `--qos-profile-overrides-path` | *(not mirrored)* | No Cerulion equivalent. |

Exactly ONE topic source is allowed: positional names, `-a`, or `-e`.
Combining them is an error, because the merge an operator would assume
("union? intersection?") is not knowable. Narrow with `-x` instead.

### `--run`: record a RUN, not a set of topics

`--run` ATTACHES the recorder to a live `cerulion graph run`. `ros2 bag record`
has no equivalent: a ROS bag describes topics, and this describes a run.

```
cerulion bag record --run                 # the one live run
cerulion bag record --run=perception      # by graph NAME
cerulion bag record --run=0x8f…           # by run id, as printed in run.json
cerulion bag record --run /odom /tf       # that run's identity, YOUR topic list
```

**`--run=<RUN>` needs the `=`.** A bare `--run` means *the sole live run*, and
every word after it is a TOPIC. Without the `=` requirement the flag would
swallow the first positional, so `--run /odom` would look for a run called
`/odom`; the last form above would be unspellable.

What the bag gains: the run's **effective `graph.yaml`**, its **`env.json`**,
its **`recorder.json`** (all three copied verbatim out of the run directory) and
a new `__cerulion/run.json` carrying the run id, the attach instant and
`attached_mid_run: true`. A run that could not write its `recorder.json`, which
holds the contract a resim judges the trace by, warns, and a bag that carries
its trace then carries no `graph.yaml` either: the bag's `run.json` names both
under `artifacts_unreadable`, `graph.yaml` as `withheld`, and the bag can be
viewed but not re-executed.

| Behaviour | Why |
|---|---|
| With `--run` alone, the run's declared outputs are the starting set | Live discovery can add other eligible topics, including topics from another graph on the same machine. |
| A declared topic with **no producer** costs that topic only | A graph legitimately holds outputs that have not fired yet; refusing the run over one would make the flag unusable. It is named on stdout and recorded in `record_coverage.json` as `declared_not_live`. |
| **Zero** live declared topics REFUSES | Nothing about the run would be captured, so a bag would be worse than the refusal. |
| Discovery is on by default when the run supplies the topic set | Set `CERULION_RECORD_DISCOVERY=off` to keep that set fixed. `--run` with `--all` keeps discovery on too. If you supply topics or `--regex`, your selection takes precedence and discovery stays off. |
| Several live runs and no id REFUSES | Recording the wrong run looks exactly like recording the right one. |
| **No** live run records standalone, loudly | An earlier `graph run` publishes no run record and is indistinguishable from no run. |
| Declared taps on a running graph are marked `attached_late` | Continuous recording excludes frames sent before each tap connects. A topic found in the initial scan can already be live even if its marker is false. |

**Scheduler trace.** Every MULTI-PROCESS `graph run` creates its per-rank trace
rings, recording or not, and declares them in its `run.json` as it creates
them. That is what makes attaching to a live run worth doing: the recorder picks
the trace up from the attach point (the partial head step is discarded, so the
trace opens on a complete step), so a bag taken off a run nobody decided in
advance to record is still re-executable. Rings created only under `--record`
would make the black box a recording-only feature, so they are created regardless.

The other consumer of those rings is the always-on rolling window every serving
graph holds; see [`docs/flashback.md`](flashback.md) for `cerulion flashback`,
what a capture carries, and the two switches that turn the black box off.

**Node-state anchors.** The trace says WHAT ran; a re-execution also needs a
checkpoint to start FROM, and those per-rank state rings admit exactly ONE
reader: a second one laps the first. So a run records whether anything is
already draining them, in `run.json` under `state_ring_consumer`
(`standing` / `none: <reason>` / absent-is-unknown), and this verb reads it. When
the run reports a standing Flashback recorder the attach DECLINES the state
plane, warns, and writes a `state_rings` verdict beside `trace` in the bag's own
`__cerulion/run.json`, where `cerulion bag info` prints it, as a `state rings:`
line. (A bag that is not a mid-run attach has no such line, which is how you
tell the two apart.) Such a bag records frames and carries no
`state_coverage.json`, so `bag play --resim` will refuse it: anchors for that
run live in the standing recorder's captures. Whether it also carries a
scheduler TRACE is a separate fact the run states under `trace_rings`: a
multi-process run declares rings and the bag gets one, and so does a
`--single-process` run of a graph whose nodes split into several executor
units, which runs them in one worker process; so does a
`--single-process --record` run of a graph that is one unit, which creates a
rank-0 ring for its own recorder and declares it (`trace_rings: declared`, same
as the multi-process shape). The monolith shapes that mint none (a plain
`--single-process` run of a graph that is one executor unit, `ros2 attach`,
`node run`, an external time source) write no `trace_rings` key
at all, so the bag reports the absence as the legacy by-omission cause and gets
neither ring nor trace. Every UNKNOWN
state proceeds instead, exactly as a manifest without the key does, and says so.

They are not free. One ring per rank reserves ~40.06 MiB APPARENT
(`65_600 + 2^20 × 40` = 42,008,640 B), plus one 106,560 B supervisor departure
ring. The segment is `ftruncate`d rather than written, so it costs a page at
first and converges on the full figure only as the ring fills.
`graph run --no-rings` declines them for a robot that would rather spend the
memory elsewhere; such a run gets frames and attachments but **no trace**, and
`__cerulion/run.json`'s `trace` field says exactly that rather than leaving a
reader to conclude the recorder lost something.

The MONOLITH shapes (`--single-process` on a graph that is one executor unit,
`cerulion ros2 attach`, `node run`) mint no ring either, and that is a decision
rather than an omission: their gating clock is WALL-driven, so a trace taken
there would carry boundaries a resim cannot re-advance to, i.e. a
`resimmable: true` that is confidently false.
Routing them onto the recording clock's discipline is not implemented.

No `bag record` flag can add a trace to a run already under way: the rings are
the run's to create, and it has already started.

A `trace` string is never inferred from an empty ring list, because an empty
list is several different facts. The run states which one in its own manifest,
under `trace_rings`.

**All three states are written.** `declared` is what every multi-process run
writes. `declined` is `graph run --no-rings`: the run had the choice and took
it. `unavailable` is a run that WANTED rings and was refused them: the
`/dev/shm` free-space gate, or a departure-ring create failure on an otherwise
plain run. The reader still keeps `absent ⇒ unknown`, because absent stays
reachable three ways (an earlier binary, one of the monolith shapes above,
or a declaration that was never written), and only `declined` and `unavailable`
license a positive claim about WHY a bag carries no trace.

| `run.json`'s `trace_rings` | Means | `trace` says | Written by this build? |
|---|---|---|---|
| `declared` | Rings were created; `rings` names them | `from the attach point`, unless a declared RANK is missing (below) | **yes**: every multi-process `graph run`, recording or not |
| `declined: <reason>` | The run DECLINED rings at launch, by CHOICE | `none: this run DECLINED …`, carrying the run's reason | **yes**: `graph run --no-rings` |
| `unavailable: <reason>` | The run wanted rings and was REFUSED, by a resource gate or a run shape whose clock cannot produce a resimmable trace | `none: this run wanted … and could not have them` | **yes**: a `/dev/shm` free-space refusal, or a failed departure ring on a plain run |
| *absent* | The run said nothing: an earlier binary, a MONOLITH shape (`--single-process` on a graph that is one executor unit / `ros2 attach` / `node run`), or a declaration that was never written | the legacy `none: the run's manifest declared no trace rings …` | **yes**, on those shapes |
| *anything else* | A state THIS BUILD does not know: a manifest written by a newer `cerulion` | `unknown: … a scheduler-trace state this build does not know (\`<token>\`) … upgrade this build to read it` | n/a: read, never written |

A present-but-unreadable value and an absent key look identical to a reader
that only asks "do I have a known state?", and they are facts about different
parties. Absent is about the **run**: it said
nothing, so the legacy cause is accurate. Unrecognised is about **this build**:
the run said something and this binary cannot read it, so the report says that
rather than reporting that the run declared no trace rings. The unreadable
token is quoted back (bounded, since it comes from a file another process
wrote) so the remedy is actionable.

Ring tags are stamped **before** the rings are created, so `rings` can name a
rank whose ring creation FAILED. That rank is recorded by number in
`declared_unavailable`, and `trace` then reads `partial: rank(s) N …`, never
`from the attach point`, which would claim a trace this bag does not carry for a
ring nothing could open. The supervisor builds that list from each worker's OWN
report, carried back through its READY sentinel, and never by inference: a rank
that made no statement is UNKNOWN and appears in NEITHER `declared_unavailable`
NOR the recorder's `--ring` set, because "this rank is unavailable" is as
positive a claim as "this rank works". Each of these strings names the CAUSE and
no flag: the reader is holding a bag, and no `bag record` flag can put a trace
into it.

`run.json` also carries `gating`, which records how the run's gating clock
advances (`quantum` / `recorded_wall` / `wall` / `polled`). It is there because
a resim judge cannot recover it from a bag: a boundary produced by a clock the
scheduler ADVANCES and one produced by a clock it merely READS are
byte-identical records with opposite meanings. Unlike `trace`, it is the
OUTCOME: a multi-process run writes the arm it asked for before its workers are
planned, then re-stamps the arm it got once its trace plane is decided, so a
run whose rings were refused reads `wall` rather than `recorded_wall`.

**`run.json`'s `trace` is the INTENT; `record_coverage.json` is the OUTCOME.**
Those two cases are the healthy ones. There is a third, and it is ordinary
rather than a corner: the run's directory is being **removed while you attach**.
A directory is deleted when the run ends, an `Ending` run stays deliberately
attachable (refusing it would make the verb race the run's own teardown), and a
ring's shared-memory name is unlinked the instant its owner drops. So a
recorder that meets an exiting run finds a manifest, or the rings it names, or
both, already gone. That costs the **trace**, never the frames: the frames are
the part that cannot be obtained later.

MCAP attachments are written when the bag is **created**, strictly before any
ring is opened, so such a bag's `run.json` was already stamped and cannot be
corrected in place. The correction is durable rather than a log line, and which
artifact carries it depends on what was lost:

| What was lost | `run.json`'s `trace` says | Where the outcome is |
|---|---|---|
| A declared ring's SHM segment | `from the attach point` (the intent) | `record_coverage.json`'s `rings_declared` + `rings_unavailable`, each ring with the transport's own error |
| The manifest itself | `unknown: … could not be read` | `artifacts_unreadable` in the same `run.json`, naming each file and why |
| The manifest, mid-rewrite | `unknown: … could not be parsed` | `run_manifest_unparsed` in the same `run.json`, carrying the bytes that were read |

The first is the split proper: `run.json` says what was intended, and
`cerulion bag info` prints the verdict:

```
trace: NONE — this recording declared 1 scheduler-trace ring(s) and could open 0.
```

`NONE` when nothing opened, `PARTIAL` when only some did. **When the two
artifacts disagree, `bag info` is right.**

The other two cannot use that channel: with no usable manifest there are no
*declared* rings, so nothing is ever recorded as unavailable and that line
never fires. `trace` therefore says **unknown** outright, because "the run
declared none" would be a claim about the run drawn from the recorder's own
failure to read it.

They stay distinct because their evidence lives in different keys, and each
`trace` string points at its own. A manifest that could not be READ leaves an
`artifacts_unreadable` entry; one that was read but would not PARSE does not
(the read succeeded) and is carried verbatim under `run_manifest_unparsed`
instead. The mid-rewrite case is ordinary rather than a corrupt-disk corner: a
run declaring its trace rings rewrites `run.json` in place, so a recorder that
attaches during that write reads an empty file. It is usually transient:
re-attaching gets the finished manifest.

A missing trace deliberately does **not** mark the coverage `INCOMPLETE`: that
verdict answers *which live producer is missing from this bag*, a different
question with a different remedy. It does withhold `coverage: COMPLETE`.

### Grade: observability, not replay

Each channel carries the **real wire `schema_hash`**, learned from that topic's
first frame: that is what makes the bag playable. The schema **name** does not
come off the wire at all, so the recorder resolves the hash against this
machine's schema corpus to get it; a hash nothing here can resolve
records `"unknown"` rather than a guessed name.

Consequences, stated plainly:

- `cerulion bag play` works fully (it validates against the hash).
- `cerulion topic echo` decodes the frames (it resolves names from the workspace
  schema store).
- **`--resim` compatibility is NOT claimed.** Re-execution needs the bagged
  graph, its env and the scheduler trace. Use `cerulion graph run --record` for
  a replay-grade bag.

A topic without a valid wire header through the whole `--schema-wait-ms` window
has its channel registration deferred until its first valid frame arrives, at
which point it is registered with its real wire schema hash and resolved name.
If no valid wire header arrives before a normal stop, finalize registers a
hash-0 placeholder channel (with 0 messages if silent, or any headerless frames
it received), whereas a recording whose recorder was killed (`SIGKILL`) does
not list topics that never received a valid frame.

### What sequence gaps tell you

Continuous recording requests zero history from each publisher. It excludes
retained frames sent before the recorder connected to that topic. For example,
if a publisher sent `/tf_static` or the robot description only at startup,
the bag may lack that state. Start recording before the first publication or
republish the state after the recorder connects.

The summary reports what the recorder observed on each topic:

- a **selected-but-silent** topic still gets a row. Zero frames means the
  recorder observed none. It does not prove the publisher sent nothing;
- a topic whose loss detection was **disabled** shows `?` rather than `0`.
  bagd zeroes the counters as unattributable when a wire-sequence anomaly
  disables gap detection, and when a topic is declared multi-publisher it never
  arms detection at all. Rendering those as `0` would claim a verification that
  never happened, so each says why: *UNKNOWN, not zero* / *UNKNOWN by
  construction*.

The summary names the bag's `__cerulion/record_health.json` attachment, which
includes `first_seq`, `last_seq`, and the reconciliation terms.

When gap detection is armed, zero detected gaps means the recorder found no
skips between the sequence numbers it observed. `last_seq` is the last
sequence the recorder observed, not the last sequence the publisher sent.
A short-lived local replacement publisher can exit before an already attached
recorder receives its final sample. Without a later sequence to reveal the
gap, `frames_lost` and `gap_events` can both stay at zero.

When you control the publishers, finish publishing but keep them alive.
Press Ctrl-C in `cerulion bag record` and wait for the `bag record finalized:`
summary before stopping those publishers. The summary does not confirm that
the final sample arrived. A delay or a publisher's recipient count does not
prove delivery. To verify capture, check the finalized MCAP for the expected
final payload on that topic. Identify the payload independently of the
recording, using a value that distinguishes the final sample from earlier
samples and samples from other publishers.

---

## `cerulion bag migrate`

```
cerulion bag migrate <BAG> [-o PATH] [--dry-run] [--yes]
```

`bag migrate` writes a corrected copy of a bag the current release cannot
re-simulate as recorded. It covers two cases:

- **Undefined graph keys.** An older bag may embed the on-disk
  `graphs/<name>.yaml` rather than the config the run executed, so a setting the
  graph format no longer defines (for example, a legacy
  `policy:` block) travels into the bag, and `bag play --resim` refuses it
  (exit 2). An MCAP attachment is sealed, so there is no way to edit it in
  place. The copy carries the same graph with those keys removed.
- **The 32-byte wire header.** A bag recorded by a release with the 32-byte
  wire header is migrated even when its graph parses, or when it has no graph
  at all (a `cerulion bag record` bag). Every whole user frame is written with
  the current 40-byte header (an untagged step tag). Readers already upgrade
  such frames as they read them, but a frame walk refuses a bag whose upgraded
  copy would pass 2 GiB; `bag migrate` upgrades one message at a time and
  writes a current copy of any size.

- A recording made with the earlier schema hash (a channel whose descriptor
  says `hash_recipe` 3, see "A recording made with the earlier schema hash"
  under `bag play`) is migrated even when its graph parses, or when it has no
  graph. Each such channel is written with the hash `bag play` serves it with:
  the first 8 bytes of every frame, the channel descriptor, which now says
  `hash_recipe` 4, and the hash binding in `__cerulion/schemas.json`. A type
  that kept its hash is rewritten too, since its descriptor changes recipe.
  The two verbs share one mapping, so a channel `bag play` serves as recorded
  is never rewritten here. The result is a bag a node built with this release
  takes with no rewrite on play.

It lists every key it would remove, with its path and its line in the embedded
document, and every topic whose frames it upgrades, and asks before writing.
`--dry-run` shows the list and writes nothing (it wins over `--yes`); `--yes`
writes without asking and is required when stdin is not a terminal.

| Property | Behaviour |
|---|---|
| Input | Read, never modified. The migrated bag is a second file, `<name>.migrated.mcap` beside the original unless `-o` says otherwise. |
| Output path | A path that already exists, or that is the input, is refused rather than overwritten. |
| Frames | Every recorded frame (user topics and Cerulion's internal streams alike) is copied with its topic, sequence, timestamps and payload bytes, in file order, except the header upgrade above. |
| Attachments | The scheduler trace and every other attachment are copied unchanged, except that the hash bindings of `__cerulion/schemas.json` for a channel recorded with the earlier schema hash name the current hash. `graph.yaml`, when the bag has one, is replaced by the corrected graph, and one new `__cerulion/migration.json` attachment records the date, the source bag's name, size and SHA-256, the keys removed, and the upgraded topics under `wire_header_upgraded_topics` (32-byte header) and `hash_recipe_upgraded_topics` (earlier schema hash). |
| The migrated graph | When the bag has one, re-rendered from the parsed config, so YAML comments and key order do not survive (the same normalization `graph run --record` applies). Your own `graphs/<name>.yaml` is not touched. |

It refuses, writing nothing, when:

- the bag's graph already parses, its frames already carry the current header
  and its channels the current hash recipe, or it has no embedded graph and
  its frames and channels are current (nothing to migrate);
- a channel was recorded with the earlier schema hash and no single
  definition in the recording or on this machine reproduces its hash. The
  refusal names the channel and its hash; add the type to the workspace
  `schemas/` folder and migrate again, or play the recording with the release
  that made it, as `bag play` does for such a channel;
- a frame of such a channel does not carry the hash its channel recorded;
- a 32-byte-header frame cannot be upgraded (shorter than the header, or
  declaring a size past its end); `cerulion bag info` counts such frames;
- the bag is not finalized (a torn bag has no attachment index;
  `cerulion bag info` reports what is readable in it);
- the graph fails to parse for a reason other than an undefined key, which is
  YAML damage a rewrite cannot repair;
- the bag already carries a `__cerulion/migration.json` attachment and still
  needs migrating (the refusal says why: the graph, the 32-byte header or the
  earlier schema hash; `bag play` still plays a recording made with the earlier
  schema hash); migrate the original recording instead;
- the bag records a channel this build's bag writer cannot register (it was
  written by a newer release); migrate with that release;
- a channel's schema descriptor, hash recipe or encoding is one this build
  cannot reproduce faithfully. A recording made with a hash recipe before the
  earlier one (`hash_recipe` 2 or lower) is one.

If the graph has simply moved on, re-recording from the current graph is the
better answer; migration is for a recording of something you cannot do again.

---

## Coverage: what a bag contains, and what it does not

`record_health.json` answers **"of the topics I tapped, what did I lose?"**. It
cannot answer **"what existed, and did I tap it?"**. A bag can finalize with
`frames_lost = 0`, truthfully, while live producers stream outside the tapped
set entirely and contribute no loss to count.
`frames_lost` also counts
headerless frames (frames with no valid wire header) that a deferred topic
received after its 4 MiB staging buffer filled with headerless frames and
before its first valid frame arrived. Those frames are dropped so the recorder
can reach the valid frame and register the topic with its real schema, and the
count makes that loss visible.

So every finalized bag carries a second, separate attachment:
`__cerulion/record_coverage.json`.

### What it says

With live discovery enabled, a new topic can join an open recording. Its tap
receives only frames published after it attaches. The recorder uses the first
frame with a valid wire header to register the channel before writing its
messages. If no such frame arrives before shutdown, its channel has a
placeholder schema.

Older recordings can report `appeared_after_bag_creation`, as in the example
below. That recorder could not add a channel after opening the file. The
missing frames are not recoverable from that bag.

```jsonc
{
  "version": 1,
  "enumerated": true,            // live-service enumeration RAN and succeeded at least once
  "discovery_requested": true,   // ...and it was asked for (vs the caller opting out)
  "enumeration_failures": 0,     // scans that failed; >0 means the list below is incomplete
  "all_channels_exact": false,   // DEPRECATED, tap mode only (a discovered channel is attach-mode); read replay_grade
  "replay_grade": "partial",     // "full" | "partial" | "observability": channels with a name AND an obtainable definition
  "tapped": {
    "/imu":      { "source": "declared",   "frames_recorded": 400, "attached_late": false },
    "/lowstate": { "source": "discovered", "frames_recorded": 91,  "attached_late": true  }
  },
  "untapped": {
    "/camera/h264": { "reason": "appeared_after_bag_creation" },
    "/bagd/status": { "reason": "excluded_internal" }
  }
}
```

- **`source`**: `declared` (the caller named it) vs `discovered` (live-service
  enumeration found it). A discovered tap is attach-mode by construction, so it
  learns its schema from the first frame.
- **`attached_late`**: the tap joined after recording started or the recorder
  joined a running graph. The marker does not count missing frames. Even a
  topic present at startup may have published before the recorder connected.
  Continuous recording excludes those earlier frames. A window-only Flashback
  may include retained frames, but cannot guarantee the start of the stream.
- **`untapped`**: every live producer that is NOT in the bag, with its reason:
  `excluded_internal`, `remote_mirror`, `budget_exhausted`,
  `appeared_after_bag_creation`, `attach_failed`. The first two are exclusions
  by RULE (the recorder's own status channel; another robot's `cerulion-netd`
  mirror) and are not counted as coverage gaps: counting them would train you
  to skim the number that matters.
- **`enumerated`**: the flag that stops an empty `untapped` list from being
  mistaken for a coverage guarantee nobody checked.
- **`replay_grade`**: `full` when every channel carries a schema name and a
  definition a reader can obtain, `partial` when some do, `observability` when
  none does. Absent on an older bag, which claims nothing either way. Read this
  rather than `all_channels_exact`, which reports only the tap
  mode and is `false` for any bag with a discovered channel, even
  a fully described one.

### How to read it

For the older manifest above, `cerulion bag info` prints the following.
The advice about widening the window applies to the older recorder:

```
record coverage: 2 topic(s) tapped (1 declared, 1 discovered); live-service enumeration RAN.
TOPIC                                       FRAMES  TAPPED VIA
/imu                                           400  declared
/lowstate                                       91  discovered  [attached after the recording started; no back-fill guaranteed]
coverage: INCOMPLETE — 1 live producer(s) existed that this bag does NOT contain:
  /camera/h264                             appeared_after_bag_creation
  appeared_after_bag_creation: MCAP channels are registered when the bag is created and are immutable afterwards, so a producer that appears later can be given no channel. Hold bag creation open longer by setting `CERULION_RECORD_DISCOVERY_SETTLE_MS=<ms>` in the recording's environment — that reaches every path, including `cerulion graph run --record`, which builds the recorder's command line itself. `cerulion bagd --discovery-settle-ms <ms>` is the same knob for a recorder you invoke by hand.
also untapped, by rule (not a coverage gap): /bagd/status [excluded_internal]
per-topic coverage detail (incl. each untapped topic's full reason) is in the bag's `__cerulion/record_coverage.json` attachment.
```

That block is the renderer's own output for the manifest above it, kept in step
by `bag_cmd::tests::the_bag_info_example_in_docs_bag_md_is_what_the_renderer_prints`.
Two rows carry more than their tag when they have more to say: a `remote_mirror`
names the origin robot or says `origin unavailable` if discovery found only
the transport marker. It means that a mirror was seen, so the topic stays
excluded for the rest of the recording. It does not say that the topic's current
producer is a mirror. An `attach_failed` carries the message: the tap could not
be opened, or it ended because the source of its frames could not be proven. In
the second case the topic can also be listed as tapped, with the frames recorded
before it ended.

A bag with **no** manifest predates the manifest itself, and `bag info` says so
explicitly: an absence of information, never a clean bill of health. A bag that
is not finalized says something different again: its attachment index is
missing, so the manifest could not be *looked at* (it may well be in the file).

### When the recorder adds topics

By default, `cerulion graph run --record` and `cerulion bag record --run`
start from the graph's declared outputs and look for other live topics.
`cerulion bag record --all` starts from every live local topic. All three
keep looking after the file opens. A directly invoked `cerulion bagd` does
the same with `--topics-json`. `--exclude` also applies to topics found later.
If the recorder finds a topic it cannot add, it names the topic in a warning
and in `record_coverage.json`.

If you name topics or use `--regex`, `bag record` selects topics
at startup and does not add new ones later. This also applies with `--run`.
For example, `cerulion bag record --run /odom /tf` takes the run's identity
but records only the two named topics. For `bagd`, use `--topic` for a fixed
selection.

### Turning discovery OFF

There are two switches, and which one you can reach depends on who launched the
recorder:

| Switch | Reaches |
|---|---|
| `CERULION_RECORD_DISCOVERY=off` | **Every** path, including `cerulion graph run --record` |
| `cerulion bagd --no-live-discovery` | Only a `cerulion bagd` you invoke **yourself** |

Use the environment switch for `graph run --record` and `bag record --run`.
Neither accepts the `bagd` flag. Only the exact value `off` disables discovery.
Any other value prints a warning and leaves the selection rule in effect.

The same asymmetry applies to the discovery SETTLE window (how long bag creation
is held open for the live topic set to stop changing):
`CERULION_RECORD_DISCOVERY_SETTLE_MS=<ms>` reaches every path;
`cerulion bagd --discovery-settle-ms <ms>` is the same knob for a hand-run
recorder.

Turning discovery off does not make a bag quieter about what it holds: such a
recording carries `enumerated: false` / `discovery_requested: false`, which
`bag info` reports as *"this bag makes NO claim about what else was live"*,
never as clean coverage.

---

## The replay contract a bag declares

A replay-grade bag (`cerulion graph run --record`) declares, in
`__cerulion/recorder.json`, the four things re-execution must not guess: the
trace stream's FORMAT, the run's COORDINATION contract, which nodes ran as
DRIVERS and how each input queued its frames.

| Key | Answers |
|---|---|
| `trace_format` | "Can this binary decode my trace records at all?" A reader refuses a bag stamped ABOVE its own supported version, rather than decoding a stream it does not understand |
| `coordination` | "Which execution contract was I recorded under?": `lockstep` or `free_run` |
| `node_external` | "Which of my nodes ran as `external` (driver) nodes?": a map of node id to `true` or `false`, one entry for every node of the recorded graph but its `ros2:` entries, `true` where the loaded node declared the `external` policy. A resim judges drivers by it and refuses a build that declares any node differently (exit 2, naming each node). ABSENT on a bag recorded before the key existed: the build you replay declares the drivers, and a warning says so. A value that is not such a map (`null` included), or one that names a node the embedded graph does not run or leaves one out, is refused with exit 2. A Cerulion older than the key reads the bag and ignores it |
| `node_inputs` | "How did each of my inputs queue its frames?": a map of node id to a map of input name to `{"backpressure": ..., "depth": ...}`, one entry for every node of the recorded graph but its `ros2:` entries, holding every input the graph wires it. `backpressure` is `block`, `drop_oldest` or `sample(N)` and `depth` the queue depth, as the run read the input: the graph's `backpressure:` and `depth:` keys where it sets them, the node's `#[input]` declaration otherwise. A `--verify` resim allows for a `block` input holding a producer in its own worker process only where this map names the input `block` at the depth the build you replay gives it; any other such input's slot is judged as if nothing held its producer. A `block` input in another worker process stands its producer down whatever this map says, by the split-edge rules of [`docs/replay_determinism_footguns.md`](replay_determinism_footguns.md). ABSENT on a bag recorded before the key: a `block` input counts only where the embedded graph sets both `backpressure: block` and `depth:` for it. A value that is not such a map counts as absent. A Cerulion older than the key reads the bag and ignores it |

`recorder.json` also carries `env_names_left_out`: how many environment
variables the bag's `env.json` left out because their name is not valid UTF-8,
`0` when none was. It is data, not part of the contract: a replay does not read
it. A bag recorded before the count has no such key.

### The `coordination` contract, and what each reading does

| Stamp | Bag it came from | Behaviour |
|---|---|---|
| **absent** | Any bag recorded before the stamp existed | Treated as `lockstep`, and the verdict SAYS the inference out loud: `coordination: lockstep (inferred: no coordination stamp)`. An absence is not a claim, so it is never printed as though it were one |
| **`lockstep`** | The barrier multi-process path, and every MONOLITH recording (a monolith is the degenerate one-rank lockstep timeline, so it stamps the same word) | The original contract, unchanged: one authoritative clock, cross-rank boundary equality, single-anchor mid-run resume |
| **`free_run`** | The free-run multi-process path: per-rank wall-faithful boundary streams sharing only the GO epoch | Re-executed **per rank**; cross-rank boundary equality is not applicable and is not checked. Such a bag also stamps a `trace_format` past 3, so an older binary refuses it rather than silently applying the lockstep contract to a stream built to violate it. See [`docs/multi_process.md`](multi_process.md) |
| **anything else** | A newer recorder, or a hand-edited bag | **Exit 2**, naming the value. Deliberately NOT inferred to lockstep: an unknown coordination is precisely the case where a guess is a silent mis-replay |

**Because every NEW bag stamps the key explicitly, an ABSENT key means exactly
"recorded before the stamp existed".** That is what makes the inferred reading safe to print as a
fact rather than a hedge.

**A `free_run` bag is what a multi-process `graph run --record` produces by
default.** The reader re-executes such a bag PER RANK. A `lockstep` stamp means
one of two things: the run opted out with `CERULION_EXECUTION_MODE=lockstep`,
or it was a MONOLITH recording (`--single-process --record` of a graph that is
one executor unit; a monolith has no ranks); the `lockstep` row above covers
both. A `--single-process --record` of a graph whose nodes split into several
units runs them in one worker process and stamps `free_run`, one rank per unit.
The variable is an execution-mode switch rather than a tuning knob; see
[`docs/multi_process.md`](multi_process.md) for the contract. All four rows
describe current behaviour.

**A bag from a newer Cerulion is refused with the upgrade remedy.** A resim
refuses (exit 2) a bag stamped with a `trace_format` above the highest this
build reads, and a bag whose `coordination` stamp this build does not know at
a format it reads, before it reads the bag's graph or any trace record. The
message says a newer Cerulion recorded the bag, adds
the bag's `cerulion_version` in parentheses when it is a plain version token
(ASCII letters, digits, `.`, `-` and `+`, at most 64 bytes) whose
`MAJOR.MINOR.PATCH` is above this build's, names the format
or the stamp and this Cerulion's version, and ends
`Upgrade Cerulion to replay it.` The recording is sound, and an upgraded
Cerulion replays it. On 2.1.0 or an earlier release the same refusal names the
newer scheduler-trace format, or the unknown `coordination` stamp, and then
calls the recording corrupt or hand-edited and says to re-record it. That
recording is sound too: upgrade Cerulion to replay it.


**A stamp never under-claims, which means every bag this build writes with a
`recorder.json` stamps 13.** (A bag with no recorder attachment carries no
stamp at all and reads as the "absent" row above, not as a 12; a
`cerulion bag record` without `--run` pushes none.) The rule: a
bag is stamped at whatever format a reader needs in order to decode everything
in it. Eight encodings set the number; the last five, read identity, batch
frames, checkpoint stops, window heads and node stops, have their own sections below. Every kind-6 record carries a
READ-SITE ROLE (`ReadSiteRole`, bits 14..16 of the record's meta word), and
reading those bits as roles is exactly what `trace_format` 5 means. The
recorder also FOLDS a run of consecutive identical reads into one counted
record, and reading that count is what `trace_format` 6 means. The recorder
also writes a kind-6 record at every gated consult a replay of the bag also
makes, an empty boundary drain's `none` record included, and reading a `drain`
role on a `none` record as that empty consult is what `trace_format` 7 means,
and producer annotations on every edge (before every read of a multi-writer
edge, once per writer run on a single-writer one) are what `trace_format` 8
means, a `batch_frame` record for each frame a multi-frame read consumed
besides the one it served is what `trace_format` 9 means, a stopped flag in
every complete checkpoint part of a node the scheduler had stopped is what
`trace_format` 10 means, a writer annotation at every read site's first
read that serves a frame after each checkpoint, with bit 0 of the next step
boundary's
`global_level` saying so, is what `trace_format` 11 means, and a NODE-STOP
record (record kind 7) after every fire that stopped its node is what
`trace_format` 12 means, and a read record for every single-frame take is
what `trace_format` 13 means.
(The one empty consult it does not record is a burst's between-fires refill,
whose empty answer ends a burst a replay does not re-derive.) Every bag this
binary writes is a format-7 bag, lockstep or free-run, folding on or off (a
fold-off stream's run words are structurally zero, which a format-7 reader
decodes as one occurrence each), since read identity every such bag is
format 8, since batch frames format 9, since checkpoint stops format 10,
since window heads format 11, since node stops format 12, and since
single-frame takes format 13. A bag
stamped 3 or 4 was recorded before the role bits existed: 4 when it is free-run
or its trace carries something a format-3 reader cannot decode, else 3. This
build writes neither.

Nothing REFUSES an older stamp. A format-5 bag replays with every record read
as one occurrence (the run count's half of the word is structurally zero
there). A bag stamped below 7 replays with its recorder's SILENCE at an empty
consult adopted: the replay stages no record there either, so the two logs hold
the same positions, and a consult its read gate holds no position for is the
reported `unplanned_consults` count rather than a divergence. A format <= 4 bag
replays with every
read-site rule on its pre-roles arm (the bits were never written, so
`read_site_role` decodes `Unstamped` and the KIND is the site vocabulary). What
the raised stamp costs is a bag this build writes being unreadable by a binary that
predates the format it stamps, which is the refusal the version gate
exists for.

The two-bit role subfield carries THREE sites: `drain` (1), `body` (2) and
`peek` (3), the last being a scheduler read that popped a frame to look at its
stamp and parked it as the per-set Sync matcher's `next_head`. Format 5
defines all three roles, so no bag on disk changes meaning. The field is full:
a fourth site needs a wider subfield and a format bump. See `docs/read_log_forensics.md` for the role
table and what each `(kind, role)` pairing means offline.

### Read identity (`trace_format` 8) and batch frames (`trace_format` 9)

A format 8 recording names, for every read on every edge, the frame it
served. The read record carries the frame's wire sequence, and the writer is
named by a PRODUCER annotation whose token is a 64-bit hash of the writer's
port id. A multi-writer edge (a `multi_publisher_topics` topic, or one no graph
node produces) carries an annotation before every read, as it has since the
annotation existed. Every other edge carries it once per WRITER RUN: the
recorder stages it before a read whose writer differs from the writer of the
last annotation on the same read stage and read site, and every later read of
that site up to the next annotation was served by that writer. A read site is
the node body's reads, or the scheduler's trigger drain and `Sync` peek
together, so a reader that splits an input's records by site finds each read's
annotation in its own split. A single-writer edge therefore carries one
annotation per read site per checkpoint window: the recording's first window,
and from format 11 each window that begins after a checkpoint (see "Window
heads" below). Before format 8 only
multi-writer edges carried the annotation. A reader below 8 decodes such a
stream (it strips annotations before comparing) but would replay it by
re-creating each consumer's queue, so the stamp moves and that reader refuses
the bag.

A format 9 recording also names every OTHER frame a multi-frame read
consumed. Before a read that popped more than one frame the recorder writes one
`batch_frame` record (outcome kind 8) per consumed frame the read does not
name, in pop order, each carrying that frame's wire sequence. On a multi-writer
edge each batch frame carries its own writer annotation; on any other edge it
is attributed to the writer of its run, as a read is, with an annotation only
where the writer changes. They are written only when all of
them and the read fit in the read stage's window; a batch deeper than that (a
queue another consumer provisioned deeper than this input's declared depth, say)
keeps its read record, which then names only its newest frame, and a fed replay
refuses that read by name. A batch's frames need not be
consecutive: on a `drop_oldest` queue a writer can refill and overflow the
queue while the node's callback runs between two receives of one batch, so a
depth-two queue can hand one batch 1, then 19 and 20 (2 to 18 evicted while the
callback for 1 ran). A reader below 9 does not know outcome kind 8, so the
stamp moves and that reader refuses the bag. A replay of a bag below format 9
stages no `batch_frame` record either, as its recorder staged none, so the two
read logs hold the same positions.

On a single-writer edge the read log grows by one record per read site per
checkpoint window, and its stage holds its plain bound plus two records (one
run-opening annotation per read site); a read of the run equal to the run's
first read folds into it. A multi-writer edge's records and its stage's pair
factor of two are what they were before format 8, so a replay of any bag
stages the recording's records on it and truncates at the same rim.

`cerulion bag play --resim all --verify` replays a free-run bag at format 8 or later with
**private per-input feeds**. Every read stage of the re-executed graph (a
node's body read, and its trigger drain where it has one) subscribes to its own
service,
`/__cerulion/replay_feed/<replay id>/<node digest>/<input index>/<body|drain>`,
and nothing else publishes there. The replay id is `u` and the 32 hex digits of
an iceoryx2 unique system id, which packs the process id, the creation time to
the nanosecond and a per-process counter, so two replays sharing an iceoryx2
config, in separate PID namespaces included, share a feed only when both mint
their id under one process id at the same nanosecond with the same counter. The
node digest is 16 lowercase hex digits of the FNV-1a hash of the node id, so a
feed name is at most 86 characters whatever the node id's length, inside the
249 character topic limit. When a read is about to pop, the replay publishes
onto that service exactly the frames the recorded read consumed, found in the
bag by `(writer, sequence)`: a multi-writer topic's frames carry the
recorder's per-frame producer labels (`__cerulion/frame_producers`), and a
topic with no label had one writer. That holds only when the replay reads the
whole label stream: when the stream cannot be read or ends in a read error,
holds a record this build cannot decode or one naming a channel the bag does
not declare, or the bag declares no label channel, a read of a topic with no
label is refused, since the frame at its sequence could be another writer's.
A read that popped several frames is fed
its `batch_frame` frames and then the frame it served, each by its own writer
and sequence; nothing is counted back from the served sequence. Live
evictions, several consumers of one topic and several writers on one topic
then change nothing about what a replayed read sees. Every frame of one feed
leaves the replay's one feed port, so a fed read keys each frame on the writer
the recording names for it: a `drop_oldest` input counts evictions and raises
its `#[on_event]` events per recorded writer, as it does per writer live, and a
callback read's `ReceivedMessage::origin` is that writer's token.

The replay first collects the `(writer, sequence)` of every frame the replayed
reads consume (only the steps inside `--duration` when it is given) and indexes
only those frames of the bag: one sorted key and one slot per frame, 40 bytes
on a 64-bit build. The budget, 1 GiB or `--feed-index-budget <BYTES>`, is
charged those bytes and 40 bytes for each producer label of the topics the
reads consume, which the index build reads to tell a topic's writers apart. A
replay whose reads need more is refused after the labels are read and before
the bag's frames are walked (exit 2, `read_identity_feed_index_budget`), naming
the bytes the reads need, the frame identities and labels they are charged for,
the budget and the flag.

A replay of a free-run recording also holds in memory, for each rank (one
process or executor unit of the recording), three things, each bounded
separately by one count, `--verifier-record-budget <COUNT>` (default 3000000):

- the rank's read log, the reads of the rank, a folded record of N identical
  reads counting N;
- the recorded frames with a wire header on the topics the rank consumes, the
  frame index, which also bounds the walk that attributes the frames of a
  `multi_publisher_topics` topic to their writers (above);
- each pass's recorded schedule, the fires plus the reads it accumulates step
  by step.

`--duration` limits the read-log count to the steps inside its window, and the
schedule accumulates only the steps the replay runs. The frame index still
covers the whole recording, so `--duration` does not help over a frame-index
refusal. The verifier holds about 330 bytes for each read at its peak, so 3000000
reads take about 1 GiB, the same size as the `--feed-index-budget` default,
and the frame index and the schedule's fires take memory on top of that; raise `--verifier-record-budget` on a host with more memory. `0` is a
usage error (exit 2), and the flag without `--resim` is one too. It is legal
with or without `--verify`. A separate bound of 200000 reads inside one step,
a guard against a corrupt recorded run count, is not tunable, and raising the
flag never raises it: a step over it is never expanded, and the rank's read log
is declined as `verifier_declined_read_log_fold_run`, refused or stood down
like a rank over the budget, with a re-record as the remedy. A lockstep recording replays on its one gating clock,
plans no read from the bag and takes no census, so this budget does not limit
its replay; the frames that attributing a `multi_publisher_topics` topic's
frames to their writers needs, above, are bounded by the same flag and apply to
it as to any replay. A free-run rank over the budget is refused only where
the replay feeds or gates its recorded reads:

- A `--verify` of a recording at `trace_format` 8 or later feeds every read,
  as above, so a rank that consumes any topic is refused (exit 2): over the
  reads before the replay's first step, with `read_identity_unplanned`, and
  over the frames before the rank's first step, with
  `read_log_budget_declined`.
- Any other replay of a free-run recording, a resim without `--verify` or a
  `--verify` of a recording below `trace_format` 8, gates only the reads of a
  topic that one rank both produces and consumes and no other rank writes,
  such as a topic inside a `process_groups:` group holding its producer and
  its consumer. A rank that consumes such a topic is refused before its first
  step (exit 2, `read_log_budget_declined`).

Neither refuses a rank over the frames when the recording holds no read of
that rank. A rank that is not refused runs, and a warning names the count and
the budget. Its re-derivation verdict stands down with a note that names the
cause (`verifier_declined_read_log_budget`,
`verifier_declined_frame_index_budget` or, always a stand-down,
`verifier_declined_schedule_budget`) and the count, and where it injects
recorded topics, they fall back to the recorded-clock injection window, so the
frame comparison on the topics it produces is declined, neither passed nor
failed (`declined_frame_comparisons`). The read-log verifier still compares
the rank's reads with the recording, so under `--verify` a read the fallback
moves is reported as an edge-read difference (exit 6).

A refusal names how many reads or frames the rank holds and the budget. A read
refusal also names the step of the first read past the budget and that step's
time into the rank's recording, counted from the rank's first step in the bag,
so on a bag that begins mid-run it is time into the bag, not into the run. The
remedy it prints for the read log is: "This replay holds each rank's read log
in memory up to this budget; raise it with `--verifier-record-budget <COUNT>`,
bound the replay with `--duration`, or replay a shorter recording of this
graph." For the frame index it is: "This replay holds the frames each rank
consumes in memory up to this budget; raise it with `--verifier-record-budget
<COUNT>` or replay a shorter recording of this graph." For the schedule it is:
"This replay holds each pass's recorded schedule in memory up to this budget;
raise it with `--verifier-record-budget <COUNT>`, bound the replay with
`--duration`, or replay a shorter recording of this graph."

The read-log budget lasts the budget divided by the rank's reads per second:
one input read at 240 Hz lasts about 3.5 hours at 3000000, and 16 inputs at
240 Hz about 13 minutes.

What cannot be fed is refused by name before the first step (exit 2), with the
node, the input, the writer and the sequence:

| Cause (`--report` code) | Meaning |
|---|---|
| `read_identity_frame_missing` | The bag holds no frame of that writer at that sequence: either the bag's frames of that writer begin at a later sequence (the recorder's taps attached after it, or the window dropped earlier frames), or the recorder lost a frame between held sequences |
| `read_identity_absent` | A read popped frames and no annotation named their writer, or a read or a `batch_frame` record on a multi-writer edge carries no annotation of its own. On a bag recorded below format 11 that begins mid-run, the message says the read continues a writer run the bag does not hold and to record the run again |
| `read_identity_writers_indistinguishable` | Several recorded frames carry one writer and one sequence; a gateway that republishes several remote writers under its own port produces this |
| `read_identity_batch_unattributed` | A read popped several frames and the recording does not name each one: a bag recorded below format 9, or a batch deeper than its read stage's window, names only the newest |
| `read_identity_batch_miscounted` | The recording names more frames for a read than it popped: a `batch_frame` record before it belongs to no frame it consumed |
| `read_identity_decimated_unattributed` | A `sample(N)` read dropped the frames it popped and names none of them |
| `read_identity_frames_unattributed` | An unlabelled topic's reads name more than one writer |
| `read_identity_labels_unread` | The topic carries no writer label the replay could read and the bag's label stream was not read in full, so the topic may have had several writers |
| `read_identity_frame_claimed_twice` | Two reads on one read stage claim the same frame of one writer, which a queue hands to one pop only |
| `read_identity_ungateable_stage` | A stage the read gate cannot drive |

A single-frame take inside a replayed node (`try_receive_one` and
`try_receive_one_owned`, the read path of an rmw `take`) is fed like any other
read from format 13 (see "Single-frame takes" below). On a bag recorded below
format 13 a take has no recorded identity: a `--verify` replay reports it as an
edge-read divergence (exit 6, `unrecorded_take`), and refuses an input whose
only reads are takes before the first step, since the bag holds no read to
feed it (`read_log_no_coverage`, exit 2).

A graph with `ros2` nodes is fed like any other. A resim never re-executes a
`ros2:` entry: its frames are recorded inputs of the native nodes that read
them, and those reads are fed by recorded identity. What the ROS 2 process
itself took is not replayed by `bag play`; `cerulion ros2 run
--replay-deliveries` replays one ROS 2 process from its own delivery log
([ROS 2 replay](ros2_replay.md)).

**Graphs `--verify` cannot feed yet.** These shapes are refused rather than
fed:

- A `sample(N)` input whose gate dropped frames
  (`read_identity_decimated_unattributed`): the decimated read names the last
  accepted frame, not the frames it popped and dropped.

- On a bag recorded below format 9, a read that popped several frames, and on
  any bag a batch deeper than its read stage's window
  (`read_identity_batch_unattributed`): the read names only its newest frame.
- A bag that starts mid-run (a `bag record --run` attach, a lapped ring, a
  Flashback window) and was recorded below format 11: on a free-run bag with
  one worker rank, a read that continues a writer run begun before the bag's
  first step names no writer (`read_identity_absent`), and the message says to
  record the run again. From format 11 a bag that begins at a checkpoint names
  the writer of every read in it and is fed. A free-run bag with several worker
  ranks is refused by every replay, `--resim all` included, since per-rank
  resume anchors are not supported. On any mid-run replay (lockstep or free-run,
  with or without `--verify`), a re-executed single-writer topic whose recorded
  frames begin after an earlier frame that the resumed trace reads is refused by
  name before step 1 (exit 2), naming the topic, the resumed step, the missing
  read sequence and step, and the first recorded sequence, instead of seeding
  the publisher from a later frame. Topics written only by external (driver)
  nodes are recorded inputs and are excluded from this check.

 Replay such a bag with `--resim all` and no
`--verify`, which re-creates each consumer's queue and labels its reads best
effort. A free-run bag that starts mid-run replays this way only when it holds
one worker rank.

The `--report` JSON says how reads were fed, as `read_identity`: fed by
recorded identity (with its read and frame counts), or best effort for a bag
recorded before format 8, a lockstep bag, and a resim without `--verify`. The
terminal verdict prints a line only for best effort, `reads: best effort, no
read identity (<reason>)`, because that narrows what the verdict covers. A
resim without `--verify` keeps each consumer's queue so a changed node's own
frames reach its in-rank consumers.

### Checkpoint stops (`trace_format` 10)

A format 10 recording states, in every complete checkpoint part, whether the
scheduler had stopped the node at that boundary: a node that returned
`NodeError::Fatal` carries the stopped flag in its framework section (section
version 5, bit 0 of the flags byte after the epoch floor), and a complete part
without it states a running node. A resim of a bag that begins after a
checkpoint keeps each node it states as stopped stopped: the node is not
fired, each `block` slot it held as a consumer starts released, the schedule
check expects no fire of it, and it is left out of the pre-anchor frame cap,
the backlog check and `anchor_pending_fires`; a topic only stopped nodes
produce needs no sequence seed. `resume.stopped_at_anchor` in the
`--report` JSON names those nodes. A bag that fires such a node in the steps
the resim executes contradicts itself and is refused before the first replayed
step (`bag internal consistency check failed`, exit 2).

A stopped node's per-message FIFO trigger input with the default `drop_oldest`
backpressure takes one more frame after the stop, when one arrives, and then
reads nothing; a later checkpoint states that frame as the node's one
unconsumed arrival, and the resim keeps the frame held, so that input reads
nothing in the resim either. A `block` or `sample(N)` trigger input of a
stopped node reads every frame at every step, in the recording and in the
resim alike. A node stopped at the checkpoint's own step by a fire that never
read its `drop_oldest` trigger input (possible only for a node not built with
`#[cerulion_node]`) holds a frame the checkpoint does not state, and a
`--verify` of the resim reports a read-log difference at that input's first
read.

The flag is a positive claim at any format, so a part that carries it states
the stop on a bag below 10 too. Below 10 a part without it states nothing, and
so does a node with no complete part at any format (a node that saves no
state, or a skipped or torn part): the resumed replay judges such a node as it
did before format 10. A reader below 10 reads past the flag and would judge a
node stopped before the checkpoint as one that owed fires, so the stamp moves
and that reader refuses the bag. A later section version can define more flag
bits, which this build reads past; a change to what they mean for a resim
comes with a new `trace_format`, which this build refuses with "Upgrade
Cerulion to replay it."

### Window heads (`trace_format` 11)

At the end of every step a checkpoint is due at, the recorder reopens every
read site's writer run, so each site's first read that serves a frame in the
next checkpoint window stages its writer's annotation again, and the next
step's STEP_BOUNDARY record sets bit 0 of its `global_level`
(`STEP_BOUNDARY_FLAG_RUNS_REOPENED`). A bag that begins at a checkpoint, such as
a Flashback capture whose window starts after the run's first reads, therefore
names the writer of every read it holds, and `--verify` feeds a free-run bag of
one worker rank that begins mid-run by read identity. A replay reopens its own
read stages before the step whose recorded boundary sets the bit (in a lockstep
bag, the nodes of the rank whose boundary sets it), so its stages hold the same
records as the recording's at each window head. A bag stamped 11 or later
whose boundary sets any other bit is refused before the first step (`bag
internal consistency check failed`, exit 2). A reader below 11 never reopens
its stages and does not read the bit, so the stamp moves and that reader
refuses the bag.

Two limits that held only in a recording's first window now hold at every
checkpoint window, on bags recorded from the start too. A writer switch on a
single-writer edge opens a third run in a window whose two read sites already
opened, and a stage near its rim drops that annotation and its read as one
pair. The overflow marker it leaves refuses every free-run replay whose read
gate drives that stage before its first step, `--resim all` included
(`read_log_record_dropped`, exit 2). A multi-frame read whose frames do not
fit below the rim after the window's openings names only its newest frame,
which `--verify` refuses (`read_identity_batch_unattributed`, exit 2).

### Node stops (`trace_format` 12)

A format 12 recording holds every stop the scheduler made: the fire that
stopped a node (a `NodeError::Fatal` return, a tick panic or a node entry found
poisoned, or the consecutive-panic breaker) is followed, on its rank's trace
ring, by a NODE-STOP record, record kind 7 in the 40-byte layout. Its `step`,
`fire_time_ns`, `node_idx` and `global_level` are those of the stopping fire,
`duration_ns` is the cause (`1` fatal error, `2` entry poisoned, `3` disabled
after consecutive panics) and `reserved` carries the rank. The stop's position
in its step's burst is the number of that node's FIRE records of the step on
its rank up to the stop record. A node stopped by a fatal error or by the
breaker fires no more; a poisoned node keeps firing with its tick skipped, so
its FIRE records go on after its stop record.

A resim of a format 12 bag holds each re-executed stop to the recorded one at
every step it executes. A stop at another fire of the burst or for another
cause, a recorded stop the re-execution does not make, and a re-executed stop
the recording does not hold are each a fire-schedule difference (exit 6 under
`--verify`), reported when the fire comparison finds no other difference, as
in `fire-schedule divergence: rank 0 step 4: the recording stops node 'sink' at
its fire 1 of the step (returned_fatal_error), and this re-execution does not
stop it there`. The schedule check judges each node by its recorded stop, so
it owes a node no fire after a recorded fatal or breaker stop whether or not
the re-execution stops it. The stops of an `external` (driver) node are not
compared, because a resim never gives a driver its device. A stop the resim
makes in a short rank's tolerated ragged tail is tolerated with the re-fire
that made it, under the same window as the fire comparison.

A NODE-STOP record whose cause is none of the three is refused (exit 2). For
a bag stamped past the formats this build reads, the resim never reaches its
records: `cerulion bag play --resim` refuses it by its format first, saying a
newer Cerulion recorded it and to upgrade. In a bag stamped 12 or below, the cause
cannot be a newer writer's, since a format at or below this build's defines no
other cause, so the bag is corrupt (`bag internal consistency check failed`).
A Flashback capture that holds one is not resimmable, and its
`anchor.resimmable_reason` reads the capture's own stamp: a newer or foreign
writer's cause, with the upgrade remedy, past the formats this build reads,
and a corrupt trace at 12 or below.
Four more stop records are refused before the first replayed step as a
corrupt bag (`bag internal consistency check failed`, exit 2): one stamped
with a rank the bag has no trace manifest for, and three shapes no recorder
writes: a stop record that does not directly follow, on its own rank, the
FIRE record of the fire that stopped its node; a second stop record of a node
that already stopped; and a stop record in a bag stamped below 12 or with no
trace format stamp.

Below 12 the trace holds no stop record, and a resim judges stops as before:
by the re-execution, and by the checkpoint a resumed bag begins at. A reader
below 12 does not define record kind 7: its record walk, which runs before its
version gate, refuses the first stop record as an unknown record kind (exit 2,
saying to upgrade cerulion), and its version gate refuses a format 12 bag that
holds no stop record.

### Single-frame takes (`trace_format` 13)

A format 13 recording records every single-frame take on a graph-wired input
(`CerulionSubscriber::try_receive_one` and `try_receive_one_owned`) as a read:
a `Taken` record (popped 1) for the frame a take delivered, after its writer's
annotation when the take opens a writer run, and a `NoFrame` record (popped 0)
for a take that found its queue empty, both under the `Body` role. A take on a
`block` input pays the credit word for every frame it removed, and a take that
finds its queue empty clears what the word still counts, as a drain does.
`Taken` is not `Served`: a take leaves the frames behind the one it delivered
queued, a latest-value input included, where a `Served` read of a latest-value
input drains its queue to the newest frame. So `--verify` counts a `block`
slot one frame lower per take, and never as emptied by one.

A `--verify` replay feeds each take the frame its recorded read took, by writer
and sequence, and holds it to that read: a take the re-execution does not make
is `never_arrived`, a take of another frame is `sequence_mismatch`, and a take
where the recording took nothing is withheld, so the frame stays in its queue.

Below 13 a take recorded nothing and paid nothing, and a replay of such a bag
takes the same unrecorded path: it stages no record for a take, asks no read
gate and pays no credit word, so its read log and its credit words match the
recording's. A reader below 13 refuses a format 13 bag by its version gate.

### The kind-6 annotations ride INSIDE the record kind

The read log's two annotation kinds, the OVERFLOW MARKER (outcome kind **6**)
and the PRODUCER TOKEN (outcome kind **7**), are *outcome* kinds in the low
half of a READ-OUTCOME record's packed field. They are **not record types of their own**,
and that encoding has two consequences:

- the record-type gate hard-refuses every record kind it does not define
  (4, 5 and from 8 on) **regardless of the stamp**, so a record type of their
  own would push every marker-bearing or
  token-bearing LOCKSTEP bag up a format. A format bump is for a WIRE change,
  which is what the role bits and run folding each are; an annotation a reader
  can pass through is not one;
- inside record kind 6, a reader that predates the annotations passes both
  through, decodes every field to the value the writer meant, and renders the
  kind as `unknown(6)` / `unknown(7)`. It reports rather than refuses.

Both annotations appear on LOCKSTEP bags too (the truncation residual and
multi-publisher edges exist under current recording), so they are carried
inside record kind 6 rather than as record types of their own. What each one
means, and how to join them offline, is
[`docs/read_log_forensics.md`](read_log_forensics.md).

---

## Schema resolution for viewers

**Resolution keys off the wire HASH, never the recorded name.** A viewer decodes
a frame by its `WireHeader.schema_hash`; a bag's schema NAME never reaches it.

### What a bag carries about its own types

A Cerulion MCAP schema record carries a 20-byte descriptor (recipe +
`schema_hash` + fixed size + the wire header version its frames were recorded
with) plus the qualified schema name. A bag recorded before the header grew to
40 bytes carries the older 18-byte descriptor, which means 32-byte headers:
every reader (`bag play`, `bag play --resim`, `bag migrate`, the Python
`open_bag`) upgrades those frames to the current layout as it reads them, with
an untagged step tag, so its frames reach every consumer in the layout a current
recording has. A message stream (`bag migrate`, `messages()`) upgrades one
message at a time. A frame walk (`bag play`, `--resim`, the Python frame
iterator) builds one upgraded copy of the bag's user frames on its first walk,
reserved at its exact size and held for as long as the bag is open, and refuses
a bag whose copy would pass 2 GiB, naming `cerulion bag migrate`, which writes a
current copy of any size. A channel recorded with the earlier schema hash
(`hash_recipe` 3) joins that copy, with its hash rewritten to the current one
(see "A recording made with the earlier schema hash" under `bag play`), and the
same limit applies; the refusal then names `bag play` without `--resim`, which
holds none of them, and `bag migrate` writes a current copy of any size with
the hash mapped as `bag play` maps it. `bag info` reads the recorded
bytes and builds no copy; it reports how much a walk would hold and which
topics `bag play` would publish with another hash.

The descriptor is per-CHANNEL and cannot hold a schema CLOSURE: `unitree_go/LowState` needs
`unitree_go/BmsState` and friends, which are not channels of the bag at all. So
the definitions ride ONE bag-level attachment, `__cerulion/schemas.json`,
alongside `__cerulion/recorder.json` and `__cerulion/record_health.json`:

| Field | What it is |
|---|---|
| `docs` | The verbatim `.msg`/YAML text of every CUSTOM type the recording's frames use, closure-complete (each doc names the others it references) |
| `hashes` | `schema_hash` → qualified name, for every type the recorder could resolve, built-ins included |

**Built-in text is deliberately omitted.** Every Cerulion binary compiles
`native_ros2_messages` in, so shipping `sensor_msgs/Image`'s text would be bytes
nobody reads. Their `hashes` binding is written anyway: it costs tens of bytes and is
what turns an `unknown` channel name into `sensor_msgs/Image` in every standard
MCAP reader.

The recorder resolves against the workspace `schemas/` store, the workspace YAML
schemas, and the built-in corpus (the SAME corpus `topic echo` decodes against),
plus `DDS_BRIDGE_CONFIG`'s `msg_dirs` when set. What lands in the bag is the
CLOSURE of the hashes actually recorded, so a robot holding 85 vendor types and
recording four carries four plus what they reference.

**Both record verbs carry it.** `cerulion bag record` runs the recorder
in-process; `cerulion graph run --record` spawns it as a subprocess, so the CLI
writes the catalog to a scratch file and hands it over with `--schema-catalog`
(the same file-across-the-spawn shape as the graph, env and recorder-identity
attachments). Single-process and multi-process recordings take the same path, so
the file format promises the same thing whichever verb wrote it.

Two guards:

- If the catalog file is ever unreadable, the recorder REFUSES to start, naming
  it. (Only reachable by invoking `cerulion bagd` by hand; the CLI writes that
  file itself.)
- Before the spawn, `graph run --record` checks the topics it is ABOUT to record
  against the catalog and **warns, naming them**, when a hash resolves to nothing
  this machine knows. That is the reachable case (edit a `.msg` without
  rebuilding its node and the compiled-in hash stops matching the workspace text),
  and without the check the recording would look healthy until someone opened
  the bag on another machine.

Two consequences worth stating plainly:

- Recording from **inside a workspace** that holds the `.msg` files is what makes
  a bag self-describing. `cerulion bag record` in a bare directory still records
  perfectly; it just cannot name or define a type nothing on that machine knows.
- A bag whose recorder resolved **nothing at all** (no text and no bindings)
  grows no attachment and is byte-identical to a pre-attachment recording. A bag
  whose topics are merely all BUILT-IN is a different case: it still gets an
  attachment, carrying the hash→name bindings (and no text), which is what lets
  any reader name its channels.

### What `bag info` / the `bag play` banner report

Each channel resolves to exactly one of EIGHT readings (seven markers plus the
unmarked case), and they are kept apart because they mean different things and
carry different remedies:

| Reading | Meaning | Renders if the viewer resolves the frame's schema hash? |
|---|---|---|
| (no marker) | The hash resolves against THIS machine's own corpus | yes |
| `[from the bag's own schema records]` | This machine never compiled it; the bag brought the definition | Only if the viewer can also resolve its nested types. A workspace override of a built-in dependency can prevent rendering. |
| `[defined by the bag, but the viewer cannot use that form]` | The definition is workspace-YAML. `topic echo` / `bag info` read it; `cerulion-vizd` parses only ROS `.msg` (the YAML parser lives in the CLI engine, which the daemon must not depend on) | decodes, does not render: express the type as a `.msg` and re-record |
| `[defined by the bag under a BUILT-IN name — the viewer refuses it]` | The bag carries a definition under a name that is ALSO a built-in; the viewer refuses to guess which one is meant | no: rename the type, or re-record against the built-in |
| `[named, but this build cannot decode it]` | The bag says what the type is and carries no text, and this build's copy hashes differently, a corpus skew | no |
| `[no schema recorded (placeholder hash 0)]` | The channel descriptor carries schema hash 0, so no type was recorded for it: either the bag was opened before the topic sent anything, or the publisher stamps hash 0 itself. `cerulion bag play` rejects frames whose wire hash differs from 0 and plays frames that carry hash 0 | only if its frames were rejected: record again with a longer `cerulion bag record --schema-wait-ms` (default 2000), or start the recording while the topic is publishing |
| `[hash resolves to nothing here]` | Nothing local knows it and the bag says nothing about it | no: re-record so the bag carries the definitions, or point `DDS_BRIDGE_CONFIG` at a `msg_dirs` |
| `[no Cerulion descriptor — unplayable]` | The channel carries no Cerulion descriptor at all, so there is no hash to resolve and the route is refused outright. Deliberately NOT folded in with the row above: that row's remedy is about resolving a hash, and cannot help a channel that has none | no: the channel was not recorded through Cerulion |

A recorded name that DISAGREES with what the hash resolves to is also called out
(`[recorded as this name, but the hash is X here]`): the two ends are looking at
different definitions of one type name, which is exactly the shape that renders
nothing while looking fine.

### How a played bag reaches the viewer

The marker `[from the bag's own schema records]` tells you where the CLI found
the definition. The viewer must also resolve the frame's schema hash. For
example, if a custom message uses a workspace override of a built-in type,
the viewer can accept the outer message but keep its own built-in definition.
The resulting layout can have a different hash. Give the override its own
package name and update the outer message before recording again.

`cerulion-vizd` builds its `FrameWalker` at daemon boot from
`native_ros2_messages::BUILTIN_MSGS` plus, if `DDS_BRIDGE_CONFIG` is set, that
config's `msg_dirs`. The other way to grow it at runtime, a REMOTE attach's
schema fetch, is unreachable for a played bag, whose frames land on LOCAL
shared memory. Without a third source a vendor-typed bag renders nothing, and
it does so quietly: vizd attaches `ok: true`, `cerulion viz` prints
`attached … → (resolving…) [(pending)]` and exits 0, and the only signal is one
`warn!` per unknown hash in `vizd.log`.

So vizd takes a `schemas` control request that side-loads definitions into that
walker, and `bag play` offers the `.msg` definitions for selected topics and their dependencies:

```
cerulion bag play go2.mcap        # publishes, and keeps offering its definitions
cerulion viz /lowstate            # starts vizd if needed; rendering requires a matching schema hash
```

The offer REPEATS (every 2 s) rather than firing once, because of the order the
two commands run in: `cerulion viz` can only attach to a topic that already
exists, so the player necessarily starts first, usually before any vizd is
running, since `cerulion viz` is what spawns one. Re-offering is free at the
daemon (seeding definitions it already holds rebuilds nothing). It is
CONNECT-ONLY: `bag play` never spawns a viewer, because it is also how frames are
fed to `topic echo` and to tests.

For a bag that carries no definitions (recorded by an older build, or outside a
workspace), the remedies are, in order: re-record from inside the workspace
holding those `.msg` files, or point `DDS_BRIDGE_CONFIG` at a config whose
`msg_dirs` includes that directory BEFORE vizd starts.

---

## Known limits

| Limit | Why | Remedy |
|---|---|---|
| [A recording can miss its final sample with no detected gap](#what-sequence-gaps-tell-you) | A gap needs a later observed sequence. | Press Ctrl-C in `cerulion bag record` and wait for `bag record finalized:` before stopping publishers you control. Check the expected final payload in the finalized MCAP when it matters. |
| Playback is not confined to this machine: its frames reach every consumer of those topics here, and while `cerulion-netd` exports one of those topics for another run, every machine netd serves receives that topic's frames too | Playback publishes onto this machine's shared-memory namespace under the recorded topic names, so whatever reads those topics on this machine receives the frames, netd's egress included; under `CERULION_LAN_ACCESS=open` netd also serves any live topic a peer demands by name, and `cerulion-remoted` streams any topic a paired desk with observe access demands; a `cerulion graph run` with an enabled `network:` block runs its own gateway, which serves the topics its `egress:` marks `external: true`, and a `cerulion graph run`, `cerulion node run` or `cerulion ros2 attach` that cannot use `cerulion-netd` runs its own permissive gateway, which serves any live topic a peer demands by name | To keep a bag's frames on this machine, play it while no Cerulion process here serves topics to the network: no `cerulion-vizd` unless it was started with exactly `CERULION_NETD_NETWORK=off`, no `cerulion-netd` unless it was started that way, no `cerulion-remoted`, and every `cerulion graph run`, `cerulion node run` and `cerulion ros2 attach` here running local-only (`--local` on `graph run` and `node run`, or `CERULION_NETWORK=off` for any of them). `cerulion viz` starts vizd; it runs until it is sent SIGINT or SIGTERM and starts `cerulion-netd` again within seconds of netd stopping, so stop vizd before netd. With neither daemon running, `CERULION_NETD_NETWORK=off CERULION_VIZD_NETWORK=off cerulion viz <TOPIC>` starts both local-only, and `cerulion topic echo --local` starts no daemon. A networked `cerulion graph run`, `cerulion node run` or `cerulion ros2 attach`, `cerulion viz`, and `cerulion topic` and `cerulion schema info` commands that reach the network start netd when it is not running; it then stays up until nothing has been connected to it for its idle grace (30 s by default; each `daemon.netd` check of `cerulion doctor` restarts that wait), and never exits on its own if it was started with `CERULION_NETD_LISTEN` set |
| Inter-topic alignment comes from file position, so it is accurate to the recorder's flush window (~100 ms), not better | Cross-channel stamp comparison is the forbidden operation: stamps from different producers share no number line | None: inherent to the design |
| A channel behind by more than 16 of its own deltas fast-forwards at up to 4x its recorded rate until it catches up | The deficit is carried in full so alignment is preserved; only the RATE is bounded, using the channel's own cadence. Routine write-batching deficits fall inside the free window and cost no wall time | None: inherent to the trade-off (the alternative is an unbounded backlog dump) |
| The 4x bound does not apply to a channel whose consecutive stamps are identical | There is no recorded cadence to divide; such frames publish as fast as the loop runs | None: faithful to the recording (it says those frames were simultaneous) |
| bagd's **declared** tap attach is all-or-nothing, so the preflight narrows but cannot close the exit-between-probe-and-attach window | The preflight probe is itself a TOCTOU: a producer can exit between it and bagd's own attach. (A DISCOVERED tap is deliberately not all-or-nothing: an inference is not a request, so its failed open is ledgered as `attach_failed` and retried, never fatal) | None: the declared attach fails as a whole, so start the recorder once every declared producer is stable |
| **With discovery on**, a topic that starts later can miss its first frames | Discovery continues after the file opens. Continuous recording requests zero history. The recorder adds the channel to the open file and marks the topic `attached_late` in `record_coverage.json` | If the first frame matters, wait for the recorder to attach before publishing. The settle window controls initial file creation only |
| **With discovery off**, the recorder does not add new topics after startup | The topic set is fixed. An empty `untapped` list with `enumerated: false` does not mean every live topic was recorded. | To pick up new topics, use `graph run --record`, `bag record --all`, or let `bag record --run` select the run's topics, with `CERULION_RECORD_DISCOVERY` unset. The settle interval has no effect when discovery is off. |
| A non-finalized bag cannot be played | The zero-copy frame walk needs the summary footer | None: only a finalized bag is playable |
| A type NEITHER this machine NOR the bag defines still renders nothing | Nothing anywhere knows it: the bag can only carry what its recording machine could resolve | Re-record from a workspace that holds the `.msg` files |
| A replay of a free-run recording holds each rank's reads, the recorded frames it consumes and each pass's recorded schedule in memory, up to `--verifier-record-budget` records of each (default 3000000), so over the read log or the frames a rank whose recorded reads it feeds or gates is refused (exit 2) before its first step, and any other rank runs with its re-derivation verdict stood down. A lockstep recording is not limited | The replay plans those reads from the recording before the first step. `--duration` limits the read-log count to the steps inside its window, but the frame index still covers the whole recording | Raise `--verifier-record-budget <COUNT>` (about 330 bytes of memory for each read), bound the replay with `--duration`, or replay a shorter recording. The refusal names the count, the budget and, for the reads, the step and time at which the rank ran past it. Which ranks a replay feeds or gates is under "Read identity" above |
