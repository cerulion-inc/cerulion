# Remote access safety: the deadman, degraded links, and offline operation

When you drive a robot from another network, three things decide whether a bad
link is safe: what happens when your control link goes quiet, what happens when
it is merely slow, and what still works when the internet does not. This page
answers those three for the remote plane, the internet path to a robot: one
iroh endpoint per robot, dial-by-key, the `cerulion/ops/1` and
`cerulion/wire/2` protocols, designed to be reachable from boot, gated by the
offline pairing access list.

A serving machine can also read paired robots through that same device
endpoint. Outbound topic mirrors use the existing pull protocol; releasing a
mirror preserves the machine's incoming remote service.

It is separate from [`docs/networking.md`](networking.md), which covers the LAN
zenoh gateway (`network:` blocks, `topic list`, mDNS).

**What ships.** The lease, deadman and e-stop state machine, and the
remote `engage-estop` verb. Engaging the e-stop records the engaged state and
its engager, refuses the calls listed below, and sends an `estop` to the
robot's `cerulion-rcpd`, again until rcpd answers that its latch closed. On
that `estop`, rcpd closes its own latch and publishes an e-stop frame on its
`journal.calls_topic`. This e-stop stops motion only through the node that
drives your actuators: write that node to read that topic and stop on a frame
whose `tool` is `estop`. The frame needs a `cerulion-rcpd` that serves
`--http` on the loopback address `cerulion-remoted` forwards to
(127.0.0.1:7801 unless `--rcp-addr` changes it), with the token
`cerulion-remoted` uses (see [Reaching rcpd from a desk](rcp.md#reaching-rcpd-from-a-desk));
without one, the attempts fail, `cerulion-remoted` logs the first failure at warn,
and no frame reaches the graph. The `engage-estop` reply does not wait for
rcpd or the graph, so confirm the stop on the robot. When rcpd answers,
`cerulion-remoted` logs a warning whose `graph_acknowledged` field says
whether a graph node answered the frame within 2 s; an answer does not show
that motion stopped.
The engaged state is persisted atomically to `<state_root>/remoted/estop.latch`
(mode `0600`, with file and parent directory sync) and holds across
`cerulion-remoted` restarts, crashes and machine reboots. If writing
`estop.latch` does not finish within 2 s, the background write continues; if
the write fails, it is not retried until another engage. In either case,
`cerulion-remoted` keeps the in-memory e-stop engaged and RCP fallback replies
report plainly that the stop may not survive a restart while retrying delivery
to `cerulion-rcpd` continues.
Graceful teardown waits (bounded) for already-read `estop` frames to finish
admission and for scheduled `estop.latch` writes to complete after draining
`cerulion-rcpd` delivery. If `estop.latch` is
present at startup in any corrupt, unreadable or non-regular form,
`cerulion-remoted` logs a warning and starts with the e-stop engaged (fail
closed). An authorized operator or owner on a non-cloud device clears it with
the `clear-estop` ops verb, which durably removes `estop.latch` before clearing
in-memory state and syncs `estop_clear` to `cerulion-rcpd`; if removing or
syncing the latch file fails, the e-stop stays engaged. A verb or rcp tool call
that it refuses says so in its error. rcpd writes its latch to `<receipts>.estop`, where
`<receipts>` is its `--receipts` path (see [E-stop](rcp.md#e-stop)), so that
latch holds across rcpd restarts until its `estop_clear`, or deleting the
file and restarting rcpd, clears it. If rcpd cannot write the file, it logs
an error and its e-stop may not survive an rcpd restart: after one, engage
the e-stop again. An
`engage-estop` engages the `cerulion-remoted` latch, sends that `estop`,
then writes a warning to the log, asks Flashback to save a recording
and returns a reply to the caller; an `estop` over the rcp plane engages
the latch without that ask.
It is the one e-stop latch the ops act verbs, `restart` and the
`cerulion/rcp/1` plane obey: while it is engaged, the ops act verbs `topic-publish` and
`service-call`, the ops verb `restart` and every tool call over the
`cerulion/rcp/1` plane except `estop` are refused, and an `estop` over that
plane engages it too (see
[`docs/rcp.md`](rcp.md#one-e-stop-for-the-ops-and-rcp-planes)). `restart`
reads it before it stops the graph and again before it starts it, so an
engage during the stop keeps the graph from starting again. An engage after
the second read leaves the started graph running, as an engage leaves any
running graph running. Apart from those refusals and the calls rcpd's latch
refuses, the e-stop gates no topic data: a graph's nodes and other local
publishers can keep publishing, and a graph's `ingress:` topics and the
topics this machine mirrors keep receiving from their producers, including a
paired producer over the remote plane and, under `CERULION_LAN_ACCESS=open`,
LAN peers. Stop those producers where they run. An `engage-estop`
refuses each rcp tool call other than `estop` that the plane has not yet sent
to the robot's `cerulion-rcpd` (it reads the latch on its open connection to
rcpd just before each send), then sends an `estop` to rcpd without waiting
for it, and sends it again while rcpd is not reachable or answers with an
error, until rcpd answers that its latch closed. It logs the first failure and
the 10th, 100th and so on at warn and the others at debug, and a delivery that
ends before rcpd answers, as at a stop by Ctrl-C or SIGTERM, at error; a kill,
a crash, the hard-exit deadline or a second stop signal may end it with no
line. That latch then refuses the mutating calls rcpd holds when the `estop`
reaches it and has not yet published;
an `estop` over the rcp plane closes rcpd's own latch too. Fit the robot
with a hardwired e-stop and rely on it for any stop that must not depend on
the network, Cerulion's daemons or a graph node. Only the `cerulion-remoted` daemon serves
`engage-estop`, `clear-estop`, `acquire-lease`, `renew-lease`, `release-lease`,
`lease-status`, `restart`, the act verbs (`topic-publish`, `service-call`,
`topic-snapshot`, `topic-echo-once`) and the `cerulion/rcp/1`
plane: a process that hosts the remote plane as a library refuses each of those
verbs with an `unsupported_host` error and serves no rcp plane. An Android app can
host the plane in its own process (see
[Host the paired remote plane](android.md#host-the-paired-remote-plane)); a
paired desk reads its catalog, schemas and topics there and cannot publish
into the app. The public iroh relays an app or a robot uses by default are for
development only: run your own relays for a robot in service. When an operator acquires the robot's exclusive control lease with
`acquire-lease`, the daemon durably persists a monotonic `fencing_token`
(`lease.fencing`, mode `0600`) across restarts and enforces the lease TTL
against the robot's monotonic clock (immune to NTP wall-clock steps): mutating
`topic-publish`, `service-call`, and mutating RCP tool calls from any other
desk are refused with `lease_held`, while read-only observation, read-only RCP
manifest tools, and `engage-estop` remain available. An owner may preempt an
active operator lease (`preempt: true`), bumping `fencing_token` so stale
commands are refused with `stale_fencing_token`. Once host shutdown is
requested, the daemon refuses `restart`, `clear-estop`, `acquire-lease`,
`renew-lease`, `release-lease`, mutating `cloud-access`, `topic-publish`, and
`service-call`, while `engage-estop` remains available. The `teleop` verb is
classified (it needs `CAP_TELEOP` and at least the operator role) but has no
handler.

## What a desk can do today

The `cerulion/wire/2` protocol carries topic data from the robot to the desk
only; the desk sends control requests, nothing else. A paired desk with observe
access can:

- read the robot's topic catalog;
- start and stop a stream of any topic it may observe, and read each frame as
  the robot publishes it (`cerulion connect` brings these into the desk's own
  shared memory);
- fetch a topic's schema, so a desk that has never seen the type can decode it;
- read the per-topic counters, and the count of log lines the robot's
  `cerulion-remoted` dropped (`status`);
- deliver a revocation epoch it carries, which the robot checks on its own.

The topic CLI and `viz --robot` also use this plane automatically for account-owned
and explicitly paired robots. `topic list` shows the robot's reachability and its
catalog without a manual connect command. Desk observers use private channels
under `/__cerulion/observers/`, keeping a robot's topic separate from a local topic
with the same canonical name; wire/2 still names the original topic. Observers of
one source share a demand, and the last observer releases the channel. Graph
ingress keeps canonical names and the single-writer contract.

An expired session is refreshed and saved before account discovery, with a 2 s
budget. If the service is unavailable, the saved account directory remains
usable. Topic reads keep cache diagnostics at debug; `topic list` reports them
on one stderr line, and an explicit `--robot` reports unavailable robot topics.

A desk cannot write a topic on the robot or send it teleop commands over
`cerulion/wire/2`. No verb on it takes a frame from the desk, and the robot
never reads a data stream from the desk. The `teleop` and `deploy` verbs
are classified but have no handler. The ops protocol (`cerulion/ops/1`) does run
the verbs the robot has registered, such as `inventory`, `log-tail`, `restart`
and `engage-estop`, for a desk with the access each one needs. Four more, the
act verbs, work on the robot's own shared memory; with `--robot`,
`cerulion topic pub`, `service call` and `topic snapshot` call `topic-publish`,
`service-call` and `topic-snapshot`:

- With the teleoperate capability (`CAP_TELEOP`) and at least the operator
  role, `topic-publish` publishes a message on a robot topic and
  `service-call` calls a robot service once. Both are refused while the
  robot's e-stop is engaged, and one already running stops when it engages.
  They also check the control lease. While another operator holds the lease,
  both are refused with `lease_held`. If the caller's own lease lapses or is
  preempted, a `topic-publish` still sending frames stops at its next frame,
  and a `service-call` whose request has not gone out does not send it. A
  lapsed lease sends nothing to the robot.
- With observe access, `topic-snapshot` reads the newest frame of a camera
  topic as a JPEG and `topic-echo-once` reads the newest message of a topic,
  decoded.

Every act verb refuses a network mirror and topics under the reserved
`/__cerulion` namespace. A live mirror is read on its source robot; other
reserved topics produce a usage error. Producer exclusions name the refused
topic and preserve its remote-access policy context.

An act verb answers in one order. `topic-publish` and `service-call` check the
e-stop first, so while it is engaged every call is refused with the e-stop
reason, and check the control lease next. Each verb then checks its arguments
(required keys, numbers, limits and that the message or service type is known
on the robot), so such a malformed request is a usage error whatever the state of the topic. Only then
does it check the topic's network mirror marker and remote-access policy; the
message or request text itself is read when the publish or call runs, after
that check. A marker that is still being torn down, because the producer or
lease that held it is closing, is opened again up to 20 times, 25 ms apart;
the request is refused with that reason only if the marker is still being torn
down after the last one.

While the desk's network kill-switch is engaged (`CERULION_NETWORK=off`),
`--robot` is refused on the desk before anything is sent to the robot.
`cerulion rcp` is refused the same way.

A graph with declared `ingress:` can pull an exported topic from a unique
same-account or explicitly paired producer over the authenticated remote plane.
The receiving graph checks the declared topic, schema, QoS and single-writer
rules. Declared imports require a native service provisioned for one publisher;
a multi-publisher service is refused even with only one live writer. The
producer serves its stream; the consumer does not send arbitrary data
frames to the producer. A machine can serve and consume through the same owned
endpoint. This is distinct from the ops `topic-publish` verb and its capability
and e-stop checks.

Account graph imports retain usable saved trust when a revocation refresh fails,
including during an account-service outage or after session expiry. The failure
is reported with the source robot and cause, and repeated failures are counted.
Every reconnect still validates the pinned source identity and producer policy.
The shared endpoint sends only the selected peer and peers with held readers;
unrelated registered robots do not consume a request's framing budget.

Each robot exports its own local producers. Imported graph topics and private
observer channels keep their source robot's access policy: read them on that
source robot. Schema reads without topic data use current producer metadata
without opening a data reader; privacy and authorization are checked again
after the metadata source returns. A refused outbound demand or an unavailable
robot during metadata discovery preserves the machine's other active readers. Failed membership
cleanup fences the outbound connection and reports transport loss. Ops snapshot, one-shot
echo, publish and service calls enforce the same source restriction. Outbound
readers retain the owned server against idle shutdown; new admission returns a retryable
refusal while shutdown is already committed. Account ownership proofs survive
the switch between consuming and serving. Reader restoration shares one bounded
budget; unresolved readers receive a named loss notice and can reconnect.

The zenoh LAN ingress compatibility path proves no identity per peer and is
closed by the default `CERULION_LAN_ACCESS=paired`. Enabling that path requires
explicit `CERULION_LAN_ACCESS=open` and warns at startup. Authenticated discovery is described in [networking](networking.md#making-a-robot-discoverable).

## The deadman: a quiet operator loses the lease

An operator can hold the robot's exclusive control lease with `acquire-lease`
and keep it with `renew-lease`. A lease that is not renewed within its time to
live (TTL) lapses. **A lapsed lease does not stop the robot.** Cerulion sends
no stop when the operator or the link goes silent.

A lapse frees the lease, and the daemon notices it only when a later request
checks the lease: there is no timer. What follows depends on the request:

- A new `acquire-lease` from any operator can take the free lease.
- While another operator holds a live lease, `topic-publish`, `service-call`
  and mutating rcp tool calls from other desks are refused with `lease_held`.
  Once that lease lapses, they are no longer refused for that reason.
- A `topic-publish` that was admitted under the caller's own lease and is
  still sending frames stops at its next frame after the lease lapses or is
  preempted. A `service-call` admitted the same way does not send its request
  if the lease lapsed before the send.
- `cerulion-remoted` checks a queued mutating rcp tool call against the lease
  just before it forwards the call. If the lease it was admitted under has
  lapsed, it still forwards the call, marked blocked with `lease_expired`,
  or with `lease_held:<desk>` when another desk now holds the lease, and
  `cerulion-rcpd` refuses it. `cerulion-rcpd` also
  refuses a mutating call whose lease ran out while the call waited.
- A call that already reached the graph is not cancelled by a lapse. The graph
  node that received it decides what happens next.

No lease is required by default, and no shipped client acquires or renews
one. `cerulion topic pub --robot` sends no lease fields, and there is no user
setting that requires a lease. So normal remote driving does not run under a
lease. With no live lease, a mutating call from any paired desk that passes
the other checks goes through, and a caller with no lease can send again
after another operator's lease lapses.

**A repeated remote `topic-publish` is capped at 500 ms from first frame to last.** With `times`
and `rate_hz`, the robot publishes the message again and again only when the
first-to-last span `(times - 1) / rate_hz` is at most 500 ms. Exact 500 ms is
allowed. The default `rate_hz` is 1.0, so `times` 2 without `rate_hz` is
refused. `times` 6 at `rate_hz` 10 is exactly 500 ms and is allowed. `times` 2
at `rate_hz` 0.05 would put 20 s between the two frames, and is refused.
Requests over 500 ms are refused before anything is published. A request whose
subscriber wait plus its frames would take longer than 90 s is still refused,
and a publish still running 100 s after it started is stopped. A running remote
publish stops if it runs more than 500 ms plus a 50 ms margin past its first
send, or when the client's connection closes. A disconnect before or at the
send gate sends zero frames, and a frame already in flight when the disconnect
lands may complete. A repeat that started while its
caller held no lease is not stopped when a lease lapses. It stops at its
next frame, with `lease_held`, if another desk acquires the lease while it
runs, and it does not resume when that lease lapses or is released. The actuator node's command
timeout stays clear during a repeat only while consecutive frames arrive
less than the timeout apart. The intended spacing is one period,
1 / `rate_hz`. The spacing is not guaranteed. The loop follows a fixed
schedule, so a frame that a slow send made overdue goes out at once, and
later frames can catch up. Do not use repeats on motion topics.

The lease TTL is set by `ttl_ms` on `acquire-lease`: **30 s** when omitted
(`DEFAULT_OPS_LEASE_TTL_MS`), from 100 ms to 5 minutes
(`MIN_OPS_LEASE_TTL_MS` to `MAX_OPS_LEASE_TTL_MS`, `crates/cerud/src/lease.rs`).
A `renew-lease` or a repeated `acquire-lease` by the holder can change it with
its own `ttl_ms`. When `ttl_ms` is omitted, `renew-lease` keeps the current
TTL, while a repeated `acquire-lease` resets it to 30 s. The
**500 ms** constant `LEASE_DEADMAN_WINDOW_MS_ROBOT_CONFIRM`
(`crates/cerud/src/constants.rs`) is the lease state's default window. It is
used as the TTL only for a lease granted with no TTL, and `acquire-lease`
always passes one. `lease-status` reports it as `deadman_window_ms`.

**The node that drives the actuators must stop on its own.** Give it a command
timeout, so it stops when commands stop arriving. Only an explicit e-stop
(`engage-estop`, or `estop` over the rcp plane) makes `cerulion-rcpd` publish
an `estop` frame, and motion stops only if your actuator node reads that frame
and stops. Fit the robot with a hardwired e-stop and rely on it for any stop
that must not depend on the network, Cerulion's daemons or a graph node.

## A slow link eats the window

The lease measures time between renewals **on the robot**, on the robot's
monotonic clock. A remote operator's renewals travel the control path, so the
cadence the robot sees is your send cadence plus the one-way latency and its
jitter. On a path with round-trip time `R` and jitter `J`, renewing every `T`
keeps the lease from lapsing only while:

```
T + (R/2) + J  <  lease TTL
```

| Path | Typical round trip | Against a lease with a 500 ms TTL |
|---|---|---|
| LAN or direct hole punch | under 5 ms | Ample. Renew every 100 ms and normal jitter does not lapse the lease. |
| Relayed wide-area | 100 to 300 ms plus jitter | Tight against a 500 ms TTL. One stall or a jitter burst can push a renewal past the TTL and lapse the lease. |

A lapse on a slow link frees the lease. It does not stop the robot, so a
degraded control link can leave a robot moving on its last command. Size the
TTL for the worst latency the paths you allow control over can produce, and
give the actuator node its own command timeout.

**Relayed paths are not refused.** Authorization does not look at the path, so a
teleop handler will not refuse a relayed connection, including relay fallback.
A slow relayed path can lapse the lease, and a lapse sends no stop. A teleop
client should show the operator the live
control-path round trip and warn as `T + (R/2) + J` approaches the lease TTL,
rather than quietly downgrading.

## E-stop does not wait behind another session

E-stop is the permission floor. Any paired session may engage it, it is never
lease-gated, and a teleop handler must not actuate while it is engaged. That has
to hold at the transport layer too, so ops sessions are served **concurrently**:
one shared ops server handles every session at once, with the receipt log behind
a brief append lock. A stalled or hostile session parks on a blocking read
holding no lock, so it cannot delay anyone else, and a reconnect loop cannot
hold a permit to keep a legitimate e-stop waiting. The safety effect takes only
the control-lease lock and runs before its audit receipt, so it never waits on
the audit log. Its reply then waits for the receipt append, a brief lock held
across one write and sync of the receipt file. Hash-chain integrity survives:
each append is one atomic critical section, so concurrent appends form one valid
tamper-evident chain.

**A blocked log does not hold an e-stop.** `cerulion-remoted` writes its log
lines to stderr from a thread of its own, through a queue of at most 4096
lines and 1 MiB. While stderr takes no more lines, as with a full pipe or a
stalled journald, no part of the daemon waits on one of those lines: a line
that does not fit in the queue, or whose write fails, is dropped and counted.
So an `estop` over `cerulion/rcp/1` and an ops `engage-estop` still reach the
robot's `cerulion-rcpd`, and a graceful stop still ends. Two writers bypass
the queue and still write to stderr directly: the iceoryx2 console logger and
the message of a panic. Once stderr takes lines again, a warning names how
many were dropped and, when more than one was, an info line says the log
caught up. The count since the daemon started is `log_lines_dropped` in the
`cerulion/wire/2` `status` reply; it leaves out the writer's own report lines
and the lines an exit discards. A host that embeds the remote plane logs
through its own subscriber and sends no such count. Each exit waits at most
100 ms for the lines still queued; past four fifths of that, all but the
newest 8 are discarded, and one error line counts them if stderr takes it in
time.

**A remote e-stop needs a path to the robot.** It does not wait for another
session to finish. It takes effect only when the network delivers it and
`cerulion-remoted` is running on the robot, admits the dial (the handshake
bounds below) and serves the session. After a session panics while it writes
a receipt, the daemon refuses every new ops session, `engage-estop` included,
until you restart `cerulion-remoted` on the robot; an `estop` over
`cerulion rcp` still engages the e-stop meanwhile. For a stop that must not
depend on the network, Cerulion's daemons or a graph node, fit the robot with
a hardwired e-stop and rely on it.
Each session is bounded by a 120 s deadline that closes an
authenticated-then-stalled connection, which is a per-session resource guard
rather than a serialization point. At most 32 TLS handshakes are pending, each
for at most 10 s. Once 16 are pending, an unvalidated address must answer a
QUIC Retry before admission. Arrivals other than paired relay keys fill at
most 24 pending slots: a validated IP holds at most four of them, relay
arrivals from keys this robot has not paired share eight per relay URL, and
custom transports share four. The last eight slots are a reserve for device
keys this robot has paired and still allows that arrive by relay, and each
such key holds at most four pending slots. A paired relay key answers one
QUIC Retry, which travels over the relay to the key's holder, before it takes
its slots or the reserve, so a peer that forges the key's relay address cannot
take them. Unpaired peers can still fill the 24 shared slots, never the
reserve: sixteen unanswered dials plus eight stranger relay handshakes, or
plus four from each of two validated addresses, are enough, and one host can
claim several addresses. A dial over a direct path uses the shared slots, and
a dial that also carries a direct address (`--addr`) is classified by the copy
that arrives first, so it gets the reserve only when the relay copy is first.
A desk whose key this robot has not yet recorded as paired, such as an account
desk on its first relay dial, also shares its relay URL's eight unpaired
slots, which one unpaired key can hold on its own. After the TLS handshake
completes, unpaired ops bootstrap sessions, refused connections, and skeleton
control-frame connections share a 64-connection concurrency cap; connections
above that cap are closed immediately. Unpaired ops bootstrap sessions must
also deliver their opening frame within 5 s before entering the blocking pool.
Paired sessions on their live plane (`cerulion/ops/1`, `cerulion/wire/2`,
`cerulion/rcp/1`) are exempt from that 64-connection cap so unpaired peers
cannot fill the daemon's blocking pool ahead of a paired `engage-estop`;
established paired sessions are not globally capped and still share the
daemon's 512-thread blocking pool with one another.

## A dropped connection does not drop the lease

The lease names its holder, and the e-stop its engager, by a session token,
and the remote plane uses the TLS-authenticated device key as that token
(`engage-estop` records its engager by that key). The key is stable per pairing, unlike the
connection id. A link that drops and reopens before the lease TTL runs
out re-presents the same identity, so a teleop handler renews the same lease: no
fresh grant, no re-arbitration, no gap in actuation. An engaged e-stop stays
engaged across a dropped connection and its reconnect while `cerulion-remoted`
keeps running, and an engage from a second paired device keeps the first
engager on record. The `clear-estop` verb clears it. When `estop.latch` is
persisted, it also stays engaged across a crash, a stop or restart of
`cerulion-netd` (which stops `cerulion-remoted` too) or a restart of the
machine; if writing `estop.latch` fails, the in-memory e-stop stays engaged
while `cerulion-remoted` runs and RCP fallback replies warn that the stop may
not survive a restart. After a crash, `cerulion-netd` starts `cerulion-remoted`
again, after a wait of at least 5 s, only while this machine still serves. A
drop **longer** than the lease TTL lapses the lease. The lapse frees the lease
and sends no stop, so the robot keeps doing what its last command told it.
An actuator node's command timeout helps only once commands stop arriving. A
repeated remote `topic-publish` is capped at 500 ms from first frame to last.
When the robot sees the client's connection close, a disconnect before or at
the send gate sends zero frames, and a frame already in flight when the
disconnect lands may complete. A lost link does not stop frames the robot
already accepted at once.

## It never bricks offline

Robots on your account are reached by signing in with `cerulion login` on the
desk: the robot adds the desk to its access list the first time the desk's
network daemon reads one of its topics. Code pairing is not available in this
release.

On the LAN, an established pairing reaches the robot with no cloud anywhere in
the connect path: a direct iroh dial to the robot address you give
(`--addr ip:port`), with the relay disabled (`--relay-disabled`), and offline
verification against the durable access list. The robot's mDNS record carries
its endpoint id (`eid=`); it does not supply a dial address, so an offline
connect needs `--addr`. Established pairings do not expire (a
time-boxed guest grant from the owner is the exception), last until revoked
(see [`docs/revocation.md`](revocation.md)), and never re-run the certificate
chain per connect; the access row is the truth.

The issuer, which mints certificates for **new** pairings, and the relay, which
provides reach from off the LAN, are conveniences rather than dependencies. A
robot with the issuer down and the relay unreachable still serves an established
pairing on the LAN.

## See also

- [`docs/revocation.md`](revocation.md): taking an account's or one device's
  access back.
- [`docs/networking.md`](networking.md): the LAN plane, discovery and what a run
  exposes by default.

## Graph ingress queue policy

A graph producer declares its reliable queue policy with its served topic
metadata. Wire forwarding sizes that queue to `send_queue`, or the actual tap
depth when omitted. At capacity it refuses the new frame, retains queued
frames in order, and exposes `wan_refused` separately from `wan_dropped`.
A source without policy metadata is unverified for graph ingress.
Best-effort datagram graph ingress is refused on this wire path.
Changing a retained topic's queue policy requires restarting `cerulion-netd`.

Observer reads use their existing bounded best-effort queue, including exports
with BestEffort policy and multiple publishers. The reliable-policy and
single-writer refusals apply to canonical graph imports.
