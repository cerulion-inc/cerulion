<!-- SPDX-License-Identifier: AGPL-3.0-only -->
# Access revocation & multi-device

A robot's owner can **revoke access**, a whole granted account OR one
specific device (desk), and have that decision reach the robot so it refuses new
connections and evicts live ones. It builds on the owner-signed grants + the
per-demand authorization and mid-session eviction sweep.

## The two revocation granularities

| Granularity | What it cuts | Robot enforcement primitive |
|---|---|---|
| **Account** | An account's entire access to a robot (all its devices) | `AccessListEpoch.revoked_accounts` → `TrustStore::is_allowed` returns `None` |
| **Device** | ONE device (transport) key; the account's OTHER devices keep access | `AccessListEpoch.revoked_devices` → `TrustStore::is_device_revoked` denies at the accept gate |

Both ride the **same signed epoch** the robot applies via
`TrustStore::apply_epoch`. Device revocation is the multi-device story: an owner can
cut a compromised laptop without locking the account's phone out of the robot.

## The lifecycle end-to-end

1. **Owner revokes** (account service, owner-only):
   `POST /v1/robots/{robot_id}/revoke` with exactly one of `{account_id}` /
   `{device_key}`. The service adds the target to the robot's revocation set, bumps
   the monotonic per-robot **epoch**, and returns a fresh `SignedEpoch` (signed by
   the intermediate). `GET /v1/robots/{robot_id}/access` inspects the current state +
   re-fetches the signed epoch to sync.
2. **Sync to the robot, two ways** (see [Epoch delivery](#epoch-delivery) below):
   a registered robot **fetches its own epoch** from the account service, and every
   desk that dials it **delivers the epoch it has cached**. Either way the robot
   calls `SharedTrust::apply_epoch`, which applies + persists it.
   `apply_epoch` is **monotonic**: it only accepts a strictly-newer epoch, so a
   rolled-back clock or a replayed old epoch changes nothing.
3. **Enforcement**:
   - **New connections**: the accept gate (`PairingAuthorizer::classify_accept` →
     `SharedTrust::snapshot_for_key`) reads the revocation and refuses: a revoked
     device reads `KeyAccess::DeviceRevoked`, a revoked account `NotAllowed`.
   - **Live sessions**: the revocation **sweep** re-checks the demander every
     interval; when the epoch flips the verdict it **closes the connection**,
     resetting every stream (eviction).

### The tombstone

A revoked account/device **cannot resurrect itself** by re-presenting a still-valid
old grant: the pairing establishment paths (`verify_chain`,
`verify_owner_grant`) refuse a revoked device (`RevokedDeviceByEpoch`) / account
(`RevokedByEpoch`). Only a **newer epoch that drops it** re-admits it (an explicit
owner re-admit); the revocation set is authoritative and `apply_epoch` replaces it
wholesale.

**A revoked device also loses its SIGNING authority**, not just its dialing access: a
grant signed by a revoked OWNER device (`verify_owner_grant`) or a revoked DELEGATOR
device (`verify_chain`'s delegation path) is refused; a stolen laptop whose device key
is revoked cannot keep minting grants that verify. The account stays valid (its other
devices still sign); only that device's authority dies.

### Cloud devices

A cloud device's access row expires with its certificate (`not_after`, or an earlier
owner-row or grant expiry), so a robot drops it even if it never sees the epoch that
revokes it, and an account service may prune a lapsed cloud device from later epochs.
Each certificate presented replaces the row's expiry: a renewal extends it, a shorter
reissue tightens it, and only the key's holder can present.

### Bounded epoch pruning (`access-epoch:v3`) and 24-hour share grants

Signed access-list epochs stay on `access-epoch:v2` (`version = 1`) until the first
revocation entry ages out, so robots that have not upgraded yet keep accepting
revocations seamlessly. Once pruning occurs, the account service emits
`access-epoch:v3` (`version = 2`), which folds three monotonic prune-floor fields into
the canonical signing payload alongside the active revocation lists:

- `min_robot_epoch` (`u32`): incremented by 1 whenever at least one expired revocation
  entry is pruned from the epoch.
- `pruned_before_ns` (`u64`): the highest `revoked_at_ns` timestamp among pruned
  account revocations.
- `device_pruned_before_ns` (`u64`): the highest `revoked_at_ns` timestamp among pruned
  device revocations.

Non-owner share grants default to a 24-hour lifetime (`DEFAULT_SHARE_GRANT_TTL_NS`)
and stamp that finite `not_after_ns` onto the robot's durable `StrongChain` access row,
so a non-owner share grant expires offline after 24 hours without an explicit revocation.
Online clients acquire share grants from `GET /v1/robots/{robot_id}/grant`, cache them
under `<config>/share-grants/<robot_id>.json`, automatically renew them before expiry
(default half-life window of 12 hours, configurable via `CERULION_GRANT_RENEW_WINDOW_S`),
and present the renewed grant to the robot's `pair` verb.

On the account service, revoked accounts remain in the signed epoch for at least
24 hours plus 5 minutes of clock skew (`DEFAULT_ACCOUNT_PRUNE_WINDOW_NS`) and revoked
devices remain for at least 7 days plus 5 minutes (`DEFAULT_DEVICE_PRUNE_WINDOW_NS`).
Pruning runs on both new revocations and authenticated access fetches (`GET` and `POST`
`/v1/robots/{id}/access`): pruning an expired account revocation advances only
`pruned_before_ns`, and pruning an expired device revocation advances only
`device_pruned_before_ns`, while incrementing `min_robot_epoch`. Keeping the two
watermarks separate guarantees that pruning a 24-hour guest account revocation never
invalidates an unrevoked owner desk's 7-day device certificate. On the robot,
`TrustStore::apply_epoch` rejects any prune-floor regression (`EpochFloorRegressed`),
evicts saved access rows and device-to-account bindings whose authorizing credential
predates the new watermark (even if the robot missed the earlier revocation epoch), and
credential verification rejects grants with `issued_at_ns <= pruned_before_ns` and
device certificates with `issued_at_ns <= device_pruned_before_ns`
(`PrePruneCredential`), keeping the signed epoch bounded in size even after hundreds
of revocations. Both `v2` (`version = 1`) and `v3` (`version = 2`) signed epochs decode
and verify cleanly for backward compatibility.

## Owner self-lockout guard

`POST /v1/robots/{id}/revoke` **REFUSES** (400) revoking the robot's OWN owner
account: that would apply wholesale (`is_allowed` short-circuits to `None`) and
permanently lock the robot out, recoverable only by a physical chassis-secret factory
reset (the epoch sets are grow-only; there is no un-revoke endpoint). The owner always
retains access; to hand a robot over, use the ownership-transfer flow, not a
self-revoke. (Revoking one of the owner's own DEVICE keys is still allowed; it cuts
one desk, the account keeps access, and it is recoverable by registering a new device.)

The robot-side `apply_epoch` additionally WARNS (observability, not enforcement) if a
synced epoch ever names the robot's own claimed owner; it applies the epoch as-is (a
robot-side carve-out could silently break a legitimate future owner change; the guard
belongs at the mint).

## Epoch delivery

**The robot fetches; desks also push.** Only the robot's own fetch stops a stolen
or otherwise hostile desk: such a desk will not deliver its own revocation, so a
revocation that travelled only through desks would never reach the robot while that
desk keeps connecting. The desk path speeds delivery through every other desk and covers
robots that are not registered to an account.

**The robot's own fetch** (registered robots, account-first). `cerulion-netd`'s
robot supervisor runs a hidden internal worker, `cerulion robot-sync-epoch`, that
fetches the robot's signed epoch and leaves it in `<state>/remoted/epoch.pending`.
It first proves possession of the robot's registered transport key: it asks
`POST /v1/robots/{id}/access/challenge` for a single-use challenge with a request
signed by that key over the current time, signs the challenge, and presents it to
`POST /v1/robots/{id}/access`, which answers the same signed epoch with no account
session. A request time more than five minutes from the service's clock, or not later
than the robot's previous request, is refused. Only requests signed by the key count
against the robot's 900 challenges an hour, so no other caller can use them up; a 429
there fails the run with nothing fetched and without trying the login, and the supervisor
backs off as for any failed fetch. A refused request time (the robot's clock more than five
minutes off, or behind its previous accepted request after the clock steps backwards)
names the time the service accepts, and the robot retries at that time, at most twice
(a clock that was ahead and then stepped far behind meets a skew refusal, then a replay
refusal), so the robot's clock never decides whether it learns its revocations.
When the service answers 404 there (no such route, or a service that does not know this
robot), or that fetch fails otherwise, it fetches `GET /v1/robots/{id}/access` with the
robot's own login instead. `cerulion-remoted` applies it
through `SharedTrust::apply_epoch`, re-verifying it against the robot's own roots.
The worker's warnings, such as a robot-key fetch that failed and fell back to the login or a
device certificate renewal that failed, go to its stderr, which netd passes through to its own
(`RUST_LOG` sets the level; the default is `warn`; colour codes only on a terminal).
The worker runs at start, every `CERULION_NETD_EPOCH_SYNC_PERIOD_S` (default 300 s), and early, at most every
5 s, when an admitted key that has not connected in the last `CERULION_REMOTED_EPOCH_RECHECK_S`
(default 60 s) connects; remoted applies a fetched epoch within `EPOCH_POLL_INTERVAL` (2 s),
and the sweep below evicts live sessions. A failed fetch backs off from 5 s doubling
to 300 s (never past the period) and changes nothing: only a verified, strictly newer epoch removes a key, so
a robot never strands.

Worst-case lag from the owner's revoke to enforcement, on a robot whose login is
valid: one fetch period plus one fetch plus one poll, by default about
300 s + 120 s + 2 s. That bound holds
whether or not the revoked key connects, and it is what applies to a desk holding one
connection open, a key that connected within the recheck interval, and a robot whose fetches are
backing off once the account service is reachable again (while it is unreachable, no
bound holds). Enforcement comes within seconds (the early fetch plus one poll) only
when the revoked key opens a new connection after the recheck interval away while
fetches are succeeding.

| Setting | Default | What it bounds and costs |
|---|---|---|
| `CERULION_NETD_EPOCH_SYNC_PERIOD_S` (30 to 86400) | 300 | The revocation lag for a key that stays away, at one HTTPS request per robot per period to the account service (288 a day). 300 s keeps that load negligible while a stolen desk that holds a connection open is cut within minutes. |
| `CERULION_REMOTED_EPOCH_RECHECK_S` (5 to 3600) | 60 | How soon a key that reconnects asks for another early fetch. Shorter cuts a quickly reconnecting revoked key sooner, at up to one extra request per key per interval. |
| Fetch deadline | 120 s | Above the worker's own bound (a robot-proof fetch bounded at 24 s, then a 30 s refresh-lock wait, a 30 s session refresh and its 1 s save, a 30 s access request: 115 s), so it never stops a session refresh midway. A device-certificate renewal starts only within the worker's first 15 s, and takes at most 62 s (a session refresh bounded to 30 s plus 1 s to save it, two 15 s requests, one 1 s store-lock wait), so it also ends by 77 s. |
| Robot-proof request timeout | 8 s | Each robot-proof request: a challenge request, up to two retries at the times the service names, the access request, all within the fetch's 24 s, three requests' timeouts. With the login fallback's 91 s after them the worker ends by 115 s. |
| Robot challenge budget | 900 an hour | The supervisor starts a fetch at most every 5 s (720 an hour); the rest covers a restarted supervisor, which fetches at once. Only requests signed by the robot's key count. A `cerulion-netd` that restarts every few seconds can use the budget up; its fetches then fail with a 429, counted by the supervisor's failure backoff, until the hour's window resets, while the robot keeps its last applied epoch. |
| `CERULION_NETD_EPOCH_SYNC_STOP_GRACE_S` (5 to 120) | 35 | How long a netd shutdown waits for a running fetch: one 30 s account request plus 5 s, so a session refresh in flight publishes its rotated, single-use token pair instead of being stopped midway. The shutdown, like the teardown before a robot server restart, sends the fetch SIGTERM as it begins, after which the fetch starts no login session fallback, session refresh or certificate renewal, so only an exchange already in flight needs this wait, which runs from that signal. A shutdown that lands during a fetch can take up to this long; one with no fetch running, or a fetch that ends sooner, does not wait. The wait overlaps the robot server's own stop, and a fetch still running once both have ended is stopped; netd's `CERULION_NETD_HARD_EXIT_MS` deadline is extended by it. The fetch runs in its own process group, so a Ctrl-C to netd's process group does not end it early. Under systemd, set `KillMode=mixed` so a service stop signals only netd and this wait applies. |
| Failure backoff | 5 s doubling to 300 s, never past the period | A short outage costs one short delay; a long one stops hammering the service. Fetching never stops, and recovery is no slower than the period. |
| Epoch and response size | 1 MiB epoch file, 2 MiB access response | The robot's daemon applies an epoch file of at most 1 MiB (the epoch as hex), about 16,000 revoked accounts and keys. The access response lists each revoked id again beside the signed epoch, so the robot-key fetch reads a response up to twice that file. A fetched epoch above the file's bound is refused before it is written, and the robot keeps its last applied epoch. |
| Apply poll | 2 s | The time from a fetched epoch to enforcement, at one file check per poll. |
| Desk refresh bound (`EPOCH_SYNC_BUDGET`) | 1 s | The most a listing or `viz --robot` waits on the account service before dialing. |

Polling is the delivery mechanism because nothing can reach a robot from the account
service today. The planned replacement is a change notification pushed from the
account service to the robot, which would make the lag a network round trip and drop
the periodic requests; the periodic fetch would then remain only as the fallback.
The robot-proof fetch needs no valid login session, so a robot whose login has lapsed,
after months offline for example, still learns its revocations once it is back online.
The worker still checks locally that the machine's stored login names the
registration's owner, so a robot signed out with `cerulion logout` keeps its last
applied epoch. When the robot-proof fetch fails, the login fallback needs a valid or
refreshable session, and a robot whose login has also lapsed then keeps its last
applied epoch.

**The desk push.** When a desk dials a robot, it hands over the latest epoch it has
cached. Before `topic list` probes the account's robots and before `viz --robot`
dials its robot, the desk refreshes that robot's cache from the account service
(the stored session only, within `EPOCH_SYNC_BUDGET`, 1 s, never blocking the dial).

**It is UNCONDITIONAL: there is no flag, env gate or config knob to withhold it**
(by design). Revocation propagation is not something a user opts into: a
knob would let someone dial a robot while silently withholding a revocation they are
holding, which would be a footgun. With nothing cached the push is a
silent no-op, and a missing or unusable cache never denies access.

| Step | Where |
|---|---|
| An online sync fetches `GET /v1/robots/{id}/access` and caches `{ intermediate, signed_epoch }` at `~/.cerulion/epochs/<robot>.epoch` (`base64url(postcard(EpochSyncWire))`) | The account-robot listing and `viz --robot` before each dial (`AccountRobotDirectory::sync_robot_epoch`), Studio / the account page (`cerulion_cli_engine::account_cmd::sync_robot_epoch_to_cache`) |
| The desk reads that cache at dial time and hex-encodes it | `cerulion_wireclient::config::resolve_epoch_sync` |
| The desk decides what to send + what the answer meant | `cerulion_wireclient::epoch` (`prepare_epoch_push` / `classify_epoch_reply`); ONE implementation, shared |
| The desk sends it on the connection it already has, right after the catalog admission gate | **BOTH** desk paths: `cerulion-netd`'s iroh WAN plane (every dial of a WAN robot) **and** the `cerulion connect` verb (`cerulion_connectd`'s session driver) |
| The robot verifies + applies it | `cerulion_remoted`'s `sync_epoch` wire verb → `SharedTrust::apply_epoch` |

Both desk paths dial the same `cerulion/wire/2` control plane and run the same shared
substrate, so they cannot diverge in what a push does or reports. The outcome is
observable state, not just a log line:
`IrohMirrorPlane::last_push_outcome(robot)` on the WAN plane and
`ConnectSummary::epoch_push` for a `cerulion connect` session, both
`cerulion_wireclient::epoch::EpochPushOutcome`. Both are SURFACED on their production
path: netd logs the robot's carriage state on every demand (including a demand that
reuses an existing connection, where no push happens), and `cerulion connect` prints a
one-line summary at session end, so an operator learns a revocation did not land
without grepping the dial's logs.

Those two lines are levelled by `EpochPushOutcome::severity()`: **three** classes, not
two, because "the robot is current" and "this desk failed to carry a revocation" do not
partition the space:

| Severity | Level | Which outcomes | Why |
|---|---|---|---|
| `Current` | `info` | `Applied`, `AlreadyCurrent` | The robot took what this desk carried, or already had it. |
| `NothingToCarry` | `debug` | `NoCacheDir`, `NoCachedEpoch` | This desk holds nothing for this robot: a never-synced desk, or a guest desk (the account service's access endpoint is owner-only). There is no revocation being withheld, and this is a PERMANENT steady state: warning about it on every connect and every demand would be a false alarm that trains operators to ignore the real one. The shared substrate still names the exact path it searched, once, at `info`. |
| `NotCarried` | `warn` | `UnverifiedRobotIdentity`, `CacheUnreadable`, `CacheTooLarge`, `NoSink`, `Rejected`, `NotDelivered`, `TransportFailed` | This desk was (or may well have been) holding a revocation that did NOT reach the robot. The one class an operator must act on. |

### One cache, resolved identically by every party

Three independent places resolve the cache: the WRITER, the `cerulion connect` session,
and `cerulion-netd`'s WAN plane. All three go through the SAME functions in
`cerulion_pairing::verify`, because a divergence is invisible at both ends; the writer
reports "cached", the reader reports "nothing cached", and revocations silently never
travel:

| Which part | The one function |
|---|---|
| The DIRECTORY | `resolve_epoch_dir`: `CERULION_EPOCH_DIR` (a DESK-wide var, honored by every path) if set, else the `epochs/` dir NEXT TO the desk key file |
| The FILE NAME | `epoch_cache_file_name`: `<robot>.epoch`, path separators neutered |
| The two joined | `epoch_cache_path_in` |

The CLI and the network daemon resolve one epoch cache path. Each party's entry
point, and the test that pins it against the same literal path:

| Party | Production resolution | Its pin |
|---|---|---|
| The cache WRITER | `account_cmd::resolve_epoch_cache_path` (env + the well-known `~/.cerulion/desk.key`), which `sync_robot_epoch_to_cache` calls | `account_cmd::the_writer_resolves_the_shared_epoch_cache_path` |
| `cerulion connect` | `epoch::resolve_epoch_dir_from_env` + `epoch_cache_path`, from `ConnectCli::into_config` | `cerulion_wireclient::epoch::both_desk_paths_resolve_one_cache_path` |
| `cerulion-netd`'s WAN plane | `WanRegistry::from_env` → `WanRegistry::epoch_cache_path` | `cerulion_netd::wan::netd_from_env_resolves_the_shared_epoch_cache_path` |

The writer anchors on the WELL-KNOWN desk key `~/.cerulion/desk.key` (the same file
`cerulion connect` defaults `--key-file` to, and the conventional target of
`CERULION_NETD_DESK_KEY`). A deployment that keeps its desk key elsewhere must set
`CERULION_EPOCH_DIR`, which is exactly why that var is DESK-WIDE: it is the ONE knob that
keeps all three in agreement.

**Which `<robot>` keys the cache: the name the DESK knows the robot by**, the
name pinned in `~/.cerulion/robots.toml` (whose name→eid binding the dial
then authenticates cryptographically), never the name the robot reports about itself in
its catalog. A peer-reported key would let the dialed robot choose which cached artifact
it is handed, e.g. another robot's signed epoch, whose revoked account/device ids are
none of its business. A desk with no pinned name for the robot it dialed (a raw `--eid`
dial, or two names pinned to one eid) pushes NOTHING and says so
(`UnverifiedRobotIdentity`); it never falls back to the peer's word to select a file.
netd is unaffected: its demand key is already the operator-configured WAN-registry name.

The cache-LOCATION check runs FIRST, so a desk with no epochs directory at all reports
`NoCacheDir` ("this desk holds nothing") rather than `UnverifiedRobotIdentity` (whose
remediation is "pin the robot's name"); the reason must match the situation the operator is
actually in. Two further `robots.toml` shapes also yield no desk-verified name, because
both are worse than pushing nothing: a name starting with `-` (which the sibling binary's
argument parser would read as a flag and abort the whole dial) and two names for DIFFERENT
robots whose `<robot>.epoch` files collide (by case on a case-insensitive filesystem, or
by the separator-neutering rule on any filesystem), which would hand one robot's signed
epoch to the other.

The cache is written atomically (temp + rename), so a reader only ever sees the old
artifact or the new one, never a truncated (and therefore unreadable) one.

This mirrors how owner-signed **grants** travel (one canonical wire shape in
`cerulion_pairing`, a desk-side resolver next to `resolve_owner_grant`, a loud
robot-side decode), on the plane the desk is already on: the WAN dial uses
`cerulion/wire/2`, so the push is a control verb there rather than a second
`cerulion/ops/1` connection.

**The desk is a courier, not a trust anchor.** There is no desk-side signature check.
The robot re-verifies the intermediate against its OWN root set plus the epoch's
signature, issuer, robot id, and the monotonic floor. A desk can therefore push
nothing the robot's own CA did not sign, and a **stale** push is a harmless reported
no-op (`applied: false`); an out-of-date desk can never roll a robot back.

**A revoked desk pushing its own revocation is correct and expected.** The robot has
not synced yet, so the desk is admitted; it delivers the epoch intact; the
sweep then evicts its **demanded streams** on the next tick (a connection holding no
demands is not swept; it lingers harmlessly, with every later demand denied at the
gate). Delivery does not depend on the courier still being welcome.

**Freshness does not deny access.** No cache (the normal state for a never-synced
desk, and for every guest: the access endpoint is owner-only), a corrupt cache, an
oversized cache, an older robot that does not know the verb, an unreachable account
service, or a robot that refuses the epoch: each is LOGGED, recorded as an outcome,
and the dial proceeds. The only fatal case is a control-stream transport failure
mid-push, which leaves the framing desynced and would break every later demand anyway
(recorded as `TransportFailed`; a re-dial recovers).

Two refusal CLASSES are kept DISTINCT because they call for different operator actions:

- **`NoSink`**: the robot has no usable epoch sink for this artifact, in three shapes:
  no sync sink is wired; it PREDATES the verb entirely (it cannot even decode the
  request, and answers the shared `UNDECODABLE_REQUEST_NEEDLE` marker); or it refuses
  the artifact's ENVELOPE VERSION (`EPOCH_VERSION_UNSUPPORTED_NEEDLE`; the two builds
  disagree on the epoch-sync wire shape). *Fix: upgrade/configure a build. The epoch
  itself is not implicated.*
- **`Rejected`**: the robot verified the epoch and refused it. *Fix: investigate the
  epoch: forged, issued for a different robot, or a skewed robot clock.*

Each shape keeps its OWN remediation text (pinned by test, so they cannot collapse into
one message), and every peer-supplied string is sanitized + length-bounded before it
reaches a desk log line; a robot's error text is fully peer-controlled and the desk is
where it becomes operator-visible output.

An **oversized** cached artifact is refused desk-side (`CacheTooLarge`) rather than
sent: a control frame over the peer's 16 MiB cap is not merely rejected by the robot's
reader, it consumes the length prefix and permanently desyncs its control stream, so
sending one would turn a cache problem into a dial that fails forever.

**Scope:** the push rides the **WAN (iroh) plane**, where pairing and the accept gate
live. The zenoh LAN plane has no trust store, so there is no epoch to apply there.

## Device self-service (the CLI surface)

A user manages their OWN devices from the CLI (account self-service, like
`cerulion login`):

- `cerulion account devices list`: enumerate your devices (id, kind, revoked state).
- `cerulion account devices revoke <device_id>`: revoke a lost/decommissioned desk.

Self-revoke is **account-scoped**: the account service refuses (404) a device the
caller does not own. Revoking has two effects:

1. It flips the cloud `devices.revoked` record, which **refuses any future
   re-registration** of the key: a revoked device can no longer obtain a fresh device
   cert (`register_device` → 409); the key is dead until you provision a NEW one.
2. It **fans the device into the revocation epoch of every robot you OWN** (reusing the
   `robot_revoke` epoch machinery), so those robots refuse it at their accept gate once
   they sync. The CLI reports how many owned robots were updated (`robots_updated`).

**Scope (what self-revoke does NOT reach):**

- A robot the account is only a **guest** on (granted-but-not-owned) is NOT cut by
  self-revoke; that robot's OWNER must revoke the device via
  `POST /v1/robots/{id}/revoke`. (accountd cannot enumerate robots the account merely
  has a desk-carried grant on; those grants live off-cloud.)
- Per-robot enforcement lands only once each robot **syncs** the new epoch (the offline
  gap below). The CLI output says so.

**Robot ACL management has no robot CLI verb** (by design:
robot-management flows live in Studio / the web account page, not the CLI). The
account-service endpoints + the `cerulion_cli_engine::account_cmd::{revoke_robot_access,
fetch_robot_access}` engine functions are the tested, ready seam those surfaces call.

### Re-signing in after a device is revoked

When a revoked desk runs `cerulion login`, `POST /v1/devices` answers `409 Conflict`
naming the revoked key. Under the local credential store lock, `cerulion login` rotates
the machine's Ed25519 key (`identity/device.key` and `desk.key`), retries device
registration once with the fresh key, clears local team `leaf.der`, `bundle`, and
`high_water` files across all team directories (leaving `high_water.lock` in place),
and prints the old and new key fingerprints and what it cleared. If the retry fails,
`cerulion login` restores the previous key on both names, leaves team state untouched,
and exits non-zero. (User-facing message wording is provisional.)

If the machine is also a registered robot sharing that machine key (checked under
`CERULION_STATE_ROOT`, or `<config>/robot-state` by default), `cerulion login` refuses
rotation and exits non-zero: replacing the key alone will not restore robot access, so
the robot must be paired again.

Key rotation writes a 0600 backup (`identity/device.key.bak`) and a phase marker
(`identity/device.key.rotation`) through `prepared`, `replaced`, and `registered`
phases. Lockless machine-key readers never mutate on-disk files during a pending
rotation; instead they resolve the effective key read-only (`prepared` returns the old
key from `device.key.bak`; `replaced` and `registered` return the new key). On-disk
repair runs only under the credential store lock on the next `cerulion login`:
`prepared` restores the old key on both names and removes the backup and marker;
`replaced` keeps the new key on both names and leaves the backup until login registers
the new key and clears team state; `registered` finishes clearing team `leaf.der`,
`bundle`, and `high_water` (never `high_water.lock`) before removing the backup and
marker.

## The Team & access page

The owner-facing surface for all of the above is the **Team & access page**, a
**hosted** web page the account service serves at `GET /team`, rendered **inside
Cerulion Studio** in an in-app webview. An owner sees their robots, each robot's
revocation state, and their own devices, and can revoke from the page.

It is hosted rather than bundled into Studio for two reasons: Studio only has to
open a webview, and access logic lives with the service that **owns** access, so
a change reaches every desk with no Studio release.

### What the page shows (and what it deliberately does not)

| Section | Source | Actions |
|---|---|---|
| **Robots you own** | `GET /v1/robots` (owner-scoped) + `GET /v1/robots/{id}/access` | revoke an account / a device key from that robot |
| **Your devices** | `GET /v1/devices` | self-revoke a desk (fans into every owned robot) |

**Grants are not listed**, and cannot be. They are **desk-carried and
signed offline**, so the account service has no grant table to enumerate (see the
scope note above). What the cloud owns, and what this page edits, is each
robot's **revocation set**. The page says so in an always-visible footer rather
than implying a completeness it does not have.

### No confirmation prompts

Revoking a device, **including the last remaining device**, carries **no
confirmation prompt** (by design). Account-keyed recovery means a
wrongly-revoked desk is re-provisioned by signing in again, so the page does not
gate the action behind a dialog. Irreversibility is stated inline (the epoch
sets are grow-only). The page's test
`team::tests::revokes_have_no_confirmation_prompt` keeps it that way.

### The credential never rides a URL

`GET /team` is **not** session-gated: a browser navigation cannot carry an
`Authorization` header, and the document itself holds **no account data**; it is
inert chrome plus the script that fetches it. Everything of value comes from the
session-authed endpoints above, each of which authenticates the bearer and enforces
owner-only on its own.

The token reaches the page over a **host handshake**:

1. The page loads and posts `{"cmd":"team_ready"}` over the host's IPC bridge.
2. Studio resolves the desk's **current** tokens from `~/.cerulion/auth.json` and
   calls `window.__cerulion_session({session_token, refresh_token, …})`.
3. The page boots. On a 401 it refreshes via `POST /v1/auth/refresh` and posts the
   **rotated** pair back (`team_session_update`) so Studio persists it: accountd's
   refresh is single-use, so the desk's stored pair must be replaced or the next
   `cerulion` cloud call would present a spent token. A failed persist is loud: the
   host acks the reason and the page raises it in a **persistent** alert bar (not a
   self-clearing toast) carrying the `cerulion login` repair. It is reported *in the
   live page* on purpose: after a successful refresh the rotated pair exists nowhere
   but that page's memory, so replacing the document to report the failure would
   destroy the desk's only live credential.

No credential is ever placed in a URL, a query string, a redirect, or an access
log. Opened in a plain browser (no host) the page renders a loud "open this from
Cerulion Studio" state, never a blank page, and never a token-paste box.

Self-containment is **enforced**, not just documented: the page inlines all CSS/JS
and is served with `Content-Security-Policy: default-src 'none'; … connect-src
'self'`, so a future edit that adds a CDN font or script is blocked at runtime
rather than silently phoning out.

## The OFFLINE gap (read this)

Revocation is **ONLINE-enforced**. The robot only learns of a revocation once it
**syncs the newer epoch**. Until then:

- Desk-carried, owner-signed grants are verified **offline** against the robot's
  own owner chain; a robot that is offline indefinitely will keep honoring a grant
  whose cloud-side revocation it has never seen.
- The defenses that DO hold offline are (a) the grant's own **finite expiry**
  (`not_after_ns`, honored at every access check) and (b) the **anti-rollback
  high-water floor** (a rolled-back clock cannot resurrect an expired credential).

The delivery rule settles **how** an epoch travels (desks push it on connect; see
[Epoch delivery](#epoch-delivery)), which narrows the gap considerably: a robot
syncs the moment ANY desk carrying a newer epoch dials it, including the revoked desk
itself. It does not eliminate the gap, because a robot nobody dials (or that only
never-synced/guest desks dial) still has not heard. For that residue the defenses
remain (a) the grant's own finite **expiry** and (b) the anti-rollback **high-water
floor**.

So: treat device/account revocation as **effective once the robot next syncs**, and
lean on short grant expiries for guests that must be revocable while the robot is
offline.

## Where the code lives

| Concern | Location |
|---|---|
| Epoch format (`revoked_devices`) | `cerulion_pairing::format::AccessListEpoch` |
| Trust-store apply + tombstone | `cerulion_pairing::verify::TrustStore` (`apply_epoch`, `is_device_revoked`, `verify_chain`/`verify_owner_grant`) |
| Robot-side sync seam | `cerulion_remoted::SharedTrust::apply_epoch` |
| Epoch-sync wire shape | `cerulion_pairing::verify::EpochSyncWire` (shared by both sides; versioned + strictly decoded) |
| Cache file name | `cerulion_pairing::verify::epoch_cache_file_name` (ONE convention the writer + every reader resolve), keyed by the DESK's name for the robot |
| Desk carriage | `cerulion_wireclient::config` (`resolve_epoch_sync`, `encode_epoch_cache`) |
| Cache DIRECTORY + key | `cerulion_pairing::verify` (`resolve_epoch_dir` + `EPOCH_DIR_ENV`, `epoch_cache_file_name`, `epoch_cache_path_in`): ONE resolver every desk path AND the writer share; `cerulion_wireclient::epoch` re-exports them + the single env read `resolve_epoch_dir_from_env` |
| Desk push DECISIONS | `cerulion_wireclient::epoch` (`prepare_epoch_push`, `classify_epoch_reply`, `EpochPushOutcome`), shared by both desk paths |
| Desk push on dial | `cerulion-netd`'s iroh WAN plane (`push_epoch`) **and** `cerulion connect` (`cerulion_connectd::worker::push_epoch`); both bound BOTH halves of the control round-trip, so a stalled peer can never hang the dial |
| Cache WRITER | `cerulion_cli_engine::account_cmd` (`sync_robot_epoch_to_cache` → `resolve_epoch_cache_path` → the shared `resolve_epoch_dir` + `epoch_cache_path_in`; `sync_robot_epoch_to_cache_at` is the path-injectable core), an engine seam for Studio / the account page, not a CLI verb |
| Robot-side `sync_epoch` verb | `cerulion_remoted::wire` (`WireRequest::SyncEpoch`, `WirePlane::with_epoch_sink`) |
| Accept-gate + demand enforcement | `cerulion_remoted::authorizer::PairingAuthorizer` (`KeyAccess::DeviceRevoked`) |
| Mid-session eviction sweep | `cerulion_remoted::wire::run_revocation_sweep` |
| Account service endpoints | `cerulion_accountd::api` (`/v1/robots` list, `/v1/robots/{id}/{revoke,access}`, `/v1/devices/{id}/revoke`) + `Ca::issue_epoch` |
| Team & access page (hosted) | `cerulion_accountd::team` (`GET /team`) + `crates/cerulion_accountd/assets/team.html` |
| Studio host (entry point + handshake) | `cerulion-studio` starts the shell binary, which opens the third child webview using `native/studio-shell/src/team_panel.rs` |
| CLI + engine | `cerulion_cli` (`account devices`) + `cerulion_cli_engine::account_cmd` |
