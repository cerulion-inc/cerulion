# cerulion_remoted

One endpoint: pubkey=EndpointId, 32B pairing seed; wire/2+ops/1.

## Invariants
- SessionWork: tickets outlive dropped waits; drain after join; settled includes failures.
- Linux: unreaped leader pins SID; capture id before SID; pidfds; fallback rechecks SID/birth nonatomically; no containment; probe waits/readiness/signals before spawn.
- Catalog/schema/demand/acts gate scope/origin before ports; acts order: e-stop, args, scope. Taps/mirrors keep leases; privacy beats caps; safety ops independent.
- `OpsServing::serving_holds`: acquire before shell/exec through drain/witness; ops/RCP/latch/owed hold shared fence; parent exclusive fences idle; never unlink; SIGTERM runs shutdown.
- `PairingAuthorizer` gates accepts/verbs; unknown denies (`authorizer_matrix_test.rs`). Shell/exec: owner+policy; no file ON/invalid OFF; no handle deny; hard-off wins; validate settings first.
- Bootstrap checks chassis secret/cert chain/owner grant/CPace witness; subject=TLS key (never client arg); validity/TTL/rollback via RemotedClock.
- `pair`: ONE proof (`owner_certificate_postcard`|`presentation_postcard`); envelope rejects trailing bytes; verify TLS key/owner/chain/scope/clocks/revocation; keep owner row; persist before bind; refuse narrower cert.
- `code-pair-finish`: binds SELF-account from auth key; refuses others; cloud needs roots-verified chain matching peer key; never keep owner row for guest.
- E-stop floor: any paired account, unleased, concurrent; unpaired cap 64 (paired exempt), 5s first frame (`estop_starvation_test.rs`). TLS: docs/remote_plane.md; paired Retry first. Trust: fail closed; durable store before bind (`trust.rs`).
- Pairing bytes: hand vectors (`format_vectors_test.rs`); change encoder+oracle. Store bumps migrate/refuse loudly (v3->v4); epochs monotonic wholesale-replace.
- Rows `(account, device)`; cloud predicate `TrustStore::cloud_allowed`->`CloudRefused`->`cloud_refusal` on all planes/verbs.
- `cerulion_link` not cancel-safe: never `select!`; one task/stream. connectd mirrors protocol (no remoted dep); `protocol_parity_test.rs`: update both.
- Sanitize/bound peer text (`sanitize_peer_text`). Audit: private files; append then forward; Exit reserve; shared line cap; external witness.
- Desk keys: 32B raw, `create_new`, 0600; never overwrite. `~/.cerulion` secrets: `atomic_write_secret`. Epoch resolver: `cerulion_pairing::verify` (one for writer+desk).
- Revocation sweep: own task/timer; assert standing revocation/eviction, not order (`epoch_push_e2e_test.rs`).
- Metadata: ns-checked netd snapshots/`SchemaSource`; no startup; recheck CAP_OBSERVE/privacy after awaits; schema reads hold no leases.
- Declared imports: Reliable/send_queue, native cap 1, one writer; observers best-effort/all writers; proxies keep flag; never re-export mirrors.
- Same-user outbound shares endpoint/runtime/node; pre-dial key/ns gate; per-call metadata; refusals keep readers/idle fence; cleanup errors fence control; retire outbound only.
- `OpsHost::EmbeddedTeleop` (`remote.teleop`): paired-only (`lan_access: "paired"`, never `"open"`); when present `enabled` required, `allowed_topics` defaults to `["/teleop/cmd_requested"]`; allows only `engage-estop`, `clear-estop`, `topic-publish` on `allowed_topics`; needs `TeleopHost` stop-hook synced on engage/clear; `shutdown` wired to `watched_with_shutdown`; single-shot publishes always go through `publish_on_manager` (process transport if none injected, never `publish_message_gated`), stamped at admission, refused unsent past `SINGLE_SHOT_MAX_AGE` (300 ms gate deadman).
- Host shutdown refusals: once daemon shutdown is requested, `restart`, `clear-estop`, `acquire-lease`, `renew-lease`, `release-lease`, mutating `cloud-access`, `topic-publish`, and `service-call` are refused while `engage-estop` still works; `EmbeddedTeleop` refuses `clear-estop`, `topic-publish`, and mutating `cloud-access` when its shutdown flag is set.

## Tests
- `wire_plane_test`: `-- --test-threads=1` (macOS 256-fd/iceoryx).
- Family: parallel (`cargo test -p <crate>`, no `#[ignore]`); `TransportManager::get_or_init()` `#[serial]`; e2e loopback iroh/relays, bounded awaits.
- remoted/link cold-compile iroh; remoted/connectd/wireclient/link/accountd need `-p`.

Before verb/trust/wire/pairing/epoch edits: docs/internals/remote-access.md.
