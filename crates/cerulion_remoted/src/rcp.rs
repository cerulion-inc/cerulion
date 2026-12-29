// SPDX-License-Identifier: AGPL-3.0-only
//! The `cerulion/rcp/1` plane: an MCP session between a desk on the robot's
//! access list and the robot's local `cerulion-rcpd`.
//!
//! ## Wire
//!
//! Each bidi stream the desk opens carries ONE MCP session. Every frame
//! ([`cerulion_link::write_frame`]) is one JSON-RPC 2.0 message, desk to robot
//! and robot to desk. The robot side is an MCP streamable HTTP client of
//! `cerulion-rcpd` on loopback: each admitted desk message becomes one `POST`
//! carrying the rcpd bearer token, the session's `Mcp-Session-Id` and
//! `MCP-Protocol-Version` once rcpd has issued them, and the
//! [`CALLER_HEADER`] naming the desk's device key and account. Every JSON-RPC
//! message rcpd answers with (a JSON body, or each `data:` event of an SSE
//! body) goes back to the desk as one frame. After `notifications/initialized`
//! the plane also opens rcpd's standalone `GET` event stream, when rcpd
//! serves one, and relays its messages.
//!
//! ## Authorization
//!
//! [`rcp_authorize`] is the one authorization entry point. At accept it
//! requires a claimed robot and a key whose account is on the access list.
//! Then EVERY desk message is parsed by [`classify_message`] and checked by
//! [`rcp_authorize`] for its class against the LIVE trust state before it is
//! forwarded. Before each frame goes back to the desk, the class that produced it is checked
//! again, and the session floor ([`RcpClass::Session`]) is checked every
//! [`RcpLimits::revoke_check`] as well; a key that fails the floor has its
//! connection closed.
//!
//! The e-stop takes no Observe/Act slot; its own bound is
//! [`RcpLimits::estops_in_flight`]. A notification takes no slot. Requests
//! past either bound are answered with an error, never queued. A task of its
//! own reads the stream's frames, and the session reader never waits on rcpd
//! or on the outbound queue: it hands each admitted message to the stream's
//! forwarder task, which sends them to rcpd in the order they were admitted
//! and waits for a lifecycle message's response head, and for the
//! `initialize` result, within [`RcpLimits::head_timeout`], before the next.
//! Each Observe, Act and Estop request is sent by a task of its own. Once its
//! connection to rcpd is open, just before it sends an Observe or Act message,
//! that task checks the key's access for the message's class again, and for
//! an Act message the e-stop latch. A `notifications/cancelled` naming a
//! request whose response head is not in yet waits for that head, so it
//! reaches rcpd after rcpd has taken the tool call it names, or once
//! `--rcp-head-timeout-ms` ([`RcpLimits::head_timeout`]) passes. Queued
//! notifications have [`FORWARD_NOTIFICATION_ROOM`] places of their own; a
//! notification past them is dropped, so a request that holds a slot always
//! fits the queue. The forwarder stops when the stream's writer has stopped
//! and ends with its session; an error reply the outbound queue cannot take
//! is dropped.
//!
//! ## The e-stop latch
//!
//! The plane obeys the robot's one e-stop latch, the
//! `cerud::lease::ControlLease` that the ops plane's `engage-estop` engages
//! and its act verbs check, through the same [`EstopLease`] they share. An
//! admitted `estop` message engages that latch through
//! [`EstopLease::engage`] before it is forwarded, so an unreachable rcpd or a
//! spent e-stop bound still leaves it engaged, and the engage is counted
//! before it waits for the lease's lock, so an act verb sends nothing more
//! once it is counted. While the latch is engaged or an engage is counted,
//! every Act message is refused with [`DENIED_CODE`] before rcpd
//! ([`ESTOP_ENGAGED_REFUSAL`]), and `estop_clear` with
//! [`ESTOP_CLEAR_REFUSAL`]; Session, Observe and Estop messages still pass.
//! The latch is read when a desk's message arrives and again on the open
//! connection to rcpd just before the plane sends it. rcpd's own latch closes
//! on an `estop` tool call, so an ops `engage-estop` on the daemon also sends
//! one into rcpd once it has engaged the latch, again until rcpd answers (see
//! [the ops e-stop in rcpd](#the-ops-e-stop-in-rcpd)): rcpd then refuses each
//! mutating call it holds when the `estop` reaches it and has not yet
//! published, and the call it is running, already published, runs on. The
//! latch persists to `<data_dir>/estop.latch` across restarts and clears only
//! through the authorized `clear-estop` ops verb. While it is clear,
//! `estop_clear` reaches rcpd as any tool call does.
//!
//! ## The ops e-stop in rcpd
//!
//! For each ops `engage-estop`, the daemon's `engage-estop` verb counts the
//! engage with `RcpdEstop::send` after it has engaged the latch, and `send`
//! returns at once. A delivery, on a task of its own, sends rcpd an
//! [`ESTOP_TOOL`] call over the plane's [`RcpLink`] and sends it again until
//! rcpd answers that its latch closed; its outcome changes neither the
//! verb's answer nor the latch.
//!
//! Each attempt opens an MCP session of its own: it reads the token file
//! with its mode check, sends `initialize`, `notifications/initialized` and
//! the `estop` call with the `reason` [`OPS_ESTOP_REASON`], each response head
//! within [`RcpLimits::head_timeout`] or 1 s, whichever is longer, and each
//! answer within 10 s after it, and then deletes the session, within 2 s.
//! [`CALLER_HEADER`] names the engager as [`caller_identity`] does, so rcpd
//! receipts and journals the `estop` under the same identity as that desk's
//! rcp calls. An attempt succeeds when the call's result says
//! `"estopped": true`. It fails when rcpd is unreachable, the token file
//! fails its check, rcpd answers with an error, an HTTP error status or a 404
//! for the session, the result does not say `estopped`, or no head or answer
//! comes in time. After a failure the delivery waits 100 ms, twice as long
//! after each further failure, at most 2 s, and tries again. A failure is
//! logged at warn with its reason the first time and at the 10th, 100th and
//! 1000th failure and so on, and at debug otherwise; the closed latch is
//! logged at warn, with the count of failed attempts.
//!
//! One delivery runs at a time. It covers every engage since rcpd last
//! answered one, under the identity of the first: an engage while it runs
//! starts none, and when that engage came after the attempt rcpd answers
//! began, the delivery sends the `estop` once more. An engage after a
//! delivery ended starts a new one. A delivery that ends before rcpd
//! answers logs at error when the daemon stops gracefully (on Ctrl-C or
//! SIGTERM, through `RcpdEstop::shut_down` in the daemon's teardown), when its
//! task panics or when its runtime is dropped; at that graceful stop an
//! attempt rcpd issued an MCP session first deletes it. One that ends while
//! it deletes the MCP session of an attempt rcpd answered logs at error when
//! an engage came after that attempt began, since the `estop` it still owed
//! that engage was not sent, and logs nothing otherwise. A stop the hard-exit
//! deadline or a second signal ends, a SIGKILL or a crash may end it with no
//! line or `DELETE`. An `estop` over this plane reaches rcpd in its own
//! stream when the stream can forward it, and starts this retrying delivery
//! under the same engager generation whenever the stream does not confirm
//! `rcpd` latched with a successful JSON-RPC `estop` result (or
//! `estop_superseded`): a lost session, no upstream, a spent e-stop-in-flight
//! bound, a full forward queue, a connect or send error, a response-head
//! timeout, any non-2xx HTTP status (or 202 without a result), a response body
//! that fails, outgrows the relay bound, ends without a confirming `estop`
//! result, returns a non-superseded error, or exceeds `OPS_ESTOP_ANSWER`, or
//! an aborted stream, dropped relay task, or stopped outbound writer before
//! confirmation. Fallback deliveries carry the sanitized `reason` (bounded to 200 characters,
//! falling back to [`OPS_ESTOP_REASON`]) of the same `estop` whose caller
//! identity and generation the delivery uses (when several `estop` calls share
//! one delivery, that is the `estop` that started it), and
//! `RcpdEstop::shut_down` hands off any still-unconfirmed rcp `estop` at
//! shutdown start so it is delivered within the drain bound. A library host
//! has no rcp link and refuses `engage-estop`.
//!
//! A request sent with rcpd's session id that rcpd answers with HTTP `404`
//! (rcpd restarted and no longer knows the session) is answered with
//! [`UPSTREAM_CODE`]. When that request is an `estop`, the plane starts the
//! retrying ops delivery and says so in the reply. The reader then reads on
//! until the desk ends its side or [`RcpLimits::drain`] passes, and sends
//! nothing more to rcpd on that stream: an authorized `estop` engages the ops
//! latch, starts the retrying ops delivery, and is answered with
//! [`UPSTREAM_CODE`] saying delivery to rcpd is pending, every other request
//! gets the session-lost error, and a notification is dropped. Then the
//! stream ends. A response body that ends without the response to its request
//! is answered with [`UPSTREAM_CODE`] too.
//!
//! | Method | Class | Requirement ([`requirement`]) |
//! |---|---|---|
//! | `initialize`, `ping`, `notifications/initialized`, `notifications/cancelled` | Session | any account on the access list |
//! | `resources/list`, `resources/read`, `resources/templates/list`, `resources/subscribe`, `resources/unsubscribe`, `subscriptions/listen`, `tools/list` | Observe | `CAP_OBSERVE` and role value <= `VIEWER` |
//! | `tools/call` with `params.name` `estop` | Estop | any account on the access list (the e-stop floor) |
//! | `tools/call`, any other tool | Act | `CAP_TELEOP` and role value <= `OPERATOR` |
//! | anything else, a batch, a response, or any message that fails the strict parse | none | denied |
//!
//! A denied request is answered with a JSON-RPC error carrying its id; a
//! message whose id cannot be read is answered with id `null`; a denied
//! notification gets no answer. Nothing denied reaches rcpd. The plane adds
//! and removes no rcpd tool limit: what rcpd refuses, it refuses.
//!
//! ## The rcpd link
//!
//! [`RcpLink`] names rcpd's loopback address and the robot-local token file.
//! The file holds the token rcpd reads from `CERULION_RCP_TOKEN`, either bare
//! or as one `CERULION_RCP_TOKEN=<token>` line, so the same file can be a
//! systemd `EnvironmentFile=` for rcpd. The daemon runs [`ensure_token_file`]
//! at startup through [`prepare`], which logs a failure at error and lets the
//! daemon serve on; the token is read, with the same mode check, when each
//! session opens, and a session that cannot read it answers every request
//! with [`UPSTREAM_CODE`]. The link must be a loopback address: [`prepare`]
//! refuses any other.

use std::borrow::Cow;
use std::collections::HashMap;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, PoisonError, Weak};
use std::time::Duration;

use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use cerulion_link::{accept_frame_stream, read_frame, write_frame, Connection, SendStream};
use cerulion_pairing::format::{AccountId, Role, Scope};
use cerulion_pairing::verify::AccessRow;
use http_body_util::{BodyExt, Empty, Full};
use hyper::body::{Bytes, Incoming};
use hyper::header::{HeaderValue, ACCEPT, AUTHORIZATION, CONTENT_TYPE, HOST};
use hyper::{Method, Request, Response, StatusCode};
use hyper_util::rt::TokioIo;
use serde_json::{json, Map, Value};
use tokio::net::TcpStream;
use tokio::sync::{mpsc, watch, Notify, OwnedSemaphorePermit, Semaphore};
use tokio::task::JoinSet;
use tracing::Instrument;

use crate::estop_lease::{EstopLease, RcpLeaseHeaders};
use crate::estop_policy::{after_answer, estop_head_bound, AfterAnswer};
use crate::trust::{KeyAccess, SharedTrust};

/// The header naming the desk's device key and account on each request to rcpd.
pub const CALLER_HEADER: &str = "x-cerulion-caller";

/// The environment variable rcpd reads its token from; also the optional
/// prefix of a token file's line.
pub const TOKEN_ENV: &str = "CERULION_RCP_TOKEN";

/// rcpd's default `--http` address, 127.0.0.1:7801.
pub const DEFAULT_RCPD_ADDR: SocketAddr = SocketAddr::V4(std::net::SocketAddrV4::new(
    std::net::Ipv4Addr::LOCALHOST,
    7801,
));

/// The largest desk message accepted, bytes: 16 times rcpd's own largest
/// call frame (64 KiB), so the bound never refuses a call rcpd would take.
pub const MAX_REQUEST_FRAME: usize = 1024 * 1024;

/// The largest message relayed back to the desk, bytes: the link's frame cap,
/// the most one frame can carry.
pub const MAX_RESPONSE_MESSAGE: usize = cerulion_link::DEFAULT_MAX_FRAME_LEN;

/// The QUIC close code of a connection whose key lost rcp access.
pub const CLOSE_REVOKED: u32 = 0x5243_0001;

// 0x5243_0002 is RETIRED (it meant "too many rcp connections for this key",
// a refusal at the per-key cap); it is never reissued.

/// The QUIC close code of a key's oldest connection, closed when a newer one
/// from the same key would pass [`RcpLimits::connections_per_key`].
pub const CLOSE_SUPERSEDED: u32 = 0x5243_0003;

/// The JSON-RPC error code of a message the plane refuses to forward.
pub const DENIED_CODE: i64 = -32001;

/// The JSON-RPC error code of a message that fails the strict parse.
pub const INVALID_REQUEST_CODE: i64 = -32600;

/// The JSON-RPC error code of a request rcpd could not be reached for.
pub const UPSTREAM_CODE: i64 = -32603;

/// How long a TCP connect to rcpd may take. rcpd is on loopback, where a
/// connect either completes at once or is refused, so this only bounds a
/// wedged host; not tunable. [`RcpdEstop::shut_down`] also holds its total
/// shutdown work to this bound: up to [`OPS_ESTOP_SHUTDOWN_DRAIN`] (3 s) to
/// let any in-flight committed `clear-estop` (capped to
/// [`OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF`], 1 s, during drain so at least 2 s
/// remain for an overtaken `estop` delivery), in-flight `engage-estop`, and
/// owed `estop` delivery settle (zero wait when nothing is in flight or owed),
/// then marks the daemon stopping and waits the remaining share (at least
/// [`OPS_ESTOP_DELETE`], 2 s) for any still-running delivery task to send its
/// session `DELETE` and exit.
pub(crate) const CONNECT_TIMEOUT: Duration = Duration::from_secs(5);

/// Frames queued for the desk per session; the byte budget
/// ([`RcpLimits::session_buffer_bytes`]) is the bound that matters, this only
/// caps the count of tiny frames.
const OUTBOUND_QUEUE: usize = 32;

/// The places for notifications in a stream's forward queue, past its request
/// slots ([`RcpLimits::in_flight`] plus [`RcpLimits::estops_in_flight`]): a
/// notification takes no slot but holds one of these places while it is
/// queued and sent.
pub const FORWARD_NOTIFICATION_ROOM: usize = 4;

/// The refusal of a request the stream cannot take: its slots, or its
/// forward queue, are full.
const TOO_MANY_IN_FLIGHT: &str = "refused: too many requests in flight on this rcp stream";

/// The rcp plane's bounds and timers. Each default states its reason; each is
/// a `cerulion-remoted` flag ([`RcpFlags`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RcpLimits {
    /// Concurrent sessions (bidi streams) per connection
    /// (`--rcp-sessions-per-connection`, default 4): one MCP client uses one;
    /// a few allow a reconnect overlapping its predecessor.
    pub sessions_per_connection: usize,
    /// Concurrent rcp connections per device key
    /// (`--rcp-connections-per-key`, default 4): one desk runs a few MCP
    /// clients at most; the cap stops one key exhausting robot sockets. A
    /// connection past it closes the key's oldest, so a desk that crashed is
    /// never locked out.
    pub connections_per_key: usize,
    /// Concurrent in-flight Observe, Act and lifecycle requests per session
    /// (`--rcp-in-flight`, default 8): rcpd serializes tool calls, so more than
    /// a few in flight only queue inside rcpd. A request past it is answered
    /// with an error, never queued.
    pub in_flight: usize,
    /// Concurrent e-stop calls per session (`--rcp-estops-in-flight`, default
    /// 2): rcpd latches on the first, so a second only covers a lost answer.
    pub estops_in_flight: usize,
    /// Bytes queued for the desk per session before producers wait
    /// (`--rcp-session-buffer-bytes`, default 32 MiB): two of the largest
    /// relayable messages ([`MAX_RESPONSE_MESSAGE`]).
    pub session_buffer_bytes: usize,
    /// How often a session re-checks the session floor with no traffic
    /// (`--rcp-revoke-check-ms`, default 5000): the longest a revoked, idle
    /// desk keeps its connection; a frame sent or answered is checked at once.
    pub revoke_check: Duration,
    /// How long rcpd may take to send a response head (`--rcp-head-timeout-ms`,
    /// default 30000): rcpd sends a streamed head before running the tool, so
    /// this bounds only a wedged rcpd, never a long tool call.
    pub head_timeout: Duration,
    /// How long forwarded requests may still answer after the desk ends its
    /// side of the stream (`--rcp-drain-ms`, default 30000). The drain starts
    /// once the forwarder is done: it has sent every message the reader
    /// admitted, or handed it to a task that sends or refuses it, or it
    /// stopped when the stream's writer stopped. The drain matches the head
    /// bound, so a request sent just before the end is not cut off. When rcpd
    /// lost the stream's session, the drain runs from the loss, and the reader
    /// reads on within it.
    pub drain: Duration,
}

impl Default for RcpLimits {
    fn default() -> Self {
        Self {
            sessions_per_connection: 4,
            connections_per_key: 4,
            in_flight: 8,
            estops_in_flight: 2,
            session_buffer_bytes: 2 * MAX_RESPONSE_MESSAGE,
            revoke_check: Duration::from_secs(5),
            head_timeout: Duration::from_secs(30),
            drain: Duration::from_secs(30),
        }
    }
}

/// The security class of one desk message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcpClass {
    /// Session lifecycle: initialize, ping, initialized, cancelled.
    Session,
    /// Reading the robot: resources, subscriptions, the tool list.
    Observe,
    /// Calling a tool.
    Act,
    /// Calling rcpd's built-in [`ESTOP_TOOL`]: the e-stop floor, any account
    /// on the access list, as the ops plane's `engage-estop`.
    Estop,
}

/// The name of rcpd's built-in e-stop tool.
pub const ESTOP_TOOL: &str = "estop";

/// The name of rcpd's built-in tool that clears its own e-stop latch.
pub const ESTOP_CLEAR_TOOL: &str = "estop_clear";

/// The HTTP header carrying `cerulion-remoted`'s epoch-scoped e-stop
/// generation (`<16-hex-epoch>:<decimal-seq>`). Pinned against
/// `cerulion_rcpd::caller::ESTOP_GEN_HEADER`.
pub const ESTOP_GEN_HEADER: &str = "x-cerulion-estop-gen";

/// The HTTP header carrying the active control-lease identifier to rcpd.
/// Pinned against `cerulion_rcpd::caller::LEASE_ID_HEADER`.
pub const LEASE_ID_HEADER: &str = "x-cerulion-lease-id";

/// The HTTP header carrying the monotonic control-lease fencing token to rcpd.
/// Pinned against `cerulion_rcpd::caller::FENCING_TOKEN_HEADER`.
pub const FENCING_TOKEN_HEADER: &str = "x-cerulion-fencing-token";

/// The HTTP header carrying the active control lease's remaining monotonic TTL
/// in milliseconds to rcpd. Pinned against
/// `cerulion_rcpd::caller::LEASE_REMAINING_MS_HEADER`.
pub const LEASE_REMAINING_MS_HEADER: &str = "x-cerulion-lease-remaining-ms";

/// The HTTP header carrying `cerulion-remoted`'s current monotonic fencing
/// counter when authorizing lease-free mutating calls in default mode. Pinned
/// against `cerulion_rcpd::caller::LEASE_CLEAR_GEN_HEADER`.
pub const LEASE_CLEAR_GEN_HEADER: &str = "x-cerulion-lease-clear-gen";

/// The HTTP header indicating that the caller is blocked from mutating tools
/// while allowing `ToolHost` to serve read-only manifest tools. Pinned against
/// `cerulion_rcpd::caller::LEASE_BLOCKED_HEADER`.
pub const LEASE_BLOCKED_HEADER: &str = "x-cerulion-lease-blocked";

/// The longest `reason` string `cerulion-rcpd` accepts on `estop` and
/// `estop_clear`, in Unicode scalar values. Pinned against
/// `cerulion_rcpd::tools::ESTOP_REASON_MAX_CHARS`.
pub const ESTOP_REASON_MAX_CHARS: usize = 200;

/// The error message of an Act message refused while the robot's e-stop
/// latch is engaged.
pub const ESTOP_ENGAGED_REFUSAL: &str = "refused: the robot's e-stop is engaged";

/// The error message of an [`ESTOP_CLEAR_TOOL`] call refused while the
/// robot's e-stop latch is engaged.
pub const ESTOP_CLEAR_REFUSAL: &str =
    "refused: the robot's ops e-stop is engaged; clear it with the clear-estop ops verb";

/// The error message of a queued RCP `estop` call dropped before reaching rcpd
/// because a newer authorized `clear-estop` already cleared its generation.
const ESTOP_SUPERSEDED_REFUSAL: &str = "refused: this e-stop was superseded by a newer clear-estop";

/// The error message of a request rcpd answered with HTTP 404 for the session
/// id it carried, and of every later request on that stream but `estop`.
const SESSION_LOST: &str = "rcpd lost this MCP session (it restarted); restart this MCP server";

/// How long an RCP `estop` fallback reply waits for `<data_dir>/estop.latch`
/// persistence before answering that the stop may not survive a
/// restart.
pub(crate) const ESTOP_PERSIST_REPLY_WAIT: Duration = Duration::from_secs(2);

/// How long daemon teardown waits for an in-flight `<data_dir>/estop.latch`
/// write after draining `rcpd` delivery.
pub(crate) const ESTOP_PERSIST_SHUTDOWN_DRAIN: Duration = Duration::from_secs(2);

/// Per-stream cap on deferred RCP `estop` fallback replies waiting on
/// `<data_dir>/estop.latch` persistence.
const MAX_DEFERRED_ESTOP_REPLIES: usize = 16;

/// The error message of an `estop` on a lost session when no retrying ops
/// delivery is configured (standalone plane without `RcpdEstop`).
const ESTOP_SESSION_LOST: &str =
    "rcpd lost this MCP session (it restarted), so this estop did not \
                                  reach it; the robot's ops e-stop is engaged; restart this MCP \
                                  server";

const ESTOP_SESSION_LOST_UNPERSISTED: &str =
    "rcpd lost this MCP session (it restarted), so this estop did not reach it; \
     the robot's ops e-stop is engaged in memory, but persisting the latch did not finish \
     so the stop may not survive a restart; restart this MCP server";

/// The error message of an `estop` on a lost session (both the first request
/// that got HTTP 404 and any later `estop` on that stream) when the retrying
/// ops delivery to rcpd is pending.
const ESTOP_SESSION_LOST_PENDING: &str =
    "rcpd lost this MCP session (it restarted), so this estop did not reach it on this stream; \
     the robot's ops e-stop is engaged and delivery to rcpd is pending; restart this MCP server";

const ESTOP_SESSION_LOST_PENDING_UNPERSISTED: &str =
    "rcpd lost this MCP session (it restarted), so this estop did not reach it on this stream; \
     the robot's ops e-stop is engaged in memory and delivery to rcpd is pending, \
     but persisting the latch did not finish so the stop may not survive a restart; \
     restart this MCP server";

/// The error message of an `estop` on a stream with no upstream when the
/// retrying ops delivery to rcpd is pending.
const ESTOP_NO_UPSTREAM_PENDING: &str =
    "rcpd is not reachable on this stream; the robot's ops e-stop is engaged and delivery to rcpd \
     is pending";

const ESTOP_NO_UPSTREAM_PENDING_UNPERSISTED: &str =
    "rcpd is not reachable on this stream; the robot's ops e-stop is engaged in memory and \
     delivery to rcpd is pending, but persisting the latch did not finish so the stop may not \
     survive a restart";

/// The error message of an `estop` refused by the per-stream estop-in-flight
/// bound when the retrying ops delivery to rcpd is pending.
const ESTOP_IN_FLIGHT_PENDING: &str =
    "refused: an e-stop is already in flight on this rcp stream; the robot's ops e-stop is \
     engaged and delivery to rcpd is pending";

const ESTOP_IN_FLIGHT_PENDING_UNPERSISTED: &str =
    "refused: an e-stop is already in flight on this rcp stream; the robot's ops e-stop is \
     engaged in memory and delivery to rcpd is pending, but persisting the latch did not finish \
     so the stop may not survive a restart";

/// The error message of an `estop` whose hand-off to the stream's forwarder
/// failed when the retrying ops delivery to rcpd is pending.
const ESTOP_QUEUE_FULL_PENDING: &str =
    "refused: this rcp stream's forward queue is full; the robot's ops e-stop is engaged and \
     delivery to rcpd is pending";

const ESTOP_QUEUE_FULL_PENDING_UNPERSISTED: &str =
    "refused: this rcp stream's forward queue is full; the robot's ops e-stop is engaged in \
     memory and delivery to rcpd is pending, but persisting the latch did not finish so the \
     stop may not survive a restart";

/// The error message of an `estop` that received no response head from rcpd
/// (connect failure, send/connection drop, or head timeout) when the retrying
/// ops delivery to rcpd is pending.
const ESTOP_FORWARD_FAILED_PENDING: &str =
    "rcpd did not answer this estop on this stream; the robot's ops e-stop is engaged and \
     delivery to rcpd is pending";

const ESTOP_FORWARD_FAILED_PENDING_UNPERSISTED: &str =
    "rcpd did not answer this estop on this stream; the robot's ops e-stop is engaged in memory \
     and delivery to rcpd is pending, but persisting the latch did not finish so the stop may \
     not survive a restart";

/// The error message of an `estop` answered by rcpd with a non-2xx HTTP status
/// (4xx or 5xx) when the retrying ops delivery to rcpd is pending.
const ESTOP_HTTP_REJECTED_PENDING: &str =
    "rcpd rejected this estop on this stream; the robot's ops e-stop is engaged and delivery to \
     rcpd is pending";

const ESTOP_HTTP_REJECTED_PENDING_UNPERSISTED: &str =
    "rcpd rejected this estop on this stream; the robot's ops e-stop is engaged in memory and \
     delivery to rcpd is pending, but persisting the latch did not finish so the stop may not \
     survive a restart";

/// The error message of an `estop` whose response body failed, timed out, or
/// ended without confirming rcpd's latch when the retrying ops delivery to rcpd
/// is pending.
const ESTOP_BODY_FAILED_PENDING: &str =
    "rcpd's answer to this estop did not confirm the latch; the robot's ops e-stop is engaged and \
     delivery to rcpd is pending";

const ESTOP_BODY_FAILED_PENDING_UNPERSISTED: &str =
    "rcpd's answer to this estop did not confirm the latch; the robot's ops e-stop is engaged in \
     memory and delivery to rcpd is pending, but persisting the latch did not finish so the stop \
     may not survive a restart";

/// What an account's scope must hold for a class: ALL of `required_caps`, and
/// a role value <= `max_role` (a lower [`Role`] value is more privileged).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RcpRequirement {
    /// Capability bits that must all be present.
    pub required_caps: u64,
    /// The least privileged role admitted.
    pub max_role: Role,
}

/// The requirement of each class. The single place the rcp policy lives.
pub fn requirement(class: RcpClass) -> RcpRequirement {
    match class {
        RcpClass::Session => RcpRequirement {
            required_caps: 0,
            max_role: Role(u16::MAX),
        },
        RcpClass::Observe => RcpRequirement {
            required_caps: Scope::CAP_OBSERVE,
            max_role: Role::VIEWER,
        },
        RcpClass::Act => RcpRequirement {
            required_caps: Scope::CAP_TELEOP,
            max_role: Role::OPERATOR,
        },
        RcpClass::Estop => RcpRequirement {
            required_caps: 0,
            max_role: Role(u16::MAX),
        },
    }
}

/// Whether `scope` meets `class`'s [`requirement`].
pub fn scope_meets(scope: Scope, class: RcpClass) -> bool {
    let req = requirement(class);
    (scope.caps & req.required_caps) == req.required_caps && scope.role.0 <= req.max_role.0
}

/// THE rcp authorization entry point, used at accept (`class` = `None`) and
/// for every message (`class` = `Some`), over one torn-free read of the
/// robot's trust state: `claimed`, the key's `access`, and the access `row`
/// that allows it (`Some` exactly when `access` is [`KeyAccess::Allowed`]).
///
/// Admits when the robot is claimed, the key is allowed by `row`, and for a
/// message, `row.scope` meets the class's [`requirement`]. A condition on the
/// caller's account or principal kind belongs here, so it holds at accept and
/// on every message at once.
///
/// # Errors
///
/// The refusal reason.
pub fn rcp_authorize(
    claimed: bool,
    access: KeyAccess,
    row: Option<&AccessRow>,
    class: Option<RcpClass>,
) -> Result<(), String> {
    if let Some(reason) = crate::authorizer::cloud_refusal(access) {
        return Err(format!("rcp plane refused: {reason}"));
    }
    if !claimed {
        return Err("rcp plane refused: robot is UNCLAIMED".to_string());
    }
    let row = match (access, row) {
        (KeyAccess::Allowed(_), Some(row)) => row,
        (KeyAccess::Allowed(_), None) => {
            return Err("rcp plane refused: no access row for an allowed key".to_string())
        }
        (KeyAccess::Unpaired, _) => {
            return Err("rcp plane refused: unpaired device key".to_string())
        }
        (KeyAccess::NotAllowed, _) => {
            return Err("rcp plane refused: the account is not on the access list \
                        (revoked, removed, or its owner-signed grant expired)"
                .to_string())
        }
        (KeyAccess::CloudRefused, _) => {
            return Err("rcp plane refused: cloud access is off on this robot".to_string())
        }
        (KeyAccess::DeviceRevoked, _) => {
            return Err(
                "rcp plane refused: this device key is revoked by the current \
                        access-list epoch"
                    .to_string(),
            )
        }
    };
    let Some(class) = class else {
        return Ok(());
    };
    if scope_meets(row.scope, class) {
        Ok(())
    } else {
        let req = requirement(class);
        Err(format!(
            "scope (role {}, caps {:#06x}) lacks the {class:?} requirement (caps {:#06x}, role \
             value <= {})",
            row.scope.role.0, row.scope.caps, req.required_caps, req.max_role.0
        ))
    }
}

/// [`rcp_authorize`] over the LIVE trust state for `device_key`.
///
/// # Errors
///
/// The refusal reason.
pub fn authorize_key(
    shared: &SharedTrust,
    device_key: &[u8; 32],
    class: Option<RcpClass>,
) -> Result<(), String> {
    let (claimed, access, row) = shared.snapshot_row_for_key(device_key);
    rcp_authorize(claimed, access, row.as_ref(), class)
}

/// One desk message that passed [`classify_message`].
#[derive(Debug, Clone, PartialEq)]
pub struct RcpMessage {
    /// Its class.
    pub class: RcpClass,
    /// Its method.
    pub method: String,
    /// Its id; `None` for a notification.
    pub id: Option<Value>,
    /// The message re-serialized from the parsed value: what is forwarded.
    pub canonical: Vec<u8>,
}

/// A desk message [`classify_message`] refused.
#[derive(Debug, Clone, PartialEq)]
pub struct RcpRefusal {
    /// The id to answer with: the message's id when readable, `Null` when not,
    /// `None` for a notification (no answer).
    pub reply_id: Option<Value>,
    /// Why.
    pub reason: String,
}

fn request_class(method: &str) -> Option<RcpClass> {
    Some(match method {
        "initialize" | "ping" => RcpClass::Session,
        "resources/list"
        | "resources/read"
        | "resources/templates/list"
        | "resources/subscribe"
        | "resources/unsubscribe"
        | "subscriptions/listen"
        | "tools/list" => RcpClass::Observe,
        "tools/call" => RcpClass::Act,
        _ => return None,
    })
}

fn notification_class(method: &str) -> Option<RcpClass> {
    match method {
        "notifications/initialized" | "notifications/cancelled" => Some(RcpClass::Session),
        _ => None,
    }
}

fn valid_id(id: &Value) -> bool {
    match id {
        Value::String(_) => true,
        Value::Number(n) => n.is_i64() || n.is_u64(),
        _ => false,
    }
}

/// Parse one desk frame strictly and classify it by its MCP method.
///
/// Admitted: a single JSON object with exactly `"jsonrpc": "2.0"`, a string
/// `method`, an optional `params` object, and for a request an `id` that is a
/// string or an integer; no other top-level key. A `tools/call` must carry a
/// `params.name` string. Anything else is refused, including batches and
/// responses.
///
/// # Errors
///
/// [`RcpRefusal`] naming the reply id and the reason.
pub fn classify_message(frame: &[u8]) -> Result<RcpMessage, RcpRefusal> {
    let unreadable = |reason: &str| RcpRefusal {
        reply_id: Some(Value::Null),
        reason: reason.to_string(),
    };
    let value: Value =
        serde_json::from_slice(frame).map_err(|e| unreadable(&format!("not JSON: {e}")))?;
    let Value::Object(obj) = value else {
        return Err(unreadable(
            "not a single JSON-RPC object (batches are refused)",
        ));
    };
    let id = obj.get("id").cloned();
    if let Some(bad) = id.as_ref().filter(|i| !valid_id(i)) {
        return Err(unreadable(&format!(
            "id must be a string or an integer, got {bad}"
        )));
    }
    let refuse = |reason: String| RcpRefusal {
        reply_id: id.clone(),
        reason,
    };
    if obj.get("jsonrpc") != Some(&Value::String("2.0".into())) {
        return Err(refuse("jsonrpc must be \"2.0\"".into()));
    }
    if let Some(key) = obj
        .keys()
        .find(|k| !matches!(k.as_str(), "jsonrpc" | "id" | "method" | "params"))
    {
        return Err(refuse(format!(
            "unexpected member {key:?} (responses and extensions are refused)"
        )));
    }
    let Some(Value::String(method)) = obj.get("method") else {
        return Err(refuse("method must be a string".into()));
    };
    let params = obj.get("params");
    if params.is_some_and(|p| !p.is_object()) {
        return Err(refuse("params must be an object".into()));
    }
    let class = if id.is_some() {
        request_class(method)
    } else {
        notification_class(method)
    };
    let Some(class) = class else {
        return Err(refuse(format!(
            "method {method:?} is not served on the rcp plane{}",
            if id.is_some() {
                ""
            } else {
                " as a notification"
            }
        )));
    };
    let class = if class == RcpClass::Act {
        match params.and_then(|p| p.get("name")) {
            Some(Value::String(name)) if name == ESTOP_TOOL => RcpClass::Estop,
            Some(Value::String(_)) => RcpClass::Act,
            _ => return Err(refuse("tools/call needs a string params.name".into())),
        }
    } else {
        class
    };
    if let Some(bad) = inexact_number(&Value::Object(obj.clone())) {
        return Err(refuse(format!(
            "the number {bad} is outside the range JSON numbers are forwarded exactly"
        )));
    }
    let canonical = serde_json::to_vec(&Value::Object(obj.clone()))
        .map_err(|e| refuse(format!("cannot re-serialize: {e}")))?;
    Ok(RcpMessage {
        class,
        method: method.clone(),
        id,
        canonical,
    })
}

/// The first number in `value` that re-serialization could change: a float of
/// magnitude 2^53 or more (an integer literal past `u64` parses as one).
fn inexact_number(value: &Value) -> Option<f64> {
    match value {
        Value::Number(n) => n
            .as_f64()
            .filter(|f| n.is_f64() && f.abs() >= 9_007_199_254_740_992.0),
        Value::Array(items) => items.iter().find_map(inexact_number),
        Value::Object(map) => map.values().find_map(inexact_number),
        _ => None,
    }
}

/// A JSON-RPC error message.
pub fn error_frame(id: Value, code: i64, message: &str) -> Vec<u8> {
    json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": message } })
        .to_string()
        .into_bytes()
}

/// The caller identity rcpd receipts a forwarded call under.
pub fn caller_identity(device_key: &[u8; 32], account: Option<AccountId>) -> String {
    match account {
        Some(a) => format!(
            "iroh:{}/account:{}",
            hex::encode(device_key),
            hex::encode(a.0)
        ),
        None => format!("iroh:{}", hex::encode(device_key)),
    }
}

/// Read the rcpd token from `path`: the file's trimmed content, minus an
/// optional `CERULION_RCP_TOKEN=` prefix. The file must pass the same checks
/// as [`ensure_token_file`]; the token must be visible ASCII.
///
/// # Errors
///
/// A reason naming the file.
pub fn load_token(path: &Path) -> Result<String, String> {
    let meta = std::fs::symlink_metadata(path)
        .map_err(|e| format!("rcpd token file {}: {e}", path.display()))?;
    check_token_file(path, &meta)?;
    let text = std::fs::read_to_string(path)
        .map_err(|e| format!("rcpd token file {}: {e}", path.display()))?;
    let line = text.trim();
    let token = line
        .strip_prefix(TOKEN_ENV)
        .and_then(|rest| rest.strip_prefix('='))
        .unwrap_or(line);
    if token.is_empty() || !token.bytes().all(|b| b.is_ascii_graphic()) {
        return Err(format!(
            "rcpd token file {} must hold one token of visible ASCII (bare, or \
             {TOKEN_ENV}=<token>)",
            path.display()
        ));
    }
    Ok(token.to_string())
}

/// Check `link` at daemon startup: a loopback rcpd address, then a private
/// token file ([`ensure_token_file`]). A token file that fails the check is
/// logged at error and is not a startup failure: the ops and wire planes
/// serve on, and each rcp session answers its requests with
/// [`UPSTREAM_CODE`] until the file passes.
///
/// # Errors
///
/// The reason the daemon refuses to start: a non-loopback rcpd address.
pub fn prepare(link: &RcpLink) -> Result<(), String> {
    if !link.addr.ip().is_loopback() {
        return Err(format!(
            "--rcp-addr {} is not a loopback address; the rcp plane sends the rcpd token \
             in cleartext HTTP, so rcpd must listen on loopback",
            link.addr
        ));
    }
    if let Err(reason) = ensure_token_file(&link.token_file) {
        tracing::error!(
            %reason,
            "cerulion_remoted: the rcp plane serves no session until the rcpd token file passes \
             its check"
        );
    }
    Ok(())
}

/// Make sure the token file at `path` exists and is private: create it when
/// absent (one `CERULION_RCP_TOKEN=<64 hex>` line from 32 random bytes,
/// created exclusively, mode 0600 on unix, synced), and refuse an existing file
/// that is not a regular file or, on unix, gives its group or others any
/// permission (read, write or execute).
///
/// # Errors
///
/// A reason naming the file.
pub fn ensure_token_file(path: &Path) -> Result<(), String> {
    match std::fs::symlink_metadata(path) {
        Ok(meta) => return check_token_file(path, &meta),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(format!("rcpd token file {}: {e}", path.display())),
    }
    let mut seed = [0u8; 32];
    getrandom::fill(&mut seed)
        .map_err(|e| format!("rcpd token file {}: no randomness: {e}", path.display()))?;
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    let created = options.open(path).and_then(|mut file| {
        use std::io::Write;
        file.write_all(format!("{TOKEN_ENV}={}\n", hex::encode(seed)).as_bytes())?;
        file.sync_all()
    });
    match created {
        Ok(()) => {
            tracing::info!(path = %path.display(), "cerulion_remoted: created the rcpd token file");
            Ok(())
        }
        // Another process created it first: check what is there.
        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
            let meta = std::fs::symlink_metadata(path)
                .map_err(|e| format!("rcpd token file {}: {e}", path.display()))?;
            check_token_file(path, &meta)
        }
        Err(e) => Err(format!(
            "rcpd token file {}: cannot create: {e}",
            path.display()
        )),
    }
}

fn check_token_file(path: &Path, meta: &std::fs::Metadata) -> Result<(), String> {
    if !meta.file_type().is_file() {
        return Err(format!(
            "rcpd token file {} is not a regular file",
            path.display()
        ));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = meta.permissions().mode() & 0o777;
        if mode & 0o077 != 0 {
            return Err(format!(
                "rcpd token file {} has mode {mode:o}; it must be private to its owner \
                 (chmod 600)",
                path.display()
            ));
        }
    }
    Ok(())
}

/// The token file's name in the daemon's state directory.
pub const RCP_TOKEN_FILENAME: &str = "rcp.token";

/// Where the robot's rcpd listens and where its token lives.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RcpLink {
    /// rcpd's `--http` address (loopback).
    pub addr: SocketAddr,
    /// The robot-local token file.
    pub token_file: PathBuf,
    /// The plane's bounds and timers.
    pub limits: RcpLimits,
}

impl RcpLink {
    /// The default link for the daemon state directory `dir`:
    /// [`DEFAULT_RCPD_ADDR`] and `dir/`[`RCP_TOKEN_FILENAME`].
    pub fn under(dir: &Path) -> Self {
        Self {
            addr: DEFAULT_RCPD_ADDR,
            token_file: dir.join(RCP_TOKEN_FILENAME),
            limits: RcpLimits::default(),
        }
    }
}

/// The daemon's rcp flags.
#[derive(Debug, Clone, Default, clap::Args)]
pub struct RcpFlags {
    /// The local cerulion-rcpd `--http` address the rcp plane forwards to.
    /// Default: 127.0.0.1:7801.
    #[arg(long, value_name = "ADDR")]
    pub rcp_addr: Option<SocketAddr>,

    /// Override the file holding the local cerulion-rcpd bearer token.
    /// Default: `<state-root>/remoted/rcp.token`.
    #[arg(long, value_name = "PATH")]
    pub rcp_token_file: Option<PathBuf>,

    /// Concurrent rcp sessions per connection. Default: 4.
    #[arg(long, value_name = "N", value_parser = clap::value_parser!(u32).range(1..))]
    pub rcp_sessions_per_connection: Option<u32>,

    /// Concurrent rcp connections per desk key. Default: 4.
    #[arg(long, value_name = "N", value_parser = clap::value_parser!(u32).range(1..))]
    pub rcp_connections_per_key: Option<u32>,

    /// Concurrent resource and tool requests per rcp session. Default: 8.
    #[arg(long, value_name = "N", value_parser = clap::value_parser!(u32).range(1..))]
    pub rcp_in_flight: Option<u32>,

    /// Concurrent e-stop calls per rcp session. Default: 2.
    #[arg(long, value_name = "N", value_parser = clap::value_parser!(u32).range(1..))]
    pub rcp_estops_in_flight: Option<u32>,

    /// Bytes queued for the desk per rcp session. Default: 33554432.
    #[arg(long, value_name = "BYTES", value_parser = clap::value_parser!(u32).range(16_777_216..))]
    pub rcp_session_buffer_bytes: Option<u32>,

    /// How often an idle rcp session re-checks access, milliseconds (at most
    /// 60000). Default: 5000.
    #[arg(long, value_name = "MS", value_parser = clap::value_parser!(u64).range(1..=60_000))]
    pub rcp_revoke_check_ms: Option<u64>,

    /// How long rcpd may take to send a response head, milliseconds. Default: 30000.
    #[arg(long, value_name = "MS", value_parser = clap::value_parser!(u64).range(1..))]
    pub rcp_head_timeout_ms: Option<u64>,

    /// How long forwarded requests may answer after the desk closes its
    /// stream, milliseconds. Default: 30000.
    #[arg(long, value_name = "MS", value_parser = clap::value_parser!(u64).range(0..))]
    pub rcp_drain_ms: Option<u64>,
}

impl RcpFlags {
    /// Apply the flags given over `link`.
    pub fn apply(self, link: &mut RcpLink) {
        if let Some(a) = self.rcp_addr {
            link.addr = a;
        }
        if let Some(p) = self.rcp_token_file {
            link.token_file = p;
        }
        let l = &mut link.limits;
        let count = |n: u32| usize::try_from(n).unwrap_or(usize::MAX);
        if let Some(n) = self.rcp_sessions_per_connection {
            l.sessions_per_connection = count(n);
        }
        if let Some(n) = self.rcp_connections_per_key {
            l.connections_per_key = count(n);
        }
        if let Some(n) = self.rcp_in_flight {
            l.in_flight = count(n);
        }
        if let Some(n) = self.rcp_estops_in_flight {
            l.estops_in_flight = count(n);
        }
        if let Some(n) = self.rcp_session_buffer_bytes {
            l.session_buffer_bytes = count(n);
        }
        if let Some(ms) = self.rcp_revoke_check_ms {
            l.revoke_check = Duration::from_millis(ms);
        }
        if let Some(ms) = self.rcp_head_timeout_ms {
            l.head_timeout = Duration::from_millis(ms);
        }
        if let Some(ms) = self.rcp_drain_ms {
            l.drain = Duration::from_millis(ms);
        }
    }
}

/// The rcp plane's serving context.
#[derive(Debug)]
pub struct RcpPlane {
    link: RcpLink,
    shared: SharedTrust,
    lease: EstopLease,
    rcpd_estop: Option<Arc<RcpdEstop>>,
    connections: Mutex<HashMap<[u8; 32], Vec<LiveConnection>>>,
    next_connection: std::sync::atomic::AtomicU64,
    #[cfg(any(test, feature = "test-seam"))]
    connect_holds: Mutex<Vec<(Value, Arc<ConnectHold>)>>,
    #[cfg(any(test, feature = "test-seam"))]
    loss_seen: Notify,
    #[cfg(test)]
    estop_body_timeout: Duration,
    #[cfg(test)]
    estop_persist_wait: Duration,
    #[cfg(test)]
    max_deferred_estop_replies: usize,
    #[cfg(test)]
    before_engage_holds: Mutex<Vec<Arc<ConnectHold>>>,
    #[cfg(test)]
    read_loop_exited: Notify,
    #[cfg(test)]
    frames_read: AtomicUsize,
    #[cfg(test)]
    frames_read_notify: Notify,
}

/// TEST SEAM: a hold on the forward of one request, between its open
/// connection to rcpd and the checks just before it is sent
/// ([`RcpPlane::hold_after_connect_for_test`]). Feature-gated, so it never
/// compiles into the production daemon.
#[doc(hidden)]
#[cfg(any(test, feature = "test-seam"))]
#[derive(Debug, Default)]
pub struct ConnectHold {
    connected: Notify,
    release: Notify,
}

#[cfg(any(test, feature = "test-seam"))]
impl ConnectHold {
    /// Resolves once the held request's connection to rcpd is open.
    pub async fn connected(&self) {
        self.connected.notified().await;
    }

    /// Let the held request go on to its checks and its send.
    pub fn release(&self) {
        self.release.notify_one();
    }
}

/// One admitted rcp connection, as the per-key table holds it.
#[derive(Debug)]
struct LiveConnection {
    id: u64,
    since: std::time::Instant,
    connection: Connection,
}

impl RcpPlane {
    /// A plane forwarding to `link`, authorizing against `shared` (the same
    /// live handle the accept gate reads), under the e-stop latch of `lease`:
    /// a clone of the [`EstopLease`] the ops plane's `engage-estop` and act
    /// verbs use, so the plane's engages are counted where the act verbs read
    /// the count.
    pub fn new(link: RcpLink, shared: SharedTrust, lease: EstopLease) -> Self {
        Self {
            link,
            shared,
            lease,
            rcpd_estop: None,
            connections: Mutex::new(HashMap::new()),
            next_connection: std::sync::atomic::AtomicU64::new(0),
            #[cfg(any(test, feature = "test-seam"))]
            connect_holds: Mutex::new(Vec::new()),
            #[cfg(any(test, feature = "test-seam"))]
            loss_seen: Notify::new(),
            #[cfg(test)]
            estop_body_timeout: OPS_ESTOP_ANSWER,
            #[cfg(test)]
            estop_persist_wait: ESTOP_PERSIST_REPLY_WAIT,
            #[cfg(test)]
            max_deferred_estop_replies: MAX_DEFERRED_ESTOP_REPLIES,
            #[cfg(test)]
            before_engage_holds: Mutex::new(Vec::new()),
            #[cfg(test)]
            read_loop_exited: Notify::new(),
            #[cfg(test)]
            frames_read: AtomicUsize::new(0),
            #[cfg(test)]
            frames_read_notify: Notify::new(),
        }
    }

    #[cfg(test)]
    pub(crate) async fn read_loop_exited_for_test(&self) {
        self.read_loop_exited.notified().await;
    }

    #[cfg(test)]
    pub(crate) async fn wait_frames_read_for_test(&self, target: usize) {
        loop {
            let notified = self.frames_read_notify.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();
            if self.frames_read.load(Ordering::Acquire) >= target {
                return;
            }
            notified.await;
        }
    }

    /// TEST SEAM: override the response-body wait bound for an in-flight rcp
    /// `estop` (defaults to [`OPS_ESTOP_ANSWER`]).
    #[cfg(test)]
    pub(crate) fn with_estop_body_timeout_for_test(mut self, timeout: Duration) -> Self {
        self.estop_body_timeout = timeout;
        self
    }

    /// TEST SEAM: override the persistence wait bound for fallback replies.
    #[cfg(test)]
    pub(crate) fn with_estop_persist_wait_for_test(mut self, timeout: Duration) -> Self {
        self.estop_persist_wait = timeout;
        self
    }

    /// TEST SEAM: override the per-stream cap on deferred fallback replies.
    #[cfg(test)]
    pub(crate) fn with_max_deferred_estop_replies_for_test(mut self, cap: usize) -> Self {
        self.max_deferred_estop_replies = cap;
        self
    }

    fn estop_persist_wait(&self) -> Duration {
        #[cfg(test)]
        {
            self.estop_persist_wait
        }
        #[cfg(not(test))]
        {
            ESTOP_PERSIST_REPLY_WAIT
        }
    }

    fn max_deferred_estop_replies(&self) -> usize {
        #[cfg(test)]
        {
            self.max_deferred_estop_replies
        }
        #[cfg(not(test))]
        {
            MAX_DEFERRED_ESTOP_REPLIES
        }
    }

    /// TEST SEAM: hold the next admitted frame in `serve_session` right after
    /// it is received from the reader task and before `engage_estop_for_rcp`.
    #[cfg(test)]
    pub(crate) fn hold_before_engage_for_test(&self) -> Arc<ConnectHold> {
        let hold = Arc::new(ConnectHold::default());
        self.before_engage_holds
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(hold.clone());
        hold
    }

    #[cfg(test)]
    async fn before_engage_for_test(&self) {
        let hold = {
            let mut holds = self
                .before_engage_holds
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if holds.is_empty() {
                return;
            }
            holds.remove(0)
        };
        hold.connected.notify_one();
        hold.release.notified().await;
    }

    /// Attach the daemon's retrying ops e-stop delivery so authorized
    /// rcp-plane `estop` calls that cannot be forwarded on their stream still
    /// reach `cerulion-rcpd` under the same engager generation.
    pub(crate) fn with_rcpd_estop(mut self, rcpd_estop: Arc<RcpdEstop>) -> Self {
        self.rcpd_estop = Some(rcpd_estop);
        self
    }

    /// Start the retrying ops delivery to rcpd for an authorized rcp-plane
    /// `estop` whose stream will not forward it, under the same engager
    /// generation `seq` and sanitized `reason`.
    fn deliver_estop_fallback(
        &self,
        device_key: &[u8; 32],
        seq: u64,
        reason: Cow<'static, str>,
    ) -> FallbackStatus {
        let Some(rcpd_estop) = &self.rcpd_estop else {
            return FallbackStatus::Unavailable;
        };
        if self.lease.is_generation_cleared(seq) {
            tracing::info!(
                seq,
                "cerulion_remoted: skipping rcp estop fallback delivery already superseded by clear-estop"
            );
            return FallbackStatus::Superseded;
        }
        let _guard = rcpd_estop.in_flight_guard();
        rcpd_estop.send_for_generation_status_with_reason(device_key, seq, reason)
    }

    /// The rcpd link.
    pub fn link(&self) -> &RcpLink {
        &self.link
    }

    /// TEST SEAM: resolves once a stream's reader has seen rcpd lose the
    /// stream's MCP session. Feature-gated, so it never compiles into the
    /// production daemon.
    #[doc(hidden)]
    #[cfg(any(test, feature = "test-seam"))]
    pub async fn session_loss_seen_for_test(&self) {
        self.loss_seen.notified().await;
    }

    /// TEST SEAM: hold the next forward of the request with JSON-RPC id `id`
    /// once its connection to rcpd is open, before the checks just before it
    /// is sent, until the returned hold is released. Feature-gated, so it
    /// never compiles into the production daemon.
    #[doc(hidden)]
    #[cfg(any(test, feature = "test-seam"))]
    pub fn hold_after_connect_for_test(&self, id: Value) -> Arc<ConnectHold> {
        let hold = Arc::new(ConnectHold::default());
        self.connect_holds
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push((id, hold.clone()));
        hold
    }

    /// The [`RcpPlane::hold_after_connect_for_test`] hold for `id`, taken once.
    #[cfg(any(test, feature = "test-seam"))]
    async fn after_connect_for_test(&self, id: Option<&Value>) {
        let hold = {
            let mut holds = self
                .connect_holds
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            match holds.iter().position(|(held, _)| Some(held) == id) {
                Some(at) => holds.remove(at).1,
                None => return,
            }
        };
        hold.connected.notify_one();
        hold.release.notified().await;
    }

    /// Admit `connection` for `key`. At [`RcpLimits::connections_per_key`]
    /// the key's oldest connection is closed with [`CLOSE_SUPERSEDED`]: the
    /// same key is the same device, so a reconnect after a crash (whose old
    /// connection the robot only drops at the QUIC idle timeout) is admitted
    /// at once.
    fn admit_connection(
        self: &Arc<Self>,
        key: [u8; 32],
        connection: &Connection,
    ) -> ConnectionSlot {
        let id = self
            .next_connection
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let mut map = self
            .connections
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let live = map.entry(key).or_default();
        while live.len() >= self.link.limits.connections_per_key.max(1) {
            let oldest = live.remove(0);
            tracing::warn!(
                key = %hex::encode(&key[..8]),
                age_ms = oldest.since.elapsed().as_millis() as u64,
                "cerulion_remoted: rcp connection superseded by a newer one from the same key"
            );
            oldest.connection.close(
                CLOSE_SUPERSEDED.into(),
                b"superseded by a newer rcp connection from this key",
            );
        }
        live.push(LiveConnection {
            id,
            since: std::time::Instant::now(),
            connection: connection.clone(),
        });
        ConnectionSlot {
            plane: self.clone(),
            key,
            id,
        }
    }
}

/// One admitted connection; removed from the per-key table on drop.
struct ConnectionSlot {
    plane: Arc<RcpPlane>,
    key: [u8; 32],
    id: u64,
}

impl Drop for ConnectionSlot {
    fn drop(&mut self) {
        let mut map = self
            .plane
            .connections
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        if let Some(live) = map.get_mut(&self.key) {
            live.retain(|c| c.id != self.id);
            if live.is_empty() {
                map.remove(&self.key);
            }
        }
    }
}

/// Who admits an already-read frame if it is dropped before `serve_session`
/// takes it.
struct ReadFrameAdmission {
    plane: Arc<RcpPlane>,
    device_key: [u8; 32],
    caller: String,
}

/// One frame the stream reader has fully read, holding its `InFlightGuard`
/// from the read until `serve_session` takes it. If it is dropped first (the
/// session aborted on close, the reader aborted while blocked handing it over,
/// or the frame still queued when the read loop ends), `Drop` runs the same
/// classify and authorize checks as the read loop and engages an authorized
/// `estop` while the guard is still held. `take` disarms that, so a frame is
/// admitted exactly once.
struct ReadFrame {
    bytes: Vec<u8>,
    in_flight: Option<InFlightGuard>,
    admission: Option<ReadFrameAdmission>,
}

impl ReadFrame {
    fn take(mut self) -> (Vec<u8>, Option<InFlightGuard>) {
        self.admission = None;
        (std::mem::take(&mut self.bytes), self.in_flight.take())
    }
}

impl Drop for ReadFrame {
    fn drop(&mut self) {
        let Some(admission) = self.admission.take() else {
            return;
        };
        let Ok(message) = classify_message(&self.bytes) else {
            return;
        };
        if message.class != RcpClass::Estop
            || authorize_key(
                &admission.plane.shared,
                &admission.device_key,
                Some(RcpClass::Estop),
            )
            .is_err()
        {
            return;
        }
        let (_, seq) = engage_estop_for_rcp(&admission.plane.lease, &admission.caller);
        let reason = extract_estop_reason(&message.canonical);
        let _ = admission
            .plane
            .deliver_estop_fallback(&admission.device_key, seq, reason);
    }
}

/// Serve one admitted rcp connection from `device_key` until it closes: each
/// bidi stream is one session, at most [`RcpLimits::sessions_per_connection`]
/// at once; past [`RcpLimits::connections_per_key`] a key's oldest connection
/// is closed in favour of this one.
pub async fn serve_rcp_connection(
    connection: Connection,
    device_key: [u8; 32],
    plane: Arc<RcpPlane>,
) {
    let _slot = plane.admit_connection(device_key, &connection);
    let slots = Arc::new(Semaphore::new(plane.link.limits.sessions_per_connection));
    let mut sessions = JoinSet::new();
    loop {
        while sessions.try_join_next().is_some() {}
        let Ok(permit) = slots.clone().acquire_owned().await else {
            break;
        };
        let (send, recv) = match accept_frame_stream(&connection).await {
            Ok(pair) => pair,
            Err(e) => {
                tracing::debug!(error = %e, "cerulion_remoted: rcp connection ended");
                break;
            }
        };
        let plane = plane.clone();
        let conn = connection.clone();
        sessions.spawn(async move {
            serve_session(send, recv, conn, device_key, plane).await;
            drop(permit);
        });
    }
    sessions.shutdown().await;
}

/// Per-session state shared by the request tasks.
struct Upstream {
    addr: SocketAddr,
    head_timeout: Duration,
    token: String,
    caller: String,
    session_id: Mutex<Option<String>>,
    protocol: Mutex<Option<String>>,
    /// Notified when rcpd answers HTTP 404 for the session id: the reader
    /// stops reading and the stream ends.
    lost: Notify,
}

impl Upstream {
    fn session_id(&self) -> Option<String> {
        self.session_id
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    fn protocol(&self) -> Option<String> {
        self.protocol
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    fn request(&self, method: Method, accept: &'static str) -> hyper::http::request::Builder {
        let mut b = Request::builder()
            .method(method)
            .uri("/mcp")
            .header(HOST, self.addr.to_string())
            .header(AUTHORIZATION, format!("Bearer {}", self.token))
            .header(ACCEPT, accept)
            .header(CALLER_HEADER, &self.caller);
        if let Some(id) = self.session_id() {
            b = b.header("mcp-session-id", id);
        }
        if let Some(v) = self.protocol() {
            b = b.header("mcp-protocol-version", v);
        }
        b
    }
}

/// One frame queued for the desk: the class whose requirement it must still
/// meet when written, and its share of the session's byte budget.
struct Outbound {
    class: RcpClass,
    frame: Vec<u8>,
    _budget: OwnedSemaphorePermit,
}

/// The sending half of a session's outbound queue, bounded by
/// [`RcpLimits::session_buffer_bytes`].
#[derive(Clone)]
struct Outlet {
    tx: mpsc::Sender<Outbound>,
    budget: Arc<Semaphore>,
    /// The budget's size: no one frame takes more.
    capacity: usize,
}

impl Outlet {
    /// Queue `frame`; `false` once the writer has stopped.
    async fn send(&self, class: RcpClass, frame: Vec<u8>) -> bool {
        let bytes = u32::try_from(frame.len().clamp(1, self.capacity)).unwrap_or(u32::MAX);
        let Ok(permit) = self.budget.clone().acquire_many_owned(bytes).await else {
            return false;
        };
        self.tx
            .send(Outbound {
                class,
                frame,
                _budget: permit,
            })
            .await
            .is_ok()
    }

    async fn error(&self, id: Value, code: i64, message: &str) -> bool {
        self.send(RcpClass::Session, error_frame(id, code, message))
            .await
    }

    /// Resolves once the stream's outbound writer has stopped.
    async fn closed(&self) {
        self.tx.closed().await;
    }

    /// Queue an error frame without waiting; `false` (the frame is dropped)
    /// when the queue or the byte budget is full or the writer has stopped.
    fn try_error(&self, id: Value, code: i64, message: &str) -> bool {
        let frame = error_frame(id, code, message);
        let bytes = u32::try_from(frame.len().clamp(1, self.capacity)).unwrap_or(u32::MAX);
        let Ok(permit) = self.budget.clone().try_acquire_many_owned(bytes) else {
            return false;
        };
        self.tx
            .try_send(Outbound {
                class: RcpClass::Session,
                frame,
                _budget: permit,
            })
            .is_ok()
    }

    fn is_closed(&self) -> bool {
        self.tx.is_closed()
    }
}

/// The id of a JSON-RPC response frame (`result` or `error`), if it is one.
fn response_id(frame: &[u8]) -> Option<Value> {
    let Ok(Value::Object(obj)) = serde_json::from_slice::<Value>(frame) else {
        return None;
    };
    if obj.contains_key("result") || obj.contains_key("error") {
        obj.get("id").cloned()
    } else {
        None
    }
}

/// Whether `message` is the response to the request `request_id`.
fn answers(request_id: Option<&Value>, message: &[u8]) -> bool {
    request_id.is_some_and(|id| response_id(message).as_ref() == Some(id))
}

/// Format `cerulion-remoted`'s `(epoch, seq)` pair for [`ESTOP_GEN_HEADER`].
fn format_estop_gen(epoch: u64, seq: u64) -> String {
    format!("{epoch:016x}:{seq}")
}

/// Engage the in-memory e-stop latch on `lease` immediately with zero disk I/O,
/// schedule coalesced persistence of `<data_dir>/estop.latch` on the lease's
/// single bounded worker, and return the `(epoch, seq)` generation so the
/// forwarded `estop` reaches rcpd without waiting on disk writes or fsyncs
/// while the reply waits for persistence before acknowledging success.
fn engage_estop_for_rcp(lease: &EstopLease, caller: &str) -> (u64, u64) {
    let (_safe, seq) = lease.engage_in_memory(caller);
    tracing::warn!(by = %caller, "cerulion_remoted: e-stop ENGAGED by an rcp estop");
    lease.schedule_persist(
        caller,
        "rcp estop tool call",
        seq,
        &tokio::runtime::Handle::current(),
    );
    (lease.epoch(), seq)
}

#[cfg(test)]
fn engage_estop(lease: &EstopLease, caller: &str) {
    let (_safe, seq) = lease.engage_in_memory(caller);
    lease.persist_engaged(caller, "rcp estop tool call", seq);
    tracing::warn!(by = %caller, "cerulion_remoted: e-stop ENGAGED by an rcp estop");
}

/// The refusal for the Act message `message` while the e-stop on `lease`
/// holds ([`EstopLease::holds`]: the latch is engaged or an engage is
/// counted), `None` while it reads clear.
fn estop_refusal(lease: &EstopLease, message: &RcpMessage) -> Option<&'static str> {
    estop_refusal_of(lease, &message.canonical)
}

/// [`estop_refusal`] for the Act message whose canonical form is `canonical`.
fn estop_refusal_of(lease: &EstopLease, canonical: &[u8]) -> Option<&'static str> {
    if !lease.holds() {
        return None;
    }
    if calls_tool(canonical, ESTOP_CLEAR_TOOL) {
        Some(ESTOP_CLEAR_REFUSAL)
    } else {
        Some(ESTOP_ENGAGED_REFUSAL)
    }
}

/// Whether the canonical message `canonical` is a `tools/call` of `tool`.
fn calls_tool(canonical: &[u8], tool: &str) -> bool {
    serde_json::from_slice::<Value>(canonical).is_ok_and(|v| {
        v.get("method").and_then(Value::as_str) == Some("tools/call")
            && v.pointer("/params/name").and_then(Value::as_str) == Some(tool)
    })
}

/// The checks a stream's request tasks run on the open connection to rcpd,
/// just before each send: the key's access for an Observe or Act message's
/// class, then for an Act message the e-stop latch. Lifecycle messages and the
/// e-stop are never refused here.
struct SendCheck {
    plane: Arc<RcpPlane>,
    device_key: [u8; 32],
    caller: String,
}

/// Snapshot of the caller's control-lease state at RCP message intake.
/// Compared against live state in [`SendCheck::evaluate`] immediately before
/// sending to `cerulion-rcpd` so a queued mutating call can never outlive its
/// original lease or inherit a newer lease token (while `ToolHost` still
/// permits read-only manifest tools).
#[derive(Debug, Clone, PartialEq, Eq)]
enum AdmittedLease {
    Active { fencing_token: u64 },
    Clear { high_water_token: u64 },
    Blocked { reason: String },
}

impl SendCheck {
    /// Evaluate access, e-stop, and (for `RcpClass::Act`) live control-lease
    /// headers immediately before sending the HTTP request to `cerulion-rcpd`,
    /// reconciling live state against `admitted_lease` captured at intake.
    /// Returns `Err(text)` when the request must be refused before reaching
    /// `rcpd`, or `Ok(lease_headers)` carrying the fresh send-time control
    /// lease headers to attach to the outbound request.
    fn evaluate(
        &self,
        class: RcpClass,
        method: &str,
        canonical: &[u8],
        estop_gen: Option<(u64, u64)>,
        admitted_lease: Option<&AdmittedLease>,
    ) -> Result<Option<RcpLeaseHeaders>, String> {
        if class == RcpClass::Estop {
            if let Some((_, seq)) = estop_gen {
                if self.plane.lease.is_generation_cleared(seq) {
                    tracing::info!(
                        %method,
                        caller = %self.caller,
                        seq,
                        "cerulion_remoted: queued rcp estop dropped because a newer clear-estop committed"
                    );
                    return Err(ESTOP_SUPERSEDED_REFUSAL.to_string());
                }
            }
            return Ok(None);
        }
        if !matches!(class, RcpClass::Observe | RcpClass::Act) {
            return Ok(None);
        }
        let allowed = authorize_key(&self.plane.shared, &self.device_key, Some(class));
        if let Err(reason) = allowed {
            tracing::info!(%method, %reason, caller = %self.caller, "cerulion_remoted: queued rcp message denied before it was sent");
            return Err(format!("denied: {method} needs more access: {reason}"));
        }
        if class == RcpClass::Act {
            let refusal = estop_refusal_of(&self.plane.lease, canonical);
            if let Some(text) = refusal {
                tracing::info!(%method, caller = %self.caller, "cerulion_remoted: queued rcp tool call refused under the e-stop");
                return Err(text.to_string());
            }
            let lease_session = hex::encode(self.device_key);
            let live = self.plane.lease.evaluate_rcp_lease_headers(&lease_session);
            let headers = match (admitted_lease, live) {
                (
                    Some(AdmittedLease::Active {
                        fencing_token: admitted_tok,
                    }),
                    RcpLeaseHeaders::Active {
                        lease_id,
                        fencing_token,
                        remaining_ms,
                    },
                ) if fencing_token == *admitted_tok => RcpLeaseHeaders::Active {
                    lease_id,
                    fencing_token,
                    remaining_ms,
                },
                (Some(AdmittedLease::Active { .. }), RcpLeaseHeaders::Blocked { reason }) => {
                    RcpLeaseHeaders::Blocked { reason }
                }
                (Some(AdmittedLease::Active { .. }), _) => RcpLeaseHeaders::Blocked {
                    reason: "lease_expired".to_string(),
                },
                (
                    Some(AdmittedLease::Clear {
                        high_water_token: admitted_gen,
                    }),
                    RcpLeaseHeaders::Clear { high_water_token },
                ) if high_water_token == *admitted_gen => {
                    RcpLeaseHeaders::Clear { high_water_token }
                }
                (Some(AdmittedLease::Clear { .. }), RcpLeaseHeaders::Blocked { reason }) => {
                    RcpLeaseHeaders::Blocked { reason }
                }
                (Some(AdmittedLease::Clear { .. }), _) => RcpLeaseHeaders::Blocked {
                    reason: "lease_changed".to_string(),
                },
                (Some(AdmittedLease::Blocked { reason }), _) => RcpLeaseHeaders::Blocked {
                    reason: reason.clone(),
                },
                (None, live) => live,
            };
            return Ok(Some(headers));
        }
        Ok(None)
    }
}

/// Outcome of attempting to start the retrying ops delivery for an rcp-plane
/// `estop` whose stream could not forward it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FallbackStatus {
    /// A retrying delivery is running (started now or already running) for
    /// this generation.
    Pending,
    /// A newer `clear-estop` already cleared this generation; no delivery was
    /// started.
    Superseded,
    /// This `RcpPlane` has no `RcpdEstop` attached (standalone plane).
    Unavailable,
}

/// Extract, sanitize, and bound the desk's `estop` reason from a canonical
/// JSON-RPC `tools/call` message. Falls back to [`OPS_ESTOP_REASON`] when the
/// reason is absent, empty, or not a string.
fn extract_estop_reason(canonical: &[u8]) -> Cow<'static, str> {
    let Ok(value) = serde_json::from_slice::<Value>(canonical) else {
        return Cow::Borrowed(OPS_ESTOP_REASON);
    };
    let Some(raw) = value
        .pointer("/params/arguments/reason")
        .and_then(Value::as_str)
    else {
        return Cow::Borrowed(OPS_ESTOP_REASON);
    };
    if raw.trim().is_empty() {
        return Cow::Borrowed(OPS_ESTOP_REASON);
    }
    let bounded: String = raw.chars().take(ESTOP_REASON_MAX_CHARS).collect();
    let sanitized = cerulion_wireclient::epoch::sanitize_peer_text(&bounded);
    if sanitized.trim().is_empty() {
        Cow::Borrowed(OPS_ESTOP_REASON)
    } else {
        Cow::Owned(sanitized)
    }
}

/// Lifecycle of an admitted rcp-plane `estop` fallback slot.
enum EstopFallbackState {
    /// Armed, not yet handed to `sender.send_request`, and accounted for in
    /// `RcpdEstop` shutdown drain.
    ArmedUnsent(InFlightGuard),
    /// Armed after `begin_send` committed to sending the HTTP request; still
    /// accounted for in `RcpdEstop` shutdown drain until confirmed or triggered.
    ArmedSent(InFlightGuard),
    /// Disarmed by a confirming `estop` result or `estop_superseded`.
    Disarmed,
    /// Already handed off to retrying ops delivery (or refused as superseded);
    /// retains the winning [`FallbackStatus`] so later reply paths report the
    /// real outcome without starting a second delivery.
    Triggered(FallbackStatus),
}

/// Shared single-shot state for an admitted rcp-plane `estop` so both the
/// stream/relay guard and [`RcpdEstop::shut_down`] can hand off its fallback
/// delivery at most once while holding [`InFlightGuard`] from admission until
/// confirmation or fallback handoff settles.
struct EstopFallbackSlot {
    id: u64,
    plane: Arc<RcpPlane>,
    device_key: [u8; 32],
    seq: u64,
    reason: Cow<'static, str>,
    state: Mutex<EstopFallbackState>,
}

impl EstopFallbackSlot {
    fn is_armed(&self) -> bool {
        matches!(
            *self.state.lock().unwrap_or_else(PoisonError::into_inner),
            EstopFallbackState::ArmedUnsent(_) | EstopFallbackState::ArmedSent(_)
        )
    }

    fn already_triggered(&self) -> Option<FallbackStatus> {
        match *self.state.lock().unwrap_or_else(PoisonError::into_inner) {
            EstopFallbackState::Triggered(status) => Some(status),
            EstopFallbackState::ArmedUnsent(_)
            | EstopFallbackState::ArmedSent(_)
            | EstopFallbackState::Disarmed => None,
        }
    }

    /// Atomically claim send ownership for an unsent `estop` right before
    /// `sender.send_request`. Synchronizes with [`Self::trigger_once`] under
    /// `self.state` so shutdown takeover cannot land between this check and
    /// the start of the send.
    fn begin_send(&self) -> Result<(), FallbackStatus> {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        match std::mem::replace(&mut *state, EstopFallbackState::Disarmed) {
            EstopFallbackState::ArmedUnsent(guard) | EstopFallbackState::ArmedSent(guard) => {
                *state = EstopFallbackState::ArmedSent(guard);
                Ok(())
            }
            EstopFallbackState::Triggered(status) => {
                *state = EstopFallbackState::Triggered(status);
                Err(status)
            }
            EstopFallbackState::Disarmed => Ok(()),
        }
    }

    fn unregister(&self) {
        if let Some(rcpd_estop) = &self.plane.rcpd_estop {
            rcpd_estop
                .pending_rcp_estops
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .slots
                .remove(&self.id);
        }
    }

    fn disarm(&self) {
        let in_flight = {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            if matches!(
                *state,
                EstopFallbackState::ArmedUnsent(_) | EstopFallbackState::ArmedSent(_)
            ) {
                match std::mem::replace(&mut *state, EstopFallbackState::Disarmed) {
                    EstopFallbackState::ArmedUnsent(guard)
                    | EstopFallbackState::ArmedSent(guard) => Some(guard),
                    EstopFallbackState::Disarmed | EstopFallbackState::Triggered(_) => None,
                }
            } else {
                None
            }
        };
        if in_flight.is_some() {
            self.unregister();
        }
        drop(in_flight);
    }

    /// Start the fallback delivery at most once. Returns `None` if the slot
    /// was disarmed by confirmation or `estop_superseded`, and returns the
    /// stored winning [`FallbackStatus`] if another path (such as shutdown
    /// handoff) already triggered it without starting a second delivery. Keeps
    /// `in_flight` alive across `deliver_estop_fallback` so
    /// `RcpdEstop::shut_down` never observes an idle gap between releasing the
    /// admission guard and starting the retrying delivery.
    fn trigger_once(&self) -> Option<FallbackStatus> {
        let (status, in_flight) = {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            match &*state {
                EstopFallbackState::Disarmed => return None,
                EstopFallbackState::Triggered(status) => return Some(*status),
                EstopFallbackState::ArmedUnsent(_) | EstopFallbackState::ArmedSent(_) => {}
            }
            let status =
                self.plane
                    .deliver_estop_fallback(&self.device_key, self.seq, self.reason.clone());
            let in_flight =
                match std::mem::replace(&mut *state, EstopFallbackState::Triggered(status)) {
                    EstopFallbackState::ArmedUnsent(guard)
                    | EstopFallbackState::ArmedSent(guard) => guard,
                    EstopFallbackState::Disarmed | EstopFallbackState::Triggered(_) => {
                        unreachable!("checked Armed above under the same lock")
                    }
                };
            (status, in_flight)
        };
        self.unregister();
        drop(in_flight);
        Some(status)
    }
}

/// Ensures an authorized rcp-plane `estop` that engaged the ops latch starts
/// the retrying ops delivery at most once if its stream, response head, or
/// response body fails, times out, disconnects, or is aborted before `rcpd`
/// confirms the latch (or reports `estop_superseded`), and accounts for the
/// in-flight `estop` in [`RcpdEstop::shut_down`] from admission until settled.
struct EstopFallbackGuard {
    slot: Arc<EstopFallbackSlot>,
}

impl EstopFallbackGuard {
    /// Returns `None` on a standalone plane with no [`RcpdEstop`] attached so
    /// standalone streams keep their original relay behavior unchanged.
    #[cfg(test)]
    fn new(
        plane: Arc<RcpPlane>,
        device_key: [u8; 32],
        seq: u64,
        reason: Cow<'static, str>,
    ) -> Option<Self> {
        Self::new_with_guard(plane, device_key, seq, reason, None)
    }

    /// Same as [`Self::new`], taking ownership of an already-held
    /// [`InFlightGuard`] acquired when the frame was read so there is no gap
    /// during shutdown drain.
    fn new_with_guard(
        plane: Arc<RcpPlane>,
        device_key: [u8; 32],
        seq: u64,
        reason: Cow<'static, str>,
        in_flight: Option<InFlightGuard>,
    ) -> Option<Self> {
        let rcpd_estop = plane.rcpd_estop.as_ref()?.clone();
        let in_flight = in_flight.unwrap_or_else(|| rcpd_estop.in_flight_guard());
        let mut pending = rcpd_estop
            .pending_rcp_estops
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        pending.next_id += 1;
        let id = pending.next_id;
        let slot = Arc::new(EstopFallbackSlot {
            id,
            plane,
            device_key,
            seq,
            reason,
            state: Mutex::new(EstopFallbackState::ArmedUnsent(in_flight)),
        });
        if pending.draining {
            drop(pending);
            let _ = slot.trigger_once();
        } else {
            pending.slots.insert(id, Arc::downgrade(&slot));
            drop(pending);
        }
        Some(Self { slot })
    }

    fn seq(&self) -> u64 {
        self.slot.seq
    }

    fn body_timeout(&self) -> Duration {
        #[cfg(test)]
        {
            self.slot.plane.estop_body_timeout
        }
        #[cfg(not(test))]
        {
            OPS_ESTOP_ANSWER
        }
    }

    fn is_armed(&self) -> bool {
        self.slot.is_armed()
    }

    fn already_triggered(&self) -> Option<FallbackStatus> {
        self.slot.already_triggered()
    }

    fn begin_send(&self) -> Result<(), FallbackStatus> {
        self.slot.begin_send()
    }

    fn disarm(&mut self) {
        self.slot.disarm();
    }

    /// Start the fallback delivery at most once. Returns `None` if the guard
    /// was disarmed by confirmation or `estop_superseded`, and returns the
    /// stored [`FallbackStatus`] if already triggered.
    fn trigger_once(&mut self) -> Option<FallbackStatus> {
        self.slot.trigger_once()
    }

    fn trigger(&mut self) -> FallbackStatus {
        self.trigger_once().unwrap_or(FallbackStatus::Unavailable)
    }
}

impl Drop for EstopFallbackGuard {
    fn drop(&mut self) {
        let _ = self.slot.trigger_once();
    }
}

#[derive(Clone, Copy)]
enum FallbackReplyKind {
    SessionLost,
    NoUpstream,
    InFlight,
    QueueFull,
    ForwardFailed,
    HttpRejected,
    BodyFailed { unavailable: &'static str },
}

impl FallbackReplyKind {
    fn claims_engaged(self, status: FallbackStatus) -> bool {
        match status {
            FallbackStatus::Pending => true,
            FallbackStatus::Unavailable => matches!(self, Self::SessionLost),
            FallbackStatus::Superseded => false,
        }
    }

    fn pending_persisted(self) -> &'static str {
        match self {
            Self::SessionLost => ESTOP_SESSION_LOST_PENDING,
            Self::NoUpstream => ESTOP_NO_UPSTREAM_PENDING,
            Self::InFlight => ESTOP_IN_FLIGHT_PENDING,
            Self::QueueFull => ESTOP_QUEUE_FULL_PENDING,
            Self::ForwardFailed => ESTOP_FORWARD_FAILED_PENDING,
            Self::HttpRejected => ESTOP_HTTP_REJECTED_PENDING,
            Self::BodyFailed { .. } => ESTOP_BODY_FAILED_PENDING,
        }
    }

    fn pending_unpersisted(self) -> &'static str {
        match self {
            Self::SessionLost => ESTOP_SESSION_LOST_PENDING_UNPERSISTED,
            Self::NoUpstream => ESTOP_NO_UPSTREAM_PENDING_UNPERSISTED,
            Self::InFlight => ESTOP_IN_FLIGHT_PENDING_UNPERSISTED,
            Self::QueueFull => ESTOP_QUEUE_FULL_PENDING_UNPERSISTED,
            Self::ForwardFailed => ESTOP_FORWARD_FAILED_PENDING_UNPERSISTED,
            Self::HttpRejected => ESTOP_HTTP_REJECTED_PENDING_UNPERSISTED,
            Self::BodyFailed { .. } => ESTOP_BODY_FAILED_PENDING_UNPERSISTED,
        }
    }

    fn unavailable_persisted(self) -> &'static str {
        match self {
            Self::SessionLost => ESTOP_SESSION_LOST,
            Self::NoUpstream => "rcpd is not reachable on this robot",
            Self::InFlight => "refused: an e-stop is already in flight on this rcp stream",
            Self::QueueFull => TOO_MANY_IN_FLIGHT,
            Self::ForwardFailed | Self::HttpRejected => "rcpd did not answer this request",
            Self::BodyFailed { unavailable } => unavailable,
        }
    }

    fn unavailable_unpersisted(self) -> &'static str {
        match self {
            Self::SessionLost => ESTOP_SESSION_LOST_UNPERSISTED,
            _ => self.unavailable_persisted(),
        }
    }
}

fn fallback_reply_for(
    status: FallbackStatus,
    kind: FallbackReplyKind,
    persisted: bool,
) -> (i64, &'static str) {
    match (status, persisted) {
        (FallbackStatus::Pending, true) => (UPSTREAM_CODE, kind.pending_persisted()),
        (FallbackStatus::Pending, false) => (UPSTREAM_CODE, kind.pending_unpersisted()),
        (FallbackStatus::Unavailable, true) => (UPSTREAM_CODE, kind.unavailable_persisted()),
        (FallbackStatus::Unavailable, false) => (UPSTREAM_CODE, kind.unavailable_unpersisted()),
        (FallbackStatus::Superseded, _) => (DENIED_CODE, ESTOP_SUPERSEDED_REFUSAL),
    }
}

/// Single choke point for every RCP `estop` fallback reply. Any reply claiming
/// the ops e-stop is engaged waits up to `wait_bound` for `estop.latch`
/// persistence, rechecks `is_generation_cleared(seq)` afterward, and reports an
/// in-memory warning on write failure or timeout without cancelling the
/// background write.
async fn resolve_estop_fallback_reply(
    lease: &EstopLease,
    seq: u64,
    status: FallbackStatus,
    kind: FallbackReplyKind,
    wait_bound: Duration,
) -> (i64, &'static str) {
    if status == FallbackStatus::Superseded || lease.is_generation_cleared(seq) {
        return (DENIED_CODE, ESTOP_SUPERSEDED_REFUSAL);
    }
    if !kind.claims_engaged(status) {
        return (UPSTREAM_CODE, kind.unavailable_persisted());
    }
    let persisted = matches!(
        tokio::time::timeout(wait_bound, lease.wait_for_persist(seq)).await,
        Ok(Ok(()))
    );
    if lease.is_generation_cleared(seq) {
        return (DENIED_CODE, ESTOP_SUPERSEDED_REFUSAL);
    }
    fallback_reply_for(status, kind, persisted)
}

fn resolve_estop_fallback_reply_now(
    lease: &EstopLease,
    seq: u64,
    status: FallbackStatus,
    kind: FallbackReplyKind,
) -> (i64, &'static str) {
    if status == FallbackStatus::Superseded || lease.is_generation_cleared(seq) {
        return (DENIED_CODE, ESTOP_SUPERSEDED_REFUSAL);
    }
    if !kind.claims_engaged(status) {
        return (UPSTREAM_CODE, kind.unavailable_persisted());
    }
    let persisted = lease.is_persisted_sync(seq);
    if lease.is_generation_cleared(seq) {
        return (DENIED_CODE, ESTOP_SUPERSEDED_REFUSAL);
    }
    fallback_reply_for(status, kind, persisted)
}

/// Ensures an aborted persistence wait (for example when `--rcp-drain-ms 0` or
/// the lost-session deadline ends session draining while the output stream is
/// still open) flushes an immediate non-durable/superseded reply rather than
/// silently dropping the desk's request.
struct DeferredReplyFlushGuard {
    lease: EstopLease,
    out: Outlet,
    pending: Option<(Value, u64, FallbackStatus, FallbackReplyKind)>,
}

impl DeferredReplyFlushGuard {
    fn disarm(&mut self) {
        self.pending = None;
    }
}

impl Drop for DeferredReplyFlushGuard {
    fn drop(&mut self) {
        if let Some((id, seq, status, kind)) = self.pending.take() {
            let (code, text) = resolve_estop_fallback_reply_now(&self.lease, seq, status, kind);
            self.out.try_error(id, code, text);
        }
    }
}

async fn resolve_estop_fallback_reply_with_flush(
    lease: &EstopLease,
    out: &Outlet,
    id: Option<&Value>,
    seq: u64,
    status: FallbackStatus,
    kind: FallbackReplyKind,
    wait_bound: Duration,
) -> (i64, &'static str) {
    let mut flush = id.cloned().map(|id| DeferredReplyFlushGuard {
        lease: lease.clone(),
        out: out.clone(),
        pending: Some((id, seq, status, kind)),
    });
    let reply = resolve_estop_fallback_reply(lease, seq, status, kind, wait_bound).await;
    if let Some(guard) = flush.as_mut() {
        guard.disarm();
    }
    reply
}

/// Bounded per-stream set of deferred `estop` fallback replies waiting on
/// `estop.latch` persistence off the `serve_session` reader loop.
struct DeferredEstopReplies {
    tasks: JoinSet<()>,
    slots: Arc<Semaphore>,
}

impl DeferredEstopReplies {
    fn new(cap: usize) -> Self {
        Self {
            tasks: JoinSet::new(),
            slots: Arc::new(Semaphore::new(cap)),
        }
    }

    fn reap(&mut self) {
        while self.tasks.try_join_next().is_some() {}
    }

    fn send(
        &mut self,
        plane: &RcpPlane,
        out: &Outlet,
        id: Value,
        seq: u64,
        status: FallbackStatus,
        kind: FallbackReplyKind,
    ) {
        self.reap();
        let needs_wait = kind.claims_engaged(status)
            && !plane.lease.is_generation_cleared(seq)
            && !plane.lease.is_persisted_sync(seq);
        if !needs_wait {
            let (code, text) = resolve_estop_fallback_reply_now(&plane.lease, seq, status, kind);
            out.try_error(id, code, text);
            return;
        }
        let Ok(permit) = self.slots.clone().try_acquire_owned() else {
            let (code, text) = resolve_estop_fallback_reply_now(&plane.lease, seq, status, kind);
            out.try_error(id, code, text);
            return;
        };
        let lease = plane.lease.clone();
        let wait_bound = plane.estop_persist_wait();
        let out = out.clone();
        // Construct the flush guard before spawning so even an abort prior to
        // the task's first poll (e.g. `--rcp-drain-ms 0`) flushes the reply.
        let mut flush = DeferredReplyFlushGuard {
            lease: lease.clone(),
            out: out.clone(),
            pending: Some((id.clone(), seq, status, kind)),
        };
        self.tasks.spawn(async move {
            let (code, text) =
                resolve_estop_fallback_reply(&lease, seq, status, kind, wait_bound).await;
            flush.disarm();
            let _ = out.error(id, code, text).await;
            drop(permit);
        });
    }

    async fn drain(&mut self, bound: Duration) {
        let drained = tokio::time::timeout(bound, async {
            while self.tasks.join_next().await.is_some() {}
        })
        .await;
        if drained.is_err() {
            self.tasks.shutdown().await;
        }
    }
}

/// Resolves when rcpd has answered HTTP 404 for this session's id; never when
/// the session has no upstream.
async fn session_lost(upstream: &Result<Arc<Upstream>, String>) {
    match upstream {
        Ok(u) => u.lost.notified().await,
        Err(_) => std::future::pending().await,
    }
}

async fn serve_session(
    mut send: SendStream,
    mut recv: cerulion_link::RecvStream,
    connection: Connection,
    device_key: [u8; 32],
    plane: Arc<RcpPlane>,
) {
    let limits = plane.link.limits;
    let caller = caller_identity(&device_key, plane.shared.account_for_key(&device_key));
    let upstream = load_token(&plane.link.token_file).map(|token| {
        Arc::new(Upstream {
            addr: plane.link.addr,
            head_timeout: limits.head_timeout,
            token,
            caller: caller.clone(),
            session_id: Mutex::new(None),
            protocol: Mutex::new(None),
            lost: Notify::new(),
        })
    });
    if let Err(reason) = &upstream {
        tracing::warn!(%reason, "cerulion_remoted: rcp session cannot reach rcpd");
    }
    let (out_tx, mut out_rx) = mpsc::channel::<Outbound>(OUTBOUND_QUEUE);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(limits.session_buffer_bytes)),
        capacity: limits.session_buffer_bytes,
    };

    // The writer: each frame must still meet the requirement of the class that
    // produced it; the session floor is also re-checked on a timer, and a key
    // that fails it has its whole connection closed.
    let shared = plane.shared.clone();
    let writer_conn = connection.clone();
    let writer = tokio::spawn(async move {
        let mut tick = tokio::time::interval(limits.revoke_check);
        let end = |reason: String| {
            tracing::warn!(%reason, "cerulion_remoted: rcp session ended by the live trust state");
            writer_conn.close(CLOSE_REVOKED.into(), b"rcp access revoked");
        };
        loop {
            tokio::select! {
                next = out_rx.recv() => {
                    let Some(item) = next else { break };
                    if let Err(reason) = authorize_key(&shared, &device_key, Some(RcpClass::Session)) {
                        end(reason);
                        break;
                    }
                    let frame = match authorize_key(&shared, &device_key, Some(item.class)) {
                        Ok(()) => item.frame,
                        // The scope no longer meets the class: a response is
                        // answered with a denial, anything else is dropped.
                        Err(reason) => match response_id(&item.frame) {
                            Some(id) => error_frame(
                                id,
                                DENIED_CODE,
                                &format!(
                                    "result withheld: {reason}; rcpd may already have acted on \
                                     this request"
                                ),
                            ),
                            None => continue,
                        },
                    };
                    if write_frame(&mut send, &frame).await.is_err() {
                        break;
                    }
                }
                _ = tick.tick() => {
                    if let Err(reason) = authorize_key(&shared, &device_key, Some(RcpClass::Session)) {
                        end(reason);
                        break;
                    }
                }
            }
        }
        let _ = send.finish();
    });

    let in_flight = Arc::new(Semaphore::new(limits.in_flight));
    let estops = Arc::new(Semaphore::new(limits.estops_in_flight));
    let notification_room = Arc::new(Semaphore::new(FORWARD_NOTIFICATION_ROOM));
    // The forwarder: every admitted message reaches rcpd from this task, in
    // the order the reader admitted it, so the reader never waits on rcpd.
    // The guard aborts it, and its tasks, when this session ends or is
    // aborted.
    let (to_forwarder, mut forwarding) = match &upstream {
        Ok(u) => {
            let capacity = limits
                .in_flight
                .saturating_add(limits.estops_in_flight)
                .saturating_add(FORWARD_NOTIFICATION_ROOM)
                .min(Semaphore::MAX_PERMITS);
            let (tx, rx) = mpsc::channel::<Admitted>(capacity);
            let check = Arc::new(SendCheck {
                plane: plane.clone(),
                device_key,
                caller: caller.clone(),
            });
            let task = tokio::spawn(forwarder(rx, u.clone(), out.clone(), check));
            (Some(tx), AbortOnDrop(Some(task)))
        }
        Err(_) => (None, AbortOnDrop(None)),
    };
    // The reader task owns `recv`: `read_frame` is not cancel-safe, so the
    // loop below selects on this channel, never on the framing. It reads one
    // frame ahead, acquires the in-flight estop guard immediately on `Ok`, and
    // ends after the first read that fails; if aborted while sending or while a
    // frame is buffered, `ReadFrame::drop` admits any authorized `estop`.
    let (frame_tx, mut frames) = mpsc::channel::<Result<ReadFrame, cerulion_link::LinkError>>(1);
    let reader_plane = plane.clone();
    let reader_caller = caller.clone();
    let mut reader = AbortOnDrop(Some(tokio::spawn(async move {
        loop {
            match read_frame(&mut recv, MAX_REQUEST_FRAME).await {
                Ok(bytes) => {
                    let in_flight = reader_plane
                        .rcpd_estop
                        .as_ref()
                        .map(|r| r.in_flight_guard());
                    let item = ReadFrame {
                        bytes,
                        in_flight,
                        admission: Some(ReadFrameAdmission {
                            plane: reader_plane.clone(),
                            device_key,
                            caller: reader_caller.clone(),
                        }),
                    };
                    #[cfg(test)]
                    {
                        reader_plane.frames_read.fetch_add(1, Ordering::AcqRel);
                        reader_plane.frames_read_notify.notify_waiters();
                    }
                    if frame_tx.send(Ok(item)).await.is_err() {
                        break;
                    }
                }
                Err(err) => {
                    let _ = frame_tx.send(Err(err)).await;
                    break;
                }
            }
        }
    })));
    let mut deferred_replies = DeferredEstopReplies::new(plane.max_deferred_estop_replies());
    let mut initialized = false;
    let mut initialize_seen = false;
    // When rcpd lost the stream's MCP session. The reader then reads on until
    // the desk ends its side or the drain bound passes, so an `estop` sent
    // after the loss still engages the ops latch and every request is answered.
    let mut lost_at: Option<tokio::time::Instant> = None;
    loop {
        if lost_at.is_some_and(|at| at.elapsed() >= limits.drain) {
            break;
        }
        let deadline = lost_at.map_or_else(tokio::time::Instant::now, |at| at + limits.drain);
        // Biased: a frame already read is taken before the loss, so a queued
        // `estop` goes the normal way.
        let read_frame = tokio::select! {
            biased;
            read = frames.recv() => match read {
                Some(Ok(f)) => f,
                Some(Err(e)) => {
                    tracing::debug!(error = %e, "cerulion_remoted: rcp session closed by the desk");
                    break;
                }
                None => break,
            },
            () = session_lost(&upstream), if lost_at.is_none() => {
                tracing::warn!(%caller, "cerulion_remoted: rcpd lost the rcp stream's MCP session; the stream ends after the drain bound");
                #[cfg(any(test, feature = "test-seam"))]
                plane.loss_seen.notify_one();
                lost_at = Some(tokio::time::Instant::now());
                continue;
            }
            () = tokio::time::sleep_until(deadline), if lost_at.is_some() => break,
        };
        #[cfg(test)]
        plane.before_engage_for_test().await;
        if out.is_closed() {
            // `read_frame` drops here, admitting any authorized `estop` while
            // still holding `InFlightGuard`.
            break;
        }
        let (frame, mut estop_in_flight) = read_frame.take();
        let message = match classify_message(&frame) {
            Ok(m) => m,
            Err(refusal) => {
                drop(estop_in_flight);
                tracing::info!(reason = %refusal.reason, %caller, "cerulion_remoted: rcp message refused");
                if let Some(id) = refusal.reply_id {
                    let reason = format!("refused: {}", refusal.reason);
                    out.try_error(id, INVALID_REQUEST_CODE, &reason);
                }
                continue;
            }
        };
        if let Err(reason) = authorize_key(&plane.shared, &device_key, Some(message.class)) {
            drop(estop_in_flight);
            tracing::info!(method = %message.method, %reason, %caller, "cerulion_remoted: rcp message denied");
            if let Some(id) = message.id {
                let text = format!("denied: {} needs more access: {reason}", message.method);
                out.try_error(id, DENIED_CODE, &text);
            }
            continue;
        }
        if message.class != RcpClass::Estop {
            estop_in_flight = None;
        }
        // rcpd no longer knows this stream's session: nothing more is sent to
        // it on this stream. An `estop` engages the ops latch and starts the
        // retrying ops delivery; a notification is dropped.
        if lost_at.is_some() {
            if message.class == RcpClass::Estop {
                let (_, seq) = engage_estop_for_rcp(&plane.lease, &caller);
                let reason = extract_estop_reason(&message.canonical);
                let status = plane.deliver_estop_fallback(&device_key, seq, reason);
                drop(estop_in_flight);
                if let Some(id) = message.id {
                    deferred_replies.send(
                        &plane,
                        &out,
                        id,
                        seq,
                        status,
                        FallbackReplyKind::SessionLost,
                    );
                }
            } else if let Some(id) = message.id {
                out.try_error(id, UPSTREAM_CODE, SESSION_LOST);
            }
            continue;
        }
        // The e-stop latch is read and engaged here, after authorization and
        // before the upstream check and the e-stop bound. For Act calls,
        // capture the caller's admission lease snapshot so `SendCheck` can
        // reject queued mutating calls whose lease changed or ended before
        // sending, while `ToolHost` still permits read-only manifest tools.
        let (estop_gen, mut estop_fallback, admitted_lease) = match message.class {
            RcpClass::Estop => {
                let gen = engage_estop_for_rcp(&plane.lease, &caller);
                let reason = extract_estop_reason(&message.canonical);
                let guard = EstopFallbackGuard::new_with_guard(
                    plane.clone(),
                    device_key,
                    gen.1,
                    reason,
                    estop_in_flight.take(),
                );
                drop(estop_in_flight);
                (Some(gen), guard, None)
            }
            RcpClass::Act => {
                if let Some(text) = estop_refusal(&plane.lease, &message) {
                    tracing::info!(method = %message.method, %caller, "cerulion_remoted: rcp tool call refused under the e-stop");
                    if let Some(id) = message.id {
                        out.try_error(id, DENIED_CODE, text);
                    }
                    continue;
                }
                let lease_session = hex::encode(device_key);
                let snapshot = match plane.lease.evaluate_rcp_lease_headers(&lease_session) {
                    RcpLeaseHeaders::Active { fencing_token, .. } => {
                        AdmittedLease::Active { fencing_token }
                    }
                    RcpLeaseHeaders::Clear { high_water_token } => {
                        AdmittedLease::Clear { high_water_token }
                    }
                    RcpLeaseHeaders::Blocked { reason } => AdmittedLease::Blocked { reason },
                };
                (None, None, Some(snapshot))
            }
            RcpClass::Session | RcpClass::Observe => (None, None, None),
        };
        let Some(to_forwarder) = &to_forwarder else {
            if let Some(mut guard) = estop_fallback.take() {
                let status = guard.trigger();
                if let Some(id) = message.id {
                    deferred_replies.send(
                        &plane,
                        &out,
                        id,
                        guard.seq(),
                        status,
                        FallbackReplyKind::NoUpstream,
                    );
                }
            } else if let Some(id) = message.id {
                out.try_error(id, UPSTREAM_CODE, "rcpd is not reachable on this robot");
            }
            continue;
        };
        // One handshake per stream; each flag is set once its message is
        // queued.
        let repeat = match message.method.as_str() {
            "initialize" => initialize_seen,
            "notifications/initialized" => initialized,
            _ => false,
        };
        if repeat {
            if let Some(id) = message.id {
                out.try_error(
                    id,
                    INVALID_REQUEST_CODE,
                    "refused: one initialize per rcp stream",
                );
            }
            continue;
        }
        let permit = match message.class {
            // The e-stop takes no Observe/Act slot and never waits: it has its
            // own small bound, past which it starts the retrying ops delivery
            // and is answered once persistence settles (off the reader loop).
            RcpClass::Estop => {
                let Ok(permit) = estops.clone().try_acquire_owned() else {
                    if let Some(mut guard) = estop_fallback.take() {
                        let status = guard.trigger();
                        if let Some(id) = message.id {
                            deferred_replies.send(
                                &plane,
                                &out,
                                id,
                                guard.seq(),
                                status,
                                FallbackReplyKind::InFlight,
                            );
                        }
                    } else if let Some(id) = message.id {
                        out.try_error(
                            id,
                            UPSTREAM_CODE,
                            "refused: an e-stop is already in flight on this rcp stream",
                        );
                    }
                    continue;
                };
                permit
            }
            // A notification takes no slot (rcpd answers it 202 with no body),
            // but one of the forward queue's notification places.
            RcpClass::Session if message.id.is_none() => {
                match notification_room.clone().try_acquire_owned() {
                    Ok(permit) => permit,
                    Err(_) => {
                        tracing::debug!(
                            method = %message.method,
                            "cerulion_remoted: rcp notification dropped: the stream's forward \
                             queue has no room for notifications"
                        );
                        continue;
                    }
                }
            }
            // A lifecycle request (its body relayed by a task) holds an
            // in-flight slot like any other request, so a desk that stops
            // reading cannot grow the task set. Lifecycle messages keep their
            // order at the forwarder: the response head (and the body of
            // `initialize`) is in before the next message is sent.
            RcpClass::Session | RcpClass::Observe | RcpClass::Act => {
                let Ok(permit) = in_flight.clone().try_acquire_owned() else {
                    if let Some(id) = message.id {
                        out.try_error(id, UPSTREAM_CODE, TOO_MANY_IN_FLIGHT);
                    }
                    continue;
                };
                permit
            }
        };
        let method = message.method.clone();
        if hand_off_with_deferred(
            to_forwarder,
            &out,
            message,
            Some(permit),
            estop_gen,
            estop_fallback,
            admitted_lease,
            Some(&mut deferred_replies),
        ) {
            match method.as_str() {
                "initialize" => initialize_seen = true,
                "notifications/initialized" => initialized = true,
                _ => {}
            }
        }
    }
    // Stop the reader and drop any buffered frames before joining the
    // forwarder and waiting out the session drain. Both a frame blocked in
    // `frame_tx.send()` and any frame queued in `frames` run `ReadFrame::drop`,
    // admitting any authorized `estop` while holding `InFlightGuard` and
    // releasing guards promptly.
    reader.abort_and_join().await;
    frames.close();
    while frames.try_recv().is_ok() {}
    #[cfg(test)]
    plane.read_loop_exited.notify_one();
    // The desk sent its last message: the forwarder sends what the reader
    // admitted, then requests already forwarded and any deferred estop fallback
    // replies may still answer, within the drain bound, which runs from the
    // loss when rcpd lost the session; the standalone stream never ends by
    // itself.
    drop(to_forwarder);
    let (mut tasks, mut streams) = forwarding.join().await.unwrap_or_default();
    streams.shutdown().await;
    let drain = lost_at.map_or(limits.drain, |at| limits.drain.saturating_sub(at.elapsed()));
    let drain_start = tokio::time::Instant::now();
    let drained =
        tokio::time::timeout(drain, async { while tasks.join_next().await.is_some() {} }).await;
    if drained.is_err() {
        tasks.shutdown().await;
    }
    deferred_replies
        .drain(drain.saturating_sub(drain_start.elapsed()))
        .await;
    if let Ok(u) = &upstream {
        if u.session_id().is_some() {
            let _ = tokio::time::timeout(CONNECT_TIMEOUT, delete_session(u)).await;
        }
    }
    drop(out);
    let _ = writer.await;
}

/// One admitted message on its way to the stream's forwarder, with the slot it
/// holds until its answer is relayed.
struct Admitted {
    message: RcpMessage,
    permit: Option<OwnedSemaphorePermit>,
    estop_gen: Option<(u64, u64)>,
    estop_fallback: Option<EstopFallbackGuard>,
    admitted_lease: Option<AdmittedLease>,
}

/// Hand `message` to the stream's forwarder without waiting; whether it was
/// queued. A full (or ended) forward queue answers a request with
/// [`UPSTREAM_CODE`] (starting the retrying ops delivery for an `estop`) and
/// drops a notification; the slot or notification place is released either way.
#[cfg(test)]
fn hand_off(
    to_forwarder: &mpsc::Sender<Admitted>,
    out: &Outlet,
    message: RcpMessage,
    permit: Option<OwnedSemaphorePermit>,
    estop_gen: Option<(u64, u64)>,
    estop_fallback: Option<EstopFallbackGuard>,
    admitted_lease: Option<AdmittedLease>,
) -> bool {
    hand_off_with_deferred(
        to_forwarder,
        out,
        message,
        permit,
        estop_gen,
        estop_fallback,
        admitted_lease,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
fn hand_off_with_deferred(
    to_forwarder: &mpsc::Sender<Admitted>,
    out: &Outlet,
    message: RcpMessage,
    permit: Option<OwnedSemaphorePermit>,
    estop_gen: Option<(u64, u64)>,
    estop_fallback: Option<EstopFallbackGuard>,
    admitted_lease: Option<AdmittedLease>,
    deferred_replies: Option<&mut DeferredEstopReplies>,
) -> bool {
    let Err(full) = to_forwarder.try_send(Admitted {
        message,
        permit,
        estop_gen,
        estop_fallback,
        admitted_lease,
    }) else {
        return true;
    };
    let Admitted {
        message,
        estop_gen,
        mut estop_fallback,
        ..
    } = full.into_inner();
    if let Some(mut guard) = estop_fallback.take() {
        let plane = guard.slot.plane.clone();
        let seq = estop_gen.map_or(guard.slot.seq, |(_, s)| s);
        let status = guard.trigger();
        match message.id {
            Some(id) => {
                if let Some(deferred) = deferred_replies {
                    deferred.send(&plane, out, id, seq, status, FallbackReplyKind::QueueFull);
                } else {
                    let (code, text) = resolve_estop_fallback_reply_now(
                        &plane.lease,
                        seq,
                        status,
                        FallbackReplyKind::QueueFull,
                    );
                    out.try_error(id, code, text);
                }
            }
            None => tracing::debug!(
                method = %message.method,
                "cerulion_remoted: rcp notification dropped: the stream's forward queue is full"
            ),
        }
        return false;
    }
    match message.id {
        Some(id) => {
            out.try_error(id, UPSTREAM_CODE, TOO_MANY_IN_FLIGHT);
        }
        None => tracing::debug!(
            method = %message.method,
            "cerulion_remoted: rcp notification dropped: the stream's forward queue is full"
        ),
    }
    false
}

/// A spawned task aborted when this guard drops, so a session that ends or is
/// aborted takes its forwarder, and the forwarder's tasks, with it.
struct AbortOnDrop<T>(Option<tokio::task::JoinHandle<T>>);

impl<T> AbortOnDrop<T> {
    /// Wait for the task's output; `None` when there is no task or it failed.
    /// The guard keeps the handle while it waits, so dropping this future
    /// still aborts the task.
    async fn join(&mut self) -> Option<T> {
        let output = self.0.as_mut()?.await.ok();
        self.0 = None;
        output
    }

    async fn abort_and_join(&mut self) {
        if let Some(handle) = self.0.take() {
            handle.abort();
            let _ = handle.await;
        }
    }
}

impl<T> Drop for AbortOnDrop<T> {
    fn drop(&mut self) {
        if let Some(task) = self.0.take() {
            task.abort();
        }
    }
}

/// The stream's forwarder: sends each message the reader admitted to rcpd,
/// in order. A lifecycle message is sent inline ([`forward`] waits for its
/// response head, and for the `initialize` result), so a session id rcpd
/// issues is recorded before the next message is sent; after
/// `notifications/initialized` it opens rcpd's standalone stream. Observe, Act
/// and Estop requests are forwarded and relayed by their own tasks, which run
/// `check` on the open connection to rcpd just before each send, so a request
/// is refused after a revoke or an engage that lands while it waits in the
/// queue or for its connection. A `notifications/cancelled` naming a request
/// whose response head is not in yet is sent by a task of its own once that
/// head is in, within [`RcpLimits::head_timeout`]; the forwarder goes on at
/// once. It stops once the stream's writer has stopped. Returns the tasks and
/// the standalone stream once the reader has closed the queue and every queued
/// message is sent or handed to a task that sends or refuses it, or once it
/// stopped.
async fn forwarder(
    mut admitted: mpsc::Receiver<Admitted>,
    upstream: Arc<Upstream>,
    out: Outlet,
    check: Arc<SendCheck>,
) -> (JoinSet<()>, JoinSet<()>) {
    let mut tasks = JoinSet::new();
    let mut streams = JoinSet::new();
    // The requests whose response head is not in yet, by id. Each request's
    // task holds the sender of its entry and drops it once the head is in or
    // the request will not be sent.
    let mut unsent: HashMap<String, watch::Receiver<()>> = HashMap::new();
    while let Some(Admitted {
        message,
        permit,
        estop_gen,
        estop_fallback,
        admitted_lease,
    }) = admitted.recv().await
    {
        // The writer has stopped (a revoke closes the connection from it):
        // nothing more is sent to rcpd, and the queued slots are released.
        // Any queued `estop`'s `EstopFallbackGuard` drops here (and when
        // `admitted` is dropped on return) and starts the retrying ops
        // delivery.
        if out.is_closed() {
            break;
        }
        // Finished tasks are reaped as the session goes, not at its end.
        while tasks.try_join_next().is_some() {}
        while streams.try_join_next().is_some() {}
        unsent.retain(|_, head| head.has_changed().is_ok());
        if message.class != RcpClass::Session {
            let (head_in, head) = watch::channel(());
            if let Some(id) = &message.id {
                unsent.insert(id.to_string(), head);
            }
            tasks.spawn(forward_and_relay(
                upstream.clone(),
                message,
                out.clone(),
                check.clone(),
                permit,
                head_in,
                estop_gen,
                estop_fallback,
                admitted_lease,
            ));
            continue;
        }
        if let Some(mut head) = cancelled_request(&message).and_then(|id| unsent.get(&id).cloned())
        {
            let (upstream, out, check) = (upstream.clone(), out.clone(), check.clone());
            tasks.spawn(async move {
                let _ = tokio::time::timeout(upstream.head_timeout, head.changed()).await;
                let _ = forward(upstream, message, out, false, check, None, None, None, None).await;
                drop(permit);
            });
            continue;
        }
        let is_initialized = message.method == "notifications/initialized";
        let is_request = message.id.is_some();
        let body = forward(
            upstream.clone(),
            message,
            out.clone(),
            true,
            check.clone(),
            None,
            None,
            None,
            None,
        )
        .await;
        // A body rcpd sends for a notification is not relayed; a request's
        // body task keeps its slot.
        if let (Some(body), true) = (body, is_request) {
            tasks.spawn(async move {
                body.await;
                drop(permit);
            });
        }
        if is_initialized && upstream.session_id().is_some() {
            streams.spawn(standalone_stream(upstream.clone(), out.clone()));
        }
    }
    (tasks, streams)
}

/// The id a `notifications/cancelled` message names (`params.requestId`), in
/// the form the forwarder keys its requests by; `None` for any other message.
fn cancelled_request(message: &RcpMessage) -> Option<String> {
    if message.method != "notifications/cancelled" {
        return None;
    }
    let value: Value = serde_json::from_slice(&message.canonical).ok()?;
    value.pointer("/params/requestId").map(Value::to_string)
}

#[allow(clippy::too_many_arguments)]
async fn forward_and_relay(
    upstream: Arc<Upstream>,
    message: RcpMessage,
    out: Outlet,
    check: Arc<SendCheck>,
    permit: Option<OwnedSemaphorePermit>,
    head_in: watch::Sender<()>,
    estop_gen: Option<(u64, u64)>,
    estop_fallback: Option<EstopFallbackGuard>,
    admitted_lease: Option<AdmittedLease>,
) {
    if let Some(body) = forward(
        upstream,
        message,
        out,
        false,
        check,
        Some(head_in),
        estop_gen,
        estop_fallback,
        admitted_lease,
    )
    .await
    {
        body.await;
    }
    drop(permit);
}

/// Open a fresh loopback HTTP/1 connection to rcpd.
struct ConnectError {
    message: String,
    refused: bool,
}

async fn connect_classified<B>(
    addr: SocketAddr,
) -> Result<hyper::client::conn::http1::SendRequest<B>, ConnectError>
where
    B: hyper::body::Body + Send + 'static,
    B::Data: Send,
    B::Error: Into<Box<dyn std::error::Error + Send + Sync>>,
{
    let stream = tokio::time::timeout(CONNECT_TIMEOUT, TcpStream::connect(addr))
        .await
        .map_err(|_| ConnectError {
            message: format!("rcpd at {addr} did not accept within {CONNECT_TIMEOUT:?}"),
            refused: false,
        })?
        .map_err(|e| ConnectError {
            refused: e.kind() == std::io::ErrorKind::ConnectionRefused,
            message: format!("rcpd at {addr}: {e}"),
        })?;
    let (sender, conn) = hyper::client::conn::http1::handshake(TokioIo::new(stream))
        .await
        .map_err(|e| ConnectError {
            message: format!("rcpd at {addr}: {e}"),
            refused: false,
        })?;
    tokio::spawn(async move {
        let _ = conn.await;
    });
    Ok(sender)
}

async fn connect<B>(addr: SocketAddr) -> Result<hyper::client::conn::http1::SendRequest<B>, String>
where
    B: hyper::body::Body + Send + 'static,
    B::Data: Send,
    B::Error: Into<Box<dyn std::error::Error + Send + Sync>>,
{
    connect_classified(addr).await.map_err(|e| e.message)
}

/// POST one admitted message to rcpd. Waits for the response head, within
/// [`RcpLimits::head_timeout`], so a session id rcpd issues is recorded before
/// the next message is sent, and returns the task that relays the body, if
/// any. For `initialize` the body is relayed before returning, so the
/// protocol version it carries is recorded too.
///
/// `inline` is true on the stream's forwarder: its failure replies never wait
/// for queue space (they are dropped when it is full), and only its relay of
/// the `initialize` result waits, within [`RcpLimits::head_timeout`]. A
/// spawned task's replies wait for queue space.
///
/// The connection to rcpd is opened first, then `check` evaluates access,
/// e-stop, and live control-lease headers right before the request is built
/// and sent, so a revoke, engage, or lease state change that lands during
/// queueing or connect is reflected accurately before rcpd sees the request.
/// `head_in` is dropped once the response head is in or the request will not
/// be sent.
///
/// An HTTP 404 to a request that carried the session id answers it with
/// [`UPSTREAM_CODE`] and notifies the session's `Upstream::lost`.
#[allow(clippy::too_many_arguments)]
async fn forward(
    upstream: Arc<Upstream>,
    message: RcpMessage,
    out: Outlet,
    inline: bool,
    check: Arc<SendCheck>,
    head_in: Option<watch::Sender<()>>,
    estop_gen: Option<(u64, u64)>,
    mut estop_fallback: Option<EstopFallbackGuard>,
    admitted_lease: Option<AdmittedLease>,
) -> Option<impl std::future::Future<Output = ()> + Send + 'static> {
    let RcpMessage {
        class,
        method,
        id,
        canonical,
    } = message;
    let send_error = |code: i64, text: &'static str| {
        let out = out.clone();
        let id = id.clone();
        async move {
            if let Some(id) = id {
                if inline {
                    out.try_error(id, code, text);
                } else {
                    out.error(id, code, text).await;
                }
            }
        }
    };
    let fail = |reason: String, code: i64, text: &'static str| async move {
        tracing::warn!(%reason, "cerulion_remoted: rcp request to rcpd failed");
        send_error(code, text).await;
    };
    let sent_session = upstream.session_id().is_some();
    let canonical = Bytes::from(canonical);
    let head = async {
        if let Some(status) = estop_fallback
            .as_ref()
            .and_then(EstopFallbackGuard::already_triggered)
        {
            return Err(NoHead::AlreadyHandedOff(status));
        }
        let mut sender = connect::<Full<Bytes>>(upstream.addr)
            .await
            .map_err(NoHead::Failed)?;
        #[cfg(any(test, feature = "test-seam"))]
        check.plane.after_connect_for_test(id.as_ref()).await;
        let lease_headers = check
            .evaluate(
                class,
                &method,
                &canonical,
                estop_gen,
                admitted_lease.as_ref(),
            )
            .map_err(NoHead::Refused)?;
        let mut builder = upstream
            .request(Method::POST, "application/json, text/event-stream")
            .header(CONTENT_TYPE, "application/json");
        if let Some((epoch, seq)) = estop_gen {
            if epoch != 0 {
                builder = builder.header(ESTOP_GEN_HEADER, format_estop_gen(epoch, seq));
            }
        }
        match lease_headers {
            Some(RcpLeaseHeaders::Active {
                lease_id,
                fencing_token,
                remaining_ms,
            }) => {
                builder = builder
                    .header(LEASE_ID_HEADER, lease_id)
                    .header(FENCING_TOKEN_HEADER, fencing_token.to_string())
                    .header(LEASE_REMAINING_MS_HEADER, remaining_ms.to_string());
            }
            Some(RcpLeaseHeaders::Clear { high_water_token }) => {
                builder = builder.header(LEASE_CLEAR_GEN_HEADER, high_water_token.to_string());
            }
            Some(RcpLeaseHeaders::Blocked { reason }) => {
                builder = builder.header(LEASE_BLOCKED_HEADER, reason);
            }
            None => {}
        }
        let request = builder
            .body(Full::new(canonical.clone()))
            .map_err(|e| NoHead::Failed(format!("cannot build the rcpd request: {e}")))?;
        if let Some(guard) = estop_fallback.as_ref() {
            if let Err(status) = guard.begin_send() {
                return Err(NoHead::AlreadyHandedOff(status));
            }
        }
        sender
            .send_request(request)
            .await
            .map_err(|e| NoHead::Failed(format!("rcpd request failed: {e}")))
    };
    let head = tokio::time::timeout(upstream.head_timeout, head).await;
    drop(head_in);
    let estop_seq = estop_gen.map(|(_, s)| s);
    let persist_wait = check.plane.estop_persist_wait();
    let response = match head {
        Ok(Ok(r)) => r,
        Ok(Err(NoHead::AlreadyHandedOff(status))) => {
            let seq = estop_fallback.take().map(|g| g.seq()).or(estop_seq);
            let (code, text) = if let Some(seq) = seq {
                resolve_estop_fallback_reply_with_flush(
                    &check.plane.lease,
                    &out,
                    id.as_ref(),
                    seq,
                    status,
                    FallbackReplyKind::ForwardFailed,
                    persist_wait,
                )
                .await
            } else {
                (UPSTREAM_CODE, "rcpd did not answer this request")
            };
            send_error(code, text).await;
            return None;
        }
        Ok(Err(NoHead::Refused(text))) => {
            if let Some(guard) = estop_fallback.as_mut() {
                guard.disarm();
            }
            if let Some(id) = id.clone() {
                if inline {
                    out.try_error(id, DENIED_CODE, &text);
                } else {
                    out.error(id, DENIED_CODE, &text).await;
                }
            }
            return None;
        }
        Ok(Err(NoHead::Failed(reason))) => {
            let (code, text) = if let Some(mut guard) = estop_fallback.take() {
                let status = guard.trigger();
                resolve_estop_fallback_reply_with_flush(
                    &check.plane.lease,
                    &out,
                    id.as_ref(),
                    guard.seq(),
                    status,
                    FallbackReplyKind::ForwardFailed,
                    persist_wait,
                )
                .await
            } else {
                (UPSTREAM_CODE, "rcpd did not answer this request")
            };
            fail(reason, code, text).await;
            return None;
        }
        Err(_) => {
            let (code, text) = if let Some(mut guard) = estop_fallback.take() {
                let status = guard.trigger();
                resolve_estop_fallback_reply_with_flush(
                    &check.plane.lease,
                    &out,
                    id.as_ref(),
                    guard.seq(),
                    status,
                    FallbackReplyKind::ForwardFailed,
                    persist_wait,
                )
                .await
            } else {
                (UPSTREAM_CODE, "rcpd did not answer this request")
            };
            fail(
                format!(
                    "rcpd sent no response head within {:?}",
                    upstream.head_timeout
                ),
                code,
                text,
            )
            .await;
            return None;
        }
    };
    let is_initialize = method == "initialize";
    if is_initialize {
        if let Some(sid) = header_text(&response, "mcp-session-id") {
            *upstream
                .session_id
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = Some(sid);
        }
    }
    let status = response.status();
    if status == StatusCode::ACCEPTED {
        if let Some(mut guard) = estop_fallback.take() {
            if let Some(fb) = guard.trigger_once() {
                let (code, text) = resolve_estop_fallback_reply_with_flush(
                    &check.plane.lease,
                    &out,
                    id.as_ref(),
                    guard.seq(),
                    fb,
                    FallbackReplyKind::BodyFailed {
                        unavailable: "rcpd did not answer this request",
                    },
                    persist_wait,
                )
                .await;
                send_error(code, text).await;
            }
        }
        return None;
    }
    if status == StatusCode::NOT_FOUND && sent_session {
        tracing::warn!("cerulion_remoted: rcpd answered HTTP 404 for the rcp stream's MCP session");
        let triggered = estop_fallback
            .take()
            .map(|mut guard| (guard.seq(), guard.trigger()));
        upstream.lost.notify_one();
        let (code, text) = if let Some((seq, fb)) = triggered {
            resolve_estop_fallback_reply_with_flush(
                &check.plane.lease,
                &out,
                id.as_ref(),
                seq,
                fb,
                FallbackReplyKind::SessionLost,
                persist_wait,
            )
            .await
        } else if class == RcpClass::Estop {
            if let Some(seq) = estop_seq {
                resolve_estop_fallback_reply_with_flush(
                    &check.plane.lease,
                    &out,
                    id.as_ref(),
                    seq,
                    FallbackStatus::Unavailable,
                    FallbackReplyKind::SessionLost,
                    persist_wait,
                )
                .await
            } else {
                (UPSTREAM_CODE, ESTOP_SESSION_LOST)
            }
        } else {
            (UPSTREAM_CODE, SESSION_LOST)
        };
        send_error(code, text).await;
        return None;
    }
    if !status.is_success() {
        let (code, text) = if let Some(mut guard) = estop_fallback.take() {
            let fb = guard.trigger();
            resolve_estop_fallback_reply_with_flush(
                &check.plane.lease,
                &out,
                id.as_ref(),
                guard.seq(),
                fb,
                FallbackReplyKind::HttpRejected,
                persist_wait,
            )
            .await
        } else {
            (UPSTREAM_CODE, "rcpd did not answer this request")
        };
        fail(format!("rcpd answered HTTP {status}"), code, text).await;
        return None;
    }
    // Keep `estop_fallback` armed into `relay_body`: rmcp's streamable HTTP
    // server sends a 200 SSE head before the session worker dispatches `estop`,
    // so only a confirming `estop` JSON-RPC result (or `estop_superseded`)
    // disarms the guard.
    let head_timeout = upstream.head_timeout;
    let persist = (class == RcpClass::Estop)
        .then(|| estop_gen.map(|(_, seq)| (check.plane.lease.clone(), seq)))
        .flatten();
    let relay = relay_body(
        response,
        upstream,
        id,
        is_initialize,
        class,
        out,
        persist,
        persist_wait,
        estop_fallback,
    );
    if is_initialize {
        if tokio::time::timeout(head_timeout, relay).await.is_err() {
            tracing::warn!("cerulion_remoted: rcpd's initialize result did not finish in time");
        }
        return None;
    }
    Some(relay)
}

/// Why [`forward`] got no response head.
enum NoHead {
    /// Shutdown or fallback already took over this `estop` before it was sent.
    AlreadyHandedOff(FallbackStatus),
    /// The checks just before the send refused the request; the reply text.
    Refused(String),
    /// rcpd could not be reached or failed the request.
    Failed(String),
}

fn header_text(response: &Response<Incoming>, name: &str) -> Option<String> {
    response
        .headers()
        .get(name)
        .and_then(|v: &HeaderValue| v.to_str().ok())
        .map(str::to_string)
}

/// Whether `message` is a successful JSON-RPC `result` (not `isError: true`)
/// answering `request_id`.
fn is_success_response(request_id: Option<&Value>, message: &[u8]) -> bool {
    let Some(expected_id) = request_id else {
        return false;
    };
    let Ok(Value::Object(obj)) = serde_json::from_slice::<Value>(message) else {
        return false;
    };
    obj.get("id") == Some(expected_id)
        && obj
            .get("result")
            .is_some_and(|result| result.get("isError") != Some(&Value::Bool(true)))
}

/// Relay one response message to `out`. When `persist` is present and
/// `message` is a successful `estop` result, wait for `<data_dir>/estop.latch`
/// persistence to cover `seq` before forwarding success; if persisting failed,
/// answer with [`UPSTREAM_CODE`] instead so `remoted` never acknowledges a stop
/// whose latch is not durable on disk.
async fn send_relayed_message(
    out: &Outlet,
    class: RcpClass,
    request_id: Option<&Value>,
    persist: Option<&(EstopLease, u64)>,
    message: Vec<u8>,
) -> bool {
    if let (Some((lease, seq)), true) = (persist, is_success_response(request_id, &message)) {
        if let Err(err) = lease.wait_for_persist(*seq).await {
            tracing::error!(
                error = %err,
                "cerulion_remoted: refusing to send success reply for rcp estop whose latch failed to persist"
            );
            if let Some(id) = request_id.cloned() {
                out.error(
                    id,
                    UPSTREAM_CODE,
                    "e-stop engaged in memory and forwarded to rcpd, but persisting estop.latch failed",
                )
                .await;
            }
            return true;
        }
    }
    out.send(class, message).await
}

/// Classification of a relayed JSON-RPC message for an in-flight `estop`.
enum EstopRelayOutcome {
    /// Not the JSON-RPC response for this `estop`'s `request_id`.
    Other,
    /// `rcpd` confirmed `"estopped": true` (not `isError: true`).
    Confirmed,
    /// `rcpd` refused with `estop_superseded` (superseded by a newer
    /// `clear-estop`); do not start a fallback delivery.
    Superseded,
    /// `rcpd` answered `request_id` with a JSON-RPC error, a non-superseded
    /// `isError: true`, or a result that does not confirm `"estopped": true`.
    Failed,
}

fn estop_relay_outcome(request_id: Option<&Value>, message: &[u8]) -> EstopRelayOutcome {
    let Some(expected_id) = request_id else {
        return EstopRelayOutcome::Other;
    };
    let Ok(Value::Object(obj)) = serde_json::from_slice::<Value>(message) else {
        return EstopRelayOutcome::Other;
    };
    if obj.get("id") != Some(expected_id) {
        return EstopRelayOutcome::Other;
    }
    if obj.get("error").is_some() {
        return EstopRelayOutcome::Failed;
    }
    let Some(result) = obj.get("result") else {
        return EstopRelayOutcome::Failed;
    };
    match estop_attempt_outcome(result) {
        Ok(EstopAttemptOutcome::Engaged { .. }) => EstopRelayOutcome::Confirmed,
        Ok(EstopAttemptOutcome::Superseded) => EstopRelayOutcome::Superseded,
        Err(_) => {
            let text = result
                .pointer("/content/0/text")
                .and_then(Value::as_str)
                .unwrap_or("");
            let body = serde_json::from_str::<Value>(text).unwrap_or(Value::Null);
            if body.pointer("/error/code").and_then(Value::as_str) == Some("estop_superseded") {
                EstopRelayOutcome::Superseded
            } else {
                EstopRelayOutcome::Failed
            }
        }
    }
}

fn handle_estop_relay_message(
    estop_fallback: &mut Option<EstopFallbackGuard>,
    request_id: Option<&Value>,
    message: &[u8],
) -> Option<FallbackStatus> {
    let guard = estop_fallback.as_mut()?;
    match estop_relay_outcome(request_id, message) {
        EstopRelayOutcome::Other => None,
        EstopRelayOutcome::Confirmed | EstopRelayOutcome::Superseded => {
            guard.disarm();
            None
        }
        EstopRelayOutcome::Failed => guard.trigger_once(),
    }
}

/// Relay a response body's JSON-RPC messages to the desk, each under `class`.
/// Records the protocol version from the initialize result before relaying
/// it. A body that fails or outgrows the relay bound, or ends without the
/// response to `request_id`, answers `request_id` with an error.
///
/// When `estop_fallback` is present, it stays armed until `request_id` is
/// answered with a confirming `estop` result (or `estop_superseded`), and
/// triggers the retrying ops delivery at most once if the body fails, times
/// out past [`OPS_ESTOP_ANSWER`], ends unanswered, returns a non-superseded
/// error (replacing `rcpd`'s error with the fallback status reply), or loses
/// the desk's outbound writer or task first. Standalone planes with no
/// [`RcpdEstop`] pass `None` and keep their original relay behavior unchanged.
#[allow(clippy::too_many_arguments)]
async fn relay_body(
    response: Response<Incoming>,
    upstream: Arc<Upstream>,
    request_id: Option<Value>,
    is_initialize: bool,
    class: RcpClass,
    out: Outlet,
    persist: Option<(EstopLease, u64)>,
    persist_wait: Duration,
    mut estop_fallback: Option<EstopFallbackGuard>,
) {
    let flush_id = request_id.clone();
    let resolve_body_fallback =
        |status: FallbackStatus, unavailable: &'static str, persist: Option<&(EstopLease, u64)>| {
            let persist = persist.cloned();
            let out = out.clone();
            let id = flush_id.clone();
            async move {
                match persist {
                    Some((lease, seq)) => {
                        resolve_estop_fallback_reply_with_flush(
                            &lease,
                            &out,
                            id.as_ref(),
                            seq,
                            status,
                            FallbackReplyKind::BodyFailed { unavailable },
                            persist_wait,
                        )
                        .await
                    }
                    None => (UPSTREAM_CODE, unavailable),
                }
            }
        };
    let sse = header_text(&response, CONTENT_TYPE.as_str())
        .is_some_and(|ct| ct.starts_with("text/event-stream"));
    let estop_deadline = estop_fallback
        .as_ref()
        .map(|guard| tokio::time::Instant::now() + guard.body_timeout());
    let mut body = response.into_body();
    let mut events = SseBuffer::default();
    let mut whole: Vec<u8> = Vec::new();
    let mut answered = false;
    let failed = loop {
        let next = if !answered
            && estop_fallback
                .as_ref()
                .is_some_and(|g| g.is_armed() || g.already_triggered().is_some())
        {
            let deadline = estop_deadline.expect("deadline set when estop_fallback is Some");
            tokio::select! {
                biased;
                next = body.frame() => next,
                () = out.closed() => {
                    if let Some(guard) = estop_fallback.as_mut() {
                        let _ = guard.trigger_once();
                    }
                    return;
                }
                () = tokio::time::sleep_until(deadline) => {
                    if let Some(status) = estop_fallback
                        .as_mut()
                        .and_then(EstopFallbackGuard::trigger_once)
                    {
                        if let Some(id) = request_id.filter(|_| !answered) {
                            let (code, text) = resolve_body_fallback(
                                status,
                                "rcpd did not answer this request",
                                persist.as_ref(),
                            )
                            .await;
                            let _ = out.error(id, code, text).await;
                        }
                    }
                    return;
                }
            }
        } else {
            body.frame().await
        };
        let Some(next) = next else {
            break false;
        };
        let Ok(frame) = next else {
            break true;
        };
        let Ok(chunk) = frame.into_data() else {
            continue;
        };
        if sse {
            let Ok(messages) = events.push(&chunk) else {
                tracing::warn!("cerulion_remoted: rcpd event exceeded the relay bound");
                break true;
            };
            for m in messages {
                if is_initialize {
                    record_protocol(&upstream, request_id.as_ref(), &m);
                }
                if let Some(status) =
                    handle_estop_relay_message(&mut estop_fallback, request_id.as_ref(), &m)
                {
                    answered = true;
                    if let Some(id) = request_id.clone() {
                        let (code, text) = resolve_body_fallback(
                            status,
                            "rcpd's answer to this request was cut off",
                            persist.as_ref(),
                        )
                        .await;
                        if !out.error(id, code, text).await {
                            return;
                        }
                    }
                    continue;
                }
                answered = answered || answers(request_id.as_ref(), &m);
                if !send_relayed_message(&out, class, request_id.as_ref(), persist.as_ref(), m)
                    .await
                {
                    if let Some(guard) = estop_fallback.as_mut() {
                        let _ = guard.trigger_once();
                    }
                    return;
                }
            }
        } else {
            if whole.len() + chunk.len() > MAX_RESPONSE_MESSAGE {
                tracing::warn!("cerulion_remoted: rcpd response exceeded the relay bound");
                break true;
            }
            whole.extend_from_slice(&chunk);
        }
    };
    if failed {
        let fb = estop_fallback
            .as_mut()
            .and_then(EstopFallbackGuard::trigger_once);
        if let Some(id) = request_id.filter(|_| !answered) {
            let (code, text) = match fb {
                Some(status) => {
                    resolve_body_fallback(
                        status,
                        "rcpd's answer to this request was cut off",
                        persist.as_ref(),
                    )
                    .await
                }
                None => (UPSTREAM_CODE, "rcpd's answer to this request was cut off"),
            };
            out.error(id, code, text).await;
        }
        return;
    }
    if !sse && !whole.is_empty() {
        if is_initialize {
            record_protocol(&upstream, request_id.as_ref(), &whole);
        }
        if let Some(status) =
            handle_estop_relay_message(&mut estop_fallback, request_id.as_ref(), &whole)
        {
            if let Some(id) = request_id.clone() {
                let (code, text) = resolve_body_fallback(
                    status,
                    "rcpd's answer to this request was cut off",
                    persist.as_ref(),
                )
                .await;
                let _ = out.error(id, code, text).await;
            }
            return;
        }
        answered = answered || answers(request_id.as_ref(), &whole);
        if !send_relayed_message(&out, class, request_id.as_ref(), persist.as_ref(), whole).await {
            if let Some(guard) = estop_fallback.as_mut() {
                let _ = guard.trigger_once();
            }
            return;
        }
    }
    let fb = estop_fallback
        .as_mut()
        .and_then(EstopFallbackGuard::trigger_once);
    if let Some(id) = request_id.filter(|_| !answered) {
        let (code, text) = match fb {
            Some(status) => {
                resolve_body_fallback(
                    status,
                    "rcpd ended its answer without a response",
                    persist.as_ref(),
                )
                .await
            }
            None => (UPSTREAM_CODE, "rcpd ended its answer without a response"),
        };
        out.error(id, code, text).await;
    }
}

fn record_protocol(upstream: &Upstream, initialize_id: Option<&Value>, message: &[u8]) {
    let Some(init_id) = initialize_id else {
        return;
    };
    if let Ok(Value::Object(obj)) = serde_json::from_slice::<Value>(message) {
        if obj.get("id") == Some(init_id) {
            if let Some(v) = protocol_version(&obj) {
                *upstream
                    .protocol
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner) = Some(v);
            }
        }
    }
}

fn protocol_version(obj: &Map<String, Value>) -> Option<String> {
    obj.get("result")?
        .get("protocolVersion")?
        .as_str()
        .filter(|v| !v.is_empty() && v.len() <= 64 && v.bytes().all(|b| b.is_ascii_graphic()))
        .map(str::to_string)
}

/// rcpd's standalone `GET` event stream, relayed as Observe until it ends.
async fn standalone_stream(upstream: Arc<Upstream>, out: Outlet) {
    let Ok(request) = upstream
        .request(Method::GET, "text/event-stream")
        .body(Empty::<Bytes>::new())
    else {
        return;
    };
    let head = async {
        let mut sender = connect::<Empty<Bytes>>(upstream.addr).await?;
        sender
            .send_request(request)
            .await
            .map_err(|e| e.to_string())
    };
    let Ok(Ok(response)) = tokio::time::timeout(upstream.head_timeout, head).await else {
        return;
    };
    if response.status() != StatusCode::OK {
        tracing::debug!(status = %response.status(), "cerulion_remoted: rcpd serves no standalone stream");
        return;
    }
    relay_body(
        response,
        upstream,
        None,
        false,
        RcpClass::Observe,
        out,
        None,
        ESTOP_PERSIST_REPLY_WAIT,
        None,
    )
    .await;
}

async fn delete_session(upstream: &Upstream) {
    let Ok(mut sender) = connect::<Empty<Bytes>>(upstream.addr).await else {
        return;
    };
    if let Ok(request) = upstream
        .request(Method::DELETE, "application/json")
        .body(Empty::<Bytes>::new())
    {
        let _ = sender.send_request(request).await;
    }
}

/// The `reason` of the [`ESTOP_TOOL`] call an ops `engage-estop` sends to
/// rcpd ([the ops e-stop in rcpd](self#the-ops-e-stop-in-rcpd)); rcpd puts it
/// in the e-stop frame the graph receives.
pub const OPS_ESTOP_REASON: &str = "the robot's ops e-stop was engaged (engage-estop)";

/// The `reason` of the [`ESTOP_TOOL`] call sent to rcpd when startup restores
/// a persisted `<data_dir>/estop.latch`.
const OPS_ESTOP_STARTUP_REASON: &str = "persisted e-stop latch restored on startup";

/// Default `reason` of the [`ESTOP_CLEAR_TOOL`] call an ops `clear-estop` sends
/// to rcpd.
const OPS_ESTOP_CLEAR_REASON: &str = "the robot's ops e-stop was cleared (clear-estop)";

/// How long one `clear-estop` sync attempt waits for each response head from
/// rcpd.
const OPS_ESTOP_CLEAR_HEAD_CAP: Duration = Duration::from_secs(2);

/// How long one `clear-estop` sync attempt waits for the `estop_clear` answer.
const OPS_ESTOP_CLEAR_ANSWER: Duration = Duration::from_secs(3);

/// Upper bound on blocking wait inside `RcpdEstop::clear_sync`.
const OPS_ESTOP_CLEAR_WAIT: Duration = Duration::from_secs(6);

/// The MCP protocol version an ops e-stop session offers rcpd.
const OPS_ESTOP_PROTOCOL: &str = "2025-06-18";

/// The JSON-RPC id of an ops e-stop session's `initialize`.
const OPS_ESTOP_INITIALIZE_ID: i64 = 0;

/// The JSON-RPC id of an ops e-stop session's [`ESTOP_TOOL`] call.
const OPS_ESTOP_CALL_ID: i64 = 1;

/// How long an ops e-stop session's answer may take once its response head
/// is in: rcpd answers an `estop` once the graph acknowledges its frame, or
/// after 2 s without that.
const OPS_ESTOP_ANSWER: Duration = Duration::from_secs(10);

/// How long the `DELETE` of an ops e-stop attempt's MCP session may take,
/// after the attempt ends and after a stop; [`RcpdEstop::shut_down`] waits
/// for the task within [`CONNECT_TIMEOUT`], which holds both
/// [`OPS_ESTOP_SHUTDOWN_DRAIN`] and this cleanup bound.
const OPS_ESTOP_DELETE: Duration = Duration::from_secs(2);
/// Maximum time [`RcpdEstop::shut_down`] waits for in-flight clears, in-flight
/// engages, and owed `estop` deliveries to settle before marking `stop = true`
/// and cancelling any remaining delivery. Zero delay when nothing is in flight
/// or owed.
pub(crate) const OPS_ESTOP_SHUTDOWN_DRAIN: Duration = Duration::from_secs(3);
/// Maximum remaining wait an in-flight committed `clear_sync` gets once
/// [`RcpdEstop::shut_down`] starts draining. Capping the clear's remaining wait
/// here guarantees `RestoreOnOvertake` runs while at least
/// `OPS_ESTOP_SHUTDOWN_DRAIN - OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF` (2 s) remain in
/// the drain window for any owed `estop` delivery to reach rcpd before
/// `stop = true` is set.
pub(crate) const OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF: Duration = Duration::from_secs(1);
const _: () =
    assert!(OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF.as_millis() < OPS_ESTOP_SHUTDOWN_DRAIN.as_millis());
const _: () = assert!(
    OPS_ESTOP_SHUTDOWN_DRAIN.as_millis() + OPS_ESTOP_DELETE.as_millis()
        <= CONNECT_TIMEOUT.as_millis()
);

/// How long an ops e-stop waits after its first failed attempt before the
/// next; each later wait doubles, up to [`OPS_ESTOP_RETRY_CAP`].
const OPS_ESTOP_RETRY_FIRST: Duration = Duration::from_millis(100);

/// The longest wait between two attempts of an ops e-stop.
const OPS_ESTOP_RETRY_CAP: Duration = Duration::from_secs(2);

/// Options for [`RcpdEstop::clear_sync_with_wait`].
struct ClearSyncOptions {
    clear_wait: Duration,
    shutdown: Option<Arc<crate::host::ShutdownFlag>>,
    in_flight: InFlightGuard,
}

/// Where and within what bounds an ops e-stop reaches rcpd: one attempt's
/// connection and response heads within `head_timeout`, each answer within
/// `answer_timeout` after its head.
#[derive(Debug, Clone)]
struct EstopTarget {
    addr: SocketAddr,
    token_file: PathBuf,
    head_timeout: Duration,
    answer_timeout: Duration,
}

impl EstopTarget {
    /// One attempt's session state as `caller`, with the token read from the
    /// token file ([`load_token`]) and no session id yet.
    ///
    /// # Errors
    ///
    /// Why the token could not be read, naming the file.
    fn upstream(&self, caller: String) -> Result<Upstream, String> {
        Ok(Upstream {
            addr: self.addr,
            head_timeout: self.head_timeout,
            token: load_token(&self.token_file)?,
            caller,
            session_id: Mutex::new(None),
            protocol: Mutex::new(None),
            lost: Notify::new(),
        })
    }
}

/// Outcome of syncing an authorized `clear-estop` to the local `cerulion-rcpd`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct RcpdClearStatus {
    /// True when `cerulion-rcpd` answered that its latch is open.
    pub(crate) cleared: bool,
    /// Diagnostic reason when `cerulion-rcpd` could not be cleared (for example
    /// unreachable, `limits.estop_clear: operator`, or overtaken by an engage).
    pub(crate) error: Option<String>,
    /// True when a downstream-only retry was aborted before sending
    /// `estop_clear` because host shutdown was requested.
    pub(crate) refused_for_shutdown: bool,
}

/// Who triggered an ops-to-rcpd `estop` delivery.
#[derive(Debug, Clone, PartialEq, Eq)]
enum EstopCaller {
    /// A paired device key (from `engage-estop` or a hex persisted actor).
    DeviceKey([u8; 32]),
    /// A non-key persisted startup actor (for example a corrupt latch file).
    Startup { label: String, header: String },
}

impl EstopCaller {
    fn from_startup_actor(actor: &str) -> Self {
        let hex_candidate = actor
            .strip_prefix("iroh:")
            .and_then(|rest| rest.split('/').next())
            .unwrap_or(actor);
        if let Ok(bytes) = hex::decode(hex_candidate) {
            if let Ok(key) = <[u8; 32]>::try_from(bytes) {
                return Self::DeviceKey(key);
            }
        }
        Self::Startup {
            label: actor.to_string(),
            header: "cerulion-remoted:persisted-latch".to_string(),
        }
    }

    fn label(&self) -> String {
        match self {
            Self::DeviceKey(key) => hex::encode(key),
            Self::Startup { label, .. } => label.clone(),
        }
    }

    fn header(&self, shared: &SharedTrust) -> String {
        match self {
            Self::DeviceKey(key) => caller_identity(key, shared.account_for_key(key)),
            Self::Startup { header, .. } => header.clone(),
        }
    }
}

/// Shared generation fence between [`RcpdEstop`] and its deliveries, updated
/// under `Owing::period`.
#[derive(Default)]
struct GenerationFence {
    /// Non-zero epoch of the daemon's `EstopLease` (`0` disables the header in
    /// standalone unit tests built with `RcpdEstop::new`).
    lease_epoch: u64,
    /// Highest engage generation superseded by an authorized `clear-estop`.
    cleared_through_gen: AtomicU64,
    /// Highest engage generation handed to `RcpdEstop`.
    max_engage_gen: AtomicU64,
}

/// Sends the robot's rcpd an [`ESTOP_TOOL`] call for an ops `engage-estop`
/// and sends it again until rcpd answers that its latch closed
/// ([the ops e-stop in rcpd](self#the-ops-e-stop-in-rcpd)), and sends
/// [`ESTOP_CLEAR_TOOL`] on an authorized `clear-estop`. One engage delivery
/// runs at a time. The daemon builds one from its [`RcpLink`], and its
/// `engage-estop` and `clear-estop` verbs hold it.
pub(crate) struct RcpdEstop {
    owing: Arc<Owing>,
    fence: Arc<GenerationFence>,
    target: EstopTarget,
    shared: SharedTrust,
    runtime: tokio::runtime::Handle,
    /// The wait after a delivery's first failed attempt.
    retry_first: Duration,
    /// The longest wait between two attempts.
    retry_cap: Duration,
    /// TEST SEAM: how long each delivery's mark waits, once it has cleared
    /// `running`, before it writes its line, if it writes one.
    #[cfg(test)]
    mark_line_delay: Duration,
    /// `true` once the daemon stops; a delivery ends when it reads `true` or
    /// this sender is dropped.
    stop: watch::Sender<bool>,
    /// Bumped when an authorized `clear-estop` cancels any pre-clear engage
    /// delivery so stale retries do not re-engage rcpd after the clear.
    cancel_epoch: watch::Sender<u64>,
    /// The latest delivery's id and task, awaited by
    /// [`RcpdEstop::shut_down`]. Its lock is never taken while
    /// `Owing::period` is held.
    task: Mutex<Option<(u64, tokio::task::JoinHandle<()>)>>,
    /// Active `clear_sync` tasks and pre-dispatch `engage-estop` calls that
    /// [`RcpdEstop::shut_down`] drains before marking `stop = true`.
    in_flight: Arc<AtomicUsize>,
    /// Signalled whenever `in_flight` reaches 0 or `Owing::running` clears to
    /// 0 so [`RcpdEstop::shut_down`] wakes as soon as teardown work settles.
    drain_notify: Arc<tokio::sync::Notify>,
    /// Set by [`RcpdEstop::shut_down`] when drain begins so any in-flight
    /// committed `clear_sync` settles by that deadline (running
    /// `RestoreOnOvertake` before the drain expires) instead of outlasting the
    /// drain up to [`OPS_ESTOP_CLEAR_WAIT`].
    drain_clear_cutoff: watch::Sender<Option<tokio::time::Instant>>,
    /// Best-effort `DELETE` tasks spawned when a `clear_sync` is cut off after
    /// rcpd already issued an MCP session ID, awaited within the remaining
    /// teardown budget in [`Self::shut_down_with_bounds`].
    clear_delete_tasks: Mutex<Vec<tokio::task::JoinHandle<()>>>,
    /// Admitted rcp-plane `estop` guards awaiting confirmation on their desk
    /// stream so [`Self::shut_down`] can hand them off to the retrying ops
    /// delivery at shutdown start.
    pending_rcp_estops: Mutex<PendingRcpEstops>,
    /// Test seam notified right after [`Self::shut_down`] publishes
    /// `drain_clear_cutoff` and enters the drain loop.
    #[cfg(any(test, feature = "test-seam"))]
    on_drain_start_for_test: Mutex<Option<tokio::sync::oneshot::Sender<()>>>,
}

#[derive(Default)]
struct PendingRcpEstops {
    draining: bool,
    next_id: u64,
    slots: HashMap<u64, Weak<EstopFallbackSlot>>,
}

/// RAII guard keeping [`RcpdEstop::shut_down`]'s bounded drain waiting while an
/// `engage-estop` dispatch or committed `clear-estop` sync is in flight.
pub(crate) struct InFlightGuard {
    in_flight: Arc<AtomicUsize>,
    drain_notify: Arc<tokio::sync::Notify>,
}

impl Drop for InFlightGuard {
    fn drop(&mut self) {
        if self.in_flight.fetch_sub(1, Ordering::AcqRel) == 1 {
            self.drain_notify.notify_waiters();
        }
    }
}

/// The engages an [`RcpdEstop`] has counted and its running delivery,
/// shared with that delivery.
struct Owing {
    /// Serializes the engage count with the start and the end of a
    /// delivery (`RcpdEstop::send`, `Owing::finish`, `Owing::clear_mark`).
    /// Held for those steps only, never across an `.await`; no log line is
    /// written and no delivery's mark is dropped while it is held, since the
    /// mark's drop takes it.
    period: Mutex<Period>,
    /// One more for each engage, added under `period`; each attempt reads it
    /// without the lock as it begins, and `Owing::finish` and a delivery's
    /// mark read it under the lock.
    engages: AtomicU64,
    /// The running delivery's id, 0 while none runs; set under `period`.
    running: AtomicU64,
    /// Shared with [`RcpdEstop`] so shutdown drain wakes as soon as `running`
    /// returns to 0.
    drain_notify: Arc<tokio::sync::Notify>,
}

/// The engages since rcpd last answered a delivery.
#[derive(Default)]
struct Period {
    /// The caller of the period's first engage, which every attempt of
    /// the period names.
    engager: Option<EstopCaller>,
    /// The reason of the same `estop` whose caller identity `engager` carries
    /// (the `estop` that started the delivery when several share one delivery).
    reason: Option<Cow<'static, str>>,
    /// The id of the last delivery started.
    last_id: u64,
}

impl Owing {
    /// Record rcpd's answer to an attempt of delivery `id` that began when
    /// the engage count read `engages_at_start`, under `period`. On
    /// [`AfterAnswer::Done`] the period ends and `running` is cleared while
    /// it still holds `id`, so the next engage starts a delivery; on
    /// [`AfterAnswer::Again`] nothing changes. It writes no log line:
    /// `Delivery::run` writes the closed-latch line before calling it and,
    /// on `Again`, the resend line after it.
    fn finish(&self, id: u64, engages_at_start: u64) -> AfterAnswer {
        let mut period = self.period.lock().unwrap_or_else(PoisonError::into_inner);
        let decision = after_answer(engages_at_start, self.engages.load(Ordering::Acquire));
        if decision == AfterAnswer::Done {
            period.engager = None;
            period.reason = None;
            let _ = self
                .running
                .compare_exchange(id, 0, Ordering::AcqRel, Ordering::Acquire);
            self.drain_notify.notify_waiters();
        }
        decision
    }

    /// Clear `running` while it holds `id`, under `period`, as the mark of
    /// delivery `id` drops. Returns the engage count read under that lock
    /// when `running` held `id`, and `None` when it did not, as after
    /// [`Owing::finish`] answered [`AfterAnswer::Done`]. An engage `send`
    /// counts before the swap is in that count; one it counts after the swap
    /// finds `running` cleared and starts a delivery. It writes no log line
    /// and leaves the period open.
    fn clear_mark(&self, id: u64) -> Option<u64> {
        let _period = self.period.lock().unwrap_or_else(PoisonError::into_inner);
        let cleared = self
            .running
            .compare_exchange(id, 0, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        if cleared {
            self.drain_notify.notify_waiters();
        }
        cleared.then(|| self.engages.load(Ordering::Acquire))
    }
}

impl std::fmt::Debug for RcpdEstop {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RcpdEstop").finish_non_exhaustive()
    }
}

impl RcpdEstop {
    pub(crate) fn is_owing(&self) -> bool {
        self.owing.running.load(Ordering::Acquire) != 0
    }

    /// A sender to the rcpd of `link`, its attempts bounded by
    /// [`estop_head_bound`] of [`RcpLimits::head_timeout`] and by
    /// [`OPS_ESTOP_ANSWER`], that names each engager's account from `shared`
    /// and runs each delivery on `runtime`.
    #[cfg(test)]
    pub(crate) fn new(
        link: &RcpLink,
        shared: SharedTrust,
        runtime: tokio::runtime::Handle,
    ) -> Self {
        Self::new_with_epoch(link, shared, runtime, 0)
    }

    /// Build [`RcpdEstop`] bound to `lease_epoch` so every `estop` and
    /// `estop_clear` sent to rcpd carries [`ESTOP_GEN_HEADER`].
    pub(crate) fn new_with_epoch(
        link: &RcpLink,
        shared: SharedTrust,
        runtime: tokio::runtime::Handle,
        lease_epoch: u64,
    ) -> Self {
        let drain_notify = Arc::new(tokio::sync::Notify::new());
        Self {
            owing: Arc::new(Owing {
                period: Mutex::new(Period::default()),
                engages: AtomicU64::new(0),
                running: AtomicU64::new(0),
                drain_notify: Arc::clone(&drain_notify),
            }),
            fence: Arc::new(GenerationFence {
                lease_epoch,
                cleared_through_gen: AtomicU64::new(0),
                max_engage_gen: AtomicU64::new(0),
            }),
            target: EstopTarget {
                addr: link.addr,
                token_file: link.token_file.clone(),
                head_timeout: estop_head_bound(link.limits.head_timeout),
                answer_timeout: OPS_ESTOP_ANSWER,
            },
            shared,
            runtime,
            retry_first: OPS_ESTOP_RETRY_FIRST,
            retry_cap: OPS_ESTOP_RETRY_CAP,
            #[cfg(test)]
            mark_line_delay: Duration::ZERO,
            stop: watch::channel(false).0,
            cancel_epoch: watch::channel(0).0,
            task: Mutex::new(None),
            in_flight: Arc::new(AtomicUsize::new(0)),
            drain_notify,
            drain_clear_cutoff: watch::channel(None).0,
            clear_delete_tasks: Mutex::new(Vec::new()),
            pending_rcp_estops: Mutex::new(PendingRcpEstops::default()),
            #[cfg(any(test, feature = "test-seam"))]
            on_drain_start_for_test: Mutex::new(None),
        }
    }

    /// Acquire a guard that keeps [`RcpdEstop::shut_down`]'s bounded drain
    /// waiting until the caller's engage dispatch or clear sync settles.
    pub(crate) fn in_flight_guard(&self) -> InFlightGuard {
        self.in_flight.fetch_add(1, Ordering::AcqRel);
        InFlightGuard {
            in_flight: Arc::clone(&self.in_flight),
            drain_notify: Arc::clone(&self.drain_notify),
        }
    }

    /// Count an engage by the device key `engager` (untagged test path) and
    /// return at once.
    #[cfg(test)]
    pub(crate) fn send(&self, engager: &[u8; 32]) -> bool {
        matches!(
            self.send_caller(
                EstopCaller::DeviceKey(*engager),
                Cow::Borrowed(OPS_ESTOP_REASON),
                None,
            ),
            SendOutcome::Started
        )
    }

    /// Count an engage by `engager` admitted at generation `engage_gen` and
    /// return at once. If an authorized `clear-estop` has already cleared
    /// through `engage_gen`, this stale engage is dropped without starting a
    /// delivery so it can never re-latch rcpd after the clear.
    pub(crate) fn send_for_generation(&self, engager: &[u8; 32], engage_gen: u64) -> bool {
        matches!(
            self.send_caller(
                EstopCaller::DeviceKey(*engager),
                Cow::Borrowed(OPS_ESTOP_REASON),
                Some(engage_gen),
            ),
            SendOutcome::Started
        )
    }

    /// Like [`Self::send_for_generation`], carrying the desk's sanitized
    /// `reason` and returning whether a delivery is pending (started or
    /// already running) or was superseded by a newer `clear-estop`.
    fn send_for_generation_status_with_reason(
        &self,
        engager: &[u8; 32],
        engage_gen: u64,
        reason: Cow<'static, str>,
    ) -> FallbackStatus {
        match self.send_caller(EstopCaller::DeviceKey(*engager), reason, Some(engage_gen)) {
            SendOutcome::Started | SendOutcome::AlreadyRunning => FallbackStatus::Pending,
            SendOutcome::Superseded => FallbackStatus::Superseded,
        }
    }

    /// Sync a persisted startup e-stop latch (admitted at `startup_gen`) to
    /// rcpd so rcpd's own latch closes even after a crash between persisting
    /// `estop.latch` and delivering the previous `estop`.
    pub(crate) fn send_startup(&self, actor: &str, startup_gen: u64) -> bool {
        matches!(
            self.send_caller(
                EstopCaller::from_startup_actor(actor),
                Cow::Borrowed(OPS_ESTOP_STARTUP_REASON),
                Some(startup_gen),
            ),
            SendOutcome::Started
        )
    }

    fn send_caller(
        &self,
        engager: EstopCaller,
        reason: Cow<'static, str>,
        engage_gen: Option<u64>,
    ) -> SendOutcome {
        let span = tracing::Span::current();
        let mut period = self
            .owing
            .period
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        if let Some(generation) = engage_gen {
            if generation <= self.fence.cleared_through_gen.load(Ordering::Acquire) {
                drop(period);
                tracing::info!(
                    by = %engager.label(),
                    engage_gen = generation,
                    "cerulion_remoted: ignoring stale engage-estop delivery already superseded by clear-estop"
                );
                return SendOutcome::Superseded;
            }
            self.fence
                .max_engage_gen
                .fetch_max(generation, Ordering::AcqRel);
        }
        let first = period
            .engager
            .get_or_insert_with(|| engager.clone())
            .clone();
        let first_reason = period.reason.get_or_insert_with(|| reason.clone()).clone();
        self.owing.engages.fetch_add(1, Ordering::AcqRel);
        if self.owing.running.load(Ordering::Acquire) != 0 {
            drop(period);
            tracing::info!(
                by = %engager.label(),
                "cerulion_remoted: an estop to rcpd is already on its way; it covers this \
                 engage-estop"
            );
            return SendOutcome::AlreadyRunning;
        }
        period.last_id += 1;
        let id = period.last_id;
        let start_cancel_epoch = *self.cancel_epoch.borrow();
        self.owing.running.store(id, Ordering::Release);
        drop(period);
        let delivery = Delivery {
            guard: Running {
                owing: self.owing.clone(),
                id,
                by: first.label(),
                attempts: 0,
                answered_at_start: None,
                #[cfg(test)]
                line_delay: self.mark_line_delay,
            },
            fence: self.fence.clone(),
            target: self.target.clone(),
            shared: self.shared.clone(),
            engager: first,
            reason: first_reason,
            retry_first: self.retry_first,
            retry_cap: self.retry_cap,
            stop: self.stop.subscribe(),
            draining: self.drain_clear_cutoff.subscribe(),
            cancel_epoch: self.cancel_epoch.subscribe(),
            start_cancel_epoch,
        };
        let task = self.runtime.spawn(delivery.run().instrument(span));
        let mut latest = self.task.lock().unwrap_or_else(PoisonError::into_inner);
        if latest.as_ref().is_none_or(|(stored, _)| *stored < id) {
            *latest = Some((id, task));
        }
        SendOutcome::Started
    }

    /// Cancel any pre-clear `estop` delivery (and fence out older not-yet-
    /// registered engages up through `seen_seq`) and send a single bounded
    /// [`ESTOP_CLEAR_TOOL`] call tagged with [`ESTOP_GEN_HEADER`] to rcpd.
    ///
    /// Timeout enforcement and post-settlement restoration run INSIDE the
    /// spawned task so a timed-out clear never continues detached in the
    /// background, and rcpd enforces `(epoch, seen_seq)` atomically inside its
    /// latch lock so a stale clear can never open a newer e-stop.
    ///
    /// Reuses an [`InFlightGuard`] already acquired before local commit so
    /// [`Self::shut_down`] never observes an idle gap between local commit and
    /// `clear_sync` entry.
    pub(crate) fn clear_sync_with_guard(
        self: &Arc<Self>,
        clearer: &[u8; 32],
        reason: &str,
        seen_seq: u64,
        lease: &EstopLease,
        in_flight: InFlightGuard,
    ) -> RcpdClearStatus {
        self.clear_sync_with_wait(
            clearer,
            reason,
            seen_seq,
            lease,
            ClearSyncOptions {
                clear_wait: OPS_ESTOP_CLEAR_WAIT,
                shutdown: None,
                in_flight,
            },
        )
    }

    /// [`Self::clear_sync_with_guard`] for a downstream-only retry (when
    /// nothing local was committed): observes `shutdown` before cancelling
    /// pre-clear deliveries and again immediately before sending `tools/call`
    /// `estop_clear` after MCP session initialization.
    pub(crate) fn clear_sync_for_retry_with_guard(
        self: &Arc<Self>,
        clearer: &[u8; 32],
        reason: &str,
        seen_seq: u64,
        lease: &EstopLease,
        shutdown: Option<Arc<crate::host::ShutdownFlag>>,
        in_flight: InFlightGuard,
    ) -> RcpdClearStatus {
        self.clear_sync_with_wait(
            clearer,
            reason,
            seen_seq,
            lease,
            ClearSyncOptions {
                clear_wait: OPS_ESTOP_CLEAR_WAIT,
                shutdown,
                in_flight,
            },
        )
    }

    fn clear_sync_with_wait(
        self: &Arc<Self>,
        clearer: &[u8; 32],
        reason: &str,
        seen_seq: u64,
        lease: &EstopLease,
        options: ClearSyncOptions,
    ) -> RcpdClearStatus {
        let ClearSyncOptions {
            clear_wait,
            shutdown,
            in_flight,
        } = options;
        if crate::act_verbs::is_shutting_down(shutdown.as_deref()) {
            return RcpdClearStatus {
                cleared: false,
                error: Some("the host is shutting down; refusing clear-estop".to_string()),
                refused_for_shutdown: true,
            };
        }
        {
            let mut period = self
                .owing
                .period
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if lease.engage_seq() != seen_seq || lease.holds() {
                return RcpdClearStatus {
                    cleared: false,
                    error: Some("overtaken by a concurrent e-stop".to_string()),
                    refused_for_shutdown: false,
                };
            }
            if crate::act_verbs::is_shutting_down(shutdown.as_deref()) {
                return RcpdClearStatus {
                    cleared: false,
                    error: Some("the host is shutting down; refusing clear-estop".to_string()),
                    refused_for_shutdown: true,
                };
            }
            // Fence out any older engage (even one that has not yet called
            // `send_for_generation`) and cancel any running pre-clear delivery.
            self.fence
                .cleared_through_gen
                .fetch_max(seen_seq, Ordering::AcqRel);
            period.engager = None;
            period.reason = None;
            self.owing.running.store(0, Ordering::Release);
            self.cancel_epoch
                .send_modify(|epoch| *epoch = epoch.saturating_add(1));
        }

        let caller = caller_identity(clearer, self.shared.account_for_key(clearer));
        let target = EstopTarget {
            addr: self.target.addr,
            token_file: self.target.token_file.clone(),
            head_timeout: self.target.head_timeout.min(OPS_ESTOP_CLEAR_HEAD_CAP),
            answer_timeout: OPS_ESTOP_CLEAR_ANSWER,
        };
        let clear_reason = if reason.trim().is_empty() {
            OPS_ESTOP_CLEAR_REASON.to_string()
        } else {
            reason.trim().to_string()
        };
        let estop_gen_header = (self.fence.lease_epoch != 0)
            .then(|| format_estop_gen(self.fence.lease_epoch, seen_seq));
        let lease_for_task = lease.clone();
        let rcpd_for_task = Arc::clone(self);
        let rcpd_for_delete = Arc::clone(self);
        let shutdown_for_task = shutdown.clone();
        let mut cutoff_rx = self.drain_clear_cutoff.subscribe();
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        self.runtime.spawn(async move {
            // Declared before `_restore` so Rust drops `_restore` FIRST (which
            // calls `send_startup` on any overtake and marks `owing.running`)
            // and only then decrements `in_flight` and wakes shutdown drain.
            let _in_flight = in_flight;
            // Ensure that however this clear task settles (success, error,
            // timeout, or cancellation/panic), if a newer engage landed on
            // `lease`, rcpd is re-engaged before responsibility ends.
            struct RestoreOnOvertake {
                rcpd: Arc<RcpdEstop>,
                lease: EstopLease,
                seen_seq: u64,
            }
            impl Drop for RestoreOnOvertake {
                fn drop(&mut self) {
                    if self.lease.engage_seq() != self.seen_seq || self.lease.holds() {
                        let seq = self.lease.engage_seq();
                        let actor = self
                            .lease
                            .latched_actor()
                            .unwrap_or_else(|| "concurrent-estop".to_string());
                        self.rcpd.send_startup(&actor, seq);
                    }
                }
            }
            let _restore = RestoreOnOvertake {
                rcpd: rcpd_for_task,
                lease: lease_for_task.clone(),
                seen_seq,
            };

            let drain_cutoff_fut = async {
                loop {
                    let deadline = *cutoff_rx.borrow_and_update();
                    if let Some(deadline) = deadline {
                        tokio::time::sleep_until(deadline).await;
                        return;
                    }
                    if cutoff_rx.changed().await.is_err() {
                        std::future::pending::<()>().await;
                    }
                }
            };

            // Keep `upstream` outside the timed `clear_fut` so cutting off the
            // clear on shutdown (or on `clear_wait`) does not drop the issued
            // MCP session ID before we can `DELETE` it.
            let (outcome, upstream_to_delete, was_cut_off) = match target.upstream(caller) {
                Err(reason) => (Err(EstopClearSessionErr::Other(reason)), None, false),
                Ok(upstream) => {
                    let clear_fut = estop_clear_session(
                        &upstream,
                        &clear_reason,
                        target.answer_timeout,
                        &lease_for_task,
                        seen_seq,
                        estop_gen_header.as_deref(),
                        shutdown_for_task.as_deref(),
                    );
                    let (outcome, was_cut_off) = tokio::select! {
                        biased;
                        res = tokio::time::timeout(clear_wait, clear_fut) => match res {
                            Ok(outcome) => (outcome, false),
                            Err(_) => (
                                Err(EstopClearSessionErr::Other(format!(
                                    "rcpd clear-estop sync timed out after {}ms",
                                    clear_wait.as_millis()
                                ))),
                                false,
                            ),
                        },
                        () = drain_cutoff_fut => (
                            Err(EstopClearSessionErr::Other(format!(
                                "rcpd clear-estop sync cut off during daemon shutdown drain after {}ms",
                                OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF.as_millis()
                            ))),
                            true,
                        ),
                    };
                    (outcome, Some(upstream), was_cut_off)
                }
            };

            // Restore on overtake PROMPTLY at cutoff (before any session DELETE)
            // so the owed `estop` delivery starts immediately.
            drop(_restore);

            if let Some(upstream) = upstream_to_delete {
                if upstream.session_id().is_some() {
                    if was_cut_off {
                        // Spawn the session DELETE and register its handle
                        // BEFORE dropping `_in_flight` so `shut_down` awaits
                        // it within the remaining teardown budget without
                        // delaying the overtake restoration or drain wakeup.
                        let handle = rcpd_for_delete.runtime.spawn(async move {
                            let _ =
                                tokio::time::timeout(OPS_ESTOP_DELETE, delete_session(&upstream))
                                    .await;
                        });
                        let mut tasks = rcpd_for_delete
                            .clear_delete_tasks
                            .lock()
                            .unwrap_or_else(PoisonError::into_inner);
                        tasks.retain(|h| !h.is_finished());
                        tasks.push(handle);
                    } else {
                        let _ =
                            tokio::time::timeout(OPS_ESTOP_DELETE, delete_session(&upstream)).await;
                    }
                }
            }

            drop(_in_flight);
            let _ = tx.send(outcome);
        });

        // Wait slightly longer than the task's internal timeout so the task
        // settles and runs its restoration guard before we reply.
        let result = match rx.recv_timeout(clear_wait + Duration::from_secs(1)) {
            Ok(outcome) => outcome,
            Err(_) => Err(EstopClearSessionErr::Other(format!(
                "rcpd clear-estop sync timed out after {}ms",
                clear_wait.as_millis()
            ))),
        };

        if lease.engage_seq() != seen_seq || lease.holds() {
            let seq = lease.engage_seq();
            let actor = lease
                .latched_actor()
                .unwrap_or_else(|| "concurrent-estop".to_string());
            self.send_startup(&actor, seq);
            return RcpdClearStatus {
                cleared: false,
                error: Some("overtaken by a concurrent e-stop".to_string()),
                refused_for_shutdown: false,
            };
        }

        match result {
            Ok(()) => {
                tracing::info!(
                    by = %hex::encode(clearer),
                    "cerulion_remoted: rcpd e-stop latch cleared by clear-estop"
                );
                RcpdClearStatus {
                    cleared: true,
                    error: None,
                    refused_for_shutdown: false,
                }
            }
            Err(EstopClearSessionErr::ShuttingDown) => RcpdClearStatus {
                cleared: false,
                error: Some("the host is shutting down; refusing clear-estop".to_string()),
                refused_for_shutdown: true,
            },
            Err(EstopClearSessionErr::Other(err)) => {
                tracing::warn!(
                    by = %hex::encode(clearer),
                    error = %err,
                    "cerulion_remoted: ops e-stop cleared, but syncing estop_clear to rcpd did not complete"
                );
                RcpdClearStatus {
                    cleared: false,
                    error: Some(err),
                    refused_for_shutdown: false,
                }
            }
        }
    }

    /// Whether [`RcpdEstop::shut_down`] has marked the daemon stopping.
    #[cfg(feature = "test-seam")]
    pub(crate) fn is_stopping(&self) -> bool {
        *self.stop.borrow()
    }

    /// Notify `tx` once [`Self::shut_down`] has published `drain_clear_cutoff`
    /// and entered its drain loop.
    #[cfg(any(test, feature = "test-seam"))]
    pub(crate) fn set_on_drain_start_for_test(&self, tx: tokio::sync::oneshot::Sender<()>) {
        *self
            .on_drain_start_for_test
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some(tx);
    }

    /// Drain any in-flight `clear-estop` syncs, in-flight `engage-estop`
    /// dispatches, and owed `estop` deliveries within
    /// [`OPS_ESTOP_SHUTDOWN_DRAIN`] (3 s), capping any in-flight committed
    /// `clear_sync`'s remaining wait to [`OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF`]
    /// (1 s) so its `RestoreOnOvertake` runs with at least 2 s remaining in the
    /// drain for an owed `estop` delivery to reach rcpd before `stop = true` is
    /// set. Transient delivery failures (including error answers from rcpd)
    /// keep retrying while drain time remains; only a clearly absent rcpd
    /// (failed token check or refused TCP connection) stops retrying early
    /// during drain. Then marks the daemon stopping and waits for any remaining
    /// delivery task within the rest of [`CONNECT_TIMEOUT`] (5 s total, keeping
    /// at least [`OPS_ESTOP_DELETE`], 2 s, so a cancelled attempt can `DELETE`
    /// its MCP session). When nothing is in flight or owed, this returns
    /// immediately with zero delay. A delivery that rcpd had not answered when
    /// cancelled logs at error.
    pub(crate) async fn shut_down(&self) {
        self.shut_down_with_bounds(
            OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF,
            OPS_ESTOP_SHUTDOWN_DRAIN,
            CONNECT_TIMEOUT,
        )
        .await;
    }

    async fn shut_down_with_bounds(
        &self,
        clear_cutoff: Duration,
        drain_bound: Duration,
        total_bound: Duration,
    ) {
        let now = tokio::time::Instant::now();
        let total_deadline = now + total_bound;
        let drain_deadline = now + drain_bound.min(total_bound);
        let cutoff_deadline = now + clear_cutoff.min(drain_bound).min(total_bound);
        self.drain_clear_cutoff.send_replace(Some(cutoff_deadline));
        // Hand off any admitted rcp-plane `estop` still waiting for
        // confirmation on its desk stream so shutdown delivers it within the
        // drain bound even if the detached connection task outlives drain.
        let pending_slots: Vec<Weak<EstopFallbackSlot>> = {
            let mut pending = self
                .pending_rcp_estops
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            pending.draining = true;
            pending.slots.drain().map(|(_, slot)| slot).collect()
        };
        for weak in pending_slots {
            if let Some(slot) = weak.upgrade() {
                let _ = slot.trigger_once();
            }
        }
        #[cfg(any(test, feature = "test-seam"))]
        if let Some(tx) = self
            .on_drain_start_for_test
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take()
        {
            let _ = tx.send(());
        }

        loop {
            let notified = self.drain_notify.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();
            if self.in_flight.load(Ordering::Acquire) == 0 && !self.is_owing() {
                break;
            }
            if tokio::time::timeout_at(drain_deadline, notified)
                .await
                .is_err()
            {
                break;
            }
        }

        self.stop.send_replace(true);
        let task = self
            .task
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        if let Some((_, task)) = task {
            let remaining = total_deadline.saturating_duration_since(tokio::time::Instant::now());
            if !remaining.is_zero() {
                let _ = tokio::time::timeout(remaining, task).await;
            }
        }
        let delete_tasks = std::mem::take(
            &mut *self
                .clear_delete_tasks
                .lock()
                .unwrap_or_else(PoisonError::into_inner),
        );
        for delete_task in delete_tasks {
            let remaining = total_deadline.saturating_duration_since(tokio::time::Instant::now());
            if remaining.is_zero() {
                delete_task.abort();
                continue;
            }
            let _ = tokio::time::timeout(remaining, delete_task).await;
        }
    }
}

/// A delivery's mark in `Owing::running`. Its drop clears `running` while
/// `running` still holds its id ([`Owing::clear_mark`]) and then, with
/// `period` released, logs at error after a stop, a panic or a dropped
/// runtime: with `answered_at_start` unset, that the delivery ended before
/// rcpd answered; with it set (an end in the session `DELETE` of the
/// attempt rcpd answered, on a panic or a dropped runtime) and an engage
/// counted since that attempt began, that the `estop` owed to that engage
/// was not sent. An end in that `DELETE` with no engage since logs nothing.
/// A delivery whose [`Owing::finish`] answers [`AfterAnswer::Done`] is
/// cleared by `finish` instead.
struct Running {
    owing: Arc<Owing>,
    id: u64,
    /// The engager's device key, hex.
    by: String,
    attempts: u64,
    /// The engage count the attempt rcpd answered with its latch closed
    /// began with, set as its estop call returns, before the session
    /// `DELETE`; `None` until then and again once the delivery sends once
    /// more.
    answered_at_start: Option<u64>,
    /// TEST SEAM: how long the drop waits, once it has cleared `running`,
    /// before it writes its line, if it writes one.
    #[cfg(test)]
    line_delay: Duration,
}

impl Drop for Running {
    fn drop(&mut self) {
        let Some(engages) = self.owing.clear_mark(self.id) else {
            return;
        };
        #[cfg(test)]
        std::thread::sleep(self.line_delay);
        match self
            .answered_at_start
            .map(|at_start| after_answer(at_start, engages))
        {
            None => tracing::error!(
                by = %self.by,
                attempts = self.attempts,
                "cerulion_remoted: the estop an ops engage-estop sent to rcpd ended before rcpd \
                 answered; rcpd's own latch may be open, and the next engage-estop sends it again"
            ),
            Some(AfterAnswer::Again) => tracing::error!(
                by = %self.by,
                attempts = self.attempts,
                "cerulion_remoted: the estop an ops engage-estop sent to rcpd ended after rcpd's \
                 latch closed, without the estop owed to a later engage-estop; rcpd's own latch \
                 may be open again, and the next engage-estop sends it"
            ),
            Some(AfterAnswer::Done) => {}
        }
    }
}

/// Internal outcome of [`RcpdEstop::send_caller`].
enum SendOutcome {
    Started,
    AlreadyRunning,
    Superseded,
}

/// One ops e-stop on its way to rcpd: attempts until rcpd answers one that
/// began after the period's last engage, or until cancelled by a daemon stop
/// or an authorized `clear-estop`.
struct Delivery {
    guard: Running,
    fence: Arc<GenerationFence>,
    target: EstopTarget,
    shared: SharedTrust,
    engager: EstopCaller,
    reason: Cow<'static, str>,
    retry_first: Duration,
    retry_cap: Duration,
    stop: watch::Receiver<bool>,
    draining: watch::Receiver<Option<tokio::time::Instant>>,
    cancel_epoch: watch::Receiver<u64>,
    start_cancel_epoch: u64,
}

impl Delivery {
    async fn run(mut self) {
        let mut failures = FailureRegimeLatch::new();
        let mut retry_in = self.retry_first;
        loop {
            let engages_at_start = self.guard.owing.engages.load(Ordering::Acquire);
            let current_gen = self.fence.max_engage_gen.load(Ordering::Acquire);
            if current_gen > 0
                && current_gen <= self.fence.cleared_through_gen.load(Ordering::Acquire)
            {
                let _ = self.guard.owing.finish(self.guard.id, engages_at_start);
                return;
            }
            let estop_gen_header = (self.fence.lease_epoch != 0 && current_gen > 0)
                .then(|| format_estop_gen(self.fence.lease_epoch, current_gen));
            self.guard.attempts += 1;
            let caller = self.engager.header(&self.shared);
            let outcome = match self.target.upstream(caller.clone()) {
                Err(reason) => Some(Err(EstopAttemptError::Absent(reason))),
                Ok(upstream) => {
                    let outcome = tokio::select! {
                        biased;
                        outcome = estop_session(
                            &upstream,
                            &self.reason,
                            self.target.answer_timeout,
                            estop_gen_header.as_deref(),
                        ) => {
                            Some(outcome)
                        }
                        () = stopping_or_cancelled(&mut self.stop, &mut self.cancel_epoch, self.start_cancel_epoch) => None,
                    };
                    if matches!(outcome, Some(Ok(_))) {
                        self.guard.answered_at_start = Some(engages_at_start);
                    }
                    if upstream.session_id().is_some() {
                        let _ =
                            tokio::time::timeout(OPS_ESTOP_DELETE, delete_session(&upstream)).await;
                    }
                    outcome
                }
            };
            let Some(outcome) = outcome else {
                return;
            };
            let err = match outcome {
                Ok(EstopAttemptOutcome::Engaged { graph_acknowledged }) => {
                    let _ = failures.on_success();
                    tracing::warn!(
                        by = %self.guard.by,
                        caller = %caller,
                        attempts = self.guard.attempts,
                        failed_attempts = failures.total_failures(),
                        graph_acknowledged,
                        "cerulion_remoted: rcpd's e-stop latch closed by an ops engage-estop"
                    );
                    match self.guard.owing.finish(self.guard.id, engages_at_start) {
                        AfterAnswer::Done => return,
                        AfterAnswer::Again => {
                            tracing::debug!(
                                by = %self.guard.by,
                                attempts = self.guard.attempts,
                                "cerulion_remoted: an engage-estop arrived during the answered \
                                 attempt; sending the estop to rcpd once more"
                            );
                            self.guard.answered_at_start = None;
                            retry_in = self.retry_first;
                            continue;
                        }
                    }
                }
                Ok(EstopAttemptOutcome::Superseded) => {
                    match self.guard.owing.finish(self.guard.id, engages_at_start) {
                        AfterAnswer::Done => return,
                        AfterAnswer::Again => {
                            self.guard.answered_at_start = None;
                            retry_in = self.retry_first;
                            continue;
                        }
                    }
                }
                Err(err) => err,
            };
            let absent = err.is_absent();
            log_failure(&mut failures, &self.guard, &caller, err.reason());
            // During shutdown drain, stop retrying early only when rcpd is
            // clearly absent (failed token check or refused TCP connection).
            // Transient failures (including error answers from rcpd) keep
            // retrying within the remaining drain window.
            if absent && self.draining.borrow().is_some() {
                return;
            }
            if absent {
                tokio::select! {
                    () = tokio::time::sleep(retry_in) => {}
                    () = wait_draining(&mut self.draining) => return,
                    () = stopping_or_cancelled(&mut self.stop, &mut self.cancel_epoch, self.start_cancel_epoch) => return,
                }
            } else {
                tokio::select! {
                    () = tokio::time::sleep(retry_in) => {}
                    () = stopping_or_cancelled(&mut self.stop, &mut self.cancel_epoch, self.start_cancel_epoch) => return,
                }
            }
            retry_in = retry_in.saturating_mul(2).min(self.retry_cap);
        }
    }
}

/// Resolves once shutdown drain has started (`Some(_)`). Never resolves if the
/// sender is dropped; [`stopping_or_cancelled`] handles that case.
async fn wait_draining(draining: &mut watch::Receiver<Option<tokio::time::Instant>>) {
    if draining.wait_for(Option::is_some).await.is_err() {
        std::future::pending::<()>().await;
    }
}

/// Log a failed attempt of the delivery `guard` marks through the
/// delivery's `failures` latch: its first failure, and each failure that
/// takes the count across a power of ten, at warn with `reason`; each other
/// failure at debug with `suppressed`.
fn log_failure(failures: &mut FailureRegimeLatch, guard: &Running, caller: &str, reason: &str) {
    const MSG: &str = "cerulion_remoted: the estop an ops engage-estop sent to rcpd failed; the \
                       ops e-stop stays engaged and the estop is sent again until rcpd answers";
    match failures.on_failure() {
        RegimeDecision::Loud => tracing::warn!(
            by = %guard.by,
            caller = %caller,
            attempts = guard.attempts,
            %reason,
            "{MSG}"
        ),
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            by = %guard.by,
            caller = %caller,
            attempts = guard.attempts,
            total_failures = total,
            suppressed,
            %reason,
            "{MSG}"
        ),
        RegimeDecision::Suppressed { suppressed } => tracing::debug!(
            by = %guard.by,
            attempts = guard.attempts,
            suppressed,
            %reason,
            "{MSG}"
        ),
    }
}

/// Resolves once `stop` reads `true`, `cancel_epoch` advances past
/// `start_epoch`, or either sender is dropped.
async fn stopping_or_cancelled(
    stop: &mut watch::Receiver<bool>,
    cancel_epoch: &mut watch::Receiver<u64>,
    start_epoch: u64,
) {
    tokio::select! {
        _ = stop.wait_for(|stopping| *stopping) => {}
        _ = cancel_epoch.wait_for(|epoch| *epoch > start_epoch) => {}
    }
}

/// The three messages of an ops e-stop attempt on `upstream`, each answer
/// within `answer_timeout` after its head. Returns whether the graph
/// acknowledged the e-stop frame.
///
/// # Errors
///
/// Why the `estop` got no answer from rcpd, or rcpd's error answer, its text
/// passed through `sanitize_peer_text`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EstopAttemptOutcome {
    Engaged { graph_acknowledged: bool },
    Superseded,
}

enum EstopAttemptError {
    /// rcpd is clearly absent (token check failed or TCP connect refused).
    Absent(String),
    /// A transient failure (rcpd error answer, HTTP error, timeout, reset,
    /// lost session) that should keep retrying while drain time remains.
    Transient(String),
}

impl EstopAttemptError {
    fn is_absent(&self) -> bool {
        matches!(self, Self::Absent(_))
    }

    fn reason(&self) -> &str {
        match self {
            Self::Absent(msg) | Self::Transient(msg) => msg,
        }
    }
}

async fn estop_session(
    upstream: &Upstream,
    reason: &str,
    answer_timeout: Duration,
    estop_gen: Option<&str>,
) -> Result<EstopAttemptOutcome, EstopAttemptError> {
    let initialize = json!({
        "jsonrpc": "2.0",
        "id": OPS_ESTOP_INITIALIZE_ID,
        "method": "initialize",
        "params": {
            "protocolVersion": OPS_ESTOP_PROTOCOL,
            "capabilities": {},
            "clientInfo": { "name": "cerulion-remoted", "version": env!("CARGO_PKG_VERSION") },
        },
    });
    let answer = ops_estop_post(upstream, &initialize, answer_timeout, None)
        .await?
        .ok_or_else(|| {
            EstopAttemptError::Transient("rcpd answered initialize with no body".to_string())
        })?;
    rpc_result(&answer, "initialize").map_err(EstopAttemptError::Transient)?;
    record_protocol(upstream, initialize.get("id"), &answer);
    let initialized = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
    ops_estop_post(upstream, &initialized, answer_timeout, None).await?;
    let call = json!({
        "jsonrpc": "2.0",
        "id": OPS_ESTOP_CALL_ID,
        "method": "tools/call",
        "params": { "name": ESTOP_TOOL, "arguments": { "reason": reason } },
    });
    let answer = ops_estop_post(upstream, &call, answer_timeout, estop_gen)
        .await?
        .ok_or_else(|| {
            EstopAttemptError::Transient("rcpd answered the estop call with no body".to_string())
        })?;
    let result = rpc_result(&answer, ESTOP_TOOL).map_err(EstopAttemptError::Transient)?;
    estop_attempt_outcome(&result).map_err(EstopAttemptError::Transient)
}

enum EstopClearSessionErr {
    ShuttingDown,
    Other(String),
}

/// Send one `estop_clear` MCP tool call on `upstream` for an authorized
/// `clear-estop`, checking that no concurrent engage arrived on `lease` before
/// sending the tool call and attaching [`ESTOP_GEN_HEADER`] so rcpd enforces
/// generation ordering inside its latch lock. When `shutdown` is `Some`
/// (downstream-only retry), also aborts before sending `estop_clear` if host
/// shutdown was requested during session initialization.
async fn estop_clear_session(
    upstream: &Upstream,
    reason: &str,
    answer_timeout: Duration,
    lease: &EstopLease,
    seen_seq: u64,
    estop_gen: Option<&str>,
    shutdown: Option<&crate::host::ShutdownFlag>,
) -> Result<(), EstopClearSessionErr> {
    let initialize = json!({
        "jsonrpc": "2.0",
        "id": OPS_ESTOP_INITIALIZE_ID,
        "method": "initialize",
        "params": {
            "protocolVersion": OPS_ESTOP_PROTOCOL,
            "capabilities": {},
            "clientInfo": { "name": "cerulion-remoted", "version": env!("CARGO_PKG_VERSION") },
        },
    });
    let answer = ops_estop_post_with_shutdown(
        upstream,
        &initialize,
        answer_timeout,
        None,
        shutdown,
        Some((lease, seen_seq)),
    )
    .await
    .map_err(EstopClearSessionErr::from)?
    .ok_or_else(|| {
        EstopClearSessionErr::Other("rcpd answered initialize with no body".to_string())
    })?;
    rpc_result(&answer, "initialize").map_err(EstopClearSessionErr::Other)?;
    record_protocol(upstream, initialize.get("id"), &answer);
    let initialized = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
    ops_estop_post_with_shutdown(
        upstream,
        &initialized,
        answer_timeout,
        None,
        shutdown,
        Some((lease, seen_seq)),
    )
    .await
    .map_err(EstopClearSessionErr::from)?;
    if lease.engage_seq() != seen_seq || lease.holds() {
        return Err(EstopClearSessionErr::Other(
            "overtaken by a concurrent e-stop".to_string(),
        ));
    }
    if crate::act_verbs::is_shutting_down(shutdown) {
        return Err(EstopClearSessionErr::ShuttingDown);
    }
    let call = json!({
        "jsonrpc": "2.0",
        "id": OPS_ESTOP_CALL_ID,
        "method": "tools/call",
        "params": { "name": ESTOP_CLEAR_TOOL, "arguments": { "reason": reason } },
    });
    let answer = ops_estop_post_with_shutdown(
        upstream,
        &call,
        answer_timeout,
        estop_gen,
        shutdown,
        Some((lease, seen_seq)),
    )
    .await
    .map_err(EstopClearSessionErr::from)?
    .ok_or_else(|| {
        EstopClearSessionErr::Other("rcpd answered the estop_clear call with no body".to_string())
    })?;
    estop_clear_outcome(
        &rpc_result(&answer, ESTOP_CLEAR_TOOL).map_err(EstopClearSessionErr::Other)?,
    )
    .map_err(EstopClearSessionErr::Other)
}

/// Validate rcpd's `estop_clear` tool result: succeeds when `isError` is not
/// `true` and the JSON payload reports `"estopped": false`.
fn estop_clear_outcome(result: &Value) -> Result<(), String> {
    let text = result
        .pointer("/content/0/text")
        .and_then(Value::as_str)
        .unwrap_or("");
    if result.get("isError") == Some(&Value::Bool(true)) {
        return Err(format!(
            "rcpd's estop_clear answered an error: {}",
            cerulion_wireclient::epoch::sanitize_peer_text(text)
        ));
    }
    let body = serde_json::from_str::<Value>(text).unwrap_or(Value::Null);
    if body.get("estopped") != Some(&Value::Bool(false)) {
        return Err(format!(
            "rcpd's estop_clear answer does not say estopped=false: {}",
            cerulion_wireclient::epoch::sanitize_peer_text(text)
        ));
    }
    Ok(())
}

/// Whether the graph acknowledged the e-stop, from the result of rcpd's
/// [`ESTOP_TOOL`] call, whose text block must say `"estopped": true`.
///
/// # Errors
///
/// A result with `isError: true`, or one whose text block does not say
/// `"estopped": true`, its text passed through `sanitize_peer_text`.
fn estop_attempt_outcome(result: &Value) -> Result<EstopAttemptOutcome, String> {
    let text = result
        .pointer("/content/0/text")
        .and_then(Value::as_str)
        .unwrap_or("");
    if result.get("isError") == Some(&Value::Bool(true)) {
        let body = serde_json::from_str::<Value>(text).unwrap_or(Value::Null);
        if body.pointer("/error/code").and_then(Value::as_str) == Some("estop_superseded") {
            return Ok(EstopAttemptOutcome::Superseded);
        }
    }
    estop_outcome(result)
        .map(|graph_acknowledged| EstopAttemptOutcome::Engaged { graph_acknowledged })
}

fn estop_outcome(result: &Value) -> Result<bool, String> {
    let text = result
        .pointer("/content/0/text")
        .and_then(Value::as_str)
        .unwrap_or("");
    if result.get("isError") == Some(&Value::Bool(true)) {
        return Err(format!(
            "rcpd's estop answered an error: {}",
            cerulion_wireclient::epoch::sanitize_peer_text(text)
        ));
    }
    let body = serde_json::from_str::<Value>(text).unwrap_or(Value::Null);
    if body.get("estopped") != Some(&Value::Bool(true)) {
        return Err(format!(
            "rcpd's estop answer does not say estopped: {}",
            cerulion_wireclient::epoch::sanitize_peer_text(text)
        ));
    }
    Ok(body.get("graph_acknowledged") == Some(&Value::Bool(true)))
}

/// The `result` of the JSON-RPC answer `answer` to `method`.
///
/// # Errors
///
/// An error answer, its message passed through `sanitize_peer_text`, or an
/// answer with no `result`.
fn rpc_result(answer: &[u8], method: &str) -> Result<Value, String> {
    let value: Value = serde_json::from_slice(answer)
        .map_err(|e| format!("rcpd's answer to {method} is not JSON: {e}"))?;
    if let Some(error) = value.get("error") {
        let code = error.get("code").and_then(Value::as_i64).unwrap_or(0);
        let message = error.get("message").and_then(Value::as_str).unwrap_or("");
        return Err(format!(
            "rcpd answered {method} with error {code}: {}",
            cerulion_wireclient::epoch::sanitize_peer_text(message)
        ));
    }
    value
        .get("result")
        .cloned()
        .ok_or_else(|| format!("rcpd's answer to {method} has no result"))
}

#[derive(Debug)]
enum OpsEstopPostErr {
    ShuttingDown,
    ConnectionRefused(String),
    Other(String),
}

impl From<OpsEstopPostErr> for EstopClearSessionErr {
    fn from(err: OpsEstopPostErr) -> Self {
        match err {
            OpsEstopPostErr::ShuttingDown => Self::ShuttingDown,
            OpsEstopPostErr::ConnectionRefused(msg) | OpsEstopPostErr::Other(msg) => {
                Self::Other(msg)
            }
        }
    }
}

/// POST `message` on a fresh connection to rcpd, recording the session id an
/// `initialize` is answered with. The connection and the response head are
/// bounded by the attempt's head timeout, [`estop_head_bound`] of
/// [`RcpLimits::head_timeout`] (at least 1 s), and the body by
/// `answer_timeout`. Returns the JSON-RPC message answering a request, or
/// `None` for a notification rcpd accepted.
///
/// # Errors
///
/// A refused TCP connect (`Absent`) or any other HTTP/protocol/timeout failure
/// (`Transient`).
async fn ops_estop_post(
    upstream: &Upstream,
    message: &Value,
    answer_timeout: Duration,
    estop_gen: Option<&str>,
) -> Result<Option<Vec<u8>>, EstopAttemptError> {
    ops_estop_post_with_shutdown(upstream, message, answer_timeout, estop_gen, None, None)
        .await
        .map_err(|err| match err {
            OpsEstopPostErr::ShuttingDown => {
                unreachable!("ops_estop_post passed no shutdown flag")
            }
            OpsEstopPostErr::ConnectionRefused(msg) => EstopAttemptError::Absent(msg),
            OpsEstopPostErr::Other(msg) => EstopAttemptError::Transient(msg),
        })
}

/// [`ops_estop_post`] with an optional host shutdown gate (for downstream-only
/// `clear-estop` retries) and an optional overtake check `(lease, seen_seq)`
/// (for any `clear-estop` sync). Re-checks both after the fresh TCP connection
/// and HTTP client handshake complete, immediately before writing the request,
/// so a clear whose connect/handshake overlapped a newer `engage-estop` or a
/// retry whose connect/handshake overlapped shutdown drops the connection
/// without sending `estop_clear`.
async fn ops_estop_post_with_shutdown(
    upstream: &Upstream,
    message: &Value,
    answer_timeout: Duration,
    estop_gen: Option<&str>,
    shutdown: Option<&crate::host::ShutdownFlag>,
    overtake: Option<(&EstopLease, u64)>,
) -> Result<Option<Vec<u8>>, OpsEstopPostErr> {
    ops_estop_post_inner(
        upstream,
        message,
        answer_timeout,
        estop_gen,
        shutdown,
        overtake,
        || {},
    )
    .await
}

async fn ops_estop_post_inner(
    upstream: &Upstream,
    message: &Value,
    answer_timeout: Duration,
    estop_gen: Option<&str>,
    shutdown: Option<&crate::host::ShutdownFlag>,
    overtake: Option<(&EstopLease, u64)>,
    after_connect: impl FnOnce(),
) -> Result<Option<Vec<u8>>, OpsEstopPostErr> {
    if let Some((lease, seen_seq)) = overtake {
        if lease.engage_seq() != seen_seq || lease.holds() {
            return Err(OpsEstopPostErr::Other(
                "overtaken by a concurrent e-stop".to_string(),
            ));
        }
    }
    if crate::act_verbs::is_shutting_down(shutdown) {
        return Err(OpsEstopPostErr::ShuttingDown);
    }
    let method = message
        .get("method")
        .and_then(Value::as_str)
        .unwrap_or_default()
        .to_string();
    let sent_session = upstream.session_id().is_some();
    let mut builder = upstream
        .request(Method::POST, "application/json, text/event-stream")
        .header(CONTENT_TYPE, "application/json");
    if let Some(gen_value) = estop_gen {
        builder = builder.header(ESTOP_GEN_HEADER, gen_value);
    }
    let request = builder
        .body(Full::new(Bytes::from(message.to_string())))
        .map_err(|e| OpsEstopPostErr::Other(format!("cannot build the rcpd request: {e}")))?;
    let head = async {
        let mut sender = connect_classified::<Full<Bytes>>(upstream.addr)
            .await
            .map_err(|err| {
                if err.refused {
                    OpsEstopPostErr::ConnectionRefused(err.message)
                } else {
                    OpsEstopPostErr::Other(err.message)
                }
            })?;
        after_connect();
        if let Some((lease, seen_seq)) = overtake {
            if lease.engage_seq() != seen_seq || lease.holds() {
                return Err(OpsEstopPostErr::Other(
                    "overtaken by a concurrent e-stop".to_string(),
                ));
            }
        }
        if crate::act_verbs::is_shutting_down(shutdown) {
            return Err(OpsEstopPostErr::ShuttingDown);
        }
        sender
            .send_request(request)
            .await
            .map_err(|e| OpsEstopPostErr::Other(format!("rcpd request failed: {e}")))
    };
    let response = tokio::time::timeout(upstream.head_timeout, head)
        .await
        .map_err(|_| {
            OpsEstopPostErr::Other(format!(
                "rcpd sent no response head to {method} within {:?}",
                upstream.head_timeout
            ))
        })??;
    if method == "initialize" {
        if let Some(sid) = header_text(&response, "mcp-session-id") {
            *upstream
                .session_id
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = Some(sid);
        }
    }
    let status = response.status();
    if status == StatusCode::ACCEPTED {
        return Ok(None);
    }
    if status == StatusCode::NOT_FOUND && sent_session {
        return Err(OpsEstopPostErr::Other(
            "rcpd lost the e-stop session (it restarted)".to_string(),
        ));
    }
    if !status.is_success() {
        return Err(OpsEstopPostErr::Other(format!(
            "rcpd answered HTTP {status}"
        )));
    }
    let Some(id) = message.get("id") else {
        return Ok(None);
    };
    tokio::time::timeout(answer_timeout, answer_of(response, id))
        .await
        .map_err(|_| {
            OpsEstopPostErr::Other(format!(
                "rcpd did not finish its answer to {method} within {answer_timeout:?}"
            ))
        })?
        .map_err(OpsEstopPostErr::Other)
        .map(Some)
}

/// The JSON-RPC message in `response`'s body that answers the request `id`,
/// from a JSON body or any `data:` event of an SSE body, within
/// [`MAX_RESPONSE_MESSAGE`].
async fn answer_of(response: Response<Incoming>, id: &Value) -> Result<Vec<u8>, String> {
    let sse = header_text(&response, CONTENT_TYPE.as_str())
        .is_some_and(|ct| ct.starts_with("text/event-stream"));
    let mut body = response.into_body();
    let mut events = SseBuffer::default();
    let mut whole: Vec<u8> = Vec::new();
    while let Some(next) = body.frame().await {
        let frame = next.map_err(|e| format!("rcpd's answer was cut off: {e}"))?;
        let Ok(chunk) = frame.into_data() else {
            continue;
        };
        if sse {
            let messages = events
                .push(&chunk)
                .map_err(|()| "an event of rcpd's answer exceeded the relay bound".to_string())?;
            if let Some(m) = messages.into_iter().find(|m| answers(Some(id), m)) {
                return Ok(m);
            }
        } else {
            if whole.len() + chunk.len() > MAX_RESPONSE_MESSAGE {
                return Err("rcpd's answer exceeded the relay bound".to_string());
            }
            whole.extend_from_slice(&chunk);
        }
    }
    if answers(Some(id), &whole) {
        return Ok(whole);
    }
    Err("rcpd ended its answer without a response".to_string())
}

/// An incremental `text/event-stream` parser yielding each event's `data`.
#[derive(Debug, Default)]
pub struct SseBuffer {
    pending: Vec<u8>,
    /// How far `pending` is known to hold no event boundary.
    scanned: usize,
}

impl SseBuffer {
    /// Feed `chunk`; return the `data` of every event it completes, in order.
    /// Events with no `data` (priming events, comments) yield nothing.
    ///
    /// # Errors
    ///
    /// `Err(())` when an unfinished event grows past [`MAX_RESPONSE_MESSAGE`],
    /// or a completed event's `data` is longer than it.
    #[allow(clippy::result_unit_err)]
    pub fn push(&mut self, chunk: &[u8]) -> Result<Vec<Vec<u8>>, ()> {
        self.pending
            .extend(chunk.iter().copied().filter(|&b| b != b'\r'));
        let mut out = Vec::new();
        loop {
            let from = self.scanned.saturating_sub(1);
            let Some(at) = self.pending[from..].windows(2).position(|w| w == b"\n\n") else {
                self.scanned = self.pending.len();
                break;
            };
            let end = from + at;
            let event: Vec<u8> = self.pending.drain(..end + 2).collect();
            self.scanned = 0;
            let mut data: Vec<u8> = Vec::new();
            let mut any = false;
            for line in event.split(|&b| b == b'\n') {
                if let Some(rest) = line.strip_prefix(b"data:") {
                    let rest = rest.strip_prefix(b" ").unwrap_or(rest);
                    if any {
                        data.push(b'\n');
                    }
                    data.extend_from_slice(rest);
                    any = true;
                }
            }
            if data.len() > MAX_RESPONSE_MESSAGE {
                return Err(());
            }
            if any && !data.iter().all(u8::is_ascii_whitespace) {
                out.push(data);
            }
        }
        if self.pending.len() > MAX_RESPONSE_MESSAGE {
            return Err(());
        }
        Ok(out)
    }
}

#[cfg(test)]
#[path = "rcp_estop_fallback_tests.rs"]
mod estop_fallback_tests;

#[cfg(test)]
#[path = "rcp_estop_persist_tests.rs"]
mod estop_persist_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use cerud::lease::{ControlLease, EstopState};

    fn class_of(text: &str) -> Result<RcpClass, RcpRefusal> {
        classify_message(text.as_bytes()).map(|m| m.class)
    }

    #[test]
    fn requirement_table_is_the_ruled_policy() {
        // Hand oracle: the class table, using only the existing capability bits.
        assert_eq!(
            requirement(RcpClass::Act),
            RcpRequirement {
                required_caps: 0b0010,
                max_role: Role(2)
            }
        );
        assert_eq!(
            requirement(RcpClass::Observe),
            RcpRequirement {
                required_caps: 0b0100,
                max_role: Role(3)
            }
        );
        assert_eq!(
            requirement(RcpClass::Session),
            RcpRequirement {
                required_caps: 0,
                max_role: Role(u16::MAX)
            }
        );
        assert_eq!(
            requirement(RcpClass::Estop),
            RcpRequirement {
                required_caps: 0,
                max_role: Role(u16::MAX)
            }
        );
    }

    #[test]
    fn scope_meets_checks_caps_and_role_independently() {
        let s = |role: u16, caps: u64| Scope {
            role: Role(role),
            caps,
        };
        // Act: TELEOP and OPERATOR-or-better.
        assert!(scope_meets(s(2, 0b0010), RcpClass::Act));
        assert!(scope_meets(s(1, 0b1111), RcpClass::Act));
        assert!(!scope_meets(s(3, 0b1111), RcpClass::Act), "viewer role");
        assert!(!scope_meets(s(2, 0b1101), RcpClass::Act), "no teleop");
        // Observe: OBSERVE and VIEWER-or-better.
        assert!(scope_meets(s(3, 0b0100), RcpClass::Observe));
        assert!(!scope_meets(s(3, 0b1011), RcpClass::Observe), "no observe");
        assert!(
            !scope_meets(s(4, 0b0100), RcpClass::Observe),
            "role past viewer"
        );
        // Session: any role up to VIEWER, no caps.
        assert!(scope_meets(s(3, 0), RcpClass::Session));
        assert!(
            scope_meets(s(u16::MAX, 0), RcpClass::Session),
            "any allowed row"
        );
        // Estop: any scope at all.
        assert!(scope_meets(s(3, 0), RcpClass::Estop));
        assert!(scope_meets(s(u16::MAX, 0), RcpClass::Estop));
    }

    #[test]
    fn methods_classify_by_the_table() {
        let req = |m: &str| format!(r#"{{"jsonrpc":"2.0","id":1,"method":"{m}","params":{{}}}}"#);
        for m in ["initialize", "ping"] {
            assert_eq!(class_of(&req(m)), Ok(RcpClass::Session), "{m}");
        }
        for m in [
            "resources/list",
            "resources/read",
            "resources/templates/list",
            "resources/subscribe",
            "resources/unsubscribe",
            "subscriptions/listen",
            "tools/list",
        ] {
            assert_eq!(class_of(&req(m)), Ok(RcpClass::Observe), "{m}");
        }
        assert_eq!(
            class_of(r#"{"jsonrpc":"2.0","id":"a","method":"tools/call","params":{"name":"x"}}"#),
            Ok(RcpClass::Act)
        );
        assert_eq!(
            class_of(
                r#"{"jsonrpc":"2.0","id":"a","method":"tools/call","params":{"name":"estop"}}"#
            ),
            Ok(RcpClass::Estop)
        );
        for near in ["Estop", "estop ", "estop.x", "e-stop", "estop_clear"] {
            let m = format!(
                r#"{{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{{"name":"{near}"}}}}"#
            );
            assert_eq!(
                class_of(&m),
                Ok(RcpClass::Act),
                "{near:?} is an ordinary tool"
            );
        }
        for m in ["notifications/initialized", "notifications/cancelled"] {
            let n = format!(r#"{{"jsonrpc":"2.0","method":"{m}"}}"#);
            assert_eq!(class_of(&n), Ok(RcpClass::Session), "{m}");
        }
        for m in [
            "prompts/list",
            "completion/complete",
            "logging/setLevel",
            "tools/Call",
            "resources/",
            "",
        ] {
            assert!(class_of(&req(m)).is_err(), "{m} must be refused");
        }
    }

    #[test]
    fn strict_parse_refuses_every_malformed_shape() {
        let cases: &[(&str, Option<Value>)] = &[
            ("not json", Some(Value::Null)),
            ("[]", Some(Value::Null)),
            (
                r#"[{"jsonrpc":"2.0","id":1,"method":"ping"}]"#,
                Some(Value::Null),
            ),
            (r#""ping""#, Some(Value::Null)),
            (
                r#"{"jsonrpc":"2.0","id":null,"method":"ping"}"#,
                Some(Value::Null),
            ),
            (
                r#"{"jsonrpc":"2.0","id":1.5,"method":"ping"}"#,
                Some(Value::Null),
            ),
            (
                r#"{"jsonrpc":"2.0","id":{},"method":"ping"}"#,
                Some(Value::Null),
            ),
            (
                r#"{"jsonrpc":"1.0","id":1,"method":"ping"}"#,
                Some(json!(1)),
            ),
            (r#"{"id":1,"method":"ping"}"#, Some(json!(1))),
            (r#"{"jsonrpc":"2.0","id":1,"method":7}"#, Some(json!(1))),
            (r#"{"jsonrpc":"2.0","id":1}"#, Some(json!(1))),
            (
                r#"{"jsonrpc":"2.0","id":1,"method":"ping","params":[]}"#,
                Some(json!(1)),
            ),
            (
                r#"{"jsonrpc":"2.0","id":1,"method":"ping","extra":1}"#,
                Some(json!(1)),
            ),
            (r#"{"jsonrpc":"2.0","id":1,"result":{}}"#, Some(json!(1))),
            (
                r#"{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{}}"#,
                Some(json!(1)),
            ),
            (
                r#"{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":3}}"#,
                Some(json!(1)),
            ),
            (
                r#"{"jsonrpc":"2.0","id":1,"method":"tools/call"}"#,
                Some(json!(1)),
            ),
            // A request method sent as a notification, and the reverse.
            (
                r#"{"jsonrpc":"2.0","method":"tools/call","params":{"name":"x"}}"#,
                None,
            ),
            (
                r#"{"jsonrpc":"2.0","id":2,"method":"notifications/initialized"}"#,
                Some(json!(2)),
            ),
        ];
        for (text, reply) in cases {
            let refusal = classify_message(text.as_bytes()).expect_err(text);
            assert_eq!(&refusal.reply_id, reply, "{text}");
        }
    }

    #[test]
    fn a_duplicate_method_key_forwards_only_what_was_classified() {
        // serde_json keeps the last duplicate; the canonical form carries only it.
        let m = classify_message(
            br#"{"jsonrpc":"2.0","id":1,"method":"tools/call","method":"resources/list"}"#,
        )
        .expect("classified");
        assert_eq!(m.class, RcpClass::Observe);
        let fwd: Value = serde_json::from_slice(&m.canonical).expect("json");
        assert_eq!(fwd["method"], json!("resources/list"));
        assert_eq!(
            String::from_utf8(m.canonical)
                .unwrap()
                .matches("method")
                .count(),
            1
        );
    }

    fn row(role: u16, caps: u64) -> AccessRow {
        AccessRow {
            account: AccountId([3; 32]),
            device: None,
            scope: Scope {
                role: Role(role),
                caps,
            },
            principal_kind: cerulion_pairing::format::PrincipalKind::Human,
            source: cerulion_pairing::verify::PairingSource::StrongChain,
            name: None,
            added_at_ns: 0,
            expires_at_ns: None,
            revoked: false,
            grant_issued_at_ns: None,
            device_cert_issued_at_ns: None,
        }
    }

    fn allowed(r: &AccessRow) -> KeyAccess {
        KeyAccess::Allowed(r.scope)
    }

    #[test]
    fn the_accept_gate_requires_claimed_and_an_allowing_row() {
        let r = row(3, 0);
        assert_eq!(rcp_authorize(true, allowed(&r), Some(&r), None), Ok(()));
        assert!(rcp_authorize(false, allowed(&r), Some(&r), None).is_err());
        assert!(rcp_authorize(true, allowed(&r), None, None).is_err());
        for a in [
            KeyAccess::Unpaired,
            KeyAccess::NotAllowed,
            KeyAccess::DeviceRevoked,
        ] {
            assert!(rcp_authorize(true, a, None, None).is_err(), "{a:?}");
        }
    }

    #[test]
    fn a_cloud_refusal_wins_over_every_other_check() {
        for claimed in [true, false] {
            for class in [
                None,
                Some(RcpClass::Session),
                Some(RcpClass::Estop),
                Some(RcpClass::Observe),
                Some(RcpClass::Act),
            ] {
                let err = rcp_authorize(claimed, KeyAccess::CloudRefused, None, class)
                    .expect_err("a cloud refusal admits nothing");
                assert!(
                    err.contains("allow-from-cloud switch is off"),
                    "{claimed} {class:?}: {err}"
                );
            }
        }
    }

    #[test]
    fn a_message_needs_the_gate_and_its_class() {
        // (claimed, row role, row caps, class, admitted): hand oracle.
        let cases = [
            (true, 2, 0b0110, RcpClass::Act, true),
            (true, 2, 0b0110, RcpClass::Observe, true),
            (true, 3, 0b0110, RcpClass::Act, false),
            (true, 2, 0b0100, RcpClass::Act, false),
            (true, 3, 0b0100, RcpClass::Observe, true),
            (true, 3, 0b0000, RcpClass::Observe, false),
            (true, 3, 0b0000, RcpClass::Session, true),
            (false, 1, 0b1111, RcpClass::Session, false),
            (true, 3, 0b0000, RcpClass::Estop, true),
            (false, 1, 0b1111, RcpClass::Estop, false),
        ];
        for (claimed, role, caps, class, admitted) in cases {
            let r = row(role, caps);
            assert_eq!(
                rcp_authorize(claimed, allowed(&r), Some(&r), Some(class)).is_ok(),
                admitted,
                "{claimed} role {role} caps {caps:#b} {class:?}"
            );
        }
        for a in [
            KeyAccess::Unpaired,
            KeyAccess::NotAllowed,
            KeyAccess::DeviceRevoked,
        ] {
            assert!(rcp_authorize(true, a, None, Some(RcpClass::Session)).is_err());
        }
    }

    #[test]
    fn sse_buffer_yields_data_across_chunk_boundaries() {
        let mut b = SseBuffer::default();
        assert_eq!(
            b.push(b"id: 0\nretry: 3000\ndata:\n\n").unwrap(),
            Vec::<Vec<u8>>::new()
        );
        assert_eq!(b.push(b"data: {\"a\"").unwrap(), Vec::<Vec<u8>>::new());
        assert_eq!(
            b.push(b":1}\r\n\r\n: ping\n\ndata: x\ndata: y\n\n")
                .unwrap(),
            vec![b"{\"a\":1}".to_vec(), b"x\ny".to_vec()]
        );
    }

    #[test]
    fn an_event_completed_past_the_relay_bound_is_refused() {
        // The event stays within the bound while it is unfinished, and passes
        // it in the chunk that holds its final blank line.
        let mut b = SseBuffer::default();
        let mut first = b"data: ".to_vec();
        first.resize(first.len() + MAX_RESPONSE_MESSAGE - 8, b'a');
        assert_eq!(b.push(&first).unwrap(), Vec::<Vec<u8>>::new());
        assert!(b.push(&[b'a'; 16]).is_err());
        let mut b = SseBuffer::default();
        assert_eq!(b.push(&first).unwrap(), Vec::<Vec<u8>>::new());
        let mut last = vec![b'a'; 16];
        last.extend_from_slice(b"\n\n");
        assert!(b.push(&last).is_err());
        // At the bound the event is relayed.
        let mut b = SseBuffer::default();
        assert_eq!(b.push(&first).unwrap(), Vec::<Vec<u8>>::new());
        let mut last = vec![b'a'; 8];
        last.extend_from_slice(b"\n\n");
        let out = b.push(&last).unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].len(), MAX_RESPONSE_MESSAGE);
    }

    #[test]
    fn token_file_accepts_bare_and_env_forms_only() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("rcp.token");
        std::fs::write(&p, "abc123\n").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o600)).unwrap();
        }
        assert_eq!(load_token(&p).unwrap(), "abc123");
        std::fs::write(&p, "CERULION_RCP_TOKEN=xyz\n").unwrap();
        assert_eq!(load_token(&p).unwrap(), "xyz");
        for bad in ["", "  \n", "a b", "CERULION_RCP_TOKEN=", "t\u{7f}"] {
            std::fs::write(&p, bad).unwrap();
            assert!(load_token(&p).is_err(), "{bad:?}");
        }
        assert!(load_token(&dir.path().join("absent")).is_err());
    }

    #[test]
    fn ensure_token_file_creates_once_then_reuses() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("rcp.token");
        ensure_token_file(&p).expect("created");
        let first = std::fs::read_to_string(&p).unwrap();
        let token = load_token(&p).expect("loads");
        assert_eq!(first, format!("CERULION_RCP_TOKEN={token}\n"));
        assert_eq!(token.len(), 64);
        assert!(token.bytes().all(|b| b.is_ascii_hexdigit()));
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(&p).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode, 0o600);
        }
        ensure_token_file(&p).expect("reused");
        assert_eq!(
            std::fs::read_to_string(&p).unwrap(),
            first,
            "never rewritten"
        );
        let other = dir.path().join("other.token");
        ensure_token_file(&other).unwrap();
        assert_ne!(
            load_token(&other).unwrap(),
            token,
            "each file gets its own token"
        );
    }

    #[cfg(unix)]
    #[test]
    fn ensure_token_file_refuses_a_shared_or_odd_file() {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("rcp.token");
        std::fs::write(&p, "CERULION_RCP_TOKEN=abc\n").unwrap();
        for mode in [0o640, 0o604, 0o620, 0o602, 0o644] {
            std::fs::set_permissions(&p, std::fs::Permissions::from_mode(mode)).unwrap();
            let err = ensure_token_file(&p).expect_err("shared mode refused");
            assert!(err.contains("chmod 600"), "{mode:o}: {err}");
        }
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o400)).unwrap();
        assert!(
            ensure_token_file(&p).is_ok(),
            "an owner-only file is reused"
        );
        let d = dir.path().join("a-dir");
        std::fs::create_dir(&d).unwrap();
        assert!(ensure_token_file(&d).is_err());
        let link = dir.path().join("link.token");
        std::os::unix::fs::symlink(&p, &link).unwrap();
        assert!(ensure_token_file(&link).is_err(), "a symlink is refused");
    }

    #[test]
    fn numbers_that_would_change_on_forwarding_are_refused() {
        let call = |n: &str| {
            format!(
                r#"{{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{{"name":"a","arguments":{{"q":[{n}]}}}}}}"#
            )
        };
        for ok in [
            "0",
            "-1",
            "18446744073709551615",
            "-9223372036854775808",
            "1.5",
            "9007199254740991.0",
        ] {
            assert!(classify_message(call(ok).as_bytes()).is_ok(), "{ok}");
        }
        for bad in ["18446744073709551616", "1e300", "-9007199254740992.0"] {
            assert!(classify_message(call(bad).as_bytes()).is_err(), "{bad}");
        }
    }

    #[cfg(unix)]
    #[test]
    fn load_token_repeats_the_mode_check() {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("rcp.token");
        std::fs::write(&p, "abc\n").unwrap();
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o600)).unwrap();
        assert_eq!(load_token(&p).unwrap(), "abc");
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o644)).unwrap();
        assert!(load_token(&p).is_err());
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o600)).unwrap();
        let link = dir.path().join("link");
        std::os::unix::fs::symlink(&p, &link).unwrap();
        assert!(load_token(&link).is_err(), "a symlink is refused");
    }

    #[test]
    fn prepare_refuses_a_non_loopback_rcpd() {
        let dir = tempfile::tempdir().unwrap();
        let mut link = RcpLink::under(dir.path());
        link.addr = "10.0.0.5:7801".parse().unwrap();
        assert!(prepare(&link).unwrap_err().contains("loopback"));
        assert!(
            !link.token_file.exists(),
            "refused before any file is written"
        );
        link.addr = "[::1]:7801".parse().unwrap();
        assert!(prepare(&link).is_ok());
        assert!(link.token_file.exists());
    }

    #[tokio::test]
    async fn the_outlet_waits_once_the_byte_budget_is_spent() {
        let (tx, mut rx) = mpsc::channel(8);
        let out = Outlet {
            tx,
            budget: Arc::new(Semaphore::new(10)),
            capacity: 10,
        };
        assert!(out.send(RcpClass::Session, vec![0; 8]).await);
        let second = out.send(RcpClass::Session, vec![0; 8]);
        tokio::pin!(second);
        assert!(
            tokio::time::timeout(Duration::from_millis(100), &mut second)
                .await
                .is_err(),
            "the second frame waits for budget"
        );
        drop(rx.recv().await.expect("first frame"));
        assert!(tokio::time::timeout(Duration::from_secs(5), second)
            .await
            .unwrap());
    }

    #[test]
    fn every_limit_flag_overrides_its_default() {
        use clap::Parser;
        #[derive(Parser)]
        struct Cli {
            #[command(flatten)]
            rcp: RcpFlags,
        }
        let mut link = RcpLink::under(Path::new("/s"));
        assert_eq!(link.limits, RcpLimits::default());
        Cli::try_parse_from([
            "x",
            "--rcp-sessions-per-connection",
            "2",
            "--rcp-connections-per-key",
            "3",
            "--rcp-in-flight",
            "5",
            "--rcp-estops-in-flight",
            "1",
            "--rcp-session-buffer-bytes",
            "20000000",
            "--rcp-revoke-check-ms",
            "250",
            "--rcp-head-timeout-ms",
            "1000",
            "--rcp-drain-ms",
            "0",
        ])
        .unwrap()
        .rcp
        .apply(&mut link);
        assert_eq!(
            link.limits,
            RcpLimits {
                sessions_per_connection: 2,
                connections_per_key: 3,
                in_flight: 5,
                estops_in_flight: 1,
                session_buffer_bytes: 20_000_000,
                revoke_check: Duration::from_millis(250),
                head_timeout: Duration::from_millis(1000),
                drain: Duration::ZERO,
            }
        );
        for bad in [
            &["x", "--rcp-in-flight", "0"][..],
            &["x", "--rcp-session-buffer-bytes", "1024"],
            &["x", "--rcp-revoke-check-ms", "0"],
            &["x", "--rcp-revoke-check-ms", "60001"],
            &["x", "--rcp-sessions-per-connection", "0"],
            &["x", "--rcp-connections-per-key", "0"],
            &["x", "--rcp-estops-in-flight", "0"],
            &["x", "--rcp-head-timeout-ms", "0"],
        ] {
            assert!(Cli::try_parse_from(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn caller_identity_names_device_and_account() {
        assert_eq!(
            caller_identity(&[0xab; 32], Some(AccountId([0x01; 32]))),
            format!("iroh:{}/account:{}", "ab".repeat(32), "01".repeat(32))
        );
        assert_eq!(
            caller_identity(&[0xab; 32], None),
            format!("iroh:{}", "ab".repeat(32))
        );
    }

    #[test]
    fn the_estop_latch_refuses_act_messages_and_fails_closed_on_poison() {
        let call = |name: &str| {
            classify_message(
                format!(
                    r#"{{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{{"name":"{name}","arguments":{{}}}}}}"#
                )
                .as_bytes(),
            )
            .unwrap()
        };
        let (step, clear) = (call("arm.step"), call("estop_clear"));
        assert_eq!(clear.class, RcpClass::Act, "estop_clear stays an Act call");
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        assert_eq!(estop_refusal(&lease, &step), None);
        assert_eq!(estop_refusal(&lease, &clear), None);

        engage_estop(&lease, "iroh:ab/account:01");
        engage_estop(&lease, "iroh:cd");
        assert_eq!(
            lease.lock().unwrap().estop(),
            &EstopState::Engaged {
                by: "iroh:ab/account:01".into()
            },
            "the first engager is kept"
        );
        assert_eq!(
            estop_refusal(&lease, &step),
            Some("refused: the robot's e-stop is engaged")
        );
        assert_eq!(
            estop_refusal(&lease, &clear),
            Some(
                "refused: the robot's ops e-stop is engaged; clear it with the clear-estop ops \
                 verb"
            )
        );

        // A lock poisoned while clear reads engaged, and an engage on it
        // still engages.
        let poisoned = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        let p = poisoned.clone();
        let _ = std::thread::spawn(move || {
            let _guard = p.lock().unwrap();
            panic!("poison the lease");
        })
        .join();
        assert!(poisoned.lease().is_poisoned());
        assert_eq!(
            estop_refusal(&poisoned, &step),
            Some("refused: the robot's e-stop is engaged")
        );
        engage_estop(&poisoned, "iroh:ef");
        assert!(matches!(
            poisoned
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .estop(),
            EstopState::Engaged { .. }
        ));
    }

    /// Polls `cond` until it holds or 10 s pass; whether it held. The poll
    /// ends on the condition, the bound only stops a regression.
    fn eventually(cond: impl Fn() -> bool) -> bool {
        let until = std::time::Instant::now() + Duration::from_secs(10);
        while !cond() {
            if std::time::Instant::now() >= until {
                return false;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        true
    }

    #[test]
    fn an_rcp_estop_is_counted_before_it_waits_for_the_lease() {
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        let held = lease.lock().unwrap();
        let engaging = {
            let lease = lease.clone();
            std::thread::spawn(move || engage_estop(&lease, "iroh:ab/account:01"))
        };
        assert!(
            eventually(|| lease.engage_pending()),
            "an rcp estop waiting for the lease's lock is not counted, so an act verb \
             would keep sending"
        );
        drop(held);
        engaging.join().unwrap();
        assert!(!lease.engage_pending(), "the engage was not counted out");
        assert!(matches!(
            lease.lock().unwrap().estop(),
            EstopState::Engaged { .. }
        ));
    }

    #[test]
    fn act_messages_are_refused_while_an_engage_is_counted() {
        let step = classify_message(
            br#"{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"arm.step","arguments":{}}}"#,
        )
        .unwrap();
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        // An engage counted in and waiting for the lock this test holds: the
        // latch still reads clear under the lock.
        let held = lease.lock().unwrap();
        let engaging = {
            let lease = lease.clone();
            std::thread::spawn(move || lease.engage("ops"))
        };
        assert!(eventually(|| lease.engage_pending()));
        let (tx, rx) = std::sync::mpsc::channel();
        let reading = {
            let lease = lease.clone();
            std::thread::spawn(move || {
                let _ = tx.send(estop_refusal(&lease, &step));
            })
        };
        // The refusal comes from the count, without the lock this test holds.
        let refusal = rx.recv_timeout(Duration::from_secs(10));
        drop(held);
        engaging.join().unwrap();
        reading.join().unwrap();
        assert_eq!(
            refusal,
            Ok(Some(ESTOP_ENGAGED_REFUSAL)),
            "an Act message was not refused while an e-stop engage was counted"
        );
    }

    /// A provisioned robot's trust state with no device bound to an account.
    fn bare_trust() -> SharedTrust {
        use cerulion_pairing::format::{PublicKey, RobotId, RootSet};
        let root = PublicKey(
            ed25519_dalek::SigningKey::from_bytes(&[1; 32])
                .verifying_key()
                .to_bytes(),
        );
        let store = cerulion_pairing::verify::TrustStore::provision(
            RobotId([5; 32]),
            PublicKey([7; 32]),
            RootSet::new(vec![root], 1).unwrap(),
            b"rcp-unit-chassis-secret",
            0,
        )
        .unwrap();
        SharedTrust::new(store, crate::DeviceAccountIndex::new(), Vec::new())
    }

    /// A link to `addr` whose token file under `dir` has `mode`. Its head
    /// timeout outlasts every bounded step, so a send that connected to a
    /// stand-in that never answers is still in flight when a step ends.
    fn link_to(dir: &Path, addr: SocketAddr, mode: u32) -> RcpLink {
        let mut link = RcpLink::under(dir);
        link.addr = addr;
        link.limits.head_timeout = Duration::from_secs(3600);
        std::fs::write(&link.token_file, "CERULION_RCP_TOKEN=unit-token\n").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&link.token_file, std::fs::Permissions::from_mode(mode))
                .unwrap();
        }
        #[cfg(not(unix))]
        let _ = mode;
        link
    }

    async fn within<F: std::future::Future>(what: &str, fut: F) -> F::Output {
        tokio::time::timeout(Duration::from_secs(20), fut)
            .await
            .unwrap_or_else(|_| panic!("'{what}' timed out"))
    }

    /// Wait until no delivery runs on `rcpd`.
    async fn until_delivered(rcpd: &RcpdEstop) {
        within("the delivery ends", async {
            while rcpd.owing.running.load(Ordering::Acquire) != 0 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await;
    }

    /// Wait until the task of the latest delivery started on `rcpd` ends. Its
    /// mark drops inside that task, so any line the mark writes is written
    /// before the task ends.
    async fn until_task_ends(rcpd: &RcpdEstop) {
        let task = rcpd.task.lock().unwrap().take();
        let (_, task) = task.expect("no delivery task was stored");
        within("the delivery's task ends", task).await.unwrap();
    }

    /// Wait on this thread, within 20 s, until `done` holds.
    fn until_blocking(what: &str, done: impl Fn() -> bool) {
        let deadline = std::time::Instant::now() + Duration::from_secs(20);
        while !done() {
            assert!(std::time::Instant::now() < deadline, "'{what}' timed out");
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// What the scripted rcpd does on a connection once it has read the
    /// request on it.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Turn {
        /// Close the connection without a byte.
        Close,
        /// Write nothing until the stand-in's release, then close.
        HoldUntilReleased,
        /// Keep the connection open and write nothing.
        Hold,
        /// Write a `200` event-stream head with session id `s`, no body, and
        /// keep the connection open.
        HeadOnly,
        /// Answer `404`, as rcpd answers a session id it does not know.
        Lost,
        /// Answer the request with a JSON-RPC error.
        Error,
        /// Answer as rcpd does once the stand-in's release comes.
        AnswerOnRelease,
        /// Answer as rcpd does, with no session id on an `initialize`.
        NoSessionId,
        /// Answer `200` with a body that is not JSON.
        NotJson,
        /// Answer the `estop` call with a result that does not say `estopped`.
        NoEstopped,
        /// Answer the `estop` call with a body shaped as rcpd writes it, with
        /// a stand-in `call_id`, when the graph did not acknowledge its e-stop
        /// frame on the default results topic within rcpd's 2 s e-stop
        /// timeout and its intent receipt was not written; the delivery reads
        /// only `estopped` and `graph_acknowledged`.
        Unacknowledged,
        /// Answer as rcpd does.
        Answer,
    }

    /// A loopback rcpd that plays `script`, in order, on each connection that
    /// sends at least one byte, and answers as rcpd does past it. Each
    /// request's kind (its JSON-RPC method, or `DELETE`) and whole text go on
    /// the receiver as it is read. A connection that closes before its first
    /// byte, as one an attempt drops when its head timeout passes before its
    /// request is written, takes no turn and puts nothing on the receiver.
    struct ScriptedRcpd {
        addr: SocketAddr,
        requests: mpsc::UnboundedReceiver<(String, String)>,
        release: Arc<Notify>,
    }

    impl ScriptedRcpd {
        async fn start(script: Vec<Turn>) -> Self {
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let (tx, requests) = mpsc::unbounded_channel();
            let release = Arc::new(Notify::new());
            let released = release.clone();
            tokio::spawn(async move {
                let mut held = Vec::new();
                let mut turns = script.into_iter();
                while let Ok((mut conn, _)) = listener.accept().await {
                    let mut buf = Vec::new();
                    let mut chunk = [0u8; 4096];
                    let request = loop {
                        if let Some(end) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                            let head = String::from_utf8_lossy(&buf[..end]).to_ascii_lowercase();
                            let length = head
                                .lines()
                                .find_map(|l| l.strip_prefix("content-length:"))
                                .map_or(0, |v| v.trim().parse::<usize>().unwrap());
                            if buf.len() >= end + 4 + length {
                                break String::from_utf8_lossy(&buf).into_owned();
                            }
                        }
                        match conn.read(&mut chunk).await {
                            Ok(0) | Err(_) => break String::from_utf8_lossy(&buf).into_owned(),
                            Ok(n) => buf.extend_from_slice(&chunk[..n]),
                        }
                    };
                    if request.is_empty() {
                        continue;
                    }
                    let body: Value = request
                        .split("\r\n\r\n")
                        .nth(1)
                        .and_then(|b| serde_json::from_str(b).ok())
                        .unwrap_or(Value::Null);
                    let kind = if request.starts_with("DELETE ") {
                        "DELETE".to_string()
                    } else {
                        body["method"].as_str().unwrap_or_default().to_string()
                    };
                    let _ = tx.send((kind.clone(), request));
                    let raw = |status: &str, extra: &str, text: &str| {
                        format!(
                            "HTTP/1.1 {status}\r\ncontent-type: application/json\r\n{extra}\
                             content-length: {}\r\nconnection: close\r\n\r\n{text}",
                            text.len()
                        )
                    };
                    let json = |status: &str, extra: &str, answer: Value| {
                        raw(status, extra, &answer.to_string())
                    };
                    let empty = |status: &str| {
                        format!(
                            "HTTP/1.1 {status}\r\ncontent-length: 0\r\nconnection: close\r\n\r\n"
                        )
                    };
                    let id = body["id"].clone();
                    let estop_answer = |text: &str| {
                        json(
                            "200 OK",
                            "",
                            json!({ "jsonrpc": "2.0", "id": id, "result": { "content": [{
                                "type": "text",
                                "text": text,
                            }] } }),
                        )
                    };
                    let mut turn = turns.next().unwrap_or(Turn::Answer);
                    if turn == Turn::AnswerOnRelease {
                        released.notified().await;
                        turn = Turn::Answer;
                    }
                    let session = if turn == Turn::NoSessionId {
                        ""
                    } else {
                        "mcp-session-id: s\r\n"
                    };
                    let reply = match turn {
                        Turn::Close => None,
                        Turn::HoldUntilReleased => {
                            released.notified().await;
                            None
                        }
                        Turn::Hold => {
                            held.push(conn);
                            continue;
                        }
                        Turn::HeadOnly => {
                            let head = "HTTP/1.1 200 OK\r\ncontent-type: text/event-stream\r\n\
                                        mcp-session-id: s\r\n\r\n";
                            let _ = conn.write_all(head.as_bytes()).await;
                            held.push(conn);
                            continue;
                        }
                        Turn::Lost => Some(empty("404 Not Found")),
                        Turn::Error => Some(json(
                            "200 OK",
                            "",
                            json!({ "jsonrpc": "2.0", "id": id,
                                    "error": { "code": -32603, "message": "unit error" } }),
                        )),
                        Turn::NotJson => Some(raw("200 OK", "", "not json")),
                        Turn::NoEstopped => Some(estop_answer(r#"{"graph_acknowledged":true}"#)),
                        Turn::Unacknowledged => Some(estop_answer(
                            r#"{"call_id":1,"estopped":true,"graph_acknowledged":false,"graph_error":"no answer on /rcp/results within 2000 ms","receipt":null,"result":null}"#,
                        )),
                        _ if kind == "DELETE" => Some(empty("200 OK")),
                        _ if id.is_null() => Some(empty("202 Accepted")),
                        _ if kind == "initialize" => Some(json(
                            "200 OK",
                            session,
                            json!({ "jsonrpc": "2.0", "id": id,
                                    "result": { "protocolVersion": "2025-06-18" } }),
                        )),
                        _ => Some(estop_answer(
                            r#"{"estopped":true,"graph_acknowledged":true}"#,
                        )),
                    };
                    if let Some(reply) = reply {
                        let _ = conn.write_all(reply.as_bytes()).await;
                    }
                }
            });
            ScriptedRcpd {
                addr,
                requests,
                release,
            }
        }

        /// The kind and text of the next request rcpd reads.
        async fn next(&mut self) -> (String, String) {
            within("rcpd reads a request", self.requests.recv())
                .await
                .expect("the scripted rcpd runs")
        }

        /// The kind and text of every request read so far and not taken.
        fn requests_so_far(&mut self) -> Vec<(String, String)> {
            std::iter::from_fn(|| self.requests.try_recv().ok()).collect()
        }

        /// The kinds of every request read so far and not taken.
        fn kinds_so_far(&mut self) -> Vec<String> {
            self.requests_so_far()
                .into_iter()
                .map(|(kind, _)| kind)
                .collect()
        }
    }

    /// The kinds of one attempt rcpd answers in full.
    ///
    /// A function, not a `const`: the walk in `ci_doc_pin_walk_test` counts a
    /// `tools/`-rooted literal in a `const` the source reads as a read of the
    /// `tools` tree, and `tools/call` is a method name.
    fn attempt() -> [&'static str; 4] {
        [
            "initialize",
            "notifications/initialized",
            "tools/call",
            "DELETE",
        ]
    }

    /// A sender to `rcpd` whose token file is under `dir`.
    fn sender_to(dir: &Path, rcpd: SocketAddr) -> RcpdEstop {
        let link = link_to(dir, rcpd, 0o600);
        RcpdEstop::new(&link, bare_trust(), tokio::runtime::Handle::current())
    }

    /// The `x-cerulion-caller` header line of a request text.
    fn caller_line(request: &str) -> &str {
        request
            .lines()
            .find(|l| l.starts_with(CALLER_HEADER))
            .unwrap_or_default()
    }

    /// The line a delivery logs when it ends before rcpd answered.
    const ENDED_EARLY: &str = "sent to rcpd ended before rcpd answered";
    /// The line a failed attempt logs.
    const ATTEMPT_FAILED: &str = "the estop an ops engage-estop sent to rcpd failed";
    /// The line rcpd's answer logs.
    const LATCH_CLOSED: &str = "rcpd's e-stop latch closed by an ops engage-estop";
    /// The line a delivery logs when it ends in the session `DELETE` of an
    /// attempt rcpd answered, with an engage counted after that attempt began.
    const OWED_RESEND: &str = "without the estop owed to a later engage-estop";

    /// Whether a captured `line` has `part`: a `name=value` field with no
    /// space must be one whole word of the line, any other part a substring.
    fn has(line: &str, part: &str) -> bool {
        if part.contains('=') && !part.contains(char::is_whitespace) {
            line.split_whitespace().any(|word| word == part)
        } else {
            line.contains(part)
        }
    }

    /// The captured lines of `logs` that have every one of `parts` ([`has`]).
    fn lines_with(logs: &[&str], parts: &[&str]) -> Vec<String> {
        logs.iter()
            .filter(|l| parts.iter().all(|p| has(l, p)))
            .map(|l| (*l).to_string())
            .collect()
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_ops_estop_that_fails_is_sent_again_with_no_new_engage() {
        let dir = tempfile::tempdir().unwrap();
        // rcpd here accepts each connection and never answers on it.
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let rcpd = sender_to(dir.path(), listener.local_addr().unwrap());
        assert!(rcpd.send(&[1; 32]), "the first engage starts a delivery");
        let (held, _) = within("the estop connects", listener.accept())
            .await
            .unwrap();
        assert!(
            !rcpd.send(&[2; 32]),
            "a second engage started a delivery while one was running"
        );
        // rcpd closes the connection: that attempt fails, and the delivery
        // connects again with no new engage.
        drop(held);
        let (_again, _) = within("the estop connects again", listener.accept())
            .await
            .unwrap();
        assert!(!rcpd.send(&[3; 32]), "the delivery ended after one failure");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_second_engage_during_a_failing_attempt_starts_nothing_and_the_estop_arrives() {
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Turn::HoldUntilReleased]).await;
        let rcpd = sender_to(dir.path(), stand_in.addr);
        assert!(rcpd.send(&[1; 32]));
        assert_eq!(stand_in.next().await.0, "initialize");
        assert!(!rcpd.send(&[2; 32]), "the second engage started a delivery");
        // The held attempt fails; the one delivery tries again and arrives.
        stand_in.release.notify_one();
        until_delivered(&rcpd).await;
        let mut kinds = vec!["initialize".to_string()];
        kinds.extend(stand_in.kinds_so_far());
        assert_eq!(kinds, [&["initialize"][..], &attempt()[..]].concat());
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_ops_estop_answered_404_then_an_error_is_sent_until_rcpd_answers() {
        use Turn::{Answer, Error, Lost};
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in =
            ScriptedRcpd::start(vec![Answer, Answer, Lost, Answer, Answer, Answer, Error]).await;
        let rcpd = sender_to(dir.path(), stand_in.addr);
        assert!(rcpd.send(&[1; 32]));
        until_delivered(&rcpd).await;
        // Each attempt is a session of its own, deleted at its end, and no
        // `tools/call` follows the answered one.
        assert_eq!(stand_in.kinds_so_far(), attempt().repeat(3));
        assert!(rcpd.send(&[2; 32]), "the delivery did not free its place");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_second_engage_after_a_delivery_ended_is_sent_under_its_own_engager() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        let rcpd = Arc::new(sender_to(dir.path(), stand_in.addr));
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        let verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(rcpd.clone());
        for engager in [[1u8; 32], [2u8; 32]] {
            let caller = CallerIdentity::verified(hex::encode(engager));
            verb.execute_with_caller(&caller, &json!({}))
                .expect("the engage answers");
            until_delivered(&rcpd).await;
            let mut call = String::new();
            for kind in attempt() {
                let (seen, text) = stand_in.next().await;
                assert_eq!(seen, kind, "{text}");
                if seen == "tools/call" {
                    call = text;
                }
            }
            assert_eq!(
                caller_line(&call),
                format!("{CALLER_HEADER}: iroh:{}", hex::encode(engager)),
                "{call}"
            );
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn an_engage_during_the_answered_attempt_sends_the_estop_once_more() {
        use Turn::{Answer, AnswerOnRelease};
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Answer, Answer, AnswerOnRelease]).await;
        let rcpd = sender_to(dir.path(), stand_in.addr);
        assert!(rcpd.send(&[1; 32]));
        let mut seen = Vec::new();
        while seen
            .last()
            .map(|(kind, _): &(String, String)| kind.as_str())
            != Some("tools/call")
        {
            seen.push(stand_in.next().await);
        }
        // rcpd holds the answer to the call it has read; this engage comes
        // after that attempt began.
        assert!(!rcpd.send(&[2; 32]), "the second engage started a delivery");
        stand_in.release.notify_one();
        until_delivered(&rcpd).await;
        seen.extend(stand_in.requests_so_far());
        let kinds: Vec<&str> = seen.iter().map(|(kind, _)| kind.as_str()).collect();
        assert_eq!(kinds, attempt().repeat(2));
        // Both calls name the period's first engager.
        let calls: Vec<&str> = seen
            .iter()
            .filter(|(kind, _)| kind == "tools/call")
            .map(|(_, text)| caller_line(text))
            .collect();
        let first = format!("{CALLER_HEADER}: iroh:{}", hex::encode([1u8; 32]));
        assert_eq!(calls, [first.as_str(), first.as_str()]);
        if cerulion_core::testing::debug_level_compiled_in() {
            assert!(logs_contain("sending the estop to rcpd once more"));
        }
        assert!(
            !logs_contain(ENDED_EARLY),
            "an answered delivery logged an early end"
        );
        let second = format!("by={}", hex::encode([2u8; 32]));
        logs_assert(|logs| {
            match lines_with(logs, &["INFO", "already on its way", &second]).len() {
                1 => Ok(()),
                n => Err(format!("{n} lines for the covered engage")),
            }
        });
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn the_wait_between_attempts_stops_growing_at_its_cap() {
        let dir = tempfile::tempdir().unwrap();
        // Sixteen failed attempts: doubling from 1 ms past a 1 ms cap would
        // wait over 65 s in all.
        let mut stand_in = ScriptedRcpd::start(vec![Turn::Close; 16]).await;
        let mut rcpd = sender_to(dir.path(), stand_in.addr);
        rcpd.retry_first = Duration::from_millis(1);
        rcpd.retry_cap = Duration::from_millis(1);
        assert!(rcpd.send(&[1; 32]));
        until_delivered(&rcpd).await;
        let kinds = stand_in.kinds_so_far();
        assert_eq!(kinds.len(), 16 + attempt().len(), "{kinds:?}");
        assert_eq!(kinds[16..], attempt(), "{kinds:?}");
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn failed_attempts_log_at_warn_at_the_first_and_tenth_failure_and_at_debug_between() {
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Turn::Close; 10]).await;
        let mut rcpd = sender_to(dir.path(), stand_in.addr);
        rcpd.retry_first = Duration::from_millis(1);
        rcpd.retry_cap = Duration::from_millis(1);
        assert!(rcpd.send(&[1; 32]));
        until_delivered(&rcpd).await;
        assert_eq!(stand_in.kinds_so_far().len(), 10 + attempt().len());
        let by = format!("by={}", hex::encode([1u8; 32]));
        logs_assert(|logs| {
            let warned = lines_with(logs, &["WARN", ATTEMPT_FAILED, &by]);
            let first = ["attempts=1", "reason=rcpd request failed"];
            let tenth = ["attempts=10", "total_failures=10", "suppressed=8"];
            match warned.as_slice() {
                [a, b] if first.iter().all(|p| has(a, p)) && tenth.iter().all(|p| has(b, p)) => {}
                _ => return Err(format!("warn lines: {warned:#?}")),
            }
            let debugged = lines_with(logs, &["DEBUG", ATTEMPT_FAILED, &by]);
            let expected = if cerulion_core::testing::debug_level_compiled_in() {
                8
            } else {
                0
            };
            if debugged.len() != expected {
                return Err(format!("debug lines: {debugged:#?}"));
            }
            let closed = lines_with(
                logs,
                &[
                    "WARN",
                    LATCH_CLOSED,
                    &by,
                    "attempts=11",
                    "failed_attempts=10",
                ],
            );
            if closed.len() != 1 {
                return Err(format!("closed-latch lines: {closed:#?}"));
            }
            Ok(())
        });
    }

    #[tokio::test]
    async fn the_delivery_waits_at_least_one_second_for_each_head() {
        let mut link = RcpLink::under(Path::new("unused-state-dir"));
        for (flag, bound) in [(1, 1_000), (1_000, 1_000), (30_000, 30_000)] {
            link.limits.head_timeout = Duration::from_millis(flag);
            let rcpd = RcpdEstop::new(&link, bare_trust(), tokio::runtime::Handle::current());
            assert_eq!(rcpd.target.head_timeout, Duration::from_millis(bound));
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_connection_closed_before_its_first_byte_is_no_request_and_takes_no_turn() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let mut stand_in = ScriptedRcpd::start(vec![Turn::Lost]).await;
        drop(tokio::net::TcpStream::connect(stand_in.addr).await.unwrap());
        let mut conn = tokio::net::TcpStream::connect(stand_in.addr).await.unwrap();
        let body = r#"{"jsonrpc":"2.0","id":1,"method":"initialize"}"#;
        let request = format!(
            "POST /mcp HTTP/1.1\r\ncontent-length: {}\r\n\r\n{body}",
            body.len()
        );
        conn.write_all(request.as_bytes()).await.unwrap();
        let mut reply = String::new();
        within("rcpd answers", conn.read_to_string(&mut reply))
            .await
            .unwrap();
        assert_eq!(stand_in.next().await, ("initialize".to_string(), request));
        assert_eq!(
            reply,
            "HTTP/1.1 404 Not Found\r\ncontent-length: 0\r\nconnection: close\r\n\r\n"
        );
        assert!(stand_in.requests_so_far().is_empty());
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_attempt_that_gets_no_head_ends_at_the_head_timeout() {
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Turn::Hold]).await;
        let mut rcpd = sender_to(dir.path(), stand_in.addr);
        rcpd.target.head_timeout = Duration::from_millis(100);
        assert!(rcpd.send(&[1; 32]));
        assert_eq!(stand_in.next().await.0, "initialize");
        // The first request's connection stays open with no head; the next
        // attempt starts anyway. Any attempt whose 100 ms passes before its
        // request is written closes a connection with no byte, for which the
        // stand-in records nothing and plays no turn.
        assert_eq!(stand_in.next().await.0, "initialize");
        until_delivered(&rcpd).await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_attempt_whose_answer_never_ends_stops_at_the_answer_bound_and_deletes_its_session()
    {
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Turn::HeadOnly]).await;
        let mut rcpd = sender_to(dir.path(), stand_in.addr);
        rcpd.target.answer_timeout = Duration::from_millis(100);
        assert!(rcpd.send(&[1; 32]));
        assert_eq!(stand_in.next().await.0, "initialize");
        let (kind, delete) = stand_in.next().await;
        assert_eq!(kind, "DELETE", "{delete}");
        assert!(delete.contains("mcp-session-id: s\r\n"), "{delete}");
        assert_eq!(stand_in.next().await.0, "initialize");
        until_delivered(&rcpd).await;
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn each_error_arm_of_an_attempt_fails_it_and_the_next_attempt_arrives() {
        use Turn::{Answer, NoEstopped, NoSessionId, NotJson};
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![
            // An `initialize` with no session id: the attempt goes on, and no
            // `DELETE` follows it.
            NoSessionId,
            Answer,
            Answer,
            // An answer that is not JSON, so it answers no request.
            NotJson,
            Answer,
            Answer,
            Answer,
            Answer,
            // An `estop` answer that does not say `estopped`.
            Answer,
            Answer,
            NoEstopped,
        ])
        .await;
        let mut rcpd = sender_to(dir.path(), stand_in.addr);
        rcpd.retry_first = Duration::from_millis(1);
        let one = attempt();
        let deliveries = [
            (one[..3].to_vec(), None),
            (
                [&["initialize"][..], &one[..]].concat(),
                Some("reason=rcpd ended its answer without a response"),
            ),
            (
                one.repeat(2),
                Some("reason=rcpd's estop answer does not say estopped"),
            ),
        ];
        for (engager, (kinds, reason)) in deliveries.into_iter().enumerate() {
            let key = [engager as u8 + 1; 32];
            assert!(rcpd.send(&key));
            until_delivered(&rcpd).await;
            assert_eq!(stand_in.kinds_so_far(), kinds);
            let by = format!("by={}", hex::encode(key));
            let attempts = if reason.is_some() {
                "attempts=2"
            } else {
                "attempts=1"
            };
            logs_assert(|logs| {
                let failed = lines_with(logs, &["WARN", ATTEMPT_FAILED, &by]);
                match (reason, failed.as_slice()) {
                    (None, []) => {}
                    (Some(reason), [line]) if line.contains(reason) => {}
                    _ => return Err(format!("failure lines: {failed:#?}")),
                }
                match lines_with(logs, &[LATCH_CLOSED, &by, attempts]).len() {
                    1 => Ok(()),
                    n => Err(format!("{n} closed-latch lines")),
                }
            });
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn an_estop_rcpd_answered_without_the_graphs_acknowledgement_ends_the_delivery_and_logs_so(
    ) {
        use Turn::{Answer, Unacknowledged};
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Answer, Answer, Unacknowledged]).await;
        let rcpd = sender_to(dir.path(), stand_in.addr);
        // rcpd answers the first delivery's estop with its latch closed and
        // the graph's acknowledgement missing, and the second's in full.
        for (key, acknowledged) in [
            ([1u8; 32], "graph_acknowledged=false"),
            ([2u8; 32], "graph_acknowledged=true"),
        ] {
            assert!(rcpd.send(&key), "the engage started no delivery");
            until_delivered(&rcpd).await;
            assert_eq!(stand_in.kinds_so_far(), attempt());
            assert_eq!(
                rcpd.owing.period.lock().unwrap().engager,
                None,
                "the answered delivery left its period open"
            );
            let by = format!("by={}", hex::encode(key));
            logs_assert(
                |logs| match lines_with(logs, &[LATCH_CLOSED, &by]).as_slice() {
                    [line]
                        if ["WARN", acknowledged, "attempts=1", "failed_attempts=0"]
                            .iter()
                            .all(|part| has(line, part)) =>
                    {
                        Ok(())
                    }
                    lines => Err(format!("closed-latch lines: {lines:#?}")),
                },
            );
        }
        logs_assert(|logs| {
            let failed = lines_with(logs, &[ATTEMPT_FAILED]);
            let early = lines_with(logs, &[ENDED_EARLY]);
            if failed.is_empty() && early.is_empty() {
                Ok(())
            } else {
                Err(format!(
                    "failure lines: {failed:#?}, early-end lines: {early:#?}"
                ))
            }
        });
    }

    /// Start a delivery to an rcpd that never answers and stop it with
    /// `shut_down`, then engage once more and wait for that delivery's task;
    /// each mark waits `line_delay` between clearing `running` and writing
    /// its end line.
    async fn stop_an_unanswered_delivery_then_engage_again(line_delay: Duration) {
        let dir = tempfile::tempdir().unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let mut rcpd = sender_to(dir.path(), listener.local_addr().unwrap());
        rcpd.mark_line_delay = line_delay;
        assert!(rcpd.send(&[1; 32]));
        let (_held, _) = within("the estop connects", listener.accept())
            .await
            .unwrap();
        within("the delivery stops", rcpd.shut_down()).await;
        assert_eq!(
            rcpd.owing.running.load(Ordering::Acquire),
            0,
            "the delivery outlived the shutdown"
        );
        // An engage after the stop still starts a delivery, which ends at its
        // first attempt, under the period's first engager: rcpd answered none.
        assert!(
            rcpd.send(&[2; 32]),
            "an engage after the stop started nothing"
        );
        until_task_ends(&rcpd).await;
    }

    /// Whether the captured lines hold exactly two early-end lines, at error,
    /// each for one attempt under `[1; 32]`.
    fn two_early_ends_for_one_attempt(logs: &[&str]) -> Result<(), String> {
        let by = format!("by={}", hex::encode([1u8; 32]));
        match lines_with(logs, &[ENDED_EARLY, "ERROR", "attempts=1", &by]).len() {
            2 => Ok(()),
            n => Err(format!("{n} early-end lines")),
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn a_delivery_rcpd_never_answers_ends_when_the_daemon_shuts_down() {
        stop_an_unanswered_delivery_then_engage_again(Duration::ZERO).await;
        logs_assert(two_early_ends_for_one_attempt);
    }

    /// A mark clears `running` before it writes its end line. Here each
    /// mark writes its line at least 50 ms after it clears `running`, and
    /// the count taken once the delivery's task ends finds both lines.
    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn an_end_line_written_50_ms_after_the_mark_clears_is_counted_once_the_task_ends() {
        let delay = Duration::from_millis(50);
        let started = std::time::Instant::now();
        stop_an_unanswered_delivery_then_engage_again(delay).await;
        logs_assert(two_early_ends_for_one_attempt);
        // `shut_down` awaits the first mark's task and `until_task_ends` the
        // second's, so the span holds both waits.
        assert!(
            started.elapsed() >= 2 * delay,
            "the marks did not wait {delay:?} each before their lines"
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn a_delivery_stopped_mid_attempt_deletes_the_session_it_opened() {
        use Turn::{Answer, Hold};
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Answer, Answer, Hold]).await;
        let rcpd = sender_to(dir.path(), stand_in.addr);
        assert!(rcpd.send(&[1; 32]));
        for kind in &attempt()[..3] {
            assert_eq!(stand_in.next().await.0, *kind);
        }
        within("the delivery stops", rcpd.shut_down()).await;
        match stand_in.requests_so_far().as_slice() {
            [(kind, text)] => {
                assert_eq!(kind, "DELETE", "{text}");
                assert!(text.contains("mcp-session-id: s\r\n"), "{text}");
            }
            other => panic!("after the stop rcpd read {other:#?}"),
        }
        logs_assert(
            |logs| match lines_with(logs, &[ENDED_EARLY, "ERROR"]).len() {
                1 => Ok(()),
                n => Err(format!("{n} early-end lines")),
            },
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn a_delivery_stopped_after_rcpd_answered_with_an_error_logs_its_early_end() {
        use Turn::{Answer, Error};
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![Answer, Answer, Error]).await;
        let mut rcpd = sender_to(dir.path(), stand_in.addr);
        // The wait after the failed attempt outlasts the test.
        rcpd.retry_first = Duration::from_secs(600);
        assert!(rcpd.send(&[1; 32]));
        // rcpd answers the estop call with an error; the session is deleted.
        for kind in attempt() {
            assert_eq!(stand_in.next().await.0, kind);
        }
        within("the delivery stops", rcpd.shut_down()).await;
        assert_eq!(rcpd.owing.running.load(Ordering::Acquire), 0);
        let by = format!("by={}", hex::encode([1u8; 32]));
        logs_assert(|logs| {
            match lines_with(logs, &[ENDED_EARLY, "ERROR", "attempts=1", &by]).len() {
                1 => Ok(()),
                n => Err(format!("{n} early-end lines")),
            }
        });
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn a_resend_stopped_mid_attempt_logs_its_early_end_and_deletes_its_session() {
        use Turn::{Answer, AnswerOnRelease, Hold};
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![
            Answer,
            Answer,
            AnswerOnRelease,
            Answer,
            Answer,
            Answer,
            Hold,
        ])
        .await;
        let rcpd = sender_to(dir.path(), stand_in.addr);
        assert!(rcpd.send(&[1; 32]));
        for kind in &attempt()[..3] {
            assert_eq!(stand_in.next().await.0, *kind);
        }
        // This engage comes during the attempt rcpd answers next, so the
        // delivery sends once more; rcpd holds the resend's call.
        assert!(!rcpd.send(&[2; 32]), "the second engage started a delivery");
        stand_in.release.notify_one();
        for kind in [
            "DELETE",
            "initialize",
            "notifications/initialized",
            "tools/call",
        ] {
            assert_eq!(stand_in.next().await.0, kind);
        }
        within("the delivery stops", rcpd.shut_down()).await;
        match stand_in.requests_so_far().as_slice() {
            [(kind, text)] => {
                assert_eq!(kind, "DELETE", "{text}");
                assert!(text.contains("mcp-session-id: s\r\n"), "{text}");
            }
            other => panic!("after the stop rcpd read {other:#?}"),
        }
        let by = format!("by={}", hex::encode([1u8; 32]));
        logs_assert(|logs| {
            match lines_with(logs, &[ENDED_EARLY, "ERROR", &by, "attempts=2"]).len() {
                1 => Ok(()),
                n => Err(format!("{n} early-end lines for the resend")),
            }
        });
    }

    #[test]
    #[tracing_test::traced_test]
    fn a_delivery_dropped_with_its_runtime_logs_that_rcpd_had_not_answered() {
        use Turn::{Answer, Hold};
        let stand_in_runtime = tokio::runtime::Runtime::new().unwrap();
        let mut stand_in =
            stand_in_runtime.block_on(ScriptedRcpd::start(vec![Answer, Answer, Hold]));
        let delivery_runtime = tokio::runtime::Runtime::new().unwrap();
        let dir = tempfile::tempdir().unwrap();
        let link = link_to(dir.path(), stand_in.addr, 0o600);
        let rcpd = RcpdEstop::new(&link, bare_trust(), delivery_runtime.handle().clone());
        assert!(rcpd.send(&[1; 32]));
        for kind in &attempt()[..3] {
            assert_eq!(stand_in_runtime.block_on(stand_in.next()).0, *kind);
        }
        drop(delivery_runtime);
        assert_eq!(rcpd.owing.running.load(Ordering::Acquire), 0);
        logs_assert(|logs| match lines_with(logs, &[ENDED_EARLY]).as_slice() {
            [line] if line.contains("ERROR") && has(line, "attempts=1") => Ok(()),
            lines => Err(format!("early-end lines: {lines:#?}")),
        });
    }

    /// The runtime's drop waits for `finish`, which runs inside the
    /// delivery's poll; its `Done` ends the period and clears the mark, so
    /// the guard's drop finds the mark gone and logs nothing, whatever it
    /// recorded. The period's engager is cleared only by that `Done`.
    #[test]
    #[tracing_test::traced_test]
    fn a_delivery_rcpd_answered_logs_no_early_end_when_its_runtime_drops_during_finish() {
        use Turn::{Answer, AnswerOnRelease};
        let stand_in_runtime = tokio::runtime::Runtime::new().unwrap();
        let mut stand_in =
            stand_in_runtime.block_on(ScriptedRcpd::start(vec![Answer, Answer, AnswerOnRelease]));
        let delivery_runtime = tokio::runtime::Runtime::new().unwrap();
        let dir = tempfile::tempdir().unwrap();
        let link = link_to(dir.path(), stand_in.addr, 0o600);
        let rcpd = RcpdEstop::new(&link, bare_trust(), delivery_runtime.handle().clone());
        assert!(rcpd.send(&[1; 32]));
        for kind in &attempt()[..3] {
            assert_eq!(stand_in_runtime.block_on(stand_in.next()).0, *kind);
        }
        // `finish` waits for this lock once rcpd has answered, on a worker
        // of the delivery's runtime; the runtime's drop waits for that
        // worker.
        let held = rcpd.owing.period.lock().unwrap();
        stand_in.release.notify_one();
        until_blocking("rcpd's answer is logged", || logs_contain(LATCH_CLOSED));
        let dropping = std::thread::spawn(move || drop(delivery_runtime));
        assert_ne!(
            rcpd.owing.running.load(Ordering::Acquire),
            0,
            "the delivery's mark cleared before finish took the lock"
        );
        drop(held);
        dropping.join().unwrap();
        assert_eq!(rcpd.owing.running.load(Ordering::Acquire), 0);
        assert_eq!(
            rcpd.owing.period.lock().unwrap().engager,
            None,
            "the delivery ended before finish ended its period"
        );
        assert!(
            !logs_contain(ENDED_EARLY),
            "an answered delivery logged an early end"
        );
    }

    #[test]
    #[tracing_test::traced_test]
    fn a_delivery_rcpd_answered_logs_no_early_end_when_its_runtime_drops_during_its_delete() {
        use Turn::{Answer, Hold};
        let stand_in_runtime = tokio::runtime::Runtime::new().unwrap();
        let mut stand_in =
            stand_in_runtime.block_on(ScriptedRcpd::start(vec![Answer, Answer, Answer, Hold]));
        let delivery_runtime = tokio::runtime::Runtime::new().unwrap();
        let dir = tempfile::tempdir().unwrap();
        let link = link_to(dir.path(), stand_in.addr, 0o600);
        let rcpd = RcpdEstop::new(&link, bare_trust(), delivery_runtime.handle().clone());
        assert!(rcpd.send(&[1; 32]));
        // rcpd answers the estop call, then holds the session's `DELETE`.
        for kind in attempt() {
            assert_eq!(stand_in_runtime.block_on(stand_in.next()).0, kind);
        }
        drop(delivery_runtime);
        assert_eq!(rcpd.owing.running.load(Ordering::Acquire), 0);
        assert!(
            !logs_contain(LATCH_CLOSED),
            "the delivery got past its DELETE before the runtime dropped"
        );
        assert!(
            !logs_contain(ENDED_EARLY),
            "a delivery rcpd answered logged an early end during its DELETE"
        );
        assert!(
            !logs_contain(OWED_RESEND),
            "a delivery with no engage since its answered attempt began logged an owed estop"
        );
    }

    /// A delivery engaged by `[1; 32]`, whose runtime is dropped while rcpd,
    /// playing `script`, holds the session `DELETE` of the attempt it
    /// answered, with `[2; 32]` engaged during that attempt: once rcpd has
    /// read the estop call and before it answers when `before_answer`, else
    /// once it has read the `DELETE`. The sender's token file is under `dir`.
    /// Returns the stand-in's runtime, the stand-in and the sender.
    fn dropped_in_the_delete(
        dir: &Path,
        script: Vec<Turn>,
        before_answer: bool,
    ) -> (tokio::runtime::Runtime, ScriptedRcpd, RcpdEstop) {
        let stand_in_runtime = tokio::runtime::Runtime::new().unwrap();
        let mut stand_in = stand_in_runtime.block_on(ScriptedRcpd::start(script));
        let delivery_runtime = tokio::runtime::Runtime::new().unwrap();
        let link = link_to(dir, stand_in.addr, 0o600);
        let rcpd = RcpdEstop::new(&link, bare_trust(), delivery_runtime.handle().clone());
        assert!(rcpd.send(&[1; 32]));
        for kind in &attempt()[..3] {
            assert_eq!(stand_in_runtime.block_on(stand_in.next()).0, *kind);
        }
        if before_answer {
            assert!(!rcpd.send(&[2; 32]), "the second engage started a delivery");
            stand_in.release.notify_one();
        }
        assert_eq!(stand_in_runtime.block_on(stand_in.next()).0, "DELETE");
        if !before_answer {
            assert!(!rcpd.send(&[2; 32]), "the second engage started a delivery");
        }
        drop(delivery_runtime);
        (stand_in_runtime, stand_in, rcpd)
    }

    /// A check that the captured lines hold exactly one owed line, at
    /// error, for the engager `by` and one attempt.
    fn one_owed_line(by: [u8; 32]) -> impl Fn(&[&str]) -> Result<(), String> {
        let by = format!("by={}", hex::encode(by));
        move |logs: &[&str]| match lines_with(logs, &[OWED_RESEND]).as_slice() {
            [line] if has(line, "ERROR") && has(line, &by) && has(line, "attempts=1") => Ok(()),
            lines => Err(format!("owed lines: {lines:#?}")),
        }
    }

    /// Whether the captured lines hold exactly one line, at info, for the
    /// engage by `[2; 32]` that a running delivery covered.
    fn one_covered_engage(logs: &[&str]) -> Result<(), String> {
        let by = format!("by={}", hex::encode([2u8; 32]));
        match lines_with(logs, &["INFO", "already on its way", &by]).len() {
            1 => Ok(()),
            n => Err(format!("{n} lines for the covered engage")),
        }
    }

    /// Check that no delivery runs on `rcpd` and that its period is still
    /// open under `[1; 32]` with two engages counted. Called once the
    /// delivery's runtime has dropped: a `period` lock held across that drop
    /// would block the delivery's mark.
    fn assert_the_period_owes_the_second_engage(rcpd: &RcpdEstop) {
        assert_eq!(rcpd.owing.running.load(Ordering::Acquire), 0);
        assert_eq!(rcpd.owing.engages.load(Ordering::Acquire), 2);
        assert_eq!(
            rcpd.owing.period.lock().unwrap().engager,
            Some(EstopCaller::DeviceKey([1; 32])),
            "the dropped delivery ended its period"
        );
    }

    /// Engage `[3; 32]` on `rcpd`, now on a runtime of its own, and check
    /// that the delivery it starts sends one whole attempt under the open
    /// period's first engager `[1; 32]`. Returns once no delivery runs.
    fn the_next_engage_sends_the_owed_estop(
        stand_in_runtime: &tokio::runtime::Runtime,
        stand_in: &mut ScriptedRcpd,
        rcpd: &mut RcpdEstop,
    ) {
        let runtime = tokio::runtime::Runtime::new().unwrap();
        rcpd.runtime = runtime.handle().clone();
        assert!(rcpd.send(&[3; 32]), "the next engage started no delivery");
        let mut call = String::new();
        for kind in attempt() {
            let (seen, text) = stand_in_runtime.block_on(stand_in.next());
            assert_eq!(seen, kind, "{text}");
            if seen == "tools/call" {
                call = text;
            }
        }
        assert_eq!(
            caller_line(&call),
            format!("{CALLER_HEADER}: iroh:{}", hex::encode([1u8; 32])),
            "{call}"
        );
        until_blocking("the next delivery ends", || {
            rcpd.owing.running.load(Ordering::Acquire) == 0
        });
    }

    /// Whether the captured lines hold exactly one closed-latch line, at
    /// warn, for one attempt under `[1; 32]`, and still exactly one owed line.
    fn one_closed_latch_after_the_owed_line(logs: &[&str]) -> Result<(), String> {
        let by = format!("by={}", hex::encode([1u8; 32]));
        match lines_with(logs, &[LATCH_CLOSED]).as_slice() {
            [line] if has(line, "WARN") && has(line, &by) && has(line, "attempts=1") => {}
            lines => return Err(format!("closed-latch lines: {lines:#?}")),
        }
        one_owed_line([1; 32])(logs)
    }

    #[test]
    #[tracing_test::traced_test]
    fn an_engage_during_the_delete_is_owed_by_a_delivery_dropped_in_it() {
        use Turn::{Answer, Hold};
        let dir = tempfile::tempdir().unwrap();
        let (stand_in_runtime, mut stand_in, mut rcpd) =
            dropped_in_the_delete(dir.path(), vec![Answer, Answer, Answer, Hold], false);
        assert!(
            !logs_contain(LATCH_CLOSED),
            "the delivery got past its DELETE before the runtime dropped"
        );
        assert!(
            !logs_contain(ENDED_EARLY),
            "a delivery rcpd answered logged an early end during its DELETE"
        );
        logs_assert(one_owed_line([1; 32]));
        logs_assert(one_covered_engage);
        assert_the_period_owes_the_second_engage(&rcpd);
        the_next_engage_sends_the_owed_estop(&stand_in_runtime, &mut stand_in, &mut rcpd);
        logs_assert(one_closed_latch_after_the_owed_line);
    }

    #[test]
    #[tracing_test::traced_test]
    fn an_engage_before_rcpd_answers_is_owed_by_a_delivery_dropped_in_its_delete() {
        use Turn::{Answer, AnswerOnRelease, Hold};
        let dir = tempfile::tempdir().unwrap();
        // The engage comes after the attempt read the engage count and before
        // rcpd answers it: the mark records the count the attempt began with,
        // and the count its drop reads holds the engage.
        let (stand_in_runtime, mut stand_in, mut rcpd) = dropped_in_the_delete(
            dir.path(),
            vec![Answer, Answer, AnswerOnRelease, Hold],
            true,
        );
        assert!(
            !logs_contain(LATCH_CLOSED),
            "the delivery got past its DELETE before the runtime dropped"
        );
        assert!(
            !logs_contain(ENDED_EARLY),
            "a delivery rcpd answered logged an early end during its DELETE"
        );
        logs_assert(one_owed_line([1; 32]));
        logs_assert(one_covered_engage);
        assert_the_period_owes_the_second_engage(&rcpd);
        the_next_engage_sends_the_owed_estop(&stand_in_runtime, &mut stand_in, &mut rcpd);
        logs_assert(one_closed_latch_after_the_owed_line);
    }

    /// Blocking tasks that hold threads of a runtime's blocking pool until
    /// [`HeldPool::release`], which its drop also calls, so a failed test
    /// still lets the runtime shut down.
    struct HeldPool {
        release: Arc<(Mutex<bool>, std::sync::Condvar)>,
    }

    impl HeldPool {
        fn release(&self) {
            let (released, wake) = &*self.release;
            *released.lock().unwrap_or_else(PoisonError::into_inner) = true;
            wake.notify_all();
        }
    }

    impl Drop for HeldPool {
        fn drop(&mut self) {
            self.release();
        }
    }

    #[test]
    #[tracing_test::traced_test]
    fn an_engage_after_rcpd_answered_reaches_rcpd_while_the_blocking_pool_is_full() {
        let stand_in_runtime = tokio::runtime::Runtime::new().unwrap();
        let mut stand_in = stand_in_runtime.block_on(ScriptedRcpd::start(vec![]));
        let delivery_runtime = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .max_blocking_threads(2)
            .enable_all()
            .build()
            .unwrap();
        let dir = tempfile::tempdir().unwrap();
        let link = link_to(dir.path(), stand_in.addr, 0o600);
        let rcpd = RcpdEstop::new(&link, bare_trust(), delivery_runtime.handle().clone());
        let pool = HeldPool {
            release: Arc::default(),
        };
        let started = Arc::new(AtomicU64::new(0));
        let holders: Vec<_> = (0..2)
            .map(|_| {
                let release = pool.release.clone();
                let started = started.clone();
                delivery_runtime.spawn_blocking(move || {
                    started.fetch_add(1, Ordering::AcqRel);
                    let (released, wake) = &*release;
                    let released = released.lock().unwrap_or_else(PoisonError::into_inner);
                    let (_released, _) = wake
                        .wait_timeout_while(released, Duration::from_secs(60), |r| !*r)
                        .unwrap_or_else(PoisonError::into_inner);
                })
            })
            .collect();
        until_blocking("both blocking threads are held", || {
            started.load(Ordering::Acquire) == 2
        });
        // Queued behind the two held threads, it runs once they are released.
        let ran = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let probe = {
            let ran = ran.clone();
            delivery_runtime.spawn_blocking(move || ran.store(true, Ordering::Release))
        };
        assert!(rcpd.send(&[1; 32]));
        for kind in attempt() {
            assert_eq!(stand_in_runtime.block_on(stand_in.next()).0, kind);
        }
        until_blocking("rcpd's answer is logged", || logs_contain(LATCH_CLOSED));
        // rcpd has answered the first delivery, and the pool is still full.
        rcpd.send(&[2; 32]);
        let second = stand_in_runtime
            .block_on(async {
                tokio::time::timeout(Duration::from_secs(5), async {
                    let mut kinds = Vec::new();
                    while kinds.last().map(String::as_str) != Some("tools/call") {
                        kinds.push(stand_in.next().await.0);
                    }
                    kinds
                })
                .await
            })
            .expect("the second engage's estop reached rcpd within 5 s");
        assert_eq!(second, attempt()[..3]);
        assert!(
            !ran.load(Ordering::Acquire),
            "the blocking pool was not full when the estop reached rcpd"
        );
        pool.release();
        delivery_runtime.block_on(async {
            for holder in holders {
                within("a held blocking task ends", holder).await.unwrap();
            }
            within("the queued blocking task runs", probe)
                .await
                .unwrap();
        });
        assert!(ran.load(Ordering::Acquire));
        until_blocking("the second delivery ends", || {
            rcpd.owing.running.load(Ordering::Acquire) == 0
        });
        assert!(
            !logs_contain(ENDED_EARLY),
            "an answered delivery logged an early end"
        );
    }

    #[test]
    #[tracing_test::traced_test]
    fn a_delivery_mark_ends_only_the_delivery_it_names_and_logs_an_unanswered_end_or_an_owed_estop()
    {
        let owing = Arc::new(Owing {
            period: Mutex::new(Period {
                engager: Some(EstopCaller::DeviceKey([2; 32])),
                reason: None,
                last_id: 4,
            }),
            engages: AtomicU64::new(1),
            running: AtomicU64::new(2),
            drain_notify: Arc::new(tokio::sync::Notify::new()),
        });
        let mark = |id: u64, answered_at_start: Option<u64>| Running {
            owing: owing.clone(),
            id,
            by: hex::encode([id as u8; 32]),
            attempts: 1,
            answered_at_start,
            line_delay: Duration::ZERO,
        };
        // A delivery that no longer runs leaves the running one alone, even
        // one whose answered attempt began before the engage counted since.
        drop(mark(1, None));
        drop(mark(1, Some(0)));
        assert_eq!(owing.running.load(Ordering::Acquire), 2);
        assert!(!logs_contain(ENDED_EARLY));
        assert!(!logs_contain(OWED_RESEND));
        // The running delivery's mark clears it; an end after an answered
        // attempt that began with every engage counted is quiet.
        drop(mark(2, Some(1)));
        assert_eq!(owing.running.load(Ordering::Acquire), 0);
        assert!(!logs_contain(ENDED_EARLY));
        assert!(!logs_contain(OWED_RESEND));
        owing.running.store(3, Ordering::Release);
        drop(mark(3, None));
        assert_eq!(owing.running.load(Ordering::Acquire), 0);
        assert!(!logs_contain(OWED_RESEND));
        // An answered attempt that began before the one engage counted owes
        // the estop to that engage.
        owing.running.store(4, Ordering::Release);
        drop(mark(4, Some(0)));
        assert_eq!(owing.running.load(Ordering::Acquire), 0);
        logs_assert(one_owed_line([4; 32]));
        let by = format!("by={}", hex::encode([3u8; 32]));
        logs_assert(|logs| match lines_with(logs, &[ENDED_EARLY]).as_slice() {
            [line] if has(line, "ERROR") && has(line, &by) => Ok(()),
            lines => Err(format!("early-end lines: {lines:#?}")),
        });
        assert_eq!(
            owing.period.lock().unwrap().engager,
            Some(EstopCaller::DeviceKey([2; 32])),
            "a delivery's mark ended its period"
        );
    }

    #[test]
    fn finish_ends_the_period_only_when_no_engage_came_during_the_answered_attempt() {
        let owing = Owing {
            period: Mutex::new(Period {
                engager: Some(EstopCaller::DeviceKey([1; 32])),
                reason: None,
                last_id: 5,
            }),
            engages: AtomicU64::new(3),
            running: AtomicU64::new(5),
            drain_notify: Arc::new(tokio::sync::Notify::new()),
        };
        assert_eq!(owing.finish(5, 2), AfterAnswer::Again);
        assert_eq!(owing.running.load(Ordering::Acquire), 5);
        assert_eq!(
            owing.period.lock().unwrap().engager,
            Some(EstopCaller::DeviceKey([1; 32]))
        );
        // Done clears the mark under the lock, so an engage right after it
        // starts a delivery.
        assert_eq!(owing.finish(5, 3), AfterAnswer::Done);
        assert_eq!(owing.running.load(Ordering::Acquire), 0);
        assert_eq!(owing.period.lock().unwrap().engager, None);
        // A mark that names another delivery stays.
        owing.running.store(6, Ordering::Release);
        assert_eq!(owing.finish(5, 3), AfterAnswer::Done);
        assert_eq!(owing.running.load(Ordering::Acquire), 6);
    }

    /// A subscriber that counts every event, at any level.
    struct CountsEvents(Arc<AtomicU64>);

    impl tracing::Subscriber for CountsEvents {
        fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
            true
        }
        fn max_level_hint(&self) -> Option<tracing::level_filters::LevelFilter> {
            Some(tracing::level_filters::LevelFilter::TRACE)
        }
        fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
        fn event(&self, _: &tracing::Event<'_>) {
            self.0.fetch_add(1, Ordering::AcqRel);
        }
        fn enter(&self, _: &tracing::span::Id) {}
        fn exit(&self, _: &tracing::span::Id) {}
    }

    #[test]
    fn finish_writes_no_log_line_while_it_holds_the_period_lock() {
        // A second live dispatcher: each callsite's interest is asked of
        // every dispatcher, so it is never cached as never.
        let _keep = tracing::Dispatch::new(tracing::subscriber::NoSubscriber::default());
        let events = Arc::new(AtomicU64::new(0));
        tracing::subscriber::with_default(CountsEvents(events.clone()), || {
            tracing::warn!("cerulion_remoted: a counted line");
            assert_eq!(events.load(Ordering::Acquire), 1, "the subscriber counts");
            let owing = Owing {
                period: Mutex::new(Period {
                    engager: Some(EstopCaller::DeviceKey([1; 32])),
                    reason: None,
                    last_id: 5,
                }),
                engages: AtomicU64::new(3),
                running: AtomicU64::new(5),
                drain_notify: Arc::new(tokio::sync::Notify::new()),
            };
            assert_eq!(owing.finish(5, 2), AfterAnswer::Again);
            assert_eq!(owing.finish(5, 3), AfterAnswer::Done);
            assert_eq!(owing.running.load(Ordering::Acquire), 0);
        });
        assert_eq!(events.load(Ordering::Acquire), 1, "finish wrote a line");
    }

    /// A subscriber that counts every event, at any level, and each event
    /// written while `owing`'s `period` lock is held.
    struct WatchesPeriod {
        owing: Arc<Owing>,
        events: Arc<AtomicU64>,
        under_lock: Arc<AtomicU64>,
    }

    impl tracing::Subscriber for WatchesPeriod {
        fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
            true
        }
        fn max_level_hint(&self) -> Option<tracing::level_filters::LevelFilter> {
            Some(tracing::level_filters::LevelFilter::TRACE)
        }
        fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
        fn event(&self, _: &tracing::Event<'_>) {
            self.events.fetch_add(1, Ordering::AcqRel);
            if matches!(
                self.owing.period.try_lock(),
                Err(std::sync::TryLockError::WouldBlock)
            ) {
                self.under_lock.fetch_add(1, Ordering::AcqRel);
            }
        }
        fn enter(&self, _: &tracing::span::Id) {}
        fn exit(&self, _: &tracing::span::Id) {}
    }

    /// Run `send(engager)` on `rcpd` under a [`WatchesPeriod`] and return
    /// its answer, the events written on this thread and how many of them
    /// were written while `period` was held.
    fn send_watched(rcpd: &RcpdEstop, engager: [u8; 32]) -> (bool, u64, u64) {
        let events = Arc::new(AtomicU64::new(0));
        let under_lock = Arc::new(AtomicU64::new(0));
        let watch = WatchesPeriod {
            owing: rcpd.owing.clone(),
            events: events.clone(),
            under_lock: under_lock.clone(),
        };
        let started = tracing::subscriber::with_default(watch, || rcpd.send(&engager));
        (
            started,
            events.load(Ordering::Acquire),
            under_lock.load(Ordering::Acquire),
        )
    }

    #[test]
    fn a_late_handle_store_from_an_older_delivery_leaves_the_newer_handle_in_the_slot() {
        let stand_in_runtime = tokio::runtime::Runtime::new().unwrap();
        let mut stand_in = stand_in_runtime.block_on(ScriptedRcpd::start(vec![]));
        let delivery_runtime = tokio::runtime::Runtime::new().unwrap();
        let dir = tempfile::tempdir().unwrap();
        let link = link_to(dir.path(), stand_in.addr, 0o600);
        let rcpd = RcpdEstop::new(&link, bare_trust(), delivery_runtime.handle().clone());
        let mut held = rcpd.task.lock().unwrap();
        std::thread::scope(|scope| {
            let sending = scope.spawn(|| rcpd.send(&[1; 32]));
            // The stand-in reads `initialize` only once the spawn has run, so
            // `send` is past the spawn and waits for the slot's lock.
            let first = stand_in_runtime.block_on(within("the first request", stand_in.next()));
            assert_eq!(first.0, "initialize");
            *held = Some((2, delivery_runtime.spawn(async {})));
            drop(held);
            assert!(sending.join().unwrap());
        });
        assert_eq!(
            rcpd.task.lock().unwrap().as_ref().map(|(id, _)| *id),
            Some(2),
            "a late store from delivery 1 replaced delivery 2's handle"
        );
        for kind in &attempt()[1..] {
            assert_eq!(
                stand_in_runtime
                    .block_on(within("a request", stand_in.next()))
                    .0,
                *kind
            );
        }
        until_blocking("the delivery ends", || {
            rcpd.owing.running.load(Ordering::Acquire) == 0
        });
    }

    #[test]
    fn send_writes_no_log_line_while_it_holds_the_period_lock() {
        // A second live dispatcher: each callsite's interest is asked of
        // every dispatcher, so it is never cached as never.
        let _keep = tracing::Dispatch::new(tracing::subscriber::NoSubscriber::default());
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let mut stand_in = runtime.block_on(ScriptedRcpd::start(vec![Turn::AnswerOnRelease]));
        let dir = tempfile::tempdir().unwrap();
        let link = link_to(dir.path(), stand_in.addr, 0o600);
        let rcpd = RcpdEstop::new(&link, bare_trust(), runtime.handle().clone());
        // A started delivery writes nothing on the engaging thread.
        assert_eq!(send_watched(&rcpd, [1; 32]), (true, 0, 0));
        assert_eq!(runtime.block_on(stand_in.next()).0, "initialize");
        // rcpd holds its answer, so the delivery still runs: the covered
        // engage writes its line once the lock is released.
        assert_eq!(send_watched(&rcpd, [2; 32]), (false, 1, 0));
        stand_in.release.notify_one();
        runtime.block_on(until_delivered(&rcpd));
        // On a runtime that has shut down, the spawn drops the delivery,
        // whose mark writes its early-end line on the sending thread. That
        // send runs on a thread of its own: a mark dropped while `send` holds
        // `period` blocks its thread on that lock, and the bounded wait below
        // fails.
        let gone = tokio::runtime::Runtime::new().unwrap();
        let handle = gone.handle().clone();
        drop(gone);
        let late = RcpdEstop::new(&link, bare_trust(), handle);
        let owing = late.owing.clone();
        let (answered, answer) = std::sync::mpsc::channel();
        let sending = std::thread::spawn(move || {
            let _ = answered.send(send_watched(&late, [3; 32]));
        });
        let answer = match answer.recv_timeout(Duration::from_secs(20)) {
            Ok(answer) => answer,
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                panic!("send dropped a delivery's mark while it held the period lock")
            }
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                panic!("the send panicked before it answered")
            }
        };
        sending.join().unwrap();
        assert_eq!(answer, (true, 1, 0));
        assert_eq!(owing.running.load(Ordering::Acquire), 0);
    }

    #[test]
    fn a_delivery_mark_writes_its_end_line_with_the_period_lock_released() {
        // A second live dispatcher: each callsite's interest is asked of
        // every dispatcher, so it is never cached as never.
        let _keep = tracing::Dispatch::new(tracing::subscriber::NoSubscriber::default());
        // Unset, the mark writes its early-end line; set to a count below
        // the two engages, its owed line.
        for answered_at_start in [None, Some(1)] {
            let owing = Arc::new(Owing {
                period: Mutex::new(Period::default()),
                engages: AtomicU64::new(2),
                running: AtomicU64::new(7),
                drain_notify: Arc::new(tokio::sync::Notify::new()),
            });
            let events = Arc::new(AtomicU64::new(0));
            let under_lock = Arc::new(AtomicU64::new(0));
            let watch = WatchesPeriod {
                owing: owing.clone(),
                events: events.clone(),
                under_lock: under_lock.clone(),
            };
            let mark = Running {
                owing: owing.clone(),
                id: 7,
                by: hex::encode([7u8; 32]),
                attempts: 1,
                answered_at_start,
                line_delay: Duration::ZERO,
            };
            tracing::subscriber::with_default(watch, || drop(mark));
            assert_eq!(
                (
                    events.load(Ordering::Acquire),
                    under_lock.load(Ordering::Acquire)
                ),
                (1, 0),
                "{answered_at_start:?}: the lines the mark wrote, and those under the lock"
            );
            assert_eq!(owing.running.load(Ordering::Acquire), 0);
        }
    }

    struct NoCapture;

    impl crate::flashback::EstopCaptureAsk for NoCapture {
        fn ask(&self, _by: &str) {}
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn an_engager_that_is_not_a_device_key_engages_and_sends_nothing() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        let rcpd = Arc::new(sender_to(dir.path(), stand_in.addr));
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        let verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(rcpd.clone());
        let caller = CallerIdentity::verified("not-a-key");
        let answer = verb
            .execute_with_caller(&caller, &json!({}))
            .expect("the engage answers");
        assert_eq!(answer["engaged"], json!(true), "{answer}");
        assert!(lease.holds(), "the engage did not engage the latch");
        assert_eq!(rcpd.owing.engages.load(Ordering::Acquire), 0);
        assert_eq!(rcpd.owing.running.load(Ordering::Acquire), 0);
        assert!(stand_in.requests_so_far().is_empty());
        logs_assert(|logs| {
            match lines_with(logs, &["WARN", "the engager is not a device key"]).len() {
                1 => Ok(()),
                n => Err(format!("{n} not-a-device-key lines")),
            }
        });
    }

    /// A log writer that holds the line containing `needle` until `release`
    /// is set, at most 60 s, and sets `held` while it waits.
    #[derive(Clone)]
    struct HoldsALine {
        needle: &'static str,
        held: Arc<std::sync::atomic::AtomicBool>,
        release: Arc<(Mutex<bool>, std::sync::Condvar)>,
    }

    impl std::io::Write for HoldsALine {
        fn write(&mut self, line: &[u8]) -> std::io::Result<usize> {
            if String::from_utf8_lossy(line).contains(self.needle) {
                self.held.store(true, Ordering::SeqCst);
                let (released, wake) = &*self.release;
                let released = released.lock().unwrap();
                let (_released, _) = wake
                    .wait_timeout_while(released, Duration::from_secs(60), |r| !*r)
                    .unwrap();
            }
            Ok(line.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn a_blocked_engaged_line_does_not_hold_the_estop_to_rcpd() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        let rcpd = Arc::new(sender_to(dir.path(), stand_in.addr));
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        let verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(rcpd.clone());
        let writer = HoldsALine {
            needle: "e-stop ENGAGED",
            held: Arc::default(),
            release: Arc::default(),
        };
        let (held, release) = (writer.held.clone(), writer.release.clone());
        // The verb runs on a thread whose log writer holds the ENGAGED line.
        let engaging = std::thread::spawn(move || {
            let subscriber = tracing_subscriber::fmt()
                .with_ansi(false)
                .with_writer(move || writer.clone())
                .finish();
            tracing::subscriber::with_default(subscriber, || {
                let caller = CallerIdentity::verified(hex::encode([7u8; 32]));
                verb.execute_with_caller(&caller, &json!({}))
            })
        });
        until_blocking("the ENGAGED line is held", || held.load(Ordering::SeqCst));
        // The estop reaches rcpd while that line is still held.
        for kind in &attempt()[..3] {
            assert_eq!(stand_in.next().await.0, *kind);
        }
        assert!(!engaging.is_finished(), "the ENGAGED line was not held");
        {
            let (released, wake) = &*release;
            *released.lock().unwrap() = true;
            wake.notify_all();
        }
        let answer = engaging.join().unwrap().expect("the engage answers");
        assert_eq!(answer["engaged"], json!(true), "{answer}");
        until_delivered(&rcpd).await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_engage_is_counted_before_its_delivery_starts() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        let rcpd = Arc::new(sender_to(dir.path(), stand_in.addr));
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        let verb = Arc::new(
            crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
                lease.clone(),
                Arc::new(NoCapture),
            )
            .with_rcpd_estop(rcpd.clone()),
        );
        let engaging = {
            let held = lease.lock().unwrap();
            let engage = verb.clone();
            let engaging = std::thread::spawn(move || {
                let caller = CallerIdentity::verified(hex::encode([7u8; 32]));
                engage.execute_with_caller(&caller, &json!({}))
            });
            until_blocking("the engage is counted", || lease.engage_pending());
            assert_eq!(rcpd.owing.running.load(Ordering::Acquire), 0);
            assert_eq!(rcpd.owing.engages.load(Ordering::Acquire), 0);
            drop(held);
            engaging
        };
        let answer = engaging.join().unwrap().expect("the engage answers");
        assert_eq!(answer["engaged"], json!(true), "{answer}");
        assert_eq!(stand_in.next().await.0, "initialize");
        until_delivered(&rcpd).await;
    }

    #[cfg(unix)]
    #[tokio::test(flavor = "multi_thread")]
    #[tracing_test::traced_test]
    async fn an_engage_whose_rcpd_token_fails_its_check_engages_and_sends_once_it_passes() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        // A token file its group can read fails the check.
        let link = link_to(dir.path(), listener.local_addr().unwrap(), 0o640);
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        let rcpd = Arc::new(RcpdEstop::new(
            &link,
            bare_trust(),
            tokio::runtime::Handle::current(),
        ));
        let verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(rcpd.clone());
        let engager = CallerIdentity::verified(hex::encode([7u8; 32]));
        let answer = verb
            .execute_with_caller(&engager, &json!({}))
            .expect("the engage answers");
        assert_eq!(answer["engaged"], json!(true), "{answer}");
        assert_eq!(
            lease.lock().unwrap().estop(),
            &EstopState::Engaged {
                by: hex::encode([7u8; 32])
            }
        );
        // The first attempt fails the check, and says why.
        let by = format!("by={}", hex::encode([7u8; 32]));
        within("the failed check is logged", async {
            while !logs_contain(ATTEMPT_FAILED) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await;
        logs_assert(
            |logs| match lines_with(logs, &[ATTEMPT_FAILED, "WARN"]).as_slice() {
                [line]
                    if has(line, &by)
                        && has(line, "attempts=1")
                        && line.contains("has mode 640") =>
                {
                    Ok(())
                }
                lines => Err(format!("failure lines: {lines:#?}")),
            },
        );
        // Once the file passes its check, the estop reaches rcpd with no
        // second engage.
        std::fs::set_permissions(&link.token_file, std::fs::Permissions::from_mode(0o600)).unwrap();
        let (_conn, _) = within("the estop reaches rcpd", listener.accept())
            .await
            .unwrap();
    }

    #[tokio::test]
    async fn only_the_daemon_given_an_rcp_link_sends_its_estop_to_rcpd() {
        use crate::host::OpsHost;
        let link = RcpLink::under(Path::new("unused-state-dir"));
        let shared = bare_trust();
        assert!(
            matches!(
                OpsHost::Embedded.with_rcpd_estop(Some(&link), &shared),
                OpsHost::Embedded
            ),
            "a library host got an rcpd e-stop sender"
        );
        assert!(matches!(
            OpsHost::daemon().with_rcpd_estop(None, &shared),
            OpsHost::Daemon { rcpd: None, .. }
        ));
        let daemon = OpsHost::daemon().with_rcpd_estop(Some(&link), &shared);
        assert!(
            matches!(daemon, OpsHost::Daemon { rcpd: Some(_), .. }),
            "the daemon with an rcp link sends no estop to rcpd"
        );
        assert!(daemon.rcpd_estop().is_some(), "the daemon cannot stop it");
        assert!(OpsHost::Embedded.rcpd_estop().is_none());
    }

    #[test]
    fn rcpds_error_text_is_sanitized_where_it_enters_the_reason() {
        let answer =
            br#"{"jsonrpc":"2.0","id":1,"error":{"code":-32602,"message":"bad\u001b[2Jcaller"}}"#;
        assert_eq!(
            rpc_result(answer, "estop"),
            Err("rcpd answered estop with error -32602: bad\u{fffd}[2Jcaller".to_string())
        );
        let answer = br#"{"jsonrpc":"2.0","id":1,"result":{"isError":false}}"#;
        assert_eq!(rpc_result(answer, "estop"), Ok(json!({ "isError": false })));
        let refused = json!({ "isError": true,
                              "content": [{ "type": "text", "text": "no\u{7}pe" }] });
        assert_eq!(
            estop_outcome(&refused),
            Err("rcpd's estop answered an error: no\u{fffd}pe".to_string())
        );
        let answered = |body: &str| json!({ "content": [{ "type": "text", "text": body }] });
        assert_eq!(
            estop_outcome(&answered(r#"{"estopped":true,"graph_acknowledged":true}"#)),
            Ok(true)
        );
        assert_eq!(
            estop_outcome(&answered(r#"{"estopped":true,"graph_acknowledged":false}"#)),
            Ok(false)
        );
        assert_eq!(
            estop_outcome(&answered("not\u{1b}json")),
            Err("rcpd's estop answer does not say estopped: not\u{fffd}json".to_string())
        );
    }

    fn write_token(dir: &Path, token: &str) -> PathBuf {
        let path = dir.join(RCP_TOKEN_FILENAME);
        crate::private_file::write_private_atomic(&path, token.as_bytes()).unwrap();
        path
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn stalled_latch_persistence_does_not_delay_estop_delivery_to_rcpd() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        let latch_path = dir.path().join("estop.latch");
        let entered = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let release = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(1_000_000),
        )
        .with_on_persist_for_test({
            let (entered, release) = (entered.clone(), release.clone());
            move || {
                entered.store(true, Ordering::SeqCst);
                let (lock, wake) = &*release;
                let guard = lock.lock().unwrap();
                let _ = wake
                    .wait_timeout_while(guard, Duration::from_secs(30), |released| !*released)
                    .unwrap();
            }
        });
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr: stand_in.addr,
                token_file: write_token(dir.path(), "token"),
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));
        let verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(rcpd.clone());

        let engaging = std::thread::spawn(move || {
            let caller = CallerIdentity::verified(hex::encode([7u8; 32]));
            verb.execute_with_caller(&caller, &json!({}))
        });

        until_blocking("persistence hook is held", || {
            entered.load(Ordering::SeqCst)
        });
        // The e-stop reaches rcpd while latch persistence is still stalled on disk!
        for kind in &attempt()[..3] {
            assert_eq!(stand_in.next().await.0, *kind);
        }
        assert!(
            !engaging.is_finished(),
            "persistence hook was not still stalled when estop reached rcpd"
        );
        {
            let (lock, wake) = &*release;
            *lock.lock().unwrap() = true;
            wake.notify_all();
        }
        let answer = engaging.join().unwrap().expect("engage answers");
        assert_eq!(answer["engaged"], json!(true));
        assert!(
            latch_path.exists(),
            "estop.latch written once disk unstalls"
        );
        until_delivered(&rcpd).await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn stale_engage_generation_after_clear_sync_never_relatches_rcpd() {
        let dir = tempfile::tempdir().unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path,
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr,
                token_file: write_token(dir.path(), "token"),
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));

        // Engage admitted at generation 1, paused before calling rcpd.send_for_generation.
        let (_, gen1) = lease.engage_in_memory(&hex::encode([1u8; 32]));
        assert_eq!(gen1, 1);

        // Authorized clear commits at seen_seq = 1 and fences cleared_through_gen = 1.
        let cleared = lease.clear().unwrap();
        assert_eq!(cleared.seen_seq, 1);
        let rcpd_for_clear = rcpd.clone();
        let lease_for_clear = lease.clone();
        let _ = tokio::task::spawn_blocking(move || {
            let in_flight = rcpd_for_clear.in_flight_guard();
            rcpd_for_clear.clear_sync_with_wait(
                &[2u8; 32],
                "cleared",
                cleared.seen_seq,
                &lease_for_clear,
                ClearSyncOptions {
                    clear_wait: Duration::from_millis(50),
                    shutdown: None,
                    in_flight,
                },
            )
        })
        .await
        .unwrap();

        // Now the paused gen-1 engage resumes and attempts to register with rcpd.
        assert!(
            !rcpd.send_for_generation(&[1u8; 32], gen1),
            "stale gen-1 engage must be dropped after gen-1 clear"
        );
        assert!(!rcpd.is_owing(), "no delivery started for stale gen-1");
        rcpd.shut_down().await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn timed_out_clear_sync_with_concurrent_engage_restores_estop_on_rcpd() {
        let dir = tempfile::tempdir().unwrap();
        // First connection hangs (triggers clear_sync timeout); subsequent
        // connections are accepted by a live stand-in that observes the restored estop.
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path,
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr,
                token_file: write_token(dir.path(), "token"),
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));

        let (_, gen1) = lease.engage_in_memory(&hex::encode([1u8; 32]));
        let cleared = lease.clear().unwrap();
        assert_eq!(cleared.seen_seq, gen1);

        // Hold the first incoming connection (the clear's initialize) silently so
        // clear_sync hits its short internal timeout, while a concurrent engage
        // arrives mid-flight.
        let lease_for_engage = lease.clone();
        let accept_task = tokio::spawn(async move {
            let (_stalled_clear_conn, _) = listener.accept().await.unwrap();
            // Concurrent engage arrives while clear_sync is stalled!
            let _ = lease_for_engage.engage_in_memory(&hex::encode([9u8; 32]));
            // Once clear_sync's internal timeout fires, its RestoreOnOvertake
            // guard must start a fresh estop delivery to rcpd!
            let (restored_conn, _) = within("restored estop connects", listener.accept())
                .await
                .unwrap();
            drop(restored_conn);
            drop(_stalled_clear_conn);
        });

        let rcpd_for_clear = rcpd.clone();
        let lease_for_clear = lease.clone();
        let status = tokio::task::spawn_blocking(move || {
            let in_flight = rcpd_for_clear.in_flight_guard();
            rcpd_for_clear.clear_sync_with_wait(
                &[2u8; 32],
                "cleared",
                cleared.seen_seq,
                &lease_for_clear,
                ClearSyncOptions {
                    clear_wait: Duration::from_millis(150),
                    shutdown: None,
                    in_flight,
                },
            )
        })
        .await
        .unwrap();
        assert!(!status.cleared, "overtaken clear must not report cleared");
        within("restored estop task", accept_task).await.unwrap();
        rcpd.shut_down().await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn rcp_estop_reaches_rcpd_immediately_but_waits_for_latch_save_before_replying() {
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        let latch_path = dir.path().join("estop.latch");
        let entered = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let release = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(1_000_000),
        )
        .with_on_persist_for_test({
            let (entered, release) = (entered.clone(), release.clone());
            move || {
                entered.store(true, Ordering::SeqCst);
                let (lock, wake) = &*release;
                let guard = lock.lock().unwrap();
                let _ = wake
                    .wait_timeout_while(guard, Duration::from_secs(30), |done| !*done)
                    .unwrap();
            }
        });
        let link = RcpLink {
            addr: stand_in.addr,
            token_file: write_token(dir.path(), "token"),
            limits: RcpLimits::default(),
        };
        let plane = Arc::new(RcpPlane::new(link, bare_trust(), lease));
        let caller = format!("iroh:{}", hex::encode([3u8; 32]));
        let upstream = Arc::new(Upstream {
            addr: stand_in.addr,
            head_timeout: Duration::from_secs(5),
            token: "token".to_string(),
            caller: caller.clone(),
            session_id: Mutex::new(None),
            protocol: Mutex::new(None),
            lost: Notify::new(),
        });
        let (tx, mut rx) = mpsc::channel::<Outbound>(8);
        let out = Outlet {
            tx,
            budget: Arc::new(Semaphore::new(64 * 1024)),
            capacity: 64 * 1024,
        };
        let check = Arc::new(SendCheck {
            plane: plane.clone(),
            device_key: [3u8; 32],
            caller: caller.clone(),
        });
        let canonical = serde_json::to_vec(&json!({
            "jsonrpc": "2.0",
            "id": 7,
            "method": "tools/call",
            "params": { "name": ESTOP_TOOL, "arguments": { "reason": "rcp test" } }
        }))
        .unwrap();
        let message = RcpMessage {
            class: RcpClass::Estop,
            method: "tools/call".to_string(),
            id: Some(json!(7)),
            canonical,
        };

        // Engage in memory and schedule coalesced persistence (stalled in hook).
        let estop_gen = engage_estop_for_rcp(&plane.lease, &caller);
        until_blocking("coalesced persist hook entered", || {
            entered.load(Ordering::SeqCst)
        });

        let (head_in, _head) = watch::channel(());
        let relay_task = tokio::spawn(forward_and_relay(
            upstream,
            message,
            out,
            check,
            None,
            head_in,
            Some(estop_gen),
            None,
            None,
        ));

        // Downstream delivery reaches rcpd immediately while disk save is stalled.
        let (seen_kind, _) = within("estop reaches rcpd", stand_in.next()).await;
        assert_eq!(seen_kind, "tools/call");

        // The caller must NOT receive a success reply before estop.latch is saved.
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(
            rx.try_recv().is_err(),
            "rcp estop success reply must wait for estop.latch persistence"
        );
        assert!(!latch_path.exists());

        // Unblock disk persistence: latch is written and caller receives success.
        {
            let (lock, wake) = &*release;
            *lock.lock().unwrap() = true;
            wake.notify_all();
        }
        let outbound = within("caller receives reply", rx.recv())
            .await
            .expect("outbound reply");
        let reply: Value = serde_json::from_slice(&outbound.frame).unwrap();
        assert_eq!(reply["id"], json!(7));
        assert!(reply.get("result").is_some(), "expected result: {reply}");
        assert!(latch_path.exists(), "estop.latch must exist before reply");
        within("relay task finishes", relay_task).await.unwrap();
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn rcp_estop_returns_error_reply_when_latch_persistence_fails() {
        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        // Put a directory at `estop.latch` so atomic rename fails with EISDIR.
        let latch_path = dir.path().join("estop.latch");
        std::fs::create_dir(&latch_path).unwrap();
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        let link = RcpLink {
            addr: stand_in.addr,
            token_file: write_token(dir.path(), "token"),
            limits: RcpLimits::default(),
        };
        let plane = Arc::new(RcpPlane::new(link, bare_trust(), lease));
        let caller = format!("iroh:{}", hex::encode([4u8; 32]));
        let upstream = Arc::new(Upstream {
            addr: stand_in.addr,
            head_timeout: Duration::from_secs(5),
            token: "token".to_string(),
            caller: caller.clone(),
            session_id: Mutex::new(None),
            protocol: Mutex::new(None),
            lost: Notify::new(),
        });
        let (tx, mut rx) = mpsc::channel::<Outbound>(8);
        let out = Outlet {
            tx,
            budget: Arc::new(Semaphore::new(64 * 1024)),
            capacity: 64 * 1024,
        };
        let check = Arc::new(SendCheck {
            plane: plane.clone(),
            device_key: [4u8; 32],
            caller: caller.clone(),
        });
        let canonical = serde_json::to_vec(&json!({
            "jsonrpc": "2.0",
            "id": 9,
            "method": "tools/call",
            "params": { "name": ESTOP_TOOL, "arguments": { "reason": "fail persist" } }
        }))
        .unwrap();
        let message = RcpMessage {
            class: RcpClass::Estop,
            method: "tools/call".to_string(),
            id: Some(json!(9)),
            canonical,
        };

        let estop_gen = engage_estop_for_rcp(&plane.lease, &caller);
        let (head_in, _head) = watch::channel(());
        let relay_task = tokio::spawn(forward_and_relay(
            upstream,
            message,
            out,
            check,
            None,
            head_in,
            Some(estop_gen),
            None,
            None,
        ));

        // Downstream delivery still reaches rcpd immediately and memory stays engaged.
        let (seen_kind, _) = within("estop reaches rcpd", stand_in.next()).await;
        assert_eq!(seen_kind, "tools/call");
        assert!(plane.lease.holds());

        // Caller gets an upstream error instead of false durable success.
        let outbound = within("caller receives error reply", rx.recv())
            .await
            .expect("outbound reply");
        let reply: Value = serde_json::from_slice(&outbound.frame).unwrap();
        assert_eq!(reply["id"], json!(9));
        assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
        assert!(
            reply["error"]["message"]
                .as_str()
                .unwrap_or("")
                .contains("estop.latch"),
            "unexpected error reply: {reply}"
        );
        within("relay task finishes", relay_task).await.unwrap();
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn engage_estop_verb_reports_persist_failure_while_stopping_memory_and_rcpd() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;

        let dir = tempfile::tempdir().unwrap();
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        // Put a directory at `estop.latch` so atomic rename fails with EISDIR.
        let latch_path = dir.path().join("estop.latch");
        std::fs::create_dir(&latch_path).unwrap();
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path,
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr: stand_in.addr,
                token_file: write_token(dir.path(), "token"),
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));
        let verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(rcpd.clone());

        let err = tokio::task::spawn_blocking(move || {
            let caller = CallerIdentity::verified(hex::encode([8u8; 32]));
            verb.execute_with_caller(&caller, &json!({ "reason": "disk full" }))
        })
        .await
        .unwrap()
        .expect_err("engage-estop must not hide a failed latch save");
        let msg = err.to_string();
        assert!(
            msg.contains("estop.latch"),
            "error must report failed latch save: {msg}"
        );
        // In-memory latch stays engaged and downstream rcpd stop still arrives.
        assert!(lease.holds(), "in-memory latch must remain engaged");
        for kind in &attempt()[..3] {
            assert_eq!(stand_in.next().await.0, *kind);
        }
        until_delivered(&rcpd).await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn concurrent_engage_during_clear_estop_rcpd_sync_wins_locally_and_reengages_rcpd() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;

        let dir = tempfile::tempdir().unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr,
                token_file: write_token(dir.path(), "token"),
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());

        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        let clearer = CallerIdentity::verified(hex::encode([0x41u8; 32]));
        let engager = CallerIdentity::verified(hex::encode([0x42u8; 32]));
        lease.engage_with_reason(&engager.id, "initial stop");
        notifier.sync();
        assert!(lease.holds());
        assert!(latch_path.exists());

        let engage_verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_estop_notifier(Arc::clone(&notifier))
        .with_rcpd_estop(Arc::clone(&rcpd));
        let clear_verb = crate::pairing_verbs::ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_rcpd_estop(Arc::clone(&rcpd))
            .with_shutdown_flag(gate.flag());

        // Deterministic barrier: accept clear_sync's TCP connection, then run a
        // real concurrent `engage-estop`, then drop the stalled clear connection
        // and serve the MCP handshake + `tools/call` `estop` on the stand-in
        // until the delivery completes.
        let engager_bg = engager.clone();
        let saw_estop_call = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let saw_estop_call_srv = Arc::clone(&saw_estop_call);
        let saw_estop_clear = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let saw_estop_clear_srv = Arc::clone(&saw_estop_clear);
        let (stop_srv_tx, mut stop_srv_rx) = tokio::sync::oneshot::channel::<()>();
        let server_task = tokio::spawn(async move {
            use tokio::io::{AsyncReadExt, AsyncWriteExt};

            let (clear_conn, _) = within("clear_sync connects", listener.accept())
                .await
                .unwrap();
            let engage_reply = tokio::task::spawn_blocking(move || {
                engage_verb.execute_with_caller(
                    &engager_bg,
                    &json!({ "reason": "concurrent stop during clear_sync" }),
                )
            })
            .await
            .unwrap()
            .expect("concurrent engage-estop must succeed");
            assert_eq!(engage_reply["engaged"], true);
            drop(clear_conn);

            loop {
                tokio::select! {
                    _ = &mut stop_srv_rx => break,
                    accepted = listener.accept() => {
                        let Ok((mut stream, _)) = accepted else { break };
                        let saw_estop_call = Arc::clone(&saw_estop_call_srv);
                        let saw_estop_clear = Arc::clone(&saw_estop_clear_srv);
                        tokio::spawn(async move {
                            let mut buf = Vec::with_capacity(1024);
                            let mut tmp = [0u8; 1024];
                            let header_end = loop {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    return;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                                if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                                    break pos + 4;
                                }
                            };
                            let headers = String::from_utf8_lossy(&buf[..header_end]);
                            let content_len: usize = headers
                                .lines()
                                .find_map(|line| {
                                    let (k, v) = line.split_once(':')?;
                                    k.eq_ignore_ascii_case("content-length")
                                        .then(|| v.trim().parse().ok())
                                        .flatten()
                                })
                                .unwrap_or(0);
                            while buf.len() < header_end + content_len {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    break;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                            }
                            let req = String::from_utf8_lossy(&buf).to_string();
                            if req.starts_with("DELETE ") {
                                let _ = stream
                                    .write_all(b"HTTP/1.1 200 OK\r\ncontent-length: 0\r\n\r\n")
                                    .await;
                                return;
                            }
                            let body_bytes = &buf[header_end..buf.len().min(header_end + content_len)];
                            let Ok(rpc) = serde_json::from_slice::<Value>(body_bytes) else {
                                return;
                            };
                            match rpc.get("method").and_then(Value::as_str) {
                                Some("initialize") => {
                                    let body = r#"{"jsonrpc":"2.0","id":0,"result":{"protocolVersion":"2025-11-25"}}"#;
                                    let resp = format!(
                                        "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\nmcp-session-id: s1\r\ncontent-length: {}\r\n\r\n{}",
                                        body.len(),
                                        body
                                    );
                                    let _ = stream.write_all(resp.as_bytes()).await;
                                }
                                Some("notifications/initialized") => {
                                    let _ = stream
                                        .write_all(b"HTTP/1.1 202 Accepted\r\ncontent-length: 0\r\n\r\n")
                                        .await;
                                }
                                Some("tools/call") => {
                                    let tool = rpc.pointer("/params/name").and_then(Value::as_str);
                                    if tool == Some(ESTOP_CLEAR_TOOL) {
                                        saw_estop_clear.store(true, Ordering::SeqCst);
                                    }
                                    assert_eq!(
                                        tool,
                                        Some(ESTOP_TOOL),
                                        "expected tools/call with name estop, got: {rpc}"
                                    );
                                    saw_estop_call.store(true, Ordering::SeqCst);
                                    let body = r#"{"jsonrpc":"2.0","id":1,"result":{"content":[{"type":"text","text":"{\"estopped\":true,\"graph_acknowledged\":true}"}]}}"#;
                                    let resp = format!(
                                        "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                        body.len(),
                                        body
                                    );
                                    let _ = stream.write_all(resp.as_bytes()).await;
                                }
                                _ => {}
                            }
                        });
                    }
                }
            }
        });

        let clear_reply = tokio::task::spawn_blocking(move || {
            clear_verb.execute_with_caller(&clearer, &json!({ "reason": "clear" }))
        })
        .await
        .unwrap()
        .expect("committed clear returns reply with rcpd_cleared=false when overtaken");

        until_delivered(&rcpd).await;
        let _ = stop_srv_tx.send(());
        within("concurrent engage and rcpd re-engage", server_task)
            .await
            .unwrap();
        assert!(
            saw_estop_call.load(Ordering::SeqCst),
            "stand-in rcpd must receive and answer tools/call estop"
        );
        assert!(
            !saw_estop_clear.load(Ordering::SeqCst),
            "overtaken clear_sync must not send estop_clear"
        );
        assert!(
            !rcpd.is_owing(),
            "rcpd estop delivery must complete after stand-in answers"
        );
        assert_eq!(
            clear_reply["rcpd_cleared"], false,
            "overtaken clear_sync must not claim rcpd_cleared=true: {clear_reply}"
        );
        assert!(
            lease.holds(),
            "newer engage-estop must leave local latch engaged"
        );
        assert!(
            latch_path.exists(),
            "newer engage-estop must leave estop.latch persisted on disk"
        );
        assert_eq!(
            observed.lock().unwrap().last().copied(),
            Some(true),
            "embedded notifier must end engaged (true)"
        );
        rcpd.shut_down().await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn daemon_restart_after_exit_during_clear_sync_reconciles_engaged_latch_to_rcpd() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;

        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let token_file = write_token(dir.path(), "token");

        // Sub-case A: clear committed (estop.latch unlinked) and daemon exits
        // mid-clear_sync with no newer engage -> disk is clear, restarted daemon
        // boots clear, and rcpd stayed engaged (never released without local clear).
        let lease_a = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        let engager = CallerIdentity::verified(hex::encode([0x51u8; 32]));
        lease_a.engage_with_reason(&engager.id, "pre-crash stop");
        let outcome = lease_a.clear().unwrap();
        assert!(outcome.was_engaged);
        assert!(!latch_path.exists());
        let restarted_a = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(2_000_000),
        );
        assert!(
            !restarted_a.holds(),
            "restarted daemon reflects committed disk clear"
        );

        // Sub-case B: a newer engage-estop persists `estop.latch` while a prior
        // clear_sync is in flight, then the daemon exits before rcpd delivery
        // completes -> restarted daemon loads `estop.latch` engaged and startup
        // `rcpd.send_startup(...)` reconciles rcpd back to engaged.
        let engage_verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            restarted_a.clone(),
            Arc::new(NoCapture),
        );
        let engaged = engage_verb
            .execute_with_caller(&engager, &json!({ "reason": "engage before crash" }))
            .unwrap();
        assert_eq!(engaged["engaged"], true);
        assert!(latch_path.exists());

        // Simulate daemon restart: fresh EstopLease::open + fresh RcpdEstop +
        // startup reconciliation (`send_startup`, matching `daemon.rs`).
        let restarted_b = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(3_000_000),
        );
        assert!(
            restarted_b.holds(),
            "restarted daemon must load persisted estop.latch as engaged"
        );
        let mut stand_in = ScriptedRcpd::start(vec![]).await;
        let rcpd_b = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr: stand_in.addr,
                token_file,
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            restarted_b.epoch(),
        ));
        let actor = restarted_b
            .latched_actor()
            .unwrap_or_else(|| "persisted-latch".to_string());
        assert!(rcpd_b.send_startup(&actor, restarted_b.engage_seq()));
        until_delivered(&rcpd_b).await;

        let mut saw_estop = false;
        while let Ok((method, body)) = stand_in.requests.try_recv() {
            if method == "tools/call" && body.contains("\"name\":\"estop\"") {
                saw_estop = true;
            }
        }
        assert!(
            saw_estop,
            "startup reconciliation must deliver tools/call estop to rcpd"
        );
        rcpd_b.shut_down().await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn downstream_retry_clear_estop_aborts_before_sending_estop_clear_when_shutdown_arrives_during_rcpd_init(
    ) {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path,
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        // Memory is clear and no durable latch/marker exists -> downstream-only retry.
        assert!(!lease.holds());

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr,
                token_file: write_token(dir.path(), "token"),
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());

        let saw_estop_clear = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let saw_estop_clear_srv = Arc::clone(&saw_estop_clear);
        let gate_srv = gate.clone();
        let server_task = tokio::spawn(async move {
            async fn read_http(conn: &mut tokio::net::TcpStream) -> String {
                let mut buf = Vec::new();
                let mut chunk = [0u8; 4096];
                loop {
                    if let Some(end) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                        let head = String::from_utf8_lossy(&buf[..end]).to_ascii_lowercase();
                        let len = head
                            .lines()
                            .find_map(|l| l.strip_prefix("content-length:"))
                            .map_or(0, |v| v.trim().parse::<usize>().unwrap());
                        if buf.len() >= end + 4 + len {
                            return String::from_utf8_lossy(&buf).into_owned();
                        }
                    }
                    match conn.read(&mut chunk).await {
                        Ok(0) | Err(_) => return String::from_utf8_lossy(&buf).into_owned(),
                        Ok(n) => buf.extend_from_slice(&chunk[..n]),
                    }
                }
            }

            // Handle `initialize`, `notifications/initialized`, and `DELETE` (session cleanup).
            for _ in 0..4 {
                let Ok(Ok((mut conn, _))) =
                    tokio::time::timeout(Duration::from_secs(5), listener.accept()).await
                else {
                    break;
                };
                let req = read_http(&mut conn).await;
                if req.contains("\"estop_clear\"") {
                    saw_estop_clear_srv.store(true, Ordering::SeqCst);
                }
                if req.starts_with("DELETE ") {
                    let _ = conn
                        .write_all(
                            b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
                        )
                        .await;
                    break;
                }
                if req.contains("\"method\":\"initialize\"") {
                    let body = serde_json::to_string(&json!({
                        "jsonrpc": "2.0",
                        "id": OPS_ESTOP_INITIALIZE_ID,
                        "result": {
                            "protocolVersion": OPS_ESTOP_PROTOCOL,
                            "capabilities": {},
                            "serverInfo": { "name": "stand-in", "version": "0.0.0" }
                        }
                    }))
                    .unwrap();
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nMcp-Session-Id: sess-1\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        body.len(),
                        body
                    );
                    let _ = conn.write_all(resp.as_bytes()).await;
                } else if req.contains("\"method\":\"notifications/initialized\"") {
                    // Request shutdown during rcpd initialization, before the client
                    // can proceed to send `tools/call` `estop_clear`.
                    gate_srv.request();
                    let _ = conn
                        .write_all(b"HTTP/1.1 202 Accepted\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                        .await;
                } else {
                    let _ = conn
                        .write_all(
                            b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
                        )
                        .await;
                }
            }
        });

        let caller = CallerIdentity::verified(hex::encode([0x55u8; 32]));
        let verb = crate::pairing_verbs::ClearEstopVerb::new(lease)
            .with_rcpd_estop(Arc::clone(&rcpd))
            .with_shutdown_flag(gate.flag());
        let err = tokio::task::spawn_blocking(move || {
            verb.execute_with_caller(&caller, &json!({ "reason": "downstream retry" }))
        })
        .await
        .unwrap()
        .expect_err("downstream-only retry must refuse when shutdown fires during rcpd init");

        assert!(
            err.to_string()
                .contains("the host is shutting down; refusing clear-estop"),
            "unexpected error: {err}"
        );
        within("stand-in server finishes", server_task)
            .await
            .unwrap();
        assert!(
            !saw_estop_clear.load(Ordering::SeqCst),
            "downstream-only retry must not send estop_clear after shutdown fires during init"
        );
        rcpd.shut_down().await;
    }

    #[tokio::test]
    async fn ops_estop_post_with_shutdown_aborts_after_connect_before_sending_request() {
        use tokio::io::AsyncReadExt as _;

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let bytes_received = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let bytes_received_srv = Arc::clone(&bytes_received);
        let server_task = tokio::spawn(async move {
            let (mut conn, _) = tokio::time::timeout(Duration::from_secs(5), listener.accept())
                .await
                .unwrap()
                .unwrap();
            let mut buf = Vec::new();
            let _ = conn.read_to_end(&mut buf).await;
            bytes_received_srv.store(buf.len(), Ordering::SeqCst);
        });

        let upstream = Upstream {
            addr,
            token: "test-token".to_string(),
            caller: "remote:test".to_string(),
            head_timeout: Duration::from_secs(5),
            session_id: Mutex::new(Some("sess-1".to_string())),
            protocol: Mutex::new(None),
            lost: Notify::new(),
        };
        let call = json!({
            "jsonrpc": "2.0",
            "id": OPS_ESTOP_CALL_ID,
            "method": "tools/call",
            "params": { "name": ESTOP_CLEAR_TOOL, "arguments": { "reason": "post-connect retry" } },
        });
        let shutdown = Arc::new(crate::host::ShutdownFlag::new());
        let shutdown_hook = Arc::clone(&shutdown);

        let err = ops_estop_post_inner(
            &upstream,
            &call,
            Duration::from_secs(5),
            Some("1:1"),
            Some(&shutdown),
            None,
            move || {
                // Shutdown arrives after TCP connect and HTTP client handshake,
                // immediately before `sender.send_request(request)` runs.
                shutdown_hook.request();
            },
        )
        .await
        .expect_err("retry post must abort when shutdown arrives during connect/handshake");

        assert!(
            matches!(err, OpsEstopPostErr::ShuttingDown),
            "expected OpsEstopPostErr::ShuttingDown, got: {err:?}"
        );
        within("stand-in server observes EOF with zero bytes", server_task)
            .await
            .unwrap();
        assert_eq!(
            bytes_received.load(Ordering::SeqCst),
            0,
            "retry post must not write any estop_clear request bytes after shutdown"
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn ops_estop_post_aborts_clear_when_overtaken_after_connect_before_sending_request() {
        use tokio::io::AsyncReadExt;

        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path,
            crate::clock::RemotedClock::fixed(1_000_000),
        );
        let (_, gen1) = lease.engage_in_memory("engager-1");
        lease.clear().unwrap();
        assert_eq!(lease.engage_seq(), gen1);

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let bytes_received = Arc::new(AtomicUsize::new(0));
        let bytes_received_srv = Arc::clone(&bytes_received);
        let server_task = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            let mut buf = [0u8; 256];
            loop {
                let n = stream.read(&mut buf).await.unwrap();
                if n == 0 {
                    break;
                }
                bytes_received_srv.fetch_add(n, Ordering::SeqCst);
            }
        });

        let token_file = dir.path().join("rcpd.token");
        std::fs::write(&token_file, "CERULION_RCP_TOKEN=unit-token\n").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&token_file, std::fs::Permissions::from_mode(0o600)).unwrap();
        }
        let target = EstopTarget {
            addr,
            token_file,
            head_timeout: Duration::from_secs(5),
            answer_timeout: Duration::from_secs(5),
        };
        let upstream = target.upstream("clearer".to_string()).unwrap();
        let call = json!({
            "jsonrpc": "2.0",
            "id": OPS_ESTOP_CALL_ID,
            "method": "tools/call",
            "params": { "name": ESTOP_CLEAR_TOOL, "arguments": { "reason": "post-connect overtake" } },
        });
        let lease_hook = lease.clone();

        let err = ops_estop_post_inner(
            &upstream,
            &call,
            Duration::from_secs(5),
            Some("1:1"),
            None,
            Some((&lease, gen1)),
            move || {
                // A newer engage-estop arrives after TCP connect and HTTP
                // handshake, immediately before `sender.send_request(request)`.
                let _ = lease_hook.engage_in_memory("engager-2");
            },
        )
        .await
        .expect_err("clear post must abort when overtaken during connect/handshake");

        assert!(
            matches!(err, OpsEstopPostErr::Other(ref msg) if msg.contains("overtaken")),
            "expected overtaken error, got: {err:?}"
        );
        within("stand-in server observes EOF with zero bytes", server_task)
            .await
            .unwrap();
        assert_eq!(
            bytes_received.load(Ordering::SeqCst),
            0,
            "overtaken clear must not write any estop_clear request bytes to rcpd"
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn shut_down_drains_overtaken_clear_sync_and_leaves_rcpd_engaged() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(1_000_000),
        );

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let rcpd_estopped = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let rcpd_estopped_srv = Arc::clone(&rcpd_estopped);
        let clear_arrived = Arc::new(tokio::sync::Notify::new());
        let clear_arrived_srv = Arc::clone(&clear_arrived);
        let release_clear = Arc::new(tokio::sync::Notify::new());
        let release_clear_srv = Arc::clone(&release_clear);
        let (stop_srv_tx, mut stop_srv_rx) = tokio::sync::oneshot::channel::<()>();

        let server_task = tokio::spawn(async move {
            loop {
                tokio::select! {
                    _ = &mut stop_srv_rx => break,
                    accepted = listener.accept() => {
                        let Ok((mut stream, _)) = accepted else { break };
                        let rcpd_estopped = Arc::clone(&rcpd_estopped_srv);
                        let clear_arrived = Arc::clone(&clear_arrived_srv);
                        let release_clear = Arc::clone(&release_clear_srv);
                        tokio::spawn(async move {
                            let mut buf = Vec::with_capacity(1024);
                            let mut tmp = [0u8; 1024];
                            let header_end = loop {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    return;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                                if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                                    break pos + 4;
                                }
                            };
                            let headers = String::from_utf8_lossy(&buf[..header_end]);
                            let content_len: usize = headers
                                .lines()
                                .find_map(|line| {
                                    let (k, v) = line.split_once(':')?;
                                    k.eq_ignore_ascii_case("content-length")
                                        .then(|| v.trim().parse().ok())
                                        .flatten()
                                })
                                .unwrap_or(0);
                            while buf.len() < header_end + content_len {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    break;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                            }
                            let req = String::from_utf8_lossy(&buf).to_string();
                            if req.starts_with("DELETE ") {
                                let _ = stream
                                    .write_all(b"HTTP/1.1 200 OK\r\ncontent-length: 0\r\n\r\n")
                                    .await;
                                return;
                            }
                            if req.contains("\"method\":\"initialize\"") {
                                let body = r#"{"jsonrpc":"2.0","id":0,"result":{"protocolVersion":"2025-11-25"}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\nmcp-session-id: s1\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                                return;
                            }
                            if req.contains("\"method\":\"notifications/initialized\"") {
                                let _ = stream
                                    .write_all(b"HTTP/1.1 202 Accepted\r\ncontent-length: 0\r\n\r\n")
                                    .await;
                                return;
                            }
                            if req.contains("\"name\":\"estop_clear\"") {
                                rcpd_estopped.store(false, Ordering::SeqCst);
                                clear_arrived.notify_one();
                                release_clear.notified().await;
                                let body = r#"{"jsonrpc":"2.0","id":1,"result":{"content":[{"type":"text","text":"{\"estopped\":false}"}]}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                                return;
                            }
                            if req.contains("\"name\":\"estop\"") {
                                rcpd_estopped.store(true, Ordering::SeqCst);
                                let body = r#"{"jsonrpc":"2.0","id":1,"result":{"content":[{"type":"text","text":"{\"estopped\":true,\"graph_acknowledged\":true}"}]}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                            }
                        });
                    }
                }
            }
        });

        let token_file = dir.path().join("rcpd.token");
        std::fs::write(&token_file, "CERULION_RCP_TOKEN=unit-token\n").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&token_file, std::fs::Permissions::from_mode(0o600)).unwrap();
        }
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr,
                token_file,
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));
        let engager = CallerIdentity {
            id: hex::encode([0x51u8; 32]),
            authenticated: true,
        };
        let engage_verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(Arc::clone(&rcpd));
        let clear_verb = crate::pairing_verbs::ClearEstopVerb::new(lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd));

        // 1. Engage e-stop and wait for rcpd to latch.
        let engaged = engage_verb
            .execute_with_caller(&engager, &json!({ "reason": "initial" }))
            .unwrap();
        assert_eq!(engaged["engaged"], true);
        until_delivered(&rcpd).await;
        assert!(rcpd_estopped.load(Ordering::SeqCst));

        // 2. Start clear-estop; wait until estop_clear reaches rcpd and clears it.
        let clear_handle = std::thread::spawn({
            let engager = engager.clone();
            move || clear_verb.execute_with_caller(&engager, &json!({ "reason": "clear" }))
        });
        within("estop_clear reaches rcpd", clear_arrived.notified()).await;
        assert!(!rcpd_estopped.load(Ordering::SeqCst));

        // 3. Overtake with a newer engage-estop while clear_sync is still in flight.
        let overtaken = engage_verb
            .execute_with_caller(&engager, &json!({ "reason": "overtake" }))
            .unwrap();
        assert_eq!(overtaken["engaged"], true);
        assert!(latch_path.exists());

        // 4. Start RcpdEstop::shut_down while clear_sync is still holding its
        //    in-flight guard, then release clear_sync's response.
        let shut_down_task = tokio::spawn({
            let rcpd = Arc::clone(&rcpd);
            async move { rcpd.shut_down().await }
        });
        tokio::task::yield_now().await;
        release_clear.notify_one();

        within(
            "shut_down drains overtaken clear and delivers estop",
            shut_down_task,
        )
        .await
        .unwrap();
        let clear_res = clear_handle.join().unwrap().unwrap();
        assert_eq!(clear_res["rcpd_cleared"], false);
        assert!(
            rcpd_estopped.load(Ordering::SeqCst),
            "rcpd must be engaged before shut_down returns"
        );
        assert!(lease.holds(), "local latch must remain engaged");
        let _ = stop_srv_tx.send(());
        let _ = server_task.await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn shut_down_adds_no_delay_when_idle_and_bounds_unreachable_rcpd() {
        let dir = tempfile::tempdir().unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let idle_rcpd = sender_to(dir.path(), listener.local_addr().unwrap());

        let idle_start = std::time::Instant::now();
        within("idle shut_down", idle_rcpd.shut_down()).await;
        let idle_elapsed = idle_start.elapsed();
        assert!(
            idle_elapsed < Duration::from_millis(250),
            "idle shut_down should add no delay, took {idle_elapsed:?}"
        );

        let busy_rcpd = sender_to(dir.path(), listener.local_addr().unwrap());
        assert!(busy_rcpd.send(&[0x77; 32]));
        let (_held, _) = within("unreachable rcpd accepts TCP", listener.accept())
            .await
            .unwrap();

        let busy_start = std::time::Instant::now();
        within("unreachable rcpd shut_down", busy_rcpd.shut_down()).await;
        let busy_elapsed = busy_start.elapsed();
        assert!(
            busy_elapsed >= OPS_ESTOP_SHUTDOWN_DRAIN.saturating_sub(Duration::from_millis(50)),
            "shut_down should drain up to OPS_ESTOP_SHUTDOWN_DRAIN, took {busy_elapsed:?}"
        );
        assert!(
            busy_elapsed <= CONNECT_TIMEOUT + Duration::from_millis(500),
            "shut_down must stay within CONNECT_TIMEOUT ({CONNECT_TIMEOUT:?}), took {busy_elapsed:?}"
        );
        assert_eq!(busy_rcpd.owing.running.load(Ordering::Acquire), 0);
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn shut_down_waits_for_clear_committed_before_clear_sync_entry() {
        use cerud::transport::CallerIdentity;
        use cerud::verbs::VerbHandler;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            latch_path.clone(),
            crate::clock::RemotedClock::fixed(1_000_000),
        );

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let rcpd_estopped = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let rcpd_estopped_srv = Arc::clone(&rcpd_estopped);
        let saw_estop_clear = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let saw_estop_clear_srv = Arc::clone(&saw_estop_clear);
        let (stop_srv_tx, mut stop_srv_rx) = tokio::sync::oneshot::channel::<()>();

        let server_task = tokio::spawn(async move {
            loop {
                tokio::select! {
                    _ = &mut stop_srv_rx => break,
                    accepted = listener.accept() => {
                        let Ok((mut stream, _)) = accepted else { break };
                        let rcpd_estopped = Arc::clone(&rcpd_estopped_srv);
                        let saw_estop_clear = Arc::clone(&saw_estop_clear_srv);
                        tokio::spawn(async move {
                            let mut buf = Vec::with_capacity(1024);
                            let mut tmp = [0u8; 1024];
                            let header_end = loop {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    return;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                                if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                                    break pos + 4;
                                }
                            };
                            let headers = String::from_utf8_lossy(&buf[..header_end]);
                            let content_len: usize = headers
                                .lines()
                                .find_map(|line| {
                                    let (k, v) = line.split_once(':')?;
                                    k.eq_ignore_ascii_case("content-length")
                                        .then(|| v.trim().parse().ok())
                                        .flatten()
                                })
                                .unwrap_or(0);
                            while buf.len() < header_end + content_len {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    break;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                            }
                            let req = String::from_utf8_lossy(&buf).to_string();
                            if req.starts_with("DELETE ") {
                                let _ = stream
                                    .write_all(b"HTTP/1.1 200 OK\r\ncontent-length: 0\r\n\r\n")
                                    .await;
                                return;
                            }
                            if req.contains("\"method\":\"initialize\"") {
                                let body = r#"{"jsonrpc":"2.0","id":0,"result":{"protocolVersion":"2025-11-25"}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\nmcp-session-id: s1\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                                return;
                            }
                            if req.contains("\"method\":\"notifications/initialized\"") {
                                let _ = stream
                                    .write_all(b"HTTP/1.1 202 Accepted\r\ncontent-length: 0\r\n\r\n")
                                    .await;
                                return;
                            }
                            if req.contains("\"name\":\"estop_clear\"") {
                                saw_estop_clear.store(true, Ordering::SeqCst);
                                rcpd_estopped.store(false, Ordering::SeqCst);
                                let body = r#"{"jsonrpc":"2.0","id":1,"result":{"content":[{"type":"text","text":"{\"estopped\":false}"}]}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                                return;
                            }
                            if req.contains("\"name\":\"estop\"") {
                                rcpd_estopped.store(true, Ordering::SeqCst);
                                let body = r#"{"jsonrpc":"2.0","id":1,"result":{"content":[{"type":"text","text":"{\"estopped\":true,\"graph_acknowledged\":true}"}]}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                            }
                        });
                    }
                }
            }
        });

        let token_file = write_token(dir.path(), "token");
        let rcpd = Arc::new(RcpdEstop::new_with_epoch(
            &RcpLink {
                addr,
                token_file,
                limits: RcpLimits::default(),
            },
            bare_trust(),
            tokio::runtime::Handle::current(),
            lease.epoch(),
        ));
        let engager = CallerIdentity::verified(hex::encode([0x61u8; 32]));
        let engage_verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
            lease.clone(),
            Arc::new(NoCapture),
        )
        .with_rcpd_estop(Arc::clone(&rcpd));

        let (entered_gap_tx, entered_gap_rx) = std::sync::mpsc::sync_channel::<()>(1);
        let (release_gap_tx, release_gap_rx) = std::sync::mpsc::sync_channel::<()>(1);
        let release_gap_rx = Arc::new(Mutex::new(release_gap_rx));
        let clear_verb = crate::pairing_verbs::ClearEstopVerb::new(lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd))
            .with_on_before_sync_for_test(move || {
                let _ = entered_gap_tx.send(());
                let _ = release_gap_rx.lock().unwrap().recv();
            });

        // 1. Engage and deliver to rcpd so rcpd is latched and idle.
        engage_verb
            .execute_with_caller(&engager, &json!({ "reason": "initial" }))
            .unwrap();
        until_delivered(&rcpd).await;
        assert!(rcpd_estopped.load(Ordering::SeqCst));
        assert!(!rcpd.is_owing());

        // 2. Start clear-estop and pause right after local commit, before
        //    notifier.sync() and before rcpd.clear_sync() runs.
        let clear_handle = std::thread::spawn({
            let engager = engager.clone();
            move || clear_verb.execute_with_caller(&engager, &json!({ "reason": "clear" }))
        });
        within("clear enters post-commit gap", async move {
            tokio::task::spawn_blocking(move || entered_gap_rx.recv().unwrap())
                .await
                .unwrap();
        })
        .await;
        assert!(!lease.holds(), "local commit already cleared lease");
        assert!(
            rcpd.in_flight.load(Ordering::Acquire) >= 1,
            "committed clear must already be counted in flight before clear_sync"
        );

        // 3. Start RcpdEstop::shut_down while paused in that gap: drain must
        //    NOT treat the gap as idle or set stop early.
        let shut_down_task = tokio::spawn({
            let rcpd = Arc::clone(&rcpd);
            async move { rcpd.shut_down().await }
        });
        tokio::task::yield_now().await;
        assert!(
            !shut_down_task.is_finished(),
            "shut_down must wait for the in-flight guard held from local commit"
        );
        assert!(
            !*rcpd.stop.borrow(),
            "shut_down must not set stop while committed clear is in the pre-sync gap"
        );

        // 4. Release the clear to enter clear_sync and settle; shut_down drains it cleanly.
        let _ = release_gap_tx.send(());
        within(
            "shut_down completes after clear_sync settles",
            shut_down_task,
        )
        .await
        .unwrap();
        let clear_reply = clear_handle.join().unwrap().unwrap();
        assert_eq!(clear_reply["cleared"], true);
        assert!(saw_estop_clear.load(Ordering::SeqCst));
        let _ = stop_srv_tx.send(());
        let _ = server_task.await;
    }
}
