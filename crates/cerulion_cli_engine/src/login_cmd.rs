// SPDX-License-Identifier: AGPL-3.0-only
//! The device-code login FLOW + the first-need runtime login gate.
//!
//! This is the **network-touching** half of login (the local state + the pure gate
//! classifier live in [`crate::auth`]). It:
//!
//! - runs the **RFC 8628 device-authorization grant** ([`run_login`]) against
//!   the account service — headless-friendly (the `user_code` + `verification_uri`
//!   print to the TTY; the user copies them into a browser on any device, exactly
//!   like other headless CLI logins),
//! - registers the machine's ed25519 **device key** (`POST /v1/devices`) and
//!   caches the returned `SignedDeviceCert` — when the service offers that
//!   surface at all; the hosted default does not, and login then takes the
//!   account id from `/v1/me` (see [`DEFAULT_ACCOUNT_SERVICE`]),
//! - persists `~/.cerulion/auth.json` (with `logged_in_ever: true`), and
//! - exposes [`ensure_login_gate`], the entry every account or remote-robot
//!   command consults, which **auto-triggers** the login flow at first-ever need.
//!
//! ## Endpoint resolution
//!
//! The account-service base URL is `CERULION_ACCOUNT_SERVICE` when set, else the
//! production default [`DEFAULT_ACCOUNT_SERVICE`] — the Supabase-backed issuer
//! the web app serves, so the CLI, Studio and app.cerulion.com are one identity.
//! The `cerulion-accountd` binary on localhost is the dev/test target, and
//! the only one that certifies device keys.
//!
//! ## Enforcement
//!
//! The gate is on in every build. Every command that calls the account service
//! or authenticates to a remote robot runs under a logged-in-ever identity, in
//! a released binary and in one built from source alike. Local and offline
//! commands do not enter this gate.
//!
//! It is asked once per machine, not once per command. The device-code flow
//! writes a durable `logged_in_ever` marker, and from then on the gate is a
//! local read: it proceeds with zero network, offline, and on an expired
//! session, for as long as the machine lives.
//!
//! One escape exists, for this repository's own runs: `CERULION_LOGIN_GATE` set
//! to exactly `off`. The workspace `.cargo/config.toml` carries it, so
//! everything cargo starts has it, and so do the few workflow jobs that run the
//! binary outside cargo. It is contributor machinery, not product surface: no
//! user documentation names it, and `docs/internals/cli.md` is where a
//! contributor reads what it is for.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use base64::engine::general_purpose::URL_SAFE_NO_PAD;
use base64::Engine;
use cerulion_pairing::pop::{sign_pop, PURPOSE_DEVICE_REGISTRATION};
use serde::Deserialize;

use crate::auth::{self, AuthState, LocalGate};
use crate::error::{CliError, CliResult};

/// Existing local authority shared by serving and frontend command gates.
pub use cerulion_netd::serving_login::require_serving_authority;

/// The production account-service base URL: the Supabase-backed issuer the web
/// app serves (`/v1/auth/device/*`, `/v1/auth/refresh`, `/v1/auth/revoke`,
/// `/v1/me`), so `cerulion login` and app.cerulion.com are ONE identity —
/// `account_id` is the Supabase user id, not a shadow account that needs
/// linking. `CERULION_ACCOUNT_SERVICE` overrides it (a local `cerulion-accountd`
/// on loopback is still a valid dev/test target).
///
/// It issues no device certificates: `/v1/devices*` is accountd's surface, and
/// login degrades to `/v1/me` for the account id when the service answers 404
/// there, and `cerulion robot register` — which needs a certified device key —
/// fails naming [`ACCOUNT_SERVICE_ENV`] instead of a bare HTTP error.
pub const DEFAULT_ACCOUNT_SERVICE: &str = "https://app.cerulion.com";

/// Env override for the account-service base URL.
pub const ACCOUNT_SERVICE_ENV: &str = "CERULION_ACCOUNT_SERVICE";

/// Exit code 7 — **the command did not run: authentication required**. Returned
/// by `main`'s first-need login gate ([`ensure_login_gate`]) when an
/// identity-needing command is refused before it executes. It lives here, with
/// the login gate that produces it, so it is platform-independent — unlike the
/// Unix-only `replay_cmd` module, which documents the full CLI-wide exit-code
/// SPACE. It deliberately sits ABOVE the re-execution 0–6 contract so a
/// login-gate refusal can never collide with its `EXIT_VIOLATION`
/// (1): a CI caller running `cerulion bag play --resim all --verify` can
/// therefore distinguish auth-refusal (7) from a data violation (1). NOT a
/// re-execution outcome — that verb never returns it.
pub const EXIT_AUTH_REQUIRED: u8 = 7;

/// Overall wall bound on the poll loop — a backstop over the server's
/// `expires_in` so a broken/hung server never hangs the CLI forever.
const POLL_HARD_CAP: Duration = Duration::from_secs(600);

/// Per-request HTTP timeout.
const HTTP_TIMEOUT: Duration = cerulion_discovery::robot_state::ACCOUNT_HTTP_TIMEOUT;

/// Resolve the account-service base URL (env override -> production default),
/// trailing slash trimmed.
pub fn account_service_base() -> String {
    let base = std::env::var(ACCOUNT_SERVICE_ENV)
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| DEFAULT_ACCOUNT_SERVICE.to_string());
    base.trim_end_matches('/').to_string()
}

/// Strip userinfo, query parameters, and fragments from an account-service URL
/// before printing it to stderr, logs, or error messages. Malformed values fail
/// closed to a placeholder so credentials can never leak.
#[must_use]
pub fn redact_service_url(raw: &str) -> String {
    match reqwest::Url::parse(raw.trim()) {
        Ok(mut parsed) => {
            let _ = parsed.set_username("");
            let _ = parsed.set_password(None);
            parsed.set_query(None);
            parsed.set_fragment(None);
            parsed.as_str().trim_end_matches('/').to_string()
        }
        Err(_) => "<invalid CERULION_ACCOUNT_SERVICE URL>".to_string(),
    }
}

/// Enforce encrypted transport when authenticating with [`auth::TOKEN_ENV`].
///
/// Non-expiring automation tokens must never be sent over plaintext HTTP to a
/// non-loopback host. Accepts `https://` URLs with a host, or `http://` URLs
/// targeting loopback (`localhost`, `127.0.0.0/8`, `::1`), and refuses
/// embedded URL credentials, query parameters, or fragments.
pub(crate) fn validate_token_transport_url(base: &str) -> CliResult<()> {
    let url = reqwest::Url::parse(base.trim()).map_err(|_| {
        CliError::Login(format!(
            "{} requires a valid https:// {} URL (or a loopback http:// URL for local testing)",
            auth::TOKEN_ENV,
            ACCOUNT_SERVICE_ENV,
        ))
    })?;
    let Some(host) = url.host_str() else {
        return Err(CliError::Login(format!(
            "{} requires a valid https:// {} URL (or a loopback http:// URL for local testing)",
            auth::TOKEN_ENV,
            ACCOUNT_SERVICE_ENV,
        )));
    };
    let is_loopback = host.eq_ignore_ascii_case("localhost")
        || host
            .trim_matches(['[', ']'])
            .parse::<std::net::IpAddr>()
            .ok()
            .is_some_and(|ip| ip.is_loopback());
    let scheme_ok = url.scheme() == "https" || (url.scheme() == "http" && is_loopback);
    if !scheme_ok
        || !url.username().is_empty()
        || url.password().is_some()
        || url.query().is_some()
        || url.fragment().is_some()
    {
        return Err(CliError::Login(format!(
            "{} requires an https:// {} URL (or a loopback http:// URL for local testing) \
             without URL credentials, query, or fragment; refusing {}",
            auth::TOKEN_ENV,
            ACCOUNT_SERVICE_ENV,
            redact_service_url(base),
        )));
    }
    Ok(())
}

// ===========================================================================
// account-service response DTOs
// ===========================================================================

#[derive(Deserialize)]
struct DeviceStart {
    device_code: String,
    user_code: String,
    verification_uri: String,
    verification_uri_complete: String,
    #[serde(default)]
    expires_in: u64,
    #[serde(default)]
    interval: u64,
}

#[derive(Deserialize)]
struct TokenResponse {
    session_token: String,
    refresh_token: String,
    #[serde(default)]
    expires_in: u64,
}

/// The RFC 8628 §3.5 error body (`{ "error": "...", "error_description": "..." }`).
#[derive(Deserialize, Default)]
struct ErrorBody {
    #[serde(default)]
    error: String,
    #[serde(default)]
    error_description: String,
}

#[derive(Deserialize)]
struct RegisterDeviceResponse {
    #[serde(rename = "device_id")]
    _device_id: String,
    device_cert: String,
    intermediate: String,
    account_id: String,
}

struct IssuedRegistration {
    response: RegisterDeviceResponse,
    challenge_account: [u8; 32],
    device_key: [u8; 32],
}

mod enrollment;
pub use enrollment::enroll_device_once_within;

pub(crate) const DEVICE_ENROLLMENT_REQUIRED: &str = "this machine's sign-in has no device certificate, so the robot cannot verify it; run `cerulion login` again to enroll this machine";

#[derive(Deserialize)]
struct AccountProfile {
    account_id: String,
    #[serde(default)]
    pairing_account_id: Option<String>,
}

fn verified_session_account(
    profile: AccountProfile,
    issued: &IssuedRegistration,
) -> CliResult<String> {
    let registration = &issued.response;
    if crate::account_identity::uuid_bytes(&profile.account_id).is_some() {
        let expected = crate::account_identity::pairing_account_id(&profile.account_id)?;
        let wire_id = URL_SAFE_NO_PAD.encode(expected.0);
        if profile.pairing_account_id.as_deref() != Some(wire_id.as_str())
            || registration.account_id != wire_id
            || issued.challenge_account != expected.0
        {
            return Err(CliError::Login(
                "the account service returned inconsistent UUID pairing identities".into(),
            ));
        }
        let binding = crate::device_binding::verify_device_binding(
            &registration.device_cert,
            &issued.device_key,
        )?;
        if binding.account != expected {
            return Err(CliError::Login(
                "the issued device certificate names a different pairing account".into(),
            ));
        }
    } else {
        // Preserve legacy authentication responses. An opaque auth label still
        // cannot pass the strict pairing resolver used by owner access.
        if profile.account_id != registration.account_id {
            return Err(CliError::Login(
                "the registered device and /v1/me name different accounts".into(),
            ));
        }
        if let Some(advertised) = profile.pairing_account_id.as_deref() {
            let expected = crate::account_identity::pairing_account_id(&profile.account_id)?;
            if URL_SAFE_NO_PAD.encode(expected.0) != advertised {
                return Err(CliError::Login(
                    "the account service returned an inconsistent pairing identity".into(),
                ));
            }
        }
    }
    Ok(profile.account_id)
}

// ===========================================================================
// the gate entry
// ===========================================================================

/// The one environment variable that switches the gate off, for this
/// repository's own test and CI runs. It is read for exactly `off` and nothing
/// else: no case folding, no trimming, no second spelling, so a value that only
/// looks like it means off leaves the gate on.
const LOGIN_GATE_ENV: &str = "CERULION_LOGIN_GATE";

/// Whether this process is one of this repository's own runs.
///
/// Those runs carry `CERULION_LOGIN_GATE=off`, from the workspace cargo
/// configuration for everything cargo starts, and from a workflow `env:` for the
/// few jobs that run the binary directly. A machine that has never signed in can
/// then run the suite, which is the reason the variable exists.
fn gate_switched_off() -> bool {
    std::env::var(LOGIN_GATE_ENV).is_ok_and(|v| v == "off")
}

/// One line, once per process, so a log can tell a run that proceeded without an
/// identity from one that had an identity to proceed on.
fn gate_off_breadcrumb() {
    use std::sync::Once;
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        tracing::debug!(
            env = LOGIN_GATE_ENV,
            "the login gate is switched off for this run"
        );
    });
}

/// The two-line refusal a machine that has never signed in receives when the
/// device-code flow has nobody to talk to (default account service). `main`
/// renders the formatted refusal from [`non_interactive_refusal`] after
/// `Error: `, then exits [`EXIT_AUTH_REQUIRED`].
///
/// It names the account service and BOTH fixes, because the two callers who
/// hit it want different ones: a person who piped the output wants the first,
/// and a CI job or a service wants the second. `CERULION_HOME` is the whole
/// provisioning story on the automation side: point it at a directory holding
/// the state of a machine that signed in, and the gate reads that state
/// instead.
pub const NON_INTERACTIVE_REFUSAL: &str = "This command requires the Cerulion account service (https://app.cerulion.com), and this machine has never signed in.\nRun `cerulion login` once in a terminal, or for automation set CERULION_TOKEN (or point CERULION_HOME at a signed-in config directory).";

/// The refusal an identity-needing command gets on a signed-out machine
/// ([`LocalGate::RefuseSignedOut`]) when no terminal can run the login
/// (default account service).
pub const SIGNED_OUT_REFUSAL: &str = "This command requires the Cerulion account service (https://app.cerulion.com), and this machine is signed out.\nRun `cerulion login` in a terminal to sign in again.";

/// Format the non-interactive never-signed-in refusal naming `service`
/// (with any URL credentials, query, or fragment stripped).
#[must_use]
pub fn non_interactive_refusal(service: &str) -> String {
    let service = redact_service_url(service);
    format!(
        "This command requires the Cerulion account service ({service}), and this machine has never signed in.\nRun `cerulion login` once in a terminal, or for automation set CERULION_TOKEN (or point CERULION_HOME at a signed-in config directory)."
    )
}

/// Format the non-interactive signed-out refusal naming `service`
/// (with any URL credentials, query, or fragment stripped).
#[must_use]
pub fn signed_out_refusal(service: &str) -> String {
    let service = redact_service_url(service);
    format!(
        "This command requires the Cerulion account service ({service}), and this machine is signed out.\nRun `cerulion login` in a terminal to sign in again."
    )
}

/// Whether the device-code flow can actually reach a person here.
///
/// The flow prints a short code and a URL and then blocks for up to ten minutes
/// waiting for someone to approve it in a browser. That only means anything when
/// somebody is reading the stream it prints to AND is present at the session it
/// blocks, so BOTH stderr and stdin must be terminals. Either one redirected is
/// a script, a CI job or a service: it gets the refusal at once rather than a
/// ten minute wait on a prompt nobody is watching.
fn interactive_login_possible() -> bool {
    use std::io::IsTerminal as _;
    std::io::stderr().is_terminal() && std::io::stdin().is_terminal()
}

/// The first-need runtime login gate. Consulted by every
/// identity-needing command. Reads LOCAL state (microsecond-cheap, zero network
/// on the proceed path) and:
///
/// - **logged-in-ever** (valid OR expired-offline) → proceed immediately, no
///   network (I3 — no offline horizon).
/// - **never logged in, at a terminal** → run the device-code login inline. One
///   time: the state it writes makes every later run proceed with zero network.
/// - **never logged in, not at a terminal** → refuse at once with
///   [`NON_INTERACTIVE_REFUSAL`], instead of starting a ten minute poll.
///
/// The one exception is this repository's own runs, which set
/// `CERULION_LOGIN_GATE=off`. See the module docs.
pub fn ensure_login_gate(out: &mut dyn Write) -> CliResult<()> {
    ensure_login_gate_carrying(out, || None).map(|_| ())
}

/// [`ensure_login_gate`] that carries a telemetry anonymous id into the login
/// it may trigger (see [`run_login_carrying`]). `telemetry_anon_id` is asked
/// only once the gate has decided to run a login, so a refusal, or a gate
/// that proceeds on local state, never takes the id. `Ok(Some)` when a login
/// ran, `Ok(None)` when the gate proceeded on local state.
pub fn ensure_login_gate_carrying(
    out: &mut dyn Write,
    telemetry_anon_id: impl FnOnce() -> Option<String>,
) -> CliResult<Option<LoginOutcome>> {
    if gate_switched_off() {
        gate_off_breadcrumb();
        return Ok(None);
    }
    gate_with(out, interactive_login_possible(), telemetry_anon_id)
}

/// [`ensure_login_gate`] with the terminal question already answered, so both
/// arms are reachable from a test without a pty.
///
/// This is NOT a bypass and cannot be made into one: `interactive = true` runs
/// the real device-code login against the real account service, `false` refuses.
/// Neither value lets a command run without an identity; the only thing it
/// chooses is which of the two never-signed-in answers a caller gets.
#[doc(hidden)]
pub fn ensure_login_gate_with(out: &mut dyn Write, interactive: bool) -> CliResult<()> {
    gate_with(out, interactive, || None).map(|_| ())
}

fn gate_with(
    out: &mut dyn Write,
    interactive: bool,
    telemetry_anon_id: impl FnOnce() -> Option<String>,
) -> CliResult<Option<LoginOutcome>> {
    // Non-interactive bearer token in CERULION_TOKEN authenticates directly
    // without touching ~/.cerulion or auth.json.
    if auth::env_token().is_some() {
        return Ok(None);
    }
    // The same local authority as supervised serving and graph registration:
    // a validated claimed robot keeps working without an auth.json or enrollment.
    #[cfg(unix)]
    if cerulion_netd::serving_login::require_serving_authority().is_ok() {
        return Ok(None);
    }
    let loaded = auth::load();
    match auth::local_gate(&loaded, auth::now_unix_ns()) {
        LocalGate::ProceedValidSession | LocalGate::ProceedExpiredLocalForever => Ok(None),
        gate @ (LocalGate::RefuseNeverLoggedIn | LocalGate::RefuseSignedOut) => {
            let service = redact_service_url(&account_service_base());
            if !interactive {
                let refusal = if gate == LocalGate::RefuseSignedOut {
                    signed_out_refusal(&service)
                } else {
                    non_interactive_refusal(&service)
                };
                return Err(CliError::Login(refusal));
            }
            writeln!(
                out,
                "\nThis command requires the Cerulion account service ({service}), and this \
                 machine is not signed in. Signing you in now (you can also run `cerulion login` \
                 yourself)...\n"
            )?;
            run_login_carrying(out, telemetry_anon_id).map(Some)
        }
    }
}

/// What a successful login produced.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoginOutcome {
    pub state: AuthState,
    /// `auth.json` named a DIFFERENT account before this login. A first
    /// login on a machine is not a switch.
    pub switched_account: bool,
    /// The telemetry anonymous id the device-start body carried, if any.
    pub telemetry_anon_id: Option<String>,
}

// ===========================================================================
// the device-code login flow
// ===========================================================================

/// Run the RFC 8628 device-authorization login end-to-end against the resolved
/// account service, persist `~/.cerulion/auth.json` (+ cache the device cert),
/// and return the fresh [`AuthState`]. This is both the explicit `cerulion
/// login` verb and the auto-trigger body.
///
/// `out` receives the human-facing prompt (the `user_code` + verification URL +
/// progress) — write it to stderr so it does not pollute a command's stdout.
pub fn run_login(out: &mut dyn Write) -> CliResult<AuthState> {
    run_login_carrying(out, || None).map(|outcome| outcome.state)
}

/// [`run_login`] with a telemetry anonymous id in the device-start body, so
/// an account service that supports it can merge the anonymous history into
/// the account it signs in. `telemetry_anon_id` is asked right before that
/// request is sent, and only then: an id it answers is on its way to the
/// service whatever the login does next. `None` sends the plain `{}` body.
pub fn run_login_carrying(
    out: &mut dyn Write,
    telemetry_anon_id: impl FnOnce() -> Option<String>,
) -> CliResult<LoginOutcome> {
    let base = account_service_base();
    let client = http_client()?;

    // 1. Start the device-authorization request.
    let telemetry_anon_id = telemetry_anon_id();
    let start: DeviceStart = post_json(
        &client,
        &base,
        "/v1/auth/device/start",
        &device_start_body(telemetry_anon_id.as_deref()),
    )?;

    // 2. Print the headless-friendly prompt.
    print_device_prompt(out, &start)?;

    // 3. Poll until the user authorizes (bounded).
    let tokens = poll_for_tokens(&client, &base, &start, out)?;

    // 4. Register the device key (→ device cert) and resolve the account id.
    //    Device registration is the design's "register the device key at login"
    //    The returned certificate binds the device to the pairing identity.
    //    `/v1/me` remains authoritative for the stored authentication identity.
    //    A service that does not implement `/v1/devices` at all (the hosted
    //    Supabase issuer is identity-only) is the ORDINARY case, not a failure:
    //    `register_device` answers `Ok(None)` for that CONFIRMED 404 surface and
    //    login resolves the account id via `/v1/me`, without a warning that
    //    names nothing the user can fix.
    //    That cert-less path DISCARDS the cached cert: it attests this machine's
    //    key under whichever account issued it, and the resolver treats that as
    //    truth, so keeping it would make the desk act as the previous account
    //    while `auth.json` names the new one. The discard is DEFERRED to the
    //    commit below rather than done here — see step 5.
    //    A cert that IS issued is deferred to the same place, and for the same
    //    reason read the other way round: caching it here, under its own lock,
    //    publishes the new account's device binding while `auth.json` still names
    //    the old one, so an exit or a failed store write in between leaves those
    //    two naming DIFFERENT accounts with nothing to reconcile them.
    //    Any OTHER registration failure (transport, 401, 5xx) is UNKNOWN, not
    //    identity-only, and refuses the login: degrading to `/v1/me` would
    //    delete a cert this service does issue on a blip, and commit an account
    //    switch with no certified key on a machine whose next `robot register`
    //    then has nothing to present. The store is not written yet, so the
    //    previous sign-in and its cert stay exactly as they were.
    let mut discard_cert = false;
    let mut issued_cert: Option<String> = None;
    let mut issued_intermediate: Option<String> = None;
    let LoginDeviceRegistration {
        issued,
        registered_seed,
        pending_rotation,
    } = register_device_for_login(&client, &base, &tokens.session_token)?;
    let auth_path_for_rollback = auth::auth_json_path();
    let pre_publish = (|| -> CliResult<(String, PathBuf, PathBuf)> {
        let account_id = match issued {
            Some(issued) => {
                let profile = fetch_account_profile(&client, &base, &tokens.session_token)?;
                let account = verified_session_account(profile, &issued)?;
                issued_cert = Some(issued.response.device_cert);
                issued_intermediate = Some(issued.response.intermediate);
                account
            }
            None => {
                let service = redact_service_url(&base);
                tracing::info!(
                    service = %service,
                    "the account service issues no device certificates; resolving the account id via /v1/me"
                );
                discard_cert = true;
                fetch_account_profile(&client, &base, &tokens.session_token)?.account_id
            }
        };

        // 5. Persist the durable local state (logged_in_ever: true).
        //    Carry this machine's install-determined role FORWARD (a
        //    re-login must NOT wipe a role the install funnel stamped). A fresh machine
        //    (no prior auth.json) reads None -> resolves to Desk (the documented default);
        //    the install funnel is the writer that sets Robot (deferred; see
        //    `auth::MachineRole`).
        //    The role read and the write that carries it forward are ONE
        //    read-modify-write, so they run under the store lock Studio takes too
        //    (`auth::with_store_lock`): a Studio refresh landing between them would
        //    otherwise be overwritten by a state derived from the store as it was
        //    before that refresh.
        let auth_path = auth::auth_json_path().ok_or_else(|| {
            CliError::Login(
                "no home directory (set CERULION_HOME) to store ~/.cerulion/auth.json".to_string(),
            )
        })?;
        //    The stale-cert discard rides in this same critical section, BEFORE the
        //    write. The two transitions are separately durable and nothing can fuse
        //    them, so one of the two interruption windows has to be chosen, and they
        //    are not symmetric: a kill AFTER the write and before the discard leaves
        //    the new account's tokens beside the OLD account's cert, and the resolver
        //    reads that cert as truth: a cross-account binding no one is told about.
        //    A kill after the discard and before the write leaves the previous
        //    sign-in with no cached cert, which resolves to the account `auth.json`
        //    still names and re-caches on the next certifying login. Losing a cache
        //    beats misbinding an identity, so the discard goes first and a write that
        //    then fails puts the certs back.
        //    A login that WAS issued a cert commits in that same order, for the same
        //    reason (clear, publish the store, then cache the new cert) so no window
        //    holds a cert and an `auth.json` naming different accounts. Its clear runs
        //    when the account changes OR when the machine key rotated: re-signing in
        //    to the same account with the same key cannot misbind, and clearing there
        //    would drop netd's relocated cache for nothing, since the new cert is
        //    written to `~/.cerulion/device.cert` and netd resolves its own path.
        let cert_path = auth::device_cert_path().ok_or_else(|| {
            CliError::Login(
                "no home directory (set CERULION_HOME) to store ~/.cerulion/device.cert"
                    .to_string(),
            )
        })?;
        // The netd overrides are validated on EVERY login, before anything is
        // published, including the ones that clear nothing (a same-account re-login,
        // an identity-only service with nothing cached). A relative override is a
        // property of the configuration, not of the branch this login takes, and a
        // login that skipped the check would report a binding netd resolves against
        // its own working directory instead.
        auth::check_netd_cert_paths().map_err(CliError::Login)?;
        Ok((account_id, auth_path, cert_path))
    })();
    let (account_id, auth_path, cert_path) = match pre_publish {
        Ok(values) => values,
        Err(err) => {
            return Err(rollback_pending_rotation_on_error(
                auth_path_for_rollback.as_deref(),
                pending_rotation,
                err,
            ));
        }
    };
    let key_rotated = !matches!(pending_rotation, PendingLoginRotation::None);
    let mut pending_rotation = Some(pending_rotation);
    let now = auth::now_unix_ns();
    let mut key_changed_failure: Option<String> = None;
    let mut cert_failure: Option<auth::ClearCertError> = None;
    let mut cert_target_failure: Option<String> = None;
    let mut cert_commit_failure: Option<String> = None;
    let mut rotation_commit_failure: Option<String> = None;
    let mut rotation_rollback_failure: Option<String> = None;
    let mut rotation_announcement: Option<(String, String)> = None;
    let mut certs_cached: Vec<String> = Vec::new();
    let mut certs_lost: Vec<String> = Vec::new();
    let mut switched_account = false;
    let written = auth::with_store_lock(&auth_path, || {
        // Verify that the machine key on disk still matches the seed we
        // registered before clearing certs or writing auth.json. If a
        // concurrent login replaced it or left a partial prepared rotation on
        // disk, refuse to publish stale bindings.
        if let Some(expected_seed) = registered_seed {
            let verify_res: Result<(), String> = (|| {
                let layout = auth::identity_layout()
                    .ok_or_else(|| "no home directory to verify machine key".to_string())?;
                if has_pending_rotation_files(&layout) {
                    let phase_text = read_bounded_regular_string_if_present(
                        &rotation_state_path(&layout),
                        MAX_ROTATION_STATE_BYTES,
                        "reading machine key rotation state",
                    )
                    .map_err(|e| format!("could not read machine key rotation state: {e}"))?;
                    match phase_text.as_deref().map(str::trim) {
                        Some("replaced") | Some("registered") => {}
                        None | Some("prepared") => {
                            return Err(
                                "a peer machine key rotation left a partial prepared state on disk"
                                    .to_string(),
                            );
                        }
                        Some(other) => {
                            return Err(format!(
                                "unrecognized machine key rotation phase '{other}'"
                            ));
                        }
                    }
                    if let Some(PendingLoginRotation::Rotated(ref rotation)) = pending_rotation {
                        rotation
                            .verify_pending_ownership()
                            .map_err(|e| e.to_string())?;
                    }
                }
                let current_seed = layout
                    .load_machine_key()
                    .map_err(|e| format!("could not read the machine key on disk: {e}"))?;
                match current_seed {
                    Some(key) if seeds_eq(key.seed(), &expected_seed) => {}
                    Some(_) => {
                        return Err("the machine key on disk changed concurrently".to_string());
                    }
                    None => {
                        return Err("the machine key on disk is missing".to_string());
                    }
                }
                for path in [layout.device_key_path(), layout.legacy_desk_key_path()] {
                    if let Some(key) = read_key_file_if_present(&path)
                        .map_err(|e| format!("could not read the machine key on disk: {e}"))?
                    {
                        if !seeds_eq(key.seed(), &expected_seed) {
                            return Err(format!(
                                "machine key file {} disagrees with the registered key",
                                path.display()
                            ));
                        }
                    }
                }
                Ok(())
            })();
            if let Err(detail) = verify_res {
                key_changed_failure = Some(format!(
                    "verifying machine key before publishing login state: {detail}; \
                     refusing to publish auth.json or device certificates"
                ));
                return Err(std::io::Error::other("machine key changed concurrently"));
            }
        }
        // An earlier login may have been killed between its clear and its
        // publication, leaving a cert moved aside. Under this same lock, and
        // before this login clears anything, that is finished one way or the
        // other: put back when the store still names the account it certifies,
        // dropped when it does not.
        auth::recover_superseded_device_certs();
        let prior = auth::load_from(&auth_path);
        let (prior_account, prior_role) = prior.prior_identity();
        let state = AuthState {
            account_id,
            session_token: tokens.session_token,
            refresh_token: tokens.refresh_token,
            expires_at_ns: now.saturating_add(tokens.expires_in.saturating_mul(1_000_000_000)),
            logged_in_ever: true,
            role: prior_role,
        };
        // Nothing is published yet, so a clear that refuses needs no rollback of
        // the store: the previous sign-in is still the one on disk, untouched,
        // including a corrupt `auth.json` (a recovery artifact, never deleted).
        let switching_accounts = prior_account.is_none_or(|p| p != state.account_id);
        switched_account = prior_account.is_some_and(|p| p != state.account_id);
        let cleared = if discard_cert
            || (issued_cert.is_some() && (switching_accounts || key_rotated))
        {
            match auth::clear_device_cert(prior_account) {
                Ok(cleared) => {
                    if cleared.any() {
                        tracing::info!(
                            replaced = issued_cert.is_some(),
                            "dropped the cached device cert(s) of the previous account: a \
                             retained one keeps naming THAT account for device binding \
                             (`replaced` is whether this login was issued one of its own)"
                        );
                    }
                    Some(cleared)
                }
                Err(e) => {
                    cert_failure = Some(e);
                    if let Some(PendingLoginRotation::Rotated(rotation)) = pending_rotation.take() {
                        let rollback = match rotation.still_owns_pending_rotation() {
                            Ok(true) => rotation.rollback(),
                            Ok(false) => Ok(()),
                            Err(e) => Err(e),
                        };
                        if let Err(rollback_err) = rollback {
                            rotation_rollback_failure = Some(rollback_err.to_string());
                        }
                    }
                    return Err(std::io::Error::other("stale device cert"));
                }
            }
        } else {
            None
        };
        // The cert is cached at every path the clear above EMPTIED as well as this
        // CLI's own: netd resolves the cert from its own environment, so a switch
        // that cleared a relocated cache and wrote only `~/.cerulion/device.cert`
        // would leave netd reading nothing: a desk with no WAN binding after a
        // login that reported success. Paths the clear did not touch are left
        // alone: on a same-account re-login they already hold that account's cert,
        // and rewriting one would replace a symlink netd rotates with a regular
        // file.
        //
        // Every one of them is STAGED here, before the store is published, and
        // published afterwards. Staging writes hidden `.device.cert.<pid>.tmp`
        // siblings no consumer reads, so it opens no window in which a cert and an
        // `auth.json` name different accounts, and it moves the only step that can
        // realistically fail (create + write + fsync in a directory that may be
        // unwritable, full or read-only) to BEFORE the publication: a target that
        // cannot take the cert refuses the whole login, certs back where they were,
        // rather than publishing a session for account B with netd still reading
        // nothing. What is left after the publication is a rename within a
        // directory that has just accepted a file.
        let mut staged: Vec<auth::StagedCert> = Vec::new();
        if let Some(cert) = issued_cert.as_deref() {
            let mut targets: Vec<PathBuf> = vec![cert_path.clone()];
            if let Some(cleared) = &cleared {
                for path in cleared.cleared_paths() {
                    if !targets.iter().any(|t| t == path) {
                        targets.push(path.to_path_buf());
                    }
                }
            }
            // A consumer holding NOTHING is cached too, cleared or not. Its two
            // causes are a login killed part-way through the per-consumer commits
            // (the ones after the kill never took it) and an override pointed at a
            // path that has never held one: in both, there is nothing to clear and
            // nothing at the path to preserve, and leaving it empty is a consumer
            // with no device binding after a login that reported success. Paths
            // that DO hold something are still left alone.
            for path in auth::absent_device_cert_consumer_paths() {
                if !targets.contains(&path) {
                    targets.push(path);
                }
            }
            for path in &targets {
                // A path that already holds THIS cert through a symlink is left
                // exactly as it is. The rewrite would be a no-op in bytes and a
                // change in kind (replacing the link with a regular file, which
                // takes the path out of whatever rotates the link's target) and
                // the only case it arises in is the same-account re-login, where
                // there is nothing to update.
                if symlink_already_holds(path, cert) {
                    tracing::info!(
                        path = %path.display(),
                        "left the device cert symlink alone: it already resolves to this \
                         account's cert, and replacing it with a regular file would take the \
                         path out of the rotation the link is part of"
                    );
                    continue;
                }
                match auth::stage_device_cert_at(path, cert) {
                    Ok(pending) => staged.push(pending),
                    Err(e) => {
                        // Nothing is published, and the staging files of the
                        // targets that DID take it are unlinked as `staged` drops.
                        cert_target_failure = Some(format!("{}: {e}", path.display()));
                        if let Some(cleared) = &cleared {
                            if let Err(lost) = cleared.put_back() {
                                certs_lost = lost;
                            }
                        }
                        if let Some(PendingLoginRotation::Rotated(rotation)) =
                            pending_rotation.take()
                        {
                            let rollback = match rotation.still_owns_pending_rotation() {
                                Ok(true) => rotation.rollback(),
                                Ok(false) => Ok(()),
                                Err(e) => Err(e),
                            };
                            if let Err(rollback_err) = rollback {
                                rotation_rollback_failure = Some(rollback_err.to_string());
                            }
                        }
                        return Err(std::io::Error::other("device cert target"));
                    }
                }
            }
        }
        // Publish the coupled leaf + issuer cache LAST. Its reader also holds
        // this lock and requires the leaf to equal device.cert and the current
        // account/key. A crash, failed rename, or identity-only login therefore
        // leaves either a matching chain or an explicit re-login requirement.
        // Identity-only login clears device.cert above, invalidating any old
        // chain without changing the existing cert recovery protocol.
        if let (Some(cert), Some(intermediate)) =
            (issued_cert.as_deref(), issued_intermediate.as_deref())
        {
            let chain_path = crate::owner_certificate::cache_path(&auth_path);
            match crate::owner_certificate::stage_at(&chain_path, cert, intermediate) {
                Ok(pending) => staged.push(pending),
                Err(e) => {
                    cert_target_failure = Some(format!("{}: {e}", chain_path.display()));
                    if let Some(cleared) = &cleared {
                        if let Err(lost) = cleared.put_back() {
                            certs_lost = lost;
                        }
                    }
                    if let Some(PendingLoginRotation::Rotated(rotation)) = pending_rotation.take() {
                        let rollback = match rotation.still_owns_pending_rotation() {
                            Ok(true) => rotation.rollback(),
                            Ok(false) => Ok(()),
                            Err(e) => Err(e),
                        };
                        if let Err(rollback_err) = rollback {
                            rotation_rollback_failure = Some(rollback_err.to_string());
                        }
                    }
                    return Err(std::io::Error::other("device chain target"));
                }
            }
        }
        // A login publishing a rotated key, whether it rotated the key
        // itself or is finishing a rotation another login started, records
        // that it is publishing before it writes auth.json. From here on the
        // rotation counts as finished for rollback, so a peer login cannot
        // restore the revoked key if this login stops between publishing
        // auth.json and committing, or its commit fails. The journal itself
        // stays `replaced` until the commit, so if this login fails to publish
        // or stops before publishing, repair does not clear team credentials.
        let mut publishing_marker_preexisted = false;
        let rotation_layout_to_mark = match pending_rotation.as_ref() {
            Some(PendingLoginRotation::PendingReplaced { layout }) => Some(layout),
            Some(PendingLoginRotation::Rotated(rotation)) => Some(&rotation.layout),
            Some(PendingLoginRotation::None) | None => None,
        };
        if let Some(layout) = rotation_layout_to_mark {
            if has_pending_rotation_files(layout) {
                // A marker already here belongs to an earlier login that
                // published, so a failure of this login must leave it.
                publishing_marker_preexisted = match rotation_is_publishing(layout) {
                    Ok(preexisted) => preexisted,
                    Err(e) => {
                        if let Some(cleared) = &cleared {
                            if let Err(lost) = cleared.put_back() {
                                certs_lost = lost;
                            }
                        }
                        return Err(std::io::Error::other(e.to_string()));
                    }
                };
                if let Err(e) = write_private_atomic(
                    &rotation_publishing_path(layout),
                    b"publishing\n",
                    "recording publishing machine key rotation state before publishing login",
                ) {
                    if let Some(cleared) = &cleared {
                        if let Err(lost) = cleared.put_back() {
                            certs_lost = lost;
                        }
                    }
                    // The marker may have been renamed into place before the
                    // failure, which would stop this login's own rollback.
                    if !publishing_marker_preexisted {
                        if let Err(marker_err) = remove_if_present_and_sync(
                            &rotation_publishing_path(layout),
                            "removing publishing machine key rotation state",
                        ) {
                            rotation_rollback_failure = Some(marker_err.to_string());
                        }
                    }
                    if let Some(PendingLoginRotation::Rotated(rotation)) = pending_rotation.take() {
                        let rollback = match rotation.still_owns_pending_rotation() {
                            Ok(true) => rotation.rollback(),
                            Ok(false) => Ok(()),
                            Err(e) => Err(e),
                        };
                        if let Err(rollback_err) = rollback {
                            rotation_rollback_failure = Some(rollback_err.to_string());
                        }
                    }
                    return Err(std::io::Error::other(e.to_string()));
                }
            }
        }
        if let Err(e) = auth::write_to(&auth_path, &state) {
            // The switch did not happen, so the certs it discarded belong back
            // where they were. Ones that cannot be put back are a LOST binding
            // and are named: the failure is no longer just "could not write".
            if let Some(cleared) = &cleared {
                if let Err(lost) = cleared.put_back() {
                    certs_lost = lost;
                }
            }
            // Nothing was published, so this login's publishing marker goes
            // away and its own rotation can roll back as before. A marker an
            // earlier login left after publishing stays.
            if let Some(layout) = pending_rotation_layout(pending_rotation.as_ref()) {
                if !publishing_marker_preexisted {
                    if let Err(marker_err) = remove_if_present_and_sync(
                        &rotation_publishing_path(layout),
                        "removing publishing machine key rotation state",
                    ) {
                        rotation_rollback_failure = Some(marker_err.to_string());
                    }
                }
            }
            if let Some(PendingLoginRotation::Rotated(rotation)) = pending_rotation.take() {
                let rollback = match rotation.still_owns_pending_rotation() {
                    Ok(true) => rotation.rollback(),
                    Ok(false) => Ok(()),
                    Err(e) => Err(e),
                };
                if let Err(rollback_err) = rollback {
                    rotation_rollback_failure = Some(rollback_err.to_string());
                }
            }
            return Err(e);
        }
        // The store now names the account these certs were issued to, so publishing
        // them can no longer split the two. The renames are still one per consumer
        // and nothing fuses them, so a failure part-way through leaves SOME consumers
        // on the new cert and the rest on nothing, and the login reports that rather
        // than returning success. The ones that landed KEEP it: every one of them
        // names the account the store now names, so nothing is misbound, and taking
        // them back out would turn a desk that is partly bound into one that is not
        // bound at all, including a path that held a perfectly good cert for this
        // same account before this login touched it. What is left empty is filled by
        // the next command that resolves the binding (which caches the cert it
        // verified at every consumer that has none) or by the next login.
        let mut committed: Vec<PathBuf> = Vec::new();
        for pending in staged {
            let path = pending.path().to_path_buf();
            match pending.commit() {
                Ok(()) => committed.push(path),
                Err(e) => {
                    cert_commit_failure = Some(format!("{}: {e}", path.display()));
                    // The stagings still pending are unlinked as they drop.
                    break;
                }
            }
        }
        // Published: the asides hold a cert for an account this machine is no
        // longer signed in to, so there is nothing left to roll back to and they
        // are dropped, including on the commit failure below, whose recovery is a
        // fresh login, never the previous account's cert.
        if let Some(cleared) = &cleared {
            cleared.discard();
        }
        if cert_commit_failure.is_some() {
            certs_cached = committed
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>();
        }
        #[cfg(test)]
        tests::publish_commit_barrier::pause_if_armed(&auth_path);
        // Commit any pending machine-key rotation only now that auth.json has
        // been written durably, so a failed login never deletes team credentials.
        match pending_rotation.take() {
            Some(PendingLoginRotation::Rotated(rotation)) => {
                let old_fp = rotation.old_fingerprint();
                let new_fp = rotation.new_fingerprint();
                match rotation.commit() {
                    Ok(()) => {
                        rotation_announcement = Some((old_fp, new_fp));
                    }
                    Err(e) => {
                        rotation_commit_failure = Some(format!(
                            "re-registered rotated device key ({old_fp} -> {new_fp}), \
                             but finalizing local key rotation failed: {e}"
                        ));
                    }
                }
            }
            Some(PendingLoginRotation::PendingReplaced { layout }) => {
                if let Err(e) = finish_pending_replaced_rotation(&layout) {
                    rotation_commit_failure =
                        Some(format!("finalizing pending local key rotation failed: {e}"));
                }
            }
            None | Some(PendingLoginRotation::None) => {}
        }
        Ok(state)
    });
    let append_rollback_failure = |base: CliError, rb: Option<String>| match rb {
        Some(rollback_err) => CliError::Login(format!(
            "{base}; rolling back the rotated device key also failed: {rollback_err}"
        )),
        None => base,
    };
    let state = match written {
        Ok(state) => state,
        Err(_) if key_changed_failure.is_some() => {
            return Err(CliError::Login(key_changed_failure.unwrap()));
        }
        // Nothing was published, so this refusal changed nothing, unless the
        // all-or-nothing clear could not put a cert back, which the message says.
        Err(_) if cert_failure.is_some() => {
            let e = cert_failure.unwrap();
            return Err(append_rollback_failure(
                stale_cert_error(&e, e.unrestored(), discard_cert),
                rotation_rollback_failure,
            ));
        }
        // A cert target that could not even be staged: the session is NOT
        // published, so the sign-in has to be re-run once the path is writable;
        // claiming success here would name the new account in the store while a
        // consumer netd reads holds nothing.
        Err(_) if cert_target_failure.is_some() => {
            let lost = if certs_lost.is_empty() {
                String::new()
            } else {
                format!(
                    "; and the device cert(s) this login discarded could not be put back ({}), \
                     so this machine has no cached device binding at all",
                    certs_lost.join("; ")
                )
            };
            return Err(append_rollback_failure(
                CliError::Login(format!(
                    "signed in upstream, but the issued device cert cannot be cached where a \
                     consumer reads it ({}), so nothing was published locally: every consumer \
                     still reads what it read before{lost}. Make that path writable and run \
                     `cerulion login` again",
                    cert_target_failure.unwrap()
                )),
                rotation_rollback_failure,
            ));
        }
        Err(e) => {
            let lost = if certs_lost.is_empty() {
                String::new()
            } else {
                format!(
                    "; and the device cert(s) this login discarded could not be put back \
                     ({}), so this machine has no cached device binding: run `cerulion login` \
                     again once the store is writable",
                    certs_lost.join("; ")
                )
            };
            let base_err =
                CliError::Login(format!("could not write ~/.cerulion/auth.json: {e}{lost}"));
            if let Some(remaining) = pending_rotation.take() {
                return Err(rollback_pending_rotation_on_error(
                    Some(&auth_path),
                    remaining,
                    base_err,
                ));
            }
            return Err(append_rollback_failure(base_err, rotation_rollback_failure));
        }
    };
    if let Some(failed) = rotation_commit_failure {
        return Err(CliError::Login(failed));
    }
    if let Some((old_fp, new_fp)) = rotation_announcement {
        tracing::info!(
            old_fingerprint = %old_fp,
            new_fingerprint = %new_fp,
            "rotated revoked device key, cleared team credentials, and re-registered"
        );
        writeln!(
            out,
            "Rotated revoked device key ({old_fp} -> {new_fp}), cleared local team credentials, and re-registered this machine."
        )?;
    }
    // The session is published and correct; the cert cache is not, and a caller
    // told "signed in" would go on to use a WAN plane with no device binding. It
    // is reported as a failure of THIS login, naming the path to fix.
    if let Some(failed) = cert_commit_failure {
        let cached = if certs_cached.is_empty() {
            " — no consumer on this desk has one, so it resolves no device binding".to_string()
        } else {
            format!(
                " — these caches did take it and KEEP it ({}), since they name the account \
                 just signed in, so the consumers reading them are bound and the rest are \
                 not",
                certs_cached.join("; ")
            )
        };
        return Err(CliError::Login(format!(
            "signed in as {}, but the issued device cert could not be published where a \
             consumer reads it ({failed}){cached}. Run `cerulion login` again with that \
             path writable",
            state.account_id
        )));
    }
    // NOT "account owner" — ownership binds at robot registration (`POST /v1/robots`); a desk
    // (Studio ⊃ CLI) signs in but owns no robot.
    writeln!(out, "\nSigned in as {}.", state.account_id)?;
    Ok(LoginOutcome {
        state,
        switched_account,
        telemetry_anon_id,
    })
}

/// Whether `path` is a SYMLINK that already resolves to exactly `cert` — the one
/// case where a cert target is left untouched rather than rewritten.
///
/// It arises on a same-account re-login: the cert has not changed, so the write
/// would alter nothing but the KIND of the entry, replacing a link (which whatever
/// maintains the target keeps rotating) with a regular file this CLI owns. A
/// regular file at the path is still rewritten — that is the CLI's own file, and
/// leaving it alone would be indistinguishable from never having checked.
///
/// Only a link to a REGULAR file is read: following one to a FIFO with no writer
/// would hang the login, so anything else answers `false` and takes the ordinary
/// replace path (which unlinks the link rather than writing through it).
pub(crate) fn symlink_already_holds(path: &Path, cert: &str) -> bool {
    match std::fs::symlink_metadata(path) {
        Ok(md) if md.file_type().is_symlink() => {}
        _ => return false,
    }
    match std::fs::metadata(path) {
        Ok(md) if md.is_file() => {}
        _ => return false,
    }
    std::fs::read(path).is_ok_and(|bytes| bytes == cert.as_bytes())
}

/// The refusal a login answers with when the stale cert outlives it. `e` names
/// the files that are still there — which is not always `~/.cerulion/device.cert`,
/// since netd's env overrides relocate the cache and naming the wrong file hands
/// the user the wrong recovery target.
///
/// `unrestored` is the second failure: the all-or-nothing clear removed those
/// certs and could not put them back, so the previous sign-in did NOT survive
/// intact — its device binding is gone. Claiming it was "left in place" would
/// send the user away from the only recovery there is (sign in again to be
/// re-certified), so the message distinguishes the two.
///
/// `identity_only` picks the CAUSE clause: a service that certifies nothing is a
/// different problem from a certifying one that just moved this machine to
/// another account, and a user told the wrong one looks for the wrong fix.
fn stale_cert_error(
    e: &auth::ClearCertError,
    unrestored: &[String],
    identity_only: bool,
) -> CliError {
    let outcome = if unrestored.is_empty() {
        "Your previous sign-in is left in place, exactly as it was. Delete the file(s) named \
         above and run `cerulion login` again"
            .to_string()
    } else {
        // NOT "delete the file(s) named above": these ones are already gone, and
        // the only thing left to do about them is to be certified again.
        format!(
            "and the device cert at {} was cleared and could NOT be put back, so the previous \
             sign-in's device binding is gone even though its session is untouched. Delete any \
             of the file(s) named above that is still there, then run `cerulion login` again to \
             be certified afresh",
            unrestored.join("; ")
        )
    };
    let cause = if identity_only {
        "this account service issues no device certificate, and one cached from an earlier \
         login could not be removed"
    } else {
        "this login was certified for a different account, and the previous account's cached \
         certificate could not be removed"
    };
    CliError::Login(format!(
        "{cause}: {e} — it would keep naming that account for device binding. {outcome}"
    ))
}

/// Print the RFC 8628 device prompt: the verification URL + short code, ready to
/// copy from an ssh session into a browser on any device.
fn print_device_prompt(out: &mut dyn Write, start: &DeviceStart) -> CliResult<()> {
    writeln!(
        out,
        "To finish signing in, open this URL in a browser on any device:\n\n    {}\n\n\
         and enter the code:\n\n    {}\n",
        start.verification_uri, start.user_code
    )?;
    writeln!(
        out,
        "(or open the direct link: {})\n",
        start.verification_uri_complete
    )?;
    writeln!(out, "Waiting for authorization...")?;
    Ok(())
}

/// Poll `/v1/auth/device/poll` until the user authorizes, honoring the server's
/// `interval` + RFC 8628 `slow_down`, bounded by `expires_in` and a hard cap.
fn poll_for_tokens(
    client: &reqwest::blocking::Client,
    base: &str,
    start: &DeviceStart,
    out: &mut dyn Write,
) -> CliResult<TokenResponse> {
    let mut interval = Duration::from_secs(start.interval.max(1));
    let expiry = if start.expires_in == 0 {
        POLL_HARD_CAP
    } else {
        Duration::from_secs(start.expires_in).min(POLL_HARD_CAP)
    };
    let deadline = Instant::now() + expiry;
    let body = serde_json::json!({ "device_code": start.device_code });
    loop {
        if Instant::now() >= deadline {
            return Err(CliError::Login(
                "login timed out waiting for authorization — run `cerulion login` again".into(),
            ));
        }
        poll_wait(interval);
        let resp = client
            .post(format!("{base}/v1/auth/device/poll"))
            .json(&body)
            .send()
            .map_err(|e| CliError::Login(format!("polling the account service failed: {e}")))?;
        if resp.status().is_success() {
            return resp
                .json::<TokenResponse>()
                .map_err(|e| CliError::Login(format!("could not parse the token response: {e}")));
        }
        let err: ErrorBody = resp.json().unwrap_or_default();
        match err.error.as_str() {
            "authorization_pending" => {
                let _ = write!(out, ".");
                let _ = out.flush();
                continue;
            }
            // RFC 8628: back off by +5s and keep polling. Clamp to the time
            // left before `deadline` so a server spamming slow_down can never
            // inflate the sleep past the POLL_HARD_CAP backstop.
            "slow_down" => {
                interval += Duration::from_secs(5);
                let remaining = deadline.saturating_duration_since(Instant::now());
                interval = interval.min(remaining.max(Duration::from_secs(1)));
                continue;
            }
            "expired_token" => {
                return Err(CliError::Login(
                    "the login code expired before you authorized — run `cerulion login` again"
                        .into(),
                ));
            }
            other => {
                let detail = if err.error_description.is_empty() {
                    other.to_string()
                } else {
                    err.error_description
                };
                return Err(CliError::Login(format!("login failed: {detail}")));
            }
        }
    }
}

/// Wait `requested` before the next device-flow poll.
///
/// The `std::thread::sleep` below is the wait in every build. The statement
/// above it is compiled only under `cfg(test)` or `test-seams`, and acts only on
/// a thread inside `PollWaitLog::shorten_during`: it records `requested` in that
/// log, blocks first if the test called `PollWaitLog::hold_next_wait`, and
/// answers 5 ms as the duration to sleep. Every other thread, and every build
/// without the gate, sleeps `requested`.
fn poll_wait(requested: Duration) {
    let slept = requested;
    #[cfg(any(test, feature = "test-seams"))]
    let slept = poll_wait_log::slept_for(slept);
    std::thread::sleep(slept);
}

#[cfg(any(test, feature = "test-seams"))]
#[doc(hidden)]
pub use poll_wait_log::PollWaitLog;

#[cfg(any(test, feature = "test-seams"))]
mod poll_wait_log {
    use std::cell::RefCell;
    use std::sync::{mpsc, Arc, Mutex, PoisonError};
    use std::time::Duration;

    /// What an opted-in thread sleeps per poll wait.
    const SHORT_POLL_WAIT: Duration = Duration::from_millis(5);

    /// **Test-only.** The intervals the device-flow poll loop asked to wait on
    /// the threads that opted in, so a test pins the 1 s floor and the
    /// `slow_down` back-off without sleeping them.
    ///
    /// The opt-in is per thread: [`PollWaitLog::shorten_during`] sets a
    /// `thread_local!` slot for the length of its closure, so a login on any
    /// other thread keeps the shipped wait. Clones share one record.
    #[derive(Clone, Default)]
    pub struct PollWaitLog {
        shared: Arc<Shared>,
    }

    #[derive(Default)]
    struct Shared {
        requested: Mutex<Vec<Duration>>,
        held: Mutex<Option<mpsc::Receiver<()>>>,
    }

    thread_local! {
        static OPTED_IN: RefCell<Option<PollWaitLog>> = const { RefCell::new(None) };
    }

    impl PollWaitLog {
        /// Run `f` on the calling thread with every poll wait it makes recorded
        /// here and shortened to 5 ms. The thread's previous opt-in, if any, is
        /// restored when `f` returns or unwinds.
        pub fn shorten_during<T>(&self, f: impl FnOnce() -> T) -> T {
            struct Restore(Option<PollWaitLog>);
            impl Drop for Restore {
                fn drop(&mut self) {
                    let previous = self.0.take();
                    OPTED_IN.with(|slot| *slot.borrow_mut() = previous);
                }
            }
            let previous = OPTED_IN.with(|slot| slot.replace(Some(self.clone())));
            let _restore = Restore(previous);
            f()
        }

        /// Block the next recorded poll wait until the returned sender sends or
        /// is dropped. The wait records its interval before it blocks.
        pub fn hold_next_wait(&self) -> mpsc::Sender<()> {
            let (release, held) = mpsc::channel();
            *self
                .shared
                .held
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = Some(held);
            release
        }

        /// Every interval recorded so far, in the order the loop asked for them.
        #[must_use]
        pub fn requested(&self) -> Vec<Duration> {
            self.shared
                .requested
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .clone()
        }
    }

    /// The duration `poll_wait` sleeps for `requested` on the calling thread:
    /// `requested` itself on a thread that has not opted in. On an opted-in
    /// thread it records `requested`, waits out a hold set by `hold_next_wait`,
    /// and answers 5 ms.
    pub(super) fn slept_for(requested: Duration) -> Duration {
        let Some(log) = OPTED_IN.with(|slot| slot.borrow().clone()) else {
            return requested;
        };
        log.shared
            .requested
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(requested);
        let held = log
            .shared
            .held
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        if let Some(held) = held {
            // A send and a dropped sender both end the hold.
            let _ = held.recv();
        }
        SHORT_POLL_WAIT
    }
}

// ===========================================================================
// sign-out
// ===========================================================================

/// What [`run_logout`] did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LogoutOutcome {
    /// No session was stored here (never signed in, or already signed out);
    /// nothing was changed.
    NotSignedIn,
    /// The local session was removed and the account service revoked it.
    SignedOut {
        /// The account this machine was signed in to.
        account_id: String,
    },
    /// The local session was removed, but the account service did not confirm
    /// the revoke, so the session stays valid there until it expires.
    SignedOutUnrevoked {
        /// The account this machine was signed in to.
        account_id: String,
        /// Why the revoke was not confirmed.
        reason: String,
    },
}

/// Sign this machine out: remove the session from `~/.cerulion/auth.json`,
/// then revoke it at the account service (`POST /v1/auth/revoke`).
///
/// The local credential goes FIRST, under the store lock, so a sign-out with
/// no network still signs the machine out; the rewritten store keeps the
/// account id and `logged_in_ever` (see [`auth::signed_out_store`]) and every
/// identity-needing command is then refused until the next `cerulion login`.
/// The revoke is the same request Studio's "Sign out" sends, and the service
/// treats an unknown token as success, so a repeat is harmless.
///
/// A device certificate cached by a certifying issuer (`cerulion-accountd`)
/// is left in place: it is revoked with `cerulion account devices revoke`,
/// and the next `cerulion login` replaces it.
///
/// A machine with no `auth.json` is left untouched (not even the store lock
/// file is created).
///
/// # Errors
///
/// The store could not be read or rewritten; nothing was signed out. A revoke
/// the service did not confirm is [`LogoutOutcome::SignedOutUnrevoked`], not
/// an error: the machine IS signed out.
pub fn run_logout() -> CliResult<LogoutOutcome> {
    let auth_path = auth::auth_json_path().ok_or_else(|| {
        CliError::Login(
            "no home directory (set CERULION_HOME) to locate ~/.cerulion/auth.json".to_string(),
        )
    })?;
    if !auth_path.try_exists().unwrap_or(true) {
        return Ok(LogoutOutcome::NotSignedIn);
    }
    let signed_out = auth::with_store_lock(&auth_path, || {
        let state = match auth::load_from(&auth_path) {
            auth::LoadedAuth::Present(state) => state,
            auth::LoadedAuth::Absent | auth::LoadedAuth::SignedOut { .. } => return Ok(None),
            auth::LoadedAuth::Corrupt(reason) => {
                return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, reason))
            }
        };
        let prior = std::fs::read(&auth_path)?;
        let body = auth::signed_out_store(&prior)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        auth::publish_store_bytes(&auth_path, &body)?;
        Ok(Some(state))
    })
    .map_err(|e| {
        CliError::Login(format!(
            "could not sign out: {} was not changed ({e})",
            auth_path.display()
        ))
    })?;
    let Some(state) = signed_out else {
        return Ok(LogoutOutcome::NotSignedIn);
    };
    Ok(match revoke_session(&state) {
        Ok(()) => LogoutOutcome::SignedOut {
            account_id: state.account_id,
        },
        Err(e) => LogoutOutcome::SignedOutUnrevoked {
            account_id: state.account_id,
            reason: e.to_string(),
        },
    })
}

/// `POST /v1/auth/revoke` for `state`'s session. The body names both tokens:
/// the hosted issuer retires the session by its `refresh_token`,
/// `cerulion-accountd` by `token` (either of the pair).
fn revoke_session(state: &AuthState) -> CliResult<()> {
    revoke_session_with_timeout(state, HTTP_TIMEOUT)
}

fn revoke_session_with_timeout(state: &AuthState, timeout: Duration) -> CliResult<()> {
    let base = account_service_base();
    let client = build_http_client_with_timeout(reqwest::redirect::Policy::default(), timeout)?;
    let path = "/v1/auth/revoke";
    let resp = client
        .post(format!("{base}{path}"))
        .bearer_auth(&state.session_token)
        .json(&serde_json::json!({
            "refresh_token": state.refresh_token,
            "token": state.refresh_token,
        }))
        .send()
        .map_err(|e| {
            let service = redact_service_url(&base);
            CliError::Login(format!(
                "the account service ({service}) is unreachable: {}",
                e.without_url()
            ))
        })?;
    let status = resp.status();
    if status.is_success() {
        return Ok(());
    }
    let err: ErrorBody = resp.json().unwrap_or_default();
    Err(CliError::Login(format!(
        "{path} refused ({status}): {}",
        if err.error_description.is_empty() {
            err.error
        } else {
            err.error_description
        }
    )))
}

/// Opportunistically refresh a STALE session: if this
/// logged-in-ever machine's cached session is expired, exchange the refresh
/// token for a fresh session (`POST /v1/auth/refresh`) and persist it. Returns
/// the fresh state, or `None` when nothing needed refreshing — and also when
/// another writer (Studio, a second `cerulion`) moved the store while the
/// exchange was in flight, in which case the refreshed session is deliberately
/// NOT published (see the publication step).
///
/// This is the **WAN-operation companion** (the fill side of [`auth::wan_gate`]'s
/// row 4) — a cloud-touching op calls it before dialing so it presents a valid
/// session. It is deliberately NOT wired into the local gate
/// ([`ensure_login_gate`]): the local proceed path stays ZERO-network (no
/// offline horizon), and a refresh failure here NEVER blocks local operation.
///
/// Account commands use this companion; automatic topic discovery uses
/// [`refresh_session_if_stale_within`] to keep the same rotation protocol bounded.
/// The e2e
/// (`stale_session_refreshes_against_the_real_service`) is its live proof.
pub fn refresh_session_if_stale() -> CliResult<Option<AuthState>> {
    refresh_session_until(None, &std::time::Instant::now)
}

/// Bound refresh-lock acquisition and the HTTP exchange by `budget`.
/// A successful rotation gets one additional second to publish or retire it.
/// Runs on the calling thread.
/// The refresh token is single-use: never abandon this exchange on a worker thread.
pub fn refresh_session_if_stale_within(budget: Duration) -> CliResult<Option<AuthState>> {
    refresh_session_until(
        Some(std::time::Instant::now() + budget),
        &std::time::Instant::now,
    )
}

/// [`refresh_session_if_stale_within`] (unbounded with no `budget`, as
/// [`refresh_session_if_stale`]) that spends no refresh token once `stopping`
/// is set: it is read before the refresh lock is taken and again right before
/// the exchange. A process told to stop (the robot's revocation worker, which
/// netd stops within a grace sized for one exchange in flight) so never starts
/// an exchange the stop can cut short.
pub(crate) fn refresh_session_if_stale_unless_stopping(
    budget: Option<Duration>,
    stopping: &std::sync::atomic::AtomicBool,
) -> CliResult<Option<AuthState>> {
    refresh_session_with_settlement(
        budget.map(|budget| std::time::Instant::now() + budget),
        &std::time::Instant::now,
        REFRESH_SETTLEMENT_BUDGET,
        Some(&|| stopping.load(std::sync::atomic::Ordering::SeqCst)),
    )
}

/// The refusal of a refresh that a stop kept from sending its exchange.
const STOP_REFUSAL: &str = "the session was not refreshed: this process is stopping";

/// Whether `error` is the refusal of a refresh a stop kept from sending its
/// exchange ([`refresh_session_if_stale_unless_stopping`]).
pub(crate) fn is_stop_refusal(error: &CliError) -> bool {
    matches!(error, CliError::Login(message) if message == STOP_REFUSAL)
}

// A successful exchange has consumed the old refresh token. Publication (or
// retirement after a concurrent sign-out) must not inherit an exhausted HTTP
// budget and discard the only replacement pair before a briefly busy store clears.
const REFRESH_SETTLEMENT_BUDGET: Duration = Duration::from_secs(1);
// Do not spend a single-use token on a request that cannot receive a reply.
const REFRESH_REQUEST_FLOOR: Duration = Duration::from_millis(250);

/// What is left of `deadline` at `now`, zero once it has passed, or `fallback`
/// for an unbounded refresh.
fn refresh_remaining(
    deadline: Option<std::time::Instant>,
    fallback: Duration,
    now: std::time::Instant,
) -> Duration {
    deadline.map_or(fallback, |deadline| deadline.saturating_duration_since(now))
}

/// Retire a rotated session that was never persisted to disk, bounded by the
/// larger of what remains of the request budget and the settlement window.
fn revoke_unpublished_session(
    state: &AuthState,
    deadline: Option<std::time::Instant>,
    settlement_deadline: Option<std::time::Instant>,
    now: std::time::Instant,
) -> CliResult<()> {
    let remaining = refresh_remaining(deadline, HTTP_TIMEOUT, now).max(refresh_remaining(
        settlement_deadline,
        Duration::ZERO,
        now,
    ));
    if remaining.is_zero() {
        return Err(CliError::Login(
            "session refresh exceeded its time budget".into(),
        ));
    }
    revoke_session_with_timeout(state, remaining)
}

/// The refresh both public wrappers call: [`refresh_session_with_settlement`]
/// with [`REFRESH_SETTLEMENT_BUDGET`]. The wrappers pass the monotonic clock.
fn refresh_session_until(
    deadline: Option<std::time::Instant>,
    now: &dyn Fn() -> std::time::Instant,
) -> CliResult<Option<AuthState>> {
    refresh_session_with_settlement(deadline, now, REFRESH_SETTLEMENT_BUDGET, None)
}

/// Every budget is read off `now`. The store wait for publishing or retiring
/// the rotated pair is `settlement`; for a bounded refresh it runs from the
/// moment the exchange answered, and a revoke after a superseded publication
/// spends what is left of it. Once `stopping` answers true, read before the
/// refresh lock and again before the exchange, no exchange is sent.
fn refresh_session_with_settlement(
    deadline: Option<std::time::Instant>,
    now: &dyn Fn() -> std::time::Instant,
    settlement: Duration,
    stopping: Option<&dyn Fn() -> bool>,
) -> CliResult<Option<AuthState>> {
    let stop_requested = || -> CliResult<()> {
        match stopping {
            Some(stopping) if stopping() => Err(CliError::Login(STOP_REFUSAL.into())),
            _ => Ok(()),
        }
    };
    let loaded = auth::load();
    let Some(state) = loaded.state() else {
        // Never logged in (or corrupt) — nothing to refresh (the gate handles it).
        return Ok(None);
    };
    if state.session_is_valid(auth::now_unix_ns()) {
        return Ok(None); // still fresh — no cloud call.
    }
    // A refresh token is single-use (beyond the account service's short reuse
    // window), so refreshes are serialized across processes: hold the refresh
    // lock, re-read, and exchange only if the stored session is still stale. A process that waited finds the session a peer
    // just refreshed and returns without a request.
    let auth_path = auth::auth_json_path().ok_or_else(|| {
        CliError::Login(
            "no home directory (set CERULION_HOME) to store ~/.cerulion/auth.json".to_string(),
        )
    })?;
    stop_requested()?;
    let refresh_lock = match deadline {
        Some(_) => auth::hold_refresh_lock_within(
            &auth_path,
            refresh_remaining(deadline, HTTP_TIMEOUT, now()),
        ),
        None => auth::hold_refresh_lock(&auth_path),
    };
    let _refreshing =
        refresh_lock.map_err(|e| CliError::Login(format!("could not refresh the session: {e}")))?;
    let loaded = auth::load_from(&auth_path);
    let Some(state) = loaded.state() else {
        return Ok(None);
    };
    if state.session_is_valid(auth::now_unix_ns()) {
        return Ok(None);
    }
    stop_requested()?;
    let base = account_service_base();
    let remaining = refresh_remaining(deadline, HTTP_TIMEOUT, now());
    if remaining < REFRESH_REQUEST_FLOOR {
        return Err(CliError::Login(
            "session refresh exceeded its time budget".into(),
        ));
    }
    let client = build_http_client_with_timeout(reqwest::redirect::Policy::default(), remaining)?;
    let refreshed: TokenResponse = post_json(
        &client,
        &base,
        "/v1/auth/refresh",
        &serde_json::json!({ "refresh_token": state.refresh_token }),
    )?;
    let settlement_deadline = deadline.map(|_| now() + settlement);
    let issued_at_ns = auth::now_unix_ns();
    let new_state = AuthState {
        account_id: state.account_id.clone(),
        session_token: refreshed.session_token,
        refresh_token: refreshed.refresh_token,
        expires_at_ns: issued_at_ns
            .saturating_add(refreshed.expires_in.saturating_mul(1_000_000_000)),
        logged_in_ever: true,
        // A token refresh preserves this machine's install-determined
        // role (it is orthogonal to the session).
        role: state.role,
    };
    // Publish under the store lock, and only if the store still holds the refresh
    // token we exchanged. The lock is taken HERE rather than around the whole
    // function on purpose: an HTTP round trip inside it would make every peer
    // writer (Studio's sign-out, a concurrent `cerulion login`) wait on the
    // network, and the lock's whole value is that it is held for microseconds.
    // So the exchange runs unlocked and the publication is conditional — a peer
    // that signed out or logged in while we were refreshing is NOT overwritten
    // with the session it just retired.
    let publication = match auth::with_store_lock_within(
        &auth_path,
        refresh_remaining(settlement_deadline, settlement, now()),
        || {
            let current = auth::load_from(&auth_path);
            let current_refresh = current.state().map(|c| c.refresh_token.as_str());
            match refresh_publication(
                current_refresh,
                &state.refresh_token,
                &new_state.refresh_token,
            ) {
                RefreshPublication::Publish => {
                    auth::write_to(&auth_path, &new_state).map(|()| RefreshPublication::Publish)
                }
                other => Ok(other),
            }
        },
    ) {
        Ok(publication) => publication,
        Err(e) => {
            // A peer holding the store lock past the settlement budget may
            // have already published this same replayed pair (from the account
            // service's reuse window). `auth.json` is renamed atomically, so a
            // lock-free read catches that case before revoking a live session.
            if auth::load_from(&auth_path)
                .state()
                .is_some_and(|c| c.refresh_token == new_state.refresh_token)
            {
                return Ok(Some(new_state));
            }
            // `write_to` is atomic (stage + rename), so any other lock timeout
            // or write error leaves `new_state` unpersisted while the
            // single-use refresh token is already spent. Retire the rotated
            // pair so no orphaned session remains live at the account service.
            return Err(
                match revoke_unpublished_session(&new_state, deadline, settlement_deadline, now()) {
                    Ok(()) => CliError::Login(format!(
                        "could not persist the refreshed session: {e}; the rotated session was revoked"
                    )),
                    Err(revoke_err) => {
                        tracing::warn!(
                            error = %revoke_err,
                            "could not revoke the unpublished refreshed session"
                        );
                        CliError::Login(format!(
                            "could not persist the refreshed session: {e}; revoking the rotated session also failed: {revoke_err}"
                        ))
                    }
                },
            );
        }
    };
    if publication == RefreshPublication::AlreadyStored {
        // A peer writer (Studio's team page) stored this same pair first: the
        // service's reuse window answered both exchanges with the pair one
        // rotation issued. It is the live pair, so it is kept, not revoked.
        return Ok(Some(new_state));
    }
    if publication == RefreshPublication::Superseded {
        // The exchange rotated the session onto `new_state` (refresh is
        // single-use), and nothing on this machine holds that pair: a sign-out
        // revoked only the pair we exchanged, and a login or a peer's refresh
        // holds a different session. Retire it whatever replaced it, so no
        // session stays live at the service that this machine cannot sign out.
        if let Err(e) = revoke_unpublished_session(&new_state, deadline, settlement_deadline, now())
        {
            tracing::warn!(error = %e, "could not revoke the unpublished refreshed session");
        }
        tracing::warn!(
            path = %auth_path.display(),
            "the local account state changed while the session was being refreshed — the \
             refreshed session was NOT written (the other writer's state stands)"
        );
        return Ok(None);
    }
    Ok(Some(new_state))
}

/// What [`refresh_session_if_stale`] does with the pair an exchange returned,
/// decided under the store lock from the refresh token the store holds now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RefreshPublication {
    /// The store still holds the exchanged token: write the new pair.
    Publish,
    /// The store already holds the new pair (a peer stored the same replayed
    /// pair): keep it.
    AlreadyStored,
    /// The store is absent, corrupt, or holds a different pair: a newer writer
    /// moved it, and the new pair is revoked unpublished.
    Superseded,
}

fn refresh_publication(
    current_refresh: Option<&str>,
    exchanged_refresh: &str,
    new_refresh: &str,
) -> RefreshPublication {
    match current_refresh {
        Some(c) if c == exchanged_refresh => RefreshPublication::Publish,
        Some(c) if c == new_refresh => RefreshPublication::AlreadyStored,
        _ => RefreshPublication::Superseded,
    }
}

/// Register this machine's ed25519 device key with the account (`POST
/// /v1/devices`) → a `SignedDeviceCert` (cached) + the account id, or `None`
/// when the service has no device-registration surface (a 404 from either
/// endpoint).
///
/// Proves possession of the device key: fetches a fresh single-use
/// challenge and signs it with the key before presenting it, so the account service
/// certifies only a key the caller actually controls (closing the device-key
/// registration-squatting DoS).
enum DeviceRegistrationAttempt {
    Issued(IssuedRegistration),
    Unsupported,
    Revoked { detail: String },
}

/// Classify a non-success `POST /v1/devices` response as a revoked device key
/// conflict (HTTP 409). Matches `error: "device_revoked"` or `error: "conflict"`
/// with a revoked-key description; does not match other 409s such as
/// `other_owner` ("registered to a different account").
fn is_revoked_device_conflict(status: reqwest::StatusCode, err: &ErrorBody) -> bool {
    if status != reqwest::StatusCode::CONFLICT {
        return false;
    }
    if err.error.eq_ignore_ascii_case("device_revoked") {
        return true;
    }
    if err.error.eq_ignore_ascii_case("conflict") {
        let desc = err.error_description.to_ascii_lowercase();
        return desc.contains("device key is revoked");
    }
    false
}

#[derive(Deserialize)]
struct RobotRegistrationKeyRef {
    #[serde(default)]
    device_key_file: Option<PathBuf>,
}

fn robot_shared_key_refusal(reason: &str) -> CliError {
    CliError::Login(format!(
        "refused to rotate revoked device key while checking robot state ({reason}): \
         this machine is also a robot sharing the machine key, so a new key alone will not \
         restore robot access and the robot must be paired again"
    ))
}

fn paths_refer_to_same_file(a: &Path, b: &Path) -> bool {
    if a == b {
        return true;
    }
    match (std::fs::canonicalize(a), std::fs::canonicalize(b)) {
        (Ok(ca), Ok(cb)) => ca == cb,
        _ => false,
    }
}

fn key_file_matches_seed(path: &Path, seed: &[u8; 32]) -> Result<bool, String> {
    // Nonblocking and bounded: a FIFO robot key must not stall login while it
    // holds the credential store lock, and an oversized file is not read whole.
    let key = cerulion_pairing::identity::read_key_file(path)
        .map_err(|e| format!("reading {} failed: {e}", path.display()))?;
    let found: [u8; 32] = *key.seed();
    let diff = found
        .iter()
        .zip(seed.iter())
        .fold(0u8, |acc, (a, b)| acc | (a ^ b));
    Ok(diff == 0)
}

const DEVICE_KEY_BACKUP_FILENAME: &str = "device.key.bak";
const DEVICE_KEY_ROTATION_STATE_FILENAME: &str = "device.key.rotation";
const ROTATION_PHASE_PREPARED: &[u8] = b"prepared\n";
const ROTATION_PHASE_REPLACED: &[u8] = b"replaced\n";
const ROTATION_PHASE_REGISTERED: &[u8] = b"registered\n";

fn rotation_backup_path(layout: &cerulion_pairing::identity::IdentityLayout) -> PathBuf {
    layout.identity_dir().join(DEVICE_KEY_BACKUP_FILENAME)
}

fn rotation_state_path(layout: &cerulion_pairing::identity::IdentityLayout) -> PathBuf {
    layout
        .identity_dir()
        .join(DEVICE_KEY_ROTATION_STATE_FILENAME)
}

/// Present from just before a login publishes `auth.json` for a rotated key
/// until that rotation is committed. While it exists the journal stays in the
/// `replaced` phase, so rollback leaves the new key alone but a repair after a
/// failed or interrupted publish does not clear team credentials.
const DEVICE_KEY_ROTATION_PUBLISHING_FILENAME: &str = "device.key.rotation.publishing";

fn rotation_publishing_path(layout: &cerulion_pairing::identity::IdentityLayout) -> PathBuf {
    layout
        .identity_dir()
        .join(DEVICE_KEY_ROTATION_PUBLISHING_FILENAME)
}

const MAX_ROTATION_STATE_BYTES: usize = 64;
pub(crate) const MAX_ROBOT_REGISTRATION_BYTES: usize = 256 * 1024;

/// Read a regular file nonblocking (on Unix, `O_NONBLOCK | O_NOFOLLOW`) with a
/// hard size bound so a substituted FIFO, symlink, or oversized file cannot
/// hang or exhaust memory while the caller holds the credential store lock.
fn read_bounded_regular_file(
    path: &Path,
    max_bytes: usize,
    step: &str,
) -> std::io::Result<Vec<u8>> {
    use std::io::Read as _;
    let mut options = std::fs::OpenOptions::new();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options.custom_flags(libc::O_NONBLOCK | libc::O_NOFOLLOW);
    }
    let file = options.open(path)?;
    let metadata = file.metadata()?;
    if !metadata.file_type().is_file() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!("{step}: expected a regular file"),
        ));
    }
    let mut bytes = Vec::new();
    file.take(max_bytes as u64 + 1).read_to_end(&mut bytes)?;
    if bytes.len() > max_bytes {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!("{step}: file exceeds {max_bytes}-byte limit"),
        ));
    }
    Ok(bytes)
}

fn read_bounded_regular_string_if_present(
    path: &Path,
    max_bytes: usize,
    step: &str,
) -> std::io::Result<Option<String>> {
    match read_bounded_regular_file(path, max_bytes, step) {
        Ok(bytes) => String::from_utf8(bytes)
            .map(Some)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e)),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e),
    }
}

fn read_bounded_key_file(
    path: &Path,
    step: &str,
) -> CliResult<cerulion_pairing::identity::MachineKey> {
    let mut bytes = read_bounded_regular_file(path, 32, step)
        .map_err(|e| CliError::Login(format!("{step} ({}): {e}", path.display())))?;
    let seed: Result<[u8; 32], _> = bytes.as_slice().try_into();
    let len = bytes.len();
    bytes.fill(0);
    match seed {
        Ok(seed) => Ok(cerulion_pairing::identity::MachineKey::from_seed(seed)),
        Err(_) => Err(CliError::Login(format!(
            "{step} ({}): expected 32 bytes, found {len}",
            path.display()
        ))),
    }
}

fn rotation_is_publishing(layout: &cerulion_pairing::identity::IdentityLayout) -> CliResult<bool> {
    let path = rotation_publishing_path(layout);
    match std::fs::symlink_metadata(&path) {
        Ok(_) => Ok(true),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(e) => Err(CliError::Login(format!(
            "inspecting machine key rotation state ({}): {e}",
            path.display()
        ))),
    }
}

fn create_secret_dir(dir: &Path, step: &'static str) -> CliResult<()> {
    let mut builder = std::fs::DirBuilder::new();
    builder.recursive(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        builder.mode(0o700);
    }
    builder
        .create(dir)
        .map_err(|e| CliError::Login(format!("{step} ({}): {e}", dir.display())))
}

fn open_private_new(path: &Path) -> std::io::Result<std::fs::File> {
    let mut opts = std::fs::OpenOptions::new();
    opts.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o600);
    }
    opts.open(path)
}

fn sync_parent_dir(path: &Path, step: &'static str) -> CliResult<()> {
    #[cfg(unix)]
    if let Some(dir) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::File::open(dir)
            .and_then(|d| d.sync_all())
            .map_err(|e| CliError::Login(format!("{step} ({}): {e}", dir.display())))?;
    }
    #[cfg(not(unix))]
    let _ = (path, step);
    Ok(())
}

fn unique_rotation_sibling(path: &Path) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let mut name = std::ffi::OsString::from(".");
    name.push(path.file_name().unwrap_or_default());
    name.push(format!(
        ".rot.{}.{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    path.with_file_name(name)
}

fn write_private_atomic(path: &Path, bytes: &[u8], step: &'static str) -> CliResult<()> {
    const ATTEMPTS: usize = 1024;
    let mut attempt = 0;
    let (tmp, mut file) = loop {
        let tmp = unique_rotation_sibling(path);
        match open_private_new(&tmp) {
            Ok(file) => break (tmp, file),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists && attempt + 1 < ATTEMPTS => {
                attempt += 1;
            }
            Err(e) => {
                return Err(CliError::Login(format!("{step} ({}): {e}", path.display())));
            }
        }
    };
    let write_res = file.write_all(bytes).and_then(|()| file.sync_all());
    drop(file);
    if let Err(e) = write_res {
        let _ = std::fs::remove_file(&tmp);
        return Err(CliError::Login(format!("{step} ({}): {e}", path.display())));
    }
    if let Err(e) = std::fs::rename(&tmp, path) {
        let _ = std::fs::remove_file(&tmp);
        return Err(CliError::Login(format!("{step} ({}): {e}", path.display())));
    }
    sync_parent_dir(path, step)
}

fn remove_if_present_and_sync(path: &Path, step: &'static str) -> CliResult<bool> {
    match std::fs::remove_file(path) {
        Ok(()) => {
            sync_parent_dir(path, step)?;
            Ok(true)
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(e) => Err(CliError::Login(format!("{step} ({}): {e}", path.display()))),
    }
}

/// Exclusive lock on a team's sibling `high_water.lock`, the same lock
/// [`cerulion_pairing::identity::IdentityLayout::raise_high_water`] holds
/// across its read and atomic replace. Never unlinks the lock file.
fn lock_high_water(team_dir: &Path) -> CliResult<std::fs::File> {
    let lock_path = team_dir.join(format!(
        "{}.lock",
        cerulion_pairing::identity::HIGH_WATER_FILENAME
    ));
    let mut opts = std::fs::OpenOptions::new();
    opts.write(true).create(true).truncate(false);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o600);
    }
    let lock = opts.open(&lock_path).map_err(|e| {
        CliError::Login(format!(
            "locking high-water state ({}): {e}",
            lock_path.display()
        ))
    })?;
    lock.lock().map_err(|e| {
        CliError::Login(format!(
            "locking high-water state ({}): {e}",
            lock_path.display()
        ))
    })?;
    Ok(lock)
}

/// Remove `leaf.der`, `bundle`, and `high_water` from every team directory
/// under `identity_dir`. Holds that team's `high_water.lock` while removing
/// `high_water`, so a peer `raise_high_water` cannot rename an old-key file
/// back after this removal. Never unlinks `high_water.lock` because another
/// process may hold an exclusive lock on its inode.
fn clear_all_team_credentials(identity_dir: &Path) -> CliResult<()> {
    let entries = match std::fs::read_dir(identity_dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(e) => {
            return Err(CliError::Login(format!(
                "clearing team credentials ({}): {e}",
                identity_dir.display()
            )));
        }
    };
    for entry in entries {
        let entry = entry.map_err(|e| {
            CliError::Login(format!(
                "clearing team credentials ({}): {e}",
                identity_dir.display()
            ))
        })?;
        let file_type = entry.file_type().map_err(|e| {
            CliError::Login(format!(
                "clearing team credentials ({}): {e}",
                entry.path().display()
            ))
        })?;
        if !file_type.is_dir() {
            continue;
        }
        let team_dir = entry.path();
        let high_water_lock = lock_high_water(&team_dir)?;
        let mut removed_any = false;
        for name in [
            cerulion_pairing::identity::LEAF_FILENAME,
            cerulion_pairing::identity::BUNDLE_FILENAME,
            cerulion_pairing::identity::HIGH_WATER_FILENAME,
        ] {
            let target = team_dir.join(name);
            match std::fs::remove_file(&target) {
                Ok(()) => removed_any = true,
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => {
                    return Err(CliError::Login(format!(
                        "clearing team credentials ({}): {e}",
                        target.display()
                    )));
                }
            }
        }
        if removed_any {
            sync_parent_dir(
                &team_dir.join(cerulion_pairing::identity::LEAF_FILENAME),
                "clearing team credentials",
            )?;
        }
        drop(high_water_lock);
    }
    Ok(())
}

/// Phase recorded in `identity/device.key.rotation` during an in-flight
/// machine-key rotation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RotationPhase {
    Prepared,
    Replaced,
    Registered,
}

fn seeds_eq(a: &[u8; 32], b: &[u8; 32]) -> bool {
    a.iter()
        .zip(b.iter())
        .fold(0u8, |acc, (x, y)| acc | (x ^ y))
        == 0
}

fn read_key_file_if_present(
    path: &Path,
) -> CliResult<Option<cerulion_pairing::identity::MachineKey>> {
    match std::fs::symlink_metadata(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(CliError::Login(format!(
            "inspecting machine key ({}): {e}",
            path.display()
        ))),
        Ok(_) => cerulion_pairing::identity::read_key_file(path)
            .map(Some)
            .map_err(|e| CliError::Login(format!("reading machine key ({}): {e}", path.display()))),
    }
}

/// Ensure neither `device.key` nor `desk.key` still holds `old_key` (or is
/// missing) when the other holds the rotated key. Caller holds `auth.lock`.
fn reconcile_rotated_key_names_locked(
    layout: &cerulion_pairing::identity::IdentityLayout,
    old_key: &cerulion_pairing::identity::MachineKey,
) -> CliResult<()> {
    let canonical = layout.device_key_path();
    let legacy = layout.legacy_desk_key_path();
    let canonical_key = read_key_file_if_present(&canonical)?;
    let legacy_key = read_key_file_if_present(&legacy)?;
    match (canonical_key, legacy_key) {
        (Some(c), Some(l)) if seeds_eq(c.seed(), l.seed()) => Ok(()),
        (Some(c), legacy_opt) if !seeds_eq(c.seed(), old_key.seed()) => {
            if legacy_opt
                .as_ref()
                .is_none_or(|l| seeds_eq(l.seed(), old_key.seed()))
            {
                write_private_atomic(&legacy, c.seed(), "updating legacy desk.key")?;
            }
            Ok(())
        }
        (canonical_opt, Some(l)) if !seeds_eq(l.seed(), old_key.seed()) => {
            if canonical_opt
                .as_ref()
                .is_none_or(|c| seeds_eq(c.seed(), old_key.seed()))
            {
                write_private_atomic(&canonical, l.seed(), "writing new machine key")?;
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

/// Repair an interrupted machine-key rotation on disk from `device.key.bak` and
/// `device.key.rotation`. A fast no-op when neither file exists.
///
/// Caller MUST hold `auth::with_store_lock`: lockless readers never mutate
/// rotation files and instead compute the reconciled key read-only.
fn repair_pending_rotation_locked(
    layout: &cerulion_pairing::identity::IdentityLayout,
) -> CliResult<()> {
    let backup_path = rotation_backup_path(layout);
    let state_path = rotation_state_path(layout);

    let state_text = match read_bounded_regular_string_if_present(
        &state_path,
        MAX_ROTATION_STATE_BYTES,
        "reading machine key rotation state",
    ) {
        Ok(text) => text,
        Err(e) => {
            return Err(CliError::Login(format!(
                "reading machine key rotation state ({}): {e}",
                state_path.display()
            )));
        }
    };
    let backup_exists = match std::fs::symlink_metadata(&backup_path) {
        Ok(_) => true,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => false,
        Err(e) => {
            return Err(CliError::Login(format!(
                "inspecting machine key backup ({}): {e}",
                backup_path.display()
            )));
        }
    };
    if state_text.is_none() && !backup_exists {
        // A publishing marker left alone, after its rotation's backup and
        // journal were removed, belongs to no rotation. Left in place, it
        // would stop the rollback of a later rotation.
        remove_if_present_and_sync(
            &rotation_publishing_path(layout),
            "removing publishing machine key rotation state",
        )?;
        return Ok(());
    }

    let phase = match state_text.as_deref().map(str::trim) {
        None | Some("prepared") => RotationPhase::Prepared,
        Some("replaced") => RotationPhase::Replaced,
        Some("registered") => RotationPhase::Registered,
        Some(other) => {
            return Err(CliError::Login(format!(
                "reading machine key rotation state ({}): unrecognized rotation phase '{other}'",
                state_path.display()
            )));
        }
    };

    let canonical = layout.device_key_path();
    let legacy = layout.legacy_desk_key_path();

    match phase {
        RotationPhase::Prepared => {
            if backup_exists {
                let old_key = read_bounded_key_file(&backup_path, "reading machine key backup")?;
                write_private_atomic(&canonical, old_key.seed(), "restoring old machine key")?;
                write_private_atomic(&legacy, old_key.seed(), "restoring legacy desk.key")?;
                remove_if_present_and_sync(&backup_path, "removing machine key backup")?;
            }
            remove_if_present_and_sync(&state_path, "removing machine key rotation state")?;
            remove_if_present_and_sync(
                &rotation_publishing_path(layout),
                "removing publishing machine key rotation state",
            )?;
        }
        RotationPhase::Replaced => {
            if backup_exists {
                let old_key = read_bounded_key_file(&backup_path, "reading machine key backup")?;
                reconcile_rotated_key_names_locked(layout, &old_key)?;
            } else {
                remove_if_present_and_sync(&state_path, "removing machine key rotation state")?;
                remove_if_present_and_sync(
                    &rotation_publishing_path(layout),
                    "removing publishing machine key rotation state",
                )?;
            }
        }
        RotationPhase::Registered => {
            if backup_exists {
                let old_key = read_bounded_key_file(&backup_path, "reading machine key backup")?;
                reconcile_rotated_key_names_locked(layout, &old_key)?;
            }
            clear_all_team_credentials(&layout.identity_dir())?;
            remove_if_present_and_sync(
                &rotation_publishing_path(layout),
                "removing publishing machine key rotation state",
            )?;
            remove_if_present_and_sync(&backup_path, "removing machine key backup")?;
            remove_if_present_and_sync(&state_path, "removing machine key rotation state")?;
        }
    }
    Ok(())
}

/// In-flight atomic rotation of this machine's Ed25519 key.
///
/// Writes a small phase journal at `identity/device.key.rotation` alongside the
/// 0600 backup `identity/device.key.bak`:
/// - `prepared`: backup written; keys may not yet be replaced. Lockless readers
///   compute the old key from `.bak` read-only; locked repair restores the old
///   key onto both `identity/device.key` and `desk.key` and removes the backup
///   and marker.
/// - `replaced`: both `identity/device.key` and `desk.key` hold the new key and
///   registration is pending. Lockless readers compute the new key read-only;
///   locked repair keeps the new key on both names and leaves the backup and
///   marker so the next login registers the new key and completes the commit.
/// - `registered`: retry registration succeeded; commit is pending. Lockless
///   readers compute the new key read-only; locked repair clears team
///   `leaf.der`, `bundle`, and `high_water` (never `high_water.lock`), then
///   removes the backup and marker.
struct MachineKeyRotation {
    layout: cerulion_pairing::identity::IdentityLayout,
    old_key: cerulion_pairing::identity::MachineKey,
    new_key: cerulion_pairing::identity::MachineKey,
}

impl MachineKeyRotation {
    fn begin(layout: &cerulion_pairing::identity::IdentityLayout) -> CliResult<Self> {
        let canonical = layout.device_key_path();
        let old_key = layout
            .load_machine_key()
            .map_err(|e| CliError::Login(format!("reading existing machine key before rotation: {e}")))?
            .ok_or_else(|| {
                CliError::Login(format!(
                    "reading existing machine key before rotation ({}): no existing machine key to rotate",
                    canonical.display()
                ))
            })?;
        create_secret_dir(&layout.identity_dir(), "creating identity directory")?;

        let mut seed = [0u8; 32];
        getrandom::fill(&mut seed).map_err(|e| {
            CliError::Login(format!(
                "generating new machine key ({}): {e}",
                canonical.display()
            ))
        })?;
        let new_key = cerulion_pairing::identity::MachineKey::from_seed(seed);
        seed.fill(0);

        let backup_path = rotation_backup_path(layout);
        let state_path = rotation_state_path(layout);
        let legacy = layout.legacy_desk_key_path();

        write_private_atomic(&backup_path, old_key.seed(), "backing up old machine key")?;
        if let Err(err) = write_private_atomic(
            &state_path,
            ROTATION_PHASE_PREPARED,
            "recording prepared machine key rotation state",
        ) {
            if std::fs::symlink_metadata(&state_path).is_err() {
                let _ = remove_if_present_and_sync(&backup_path, "removing machine key backup");
            }
            return Err(err);
        }

        // Once `prepared` is written, leave `.bak` and `prepared` intact on any
        // error writing `canonical`, `legacy`, or `replaced` so lockless readers
        // continue reading the old key from `.bak` and locked repair restores
        // both names cleanly.
        write_private_atomic(&canonical, new_key.seed(), "writing new machine key")?;
        write_private_atomic(&legacy, new_key.seed(), "updating legacy desk.key")?;
        write_private_atomic(
            &state_path,
            ROTATION_PHASE_REPLACED,
            "recording replaced machine key rotation state",
        )?;

        Ok(Self {
            layout: layout.clone(),
            old_key,
            new_key,
        })
    }

    fn new_key(&self) -> &cerulion_pairing::identity::MachineKey {
        &self.new_key
    }

    fn old_fingerprint(&self) -> String {
        self.old_key.short_fingerprint()
    }

    fn new_fingerprint(&self) -> String {
        self.new_key.short_fingerprint()
    }

    /// Verify that a pending rotation journal on disk still belongs to this
    /// rotation: the phase is `replaced` or `registered`, any present backup
    /// holds `self.old_key` (required for `replaced`), and both `device.key`
    /// and `desk.key` exist and hold `self.new_key`. Caller holds the store lock.
    fn verify_pending_ownership(&self) -> CliResult<()> {
        let backup_path = rotation_backup_path(&self.layout);
        let state_path = rotation_state_path(&self.layout);
        let has_backup = match std::fs::symlink_metadata(&backup_path) {
            Ok(_) => true,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => false,
            Err(e) => {
                return Err(CliError::Login(format!(
                    "inspecting machine key backup ({}): {e}",
                    backup_path.display()
                )));
            }
        };
        let phase_text = read_bounded_regular_string_if_present(
            &state_path,
            MAX_ROTATION_STATE_BYTES,
            "reading machine key rotation state",
        )
        .map_err(|e| {
            CliError::Login(format!(
                "reading machine key rotation state ({}): {e}",
                state_path.display()
            ))
        })?;
        match phase_text.as_deref().map(str::trim) {
            Some("replaced") => {
                if !has_backup {
                    return Err(CliError::Login(format!(
                        "refusing to commit machine key rotation: backup {} is missing while journal {} is in replaced phase; journal was kept",
                        backup_path.display(),
                        state_path.display()
                    )));
                }
            }
            Some("registered") => {}
            None | Some("prepared") => {
                return Err(CliError::Login(format!(
                    "refusing to commit machine key rotation: journal {} is in prepared phase and does not belong to this rotation; journal and backup were kept",
                    state_path.display()
                )));
            }
            Some(other) => {
                return Err(CliError::Login(format!(
                    "refusing to commit machine key rotation: unrecognized rotation phase '{other}' in {}; journal and backup were kept",
                    state_path.display()
                )));
            }
        }
        if has_backup {
            let backup_key = read_bounded_key_file(&backup_path, "reading machine key backup")?;
            if !seeds_eq(backup_key.seed(), self.old_key.seed()) {
                return Err(CliError::Login(format!(
                    "refusing to commit machine key rotation: backup {} belongs to a different rotation; journal and backup were kept",
                    backup_path.display()
                )));
            }
        }
        for path in [
            self.layout.device_key_path(),
            self.layout.legacy_desk_key_path(),
        ] {
            match read_key_file_if_present(&path)? {
                Some(key) if seeds_eq(key.seed(), self.new_key.seed()) => {}
                Some(_) => {
                    return Err(CliError::Login(format!(
                        "refusing to commit machine key rotation: {} does not hold this rotation's new key; journal and backup were kept",
                        path.display()
                    )));
                }
                None => {
                    return Err(CliError::Login(format!(
                        "refusing to commit machine key rotation: {} is missing; journal and backup were kept",
                        path.display()
                    )));
                }
            }
        }
        Ok(())
    }

    fn commit(self) -> CliResult<()> {
        let backup_path = rotation_backup_path(&self.layout);
        let state_path = rotation_state_path(&self.layout);
        // Caller holds the store lock. If another login already committed this
        // rotation, its journal and backup are gone. Committing again would
        // recreate the journal and delete team credentials issued since then.
        let present = |path: &Path| -> CliResult<bool> {
            match std::fs::symlink_metadata(path) {
                Ok(_) => Ok(true),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
                Err(e) => Err(CliError::Login(format!(
                    "inspecting machine key rotation state ({}): {e}",
                    path.display()
                ))),
            }
        };
        if !present(&state_path)? && !present(&backup_path)? {
            return Ok(());
        }
        self.verify_pending_ownership()?;
        write_private_atomic(
            &state_path,
            ROTATION_PHASE_REGISTERED,
            "recording registered machine key rotation state",
        )?;
        clear_all_team_credentials(&self.layout.identity_dir())?;
        remove_if_present_and_sync(
            &rotation_publishing_path(&self.layout),
            "removing publishing machine key rotation state",
        )?;
        remove_if_present_and_sync(&backup_path, "removing machine key backup")?;
        remove_if_present_and_sync(&state_path, "removing machine key rotation state")?;
        Ok(())
    }

    /// Whether this rotation is still pending on disk with its own new key on
    /// both `identity/device.key` and `desk.key`. False once another login
    /// committed it (journal removed) or replaced the key. Caller holds the
    /// store lock.
    fn still_owns_pending_rotation(&self) -> CliResult<bool> {
        if !has_pending_rotation_files(&self.layout) {
            return Ok(false);
        }
        // A login records that it is publishing before it writes auth.json,
        // and writes the registered phase only once it has published. If
        // cleanup then fails, the marker or journal stays behind, but the
        // rotation is finished for rollback and rolling it back could restore
        // the revoked key under that published login.
        if rotation_is_publishing(&self.layout)? {
            return Ok(false);
        }
        match read_bounded_regular_string_if_present(
            &rotation_state_path(&self.layout),
            MAX_ROTATION_STATE_BYTES,
            "reading machine key rotation state before rollback",
        ) {
            Ok(Some(text)) if text.trim() == "registered" => return Ok(false),
            Ok(_) => {}
            Err(e) => {
                return Err(CliError::Login(format!(
                    "reading machine key rotation state before rollback: {e}"
                )));
            }
        }
        let holds_new = |path: &Path| -> CliResult<bool> {
            match std::fs::symlink_metadata(path) {
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
                Err(e) => Err(CliError::Login(format!(
                    "inspecting machine key ({}) before rollback: {e}",
                    path.display()
                ))),
                Ok(_) => {
                    let key = cerulion_pairing::identity::read_key_file(path).map_err(|e| {
                        CliError::Login(format!(
                            "reading machine key ({}) before rollback: {e}",
                            path.display()
                        ))
                    })?;
                    Ok(seeds_eq(key.seed(), self.new_key.seed()))
                }
            }
        };
        Ok(holds_new(&self.layout.device_key_path())?
            && holds_new(&self.layout.legacy_desk_key_path())?)
    }

    fn rollback(self) -> CliResult<()> {
        // Every rollback goes through this check, so no caller can restore the
        // revoked key once another login has published or finished this
        // rotation. Caller holds the store lock.
        if !self.still_owns_pending_rotation()? {
            return Ok(());
        }
        let canonical = self.layout.device_key_path();
        let legacy = self.layout.legacy_desk_key_path();
        let backup_path = rotation_backup_path(&self.layout);
        let state_path = rotation_state_path(&self.layout);
        write_private_atomic(
            &state_path,
            ROTATION_PHASE_PREPARED,
            "recording prepared machine key rotation state for rollback",
        )?;
        write_private_atomic(&canonical, self.old_key.seed(), "restoring old machine key")?;
        write_private_atomic(&legacy, self.old_key.seed(), "restoring legacy desk.key")?;
        remove_if_present_and_sync(&backup_path, "removing machine key backup")?;
        remove_if_present_and_sync(&state_path, "removing machine key rotation state")?;
        Ok(())
    }
}

/// Complete a prior rotation that crashed in the `replaced` phase once a
/// subsequent login has successfully registered the new key.
fn finish_pending_replaced_rotation(
    layout: &cerulion_pairing::identity::IdentityLayout,
) -> CliResult<bool> {
    let backup_path = rotation_backup_path(layout);
    let state_path = rotation_state_path(layout);
    let has_backup = std::fs::symlink_metadata(&backup_path).is_ok();
    let has_state = std::fs::symlink_metadata(&state_path).is_ok();
    if !has_backup && !has_state {
        return Ok(false);
    }
    // Read the phase under the caller's store lock. A rotation another login
    // left in `prepared` has not finished replacing the key, so the two key
    // names can disagree. Recover it the way crash repair does (restore the
    // backup to both names) instead of finishing it.
    let phase = read_bounded_regular_string_if_present(
        &state_path,
        MAX_ROTATION_STATE_BYTES,
        "reading machine key rotation state",
    )
    .map_err(|e| {
        CliError::Login(format!(
            "reading machine key rotation state ({}): {e}",
            state_path.display()
        ))
    })?;
    let phase = phase.as_deref().map(str::trim);
    if let Some(other) = phase {
        if !matches!(other, "prepared" | "replaced" | "registered") {
            return Err(CliError::Login(format!(
                "reading machine key rotation state ({}): unrecognized rotation phase '{other}'; the rotation journal and backup were kept",
                state_path.display()
            )));
        }
    }
    if matches!(phase, None | Some("prepared")) {
        if has_backup {
            let old_key = read_bounded_key_file(&backup_path, "reading machine key backup")?;
            write_private_atomic(
                &layout.device_key_path(),
                old_key.seed(),
                "restoring old machine key",
            )?;
            write_private_atomic(
                &layout.legacy_desk_key_path(),
                old_key.seed(),
                "restoring legacy desk.key",
            )?;
            remove_if_present_and_sync(&backup_path, "removing machine key backup")?;
        }
        remove_if_present_and_sync(&state_path, "removing machine key rotation state")?;
        remove_if_present_and_sync(
            &rotation_publishing_path(layout),
            "removing publishing machine key rotation state",
        )?;
        return Ok(false);
    }
    // Only a replaced or registered rotation whose two key names agree may be
    // finished. Never delete the journal or backup while they disagree.
    let canonical = read_key_file_if_present(&layout.device_key_path())?;
    let legacy = read_key_file_if_present(&layout.legacy_desk_key_path())?;
    let agree = match (&canonical, &legacy) {
        (Some(c), Some(l)) => seeds_eq(c.seed(), l.seed()),
        (Some(_), None) | (None, Some(_)) => true,
        (None, None) => false,
    };
    if !agree {
        return Err(CliError::Login(format!(
            "finalizing pending local key rotation refused: {} and {} hold different machine keys; the rotation journal and backup were kept",
            layout.device_key_path().display(),
            layout.legacy_desk_key_path().display()
        )));
    }
    write_private_atomic(
        &state_path,
        ROTATION_PHASE_REGISTERED,
        "recording registered machine key rotation state",
    )?;
    clear_all_team_credentials(&layout.identity_dir())?;
    remove_if_present_and_sync(
        &rotation_publishing_path(layout),
        "removing publishing machine key rotation state",
    )?;
    remove_if_present_and_sync(&backup_path, "removing machine key backup")?;
    remove_if_present_and_sync(&state_path, "removing machine key rotation state")?;
    Ok(true)
}

/// Refuse to rotate the machine key if this machine is also a robot sharing
/// that key under the resolved robot state root (`CERULION_STATE_ROOT`, else
/// `<config>/robot-state`). Fails safe if robot state exists and cannot be read
/// or parsed.
fn ensure_not_shared_with_robot(
    layout: &cerulion_pairing::identity::IdentityLayout,
    current_seed: &[u8; 32],
) -> CliResult<()> {
    let robot_state_dir = cerulion_discovery::robot_state::resolve_from(
        std::env::var_os("CERULION_STATE_ROOT").as_deref(),
        Some(layout.config_dir().as_os_str()),
        None,
    )
    .unwrap_or_else(|| layout.config_dir().join("robot-state"));
    let reg_path = robot_state_dir.join("robot-registration.json");
    match std::fs::symlink_metadata(&reg_path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => {
            return Err(robot_shared_key_refusal(&format!(
                "inspecting {} failed: {e}",
                reg_path.display()
            )));
        }
        Ok(_) => {
            let bytes = read_bounded_regular_file(
                &reg_path,
                MAX_ROBOT_REGISTRATION_BYTES,
                "reading robot registration",
            )
            .map_err(|e| {
                robot_shared_key_refusal(&format!("reading {} failed: {e}", reg_path.display()))
            })?;
            let text = String::from_utf8(bytes).map_err(|e| {
                robot_shared_key_refusal(&format!("reading {} failed: {e}", reg_path.display()))
            })?;
            let parsed: RobotRegistrationKeyRef = serde_json::from_str(&text).map_err(|e| {
                robot_shared_key_refusal(&format!("parsing {} failed: {e}", reg_path.display()))
            })?;
            let key_path = parsed.device_key_file.ok_or_else(|| {
                robot_shared_key_refusal(&format!(
                    "{} is present without device_key_file",
                    reg_path.display()
                ))
            })?;
            let resolved = if key_path.is_relative() {
                robot_state_dir.join(&key_path)
            } else {
                key_path
            };
            if paths_refer_to_same_file(&resolved, &layout.device_key_path())
                || paths_refer_to_same_file(&resolved, &layout.legacy_desk_key_path())
            {
                return Err(robot_shared_key_refusal(&format!(
                    "{} references this machine's device key at {}",
                    reg_path.display(),
                    resolved.display()
                )));
            }
            match key_file_matches_seed(&resolved, current_seed) {
                Ok(true) => {
                    return Err(robot_shared_key_refusal(&format!(
                        "{} points to {} holding the same machine key",
                        reg_path.display(),
                        resolved.display()
                    )));
                }
                Ok(false) => {}
                Err(reason) => {
                    return Err(robot_shared_key_refusal(&format!(
                        "{} references {} ({reason})",
                        reg_path.display(),
                        resolved.display()
                    )));
                }
            }
        }
    }

    let remoted_key_path = robot_state_dir.join("remoted").join("device_key");
    match std::fs::symlink_metadata(&remoted_key_path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => {
            return Err(robot_shared_key_refusal(&format!(
                "inspecting {} failed: {e}",
                remoted_key_path.display()
            )));
        }
        Ok(_) => match key_file_matches_seed(&remoted_key_path, current_seed) {
            Ok(true) => {
                return Err(robot_shared_key_refusal(&format!(
                    "{} holds the same machine key",
                    remoted_key_path.display()
                )));
            }
            Ok(false) => {}
            Err(reason) => {
                return Err(robot_shared_key_refusal(&reason));
            }
        },
    }

    Ok(())
}

enum PendingLoginRotation {
    None,
    Rotated(MachineKeyRotation),
    PendingReplaced {
        layout: cerulion_pairing::identity::IdentityLayout,
    },
}

struct LoginDeviceRegistration {
    issued: Option<IssuedRegistration>,
    registered_seed: Option<[u8; 32]>,
    pending_rotation: PendingLoginRotation,
}

fn pending_rotation_layout(
    pending_rotation: Option<&PendingLoginRotation>,
) -> Option<&cerulion_pairing::identity::IdentityLayout> {
    match pending_rotation {
        Some(PendingLoginRotation::PendingReplaced { layout }) => Some(layout),
        Some(PendingLoginRotation::Rotated(rotation)) => Some(&rotation.layout),
        Some(PendingLoginRotation::None) | None => None,
    }
}

fn has_pending_rotation_files(layout: &cerulion_pairing::identity::IdentityLayout) -> bool {
    std::fs::symlink_metadata(rotation_backup_path(layout)).is_ok()
        || std::fs::symlink_metadata(rotation_state_path(layout)).is_ok()
}

fn rollback_pending_rotation_on_error(
    auth_path: Option<&Path>,
    pending_rotation: PendingLoginRotation,
    err: CliError,
) -> CliError {
    let PendingLoginRotation::Rotated(rotation) = pending_rotation else {
        // PendingReplaced is intentionally left pending in `replaced` phase so
        // team credentials remain untouched.
        return err;
    };
    // Another login may have registered this rotation's new key and finished
    // (committed) the rotation while this login was outside the store lock.
    // Under the lock, roll back only while the journal is still present and
    // both key names still hold this rotation's new key.
    let guarded = || -> CliResult<()> {
        if rotation.still_owns_pending_rotation()? {
            rotation.rollback()
        } else {
            Ok(())
        }
    };
    let rollback_res = match auth_path {
        Some(path) => auth::with_store_lock(path, || Ok(guarded()))
            .map_err(|e| CliError::Login(format!("locking credential store for rollback: {e}")))
            .and_then(|inner| inner),
        None => guarded(),
    };
    match rollback_res {
        Ok(()) => err,
        Err(rollback_err) => CliError::Login(format!(
            "{err}; rolling back the rotated device key also failed: {rollback_err}"
        )),
    }
}

/// Register this machine's ed25519 device key during `cerulion login`,
/// rotating the key atomically and retrying once if the service reports the
/// existing key is revoked (409). Any pending rotation is returned uncommitted
/// so the caller commits it only after `auth.json` is written durably.
fn register_device_for_login(
    client: &reqwest::blocking::Client,
    base: &str,
    session_token: &str,
) -> CliResult<LoginDeviceRegistration> {
    let layout = auth::identity_layout().ok_or_else(|| {
        CliError::Login("no home directory (set CERULION_HOME) to store the device key".into())
    })?;
    let auth_path = auth::auth_json_path().ok_or_else(|| {
        CliError::Login(
            "no home directory (set CERULION_HOME) to store ~/.cerulion/auth.json".into(),
        )
    })?;
    // Run any pending crash recovery and machine-key load under the store lock.
    let seed = auth::with_store_lock(&auth_path, || {
        Ok((|| -> CliResult<[u8; 32]> {
            repair_pending_rotation_locked(&layout)?;
            ensure_device_key_seed_in(&layout)
        })())
    })
    .map_err(|e| CliError::Login(format!("locking credential store for device key load: {e}")))??;
    match register_device_key_attempt(client, base, session_token, &seed, "human")? {
        DeviceRegistrationAttempt::Issued(issued) => {
            let pending_rotation = if has_pending_rotation_files(&layout) {
                PendingLoginRotation::PendingReplaced { layout }
            } else {
                PendingLoginRotation::None
            };
            Ok(LoginDeviceRegistration {
                issued: Some(issued),
                registered_seed: Some(seed),
                pending_rotation,
            })
        }
        DeviceRegistrationAttempt::Unsupported => {
            // The service issues no device certificates, but a rotation left by
            // an earlier crash is still pending. Carry it so this login marks
            // it publishing and finishes it once auth.json is written, instead
            // of reporting success while pairing stays blocked.
            let pending_rotation = if has_pending_rotation_files(&layout) {
                PendingLoginRotation::PendingReplaced { layout }
            } else {
                PendingLoginRotation::None
            };
            Ok(LoginDeviceRegistration {
                issued: None,
                registered_seed: None,
                pending_rotation,
            })
        }
        DeviceRegistrationAttempt::Revoked { .. } => {
            auth::with_store_lock(&auth_path, || {
                Ok((|| -> CliResult<LoginDeviceRegistration> {
                    repair_pending_rotation_locked(&layout)?;
                    let locked_seed = ensure_device_key_seed_in(&layout)?;
                    if !seeds_eq(&locked_seed, &seed) {
                        // Another login already rotated the key before we
                        // acquired the lock; register the fresh key once
                        // without rotating it again.
                        return match register_device_with_seed(
                            client,
                            base,
                            session_token,
                            locked_seed,
                        )? {
                            Some(issued) => {
                                // The other login rotated the key and may not
                                // have finished its rotation yet. Carry that
                                // pending rotation so this login finishes it
                                // once its own login state is published.
                                let pending_rotation = if has_pending_rotation_files(&layout) {
                                    PendingLoginRotation::PendingReplaced {
                                        layout: layout.clone(),
                                    }
                                } else {
                                    PendingLoginRotation::None
                                };
                                Ok(LoginDeviceRegistration {
                                    issued: Some(issued),
                                    registered_seed: Some(locked_seed),
                                    pending_rotation,
                                })
                            }
                            None => {
                                // The service issues no device certificates.
                                // Carry a rotation the other login left so
                                // this login settles it after auth.json.
                                let pending_rotation = if has_pending_rotation_files(&layout) {
                                    PendingLoginRotation::PendingReplaced {
                                        layout: layout.clone(),
                                    }
                                } else {
                                    PendingLoginRotation::None
                                };
                                Ok(LoginDeviceRegistration {
                                    issued: None,
                                    registered_seed: None,
                                    pending_rotation,
                                })
                            }
                        };
                    }
                    ensure_not_shared_with_robot(&layout, &locked_seed)?;
                    let rotation = MachineKeyRotation::begin(&layout).map_err(|e| {
                        CliError::Login(format!("rotating revoked device key failed: {e}"))
                    })?;
                    let retry_seed = *rotation.new_key().seed();
                    match register_device_with_seed(client, base, session_token, retry_seed) {
                        Ok(Some(issued)) => Ok(LoginDeviceRegistration {
                            issued: Some(issued),
                            registered_seed: Some(retry_seed),
                            pending_rotation: PendingLoginRotation::Rotated(rotation),
                        }),
                        retry_failure => {
                            let retry_msg = match retry_failure {
                                Err(e) => e.to_string(),
                                Ok(None) => {
                                    "account service returned 404 for device registration on retry"
                                        .to_string()
                                }
                                Ok(Some(_)) => unreachable!(),
                            };
                            match rotation.rollback() {
                                Ok(()) => Err(CliError::Login(format!(
                                    "re-registering rotated device key failed ({retry_msg}); restored the previous device key"
                                ))),
                                Err(rollback_err) => Err(CliError::Login(format!(
                                    "re-registering rotated device key failed ({retry_msg}); rolling back to the previous device key also failed: {rollback_err}"
                                ))),
                            }
                        }
                    }
                })())
            })
            .map_err(|e| {
                CliError::Login(format!(
                    "locking credential store for device key rotation: {e}"
                ))
            })?
        }
    }
}

fn register_device_with_seed(
    client: &reqwest::blocking::Client,
    base: &str,
    session_token: &str,
    seed: [u8; 32],
) -> CliResult<Option<IssuedRegistration>> {
    register_device_key(client, base, session_token, &seed, "human")
}

#[cfg(unix)]
/// A certificate re-issued for a device key that is already registered: the
/// leaf and the intermediate it was issued under, both base64url as served.
pub(crate) struct ReissuedCert {
    pub(crate) device_cert: String,
    pub(crate) intermediate: String,
}

#[cfg(unix)]
/// Register `seed`'s key again (`POST /v1/devices/challenge` + `POST
/// /v1/devices`) and return the certificate the service mints from its stored
/// row for that key. `None` when the service has no device surface (404).
/// Never creates or reads any other key.
pub(crate) fn reregister_device_key(
    client: &reqwest::blocking::Client,
    base: &str,
    session_token: &str,
    seed: &[u8; 32],
    principal_kind: &str,
) -> CliResult<Option<ReissuedCert>> {
    Ok(
        register_device_key(client, base, session_token, seed, principal_kind)?.map(|issued| {
            ReissuedCert {
                device_cert: issued.response.device_cert,
                intermediate: issued.response.intermediate,
            }
        }),
    )
}

fn register_device_key(
    client: &reqwest::blocking::Client,
    base: &str,
    session_token: &str,
    seed: &[u8; 32],
    principal_kind: &str,
) -> CliResult<Option<IssuedRegistration>> {
    match register_device_key_attempt(client, base, session_token, seed, principal_kind)? {
        DeviceRegistrationAttempt::Issued(issued) => Ok(Some(issued)),
        DeviceRegistrationAttempt::Unsupported => Ok(None),
        DeviceRegistrationAttempt::Revoked { detail } => Err(CliError::Login(format!(
            "device registration refused (409 Conflict): {detail}"
        ))),
    }
}

fn register_device_key_attempt(
    client: &reqwest::blocking::Client,
    base: &str,
    session_token: &str,
    seed: &[u8; 32],
    principal_kind: &str,
) -> CliResult<DeviceRegistrationAttempt> {
    let signing = ed25519_dalek::SigningKey::from_bytes(seed);
    let public_key = signing.verifying_key().to_bytes();
    let Some((pop_challenge, pop_account)) = fetch_pop_challenge(client, base, session_token)?
    else {
        return Ok(DeviceRegistrationAttempt::Unsupported);
    };
    let pop_signature = sign_pop(
        &signing,
        PURPOSE_DEVICE_REGISTRATION,
        &pop_account,
        &public_key,
        &pop_challenge,
    );
    let body = serde_json::json!({
        "public_key": URL_SAFE_NO_PAD.encode(public_key),
        "principal_kind": principal_kind,
        "pop_challenge": pop_challenge,
        "pop_signature": URL_SAFE_NO_PAD.encode(pop_signature.0),
    });
    let resp = client
        .post(format!("{base}/v1/devices"))
        .bearer_auth(session_token)
        .json(&body)
        .send()
        .map_err(|e| CliError::Login(format!("registering the device key failed: {e}")))?;
    if resp.status().as_u16() == 404 {
        return Ok(DeviceRegistrationAttempt::Unsupported);
    }
    if !resp.status().is_success() {
        let status = resp.status();
        let err: ErrorBody = resp.json().unwrap_or_default();
        let detail = if err.error_description.is_empty() {
            err.error.clone()
        } else {
            err.error_description.clone()
        };
        if is_revoked_device_conflict(status, &err) {
            return Ok(DeviceRegistrationAttempt::Revoked { detail });
        }
        return Err(CliError::Login(format!(
            "device registration refused ({status}): {detail}"
        )));
    }
    resp.json::<RegisterDeviceResponse>()
        .map(|response| {
            DeviceRegistrationAttempt::Issued(IssuedRegistration {
                response,
                challenge_account: pop_account,
                device_key: public_key,
            })
        })
        .map_err(|e| CliError::Login(format!("could not parse the device-cert response: {e}")))
}

/// The `POST /v1/devices/challenge` response: the single-use PoP
/// challenge + the account it is bound to (so the client signs the exact message the
/// service rebuilds).
#[derive(Deserialize)]
struct ChallengeResponse {
    challenge: String,
    account_id: String,
    #[serde(default, rename = "expires_in")]
    _expires_in: u64,
}

/// Fetch a fresh proof-of-possession challenge (`POST /v1/devices/challenge`,
/// session-authed) and return `(challenge, account)`: the account is the 32-byte
/// `AccountId` the challenge is bound to, decoded from the response so the caller signs
/// the exact message the service rebuilds. Shared by the device-registration
/// (login) + robot-registration (install) PoP paths so both fetch challenges the same
/// way. A stale session (401) names the fix (`cerulion login`).
///
/// `None` means this service has no such endpoint (404): the hosted
/// Supabase-backed issuer is identity-only, and a caller that needs a
/// certificate must say so itself rather than read a 404 as a network fault.
pub(crate) fn fetch_pop_challenge(
    client: &reqwest::blocking::Client,
    base: &str,
    session_token: &str,
) -> CliResult<Option<(String, [u8; 32])>> {
    let resp = client
        .post(format!("{base}/v1/devices/challenge"))
        .bearer_auth(session_token)
        .send()
        .map_err(|e| {
            let service = redact_service_url(base);
            CliError::Login(format!(
                "requesting a proof-of-possession challenge ({service}) failed: {}",
                e.without_url()
            ))
        })?;
    if resp.status().as_u16() == 404 {
        return Ok(None);
    }
    if !resp.status().is_success() {
        let status = resp.status();
        let err: ErrorBody = resp.json().unwrap_or_default();
        let detail = if err.error_description.is_empty() {
            err.error
        } else {
            err.error_description
        };
        if status.as_u16() == 401 {
            return Err(CliError::Login(format!(
                "the account service refused the session ({status}): {detail}; run `cerulion login`"
            )));
        }
        return Err(CliError::Login(format!(
            "requesting a proof-of-possession challenge refused ({status}): {detail}"
        )));
    }
    let ch: ChallengeResponse = resp.json().map_err(|e| {
        CliError::Login(format!(
            "could not parse the /v1/devices/challenge response: {e}"
        ))
    })?;
    let account: [u8; 32] = URL_SAFE_NO_PAD
        .decode(&ch.account_id)
        .map_err(|e| CliError::Login(format!("challenge account_id is not base64url: {e}")))?
        .try_into()
        .map_err(|_| CliError::Login("challenge account_id is not 32 bytes".into()))?;
    Ok(Some((ch.challenge, account)))
}

/// Fetch the authenticated account identity, preserving a hosted UUID as itself.
fn fetch_account_profile(
    client: &reqwest::blocking::Client,
    base: &str,
    session_token: &str,
) -> CliResult<AccountProfile> {
    let resp = client
        .get(format!("{base}/v1/me"))
        .bearer_auth(session_token)
        .send()
        .map_err(|e| CliError::Login(format!("resolving the account (/v1/me) failed: {e}")))?;
    if !resp.status().is_success() {
        return Err(CliError::Login(format!(
            "/v1/me refused the session ({})",
            resp.status()
        )));
    }
    resp.json::<AccountProfile>()
        .map_err(|e| CliError::Login(format!("could not parse /v1/me: {e}")))
}

/// Load this machine's 32-byte ed25519 device seed, creating it (0600) if no
/// key exists. The one machine key of [`auth::identity_layout`]: shared with the
/// `cerulion connect`/`pair` desk identity (Studio and CLI alike). `pub(crate)`
/// so the robot-claim flow ([`crate::robot_cmd`]) presents the SAME machine key
/// as its transport identity (never a second device key).
pub(crate) fn ensure_device_key_seed() -> CliResult<[u8; 32]> {
    let layout = auth::identity_layout().ok_or_else(|| {
        CliError::Login("no home directory (set CERULION_HOME) to store the device key".into())
    })?;
    ensure_device_key_seed_in(&layout)
}

/// The layout-explicit body of [`ensure_device_key_seed`] (testable without env).
fn ensure_device_key_seed_in(
    layout: &cerulion_pairing::identity::IdentityLayout,
) -> CliResult<[u8; 32]> {
    use cerulion_pairing::identity::KeyOrigin;
    let (key, origin) = layout
        .load_or_create_machine_key()
        .map_err(|e| CliError::Login(e.to_string()))?;
    match origin {
        KeyOrigin::Created => tracing::info!(
            fingerprint = %key.short_fingerprint(),
            path = %layout.device_key_path().display(),
            "created this machine's device key"
        ),
        KeyOrigin::AdoptedLegacy => tracing::info!(
            fingerprint = %key.short_fingerprint(),
            path = %layout.device_key_path().display(),
            "this machine's existing desk.key is now also its identity/device.key"
        ),
        KeyOrigin::Existing => {}
    }
    Ok(*key.seed())
}

// ===========================================================================
// HTTP helpers
// ===========================================================================

/// The ONLY place a reqwest client is built in this crate: the rustls provider
/// install must precede every `ClientConfig::builder()` (a second builder
/// anywhere else would be one that forgets it), so account_cmd and robot_cmd
/// build through here too.
pub(crate) fn http_client() -> CliResult<reqwest::blocking::Client> {
    build_http_client(reqwest::redirect::Policy::default())
}

/// Keep account catalog and trust-root requests at their validated service origin.
pub(crate) fn http_client_without_redirects() -> CliResult<reqwest::blocking::Client> {
    build_http_client(reqwest::redirect::Policy::none())
}

#[cfg(unix)]
/// [`http_client_without_redirects`] with a per-request timeout of `timeout`, for
/// callers that make several requests inside a fixed overall deadline.
pub(crate) fn http_client_bounded(timeout: Duration) -> CliResult<reqwest::blocking::Client> {
    build_http_client_with_timeout(reqwest::redirect::Policy::none(), timeout)
}

fn build_http_client(redirect: reqwest::redirect::Policy) -> CliResult<reqwest::blocking::Client> {
    build_http_client_with_timeout(redirect, HTTP_TIMEOUT)
}

fn build_http_client_with_timeout(
    redirect: reqwest::redirect::Policy,
    timeout: Duration,
) -> CliResult<reqwest::blocking::Client> {
    use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
    static FAILURES: std::sync::OnceLock<std::sync::Mutex<FailureRegimeLatch>> =
        std::sync::OnceLock::new();
    let result = build_secure_http_client(redirect, timeout);
    let mut failures = FAILURES
        .get_or_init(|| std::sync::Mutex::new(FailureRegimeLatch::new()))
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    match &result {
        Err(error) => match failures.on_failure() {
            RegimeDecision::Loud => {
                tracing::warn!(error = %error, "account service unavailable: could not build a secure HTTP client; local topics remain available")
            }
            RegimeDecision::Suppressed { suppressed }
            | RegimeDecision::StillFailing { suppressed, .. } => {
                tracing::debug!(suppressed, "account HTTP client remains unavailable")
            }
        },
        Ok(_) => {
            if let Some(total_failures) = failures.on_success() {
                tracing::info!(total_failures, "account HTTP client is available again");
            }
        }
    }
    result
}

#[cfg(any(target_os = "android", test))]
mod android_tls;

fn build_secure_http_client(
    redirect: reqwest::redirect::Policy,
    timeout: Duration,
) -> CliResult<reqwest::blocking::Client> {
    // `install_default` refuses a second install and hands the provider back in
    // the Err: the already-installed case (an earlier client here, or a host
    // that set one), not a failure.
    let _ = rustls::crypto::ring::default_provider().install_default();
    let mut headers = reqwest::header::HeaderMap::new();
    headers.insert(
        "cerulion-pairing-protocol",
        reqwest::header::HeaderValue::from_static("1"),
    );
    let builder = reqwest::blocking::Client::builder()
        .redirect(redirect)
        .default_headers(headers)
        .timeout(timeout)
        .user_agent(concat!("cerulion-cli/", env!("CARGO_PKG_VERSION")));
    // The standalone Android CLI has no JVM. Use the system's certificate
    // roots directly, with ordinary certificate and hostname verification.
    #[cfg(any(target_os = "android", test))]
    let builder = android_tls::configure(builder)?;
    builder
        .build()
        .map_err(|e| CliError::Login(format!("could not build a secure HTTP client: {e}")))
}

fn empty_body() -> serde_json::Value {
    serde_json::json!({})
}

/// The device-start body: `{}`, or `{"telemetry_anon_id": ...}`.
fn device_start_body(telemetry_anon_id: Option<&str>) -> serde_json::Value {
    match telemetry_anon_id {
        Some(anon_id) => serde_json::json!({ "telemetry_anon_id": anon_id }),
        None => empty_body(),
    }
}

/// POST a JSON body and deserialize a successful JSON response; non-2xx maps to a
/// [`CliError::Login`] carrying the server's error body.
fn post_json<T: for<'de> Deserialize<'de>>(
    client: &reqwest::blocking::Client,
    base: &str,
    path: &str,
    body: &serde_json::Value,
) -> CliResult<T> {
    let resp = client
        .post(format!("{base}{path}"))
        .json(body)
        .send()
        .map_err(|e| {
            let service = redact_service_url(base);
            CliError::Login(format!(
                "the account service ({service}) is unreachable: {}",
                e.without_url()
            ))
        })?;
    if !resp.status().is_success() {
        let status = resp.status();
        let err: ErrorBody = resp.json().unwrap_or_default();
        return Err(CliError::Login(format!(
            "{path} refused ({status}): {}",
            if err.error_description.is_empty() {
                err.error
            } else {
                err.error_description
            }
        )));
    }
    resp.json::<T>()
        .map_err(|e| CliError::Login(format!("could not parse the {path} response: {e}")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clearing_team_credentials_waits_for_the_high_water_lock() {
        let dir = tempfile::tempdir().unwrap();
        let layout = cerulion_pairing::identity::IdentityLayout::at(dir.path().to_path_buf());
        let team = cerulion_pairing::identity::TeamDirName::new("acme").unwrap();
        let team_dir = layout.team_dir(&team);
        std::fs::create_dir_all(&team_dir).unwrap();
        let old_key = cerulion_pairing::identity::MachineKey::from_seed([0x11; 32]);
        layout
            .raise_high_water(
                &team,
                &old_key,
                cerulion_pairing::identity::HighWater {
                    clock_unix_s: 500,
                    bundle_generation: 3,
                    status_seq: 7,
                },
            )
            .unwrap();
        let lock_path = team_dir.join("high_water.lock");
        let held = std::fs::OpenOptions::new()
            .write(true)
            .open(&lock_path)
            .unwrap();
        held.lock().unwrap();

        let identity_dir = layout.identity_dir();
        let worker = std::thread::spawn(move || clear_all_team_credentials(&identity_dir));
        std::thread::sleep(Duration::from_millis(300));
        assert!(
            layout.high_water_path(&team).exists(),
            "high_water was removed while a peer held high_water.lock"
        );
        // The peer that holds the lock finishes its old-key replace.
        let rewritten = cerulion_pairing::identity::encode_high_water(
            &cerulion_pairing::identity::HighWater {
                clock_unix_s: 900,
                bundle_generation: 4,
                status_seq: 8,
            },
            &old_key,
        );
        std::fs::write(layout.high_water_path(&team), rewritten).unwrap();
        held.unlock().unwrap();
        worker.join().unwrap().unwrap();
        assert!(
            !layout.high_water_path(&team).exists(),
            "high_water must be gone after the lock is released"
        );
        assert!(lock_path.exists(), "high_water.lock must never be unlinked");
    }

    #[test]
    fn the_refresh_budget_left_is_read_off_the_given_instant_and_stops_at_zero() {
        let now = std::time::Instant::now();
        let fallback = Duration::from_millis(700);
        assert_eq!(refresh_remaining(None, fallback, now), fallback);
        assert_eq!(
            refresh_remaining(Some(now + Duration::from_millis(5)), fallback, now),
            Duration::from_millis(5)
        );
        assert_eq!(
            refresh_remaining(Some(now), fallback, now + Duration::from_millis(1)),
            Duration::ZERO
        );
    }

    #[test]
    fn a_refreshed_pair_a_peer_already_stored_is_kept_not_revoked() {
        use RefreshPublication::*;
        assert_eq!(refresh_publication(Some("A"), "A", "B"), Publish);
        assert_eq!(refresh_publication(Some("B"), "A", "B"), AlreadyStored);
        assert_eq!(refresh_publication(Some("C"), "A", "B"), Superseded);
        assert_eq!(refresh_publication(None, "A", "B"), Superseded);
    }

    #[test]
    fn device_start_body_carries_only_the_anon_id() {
        assert_eq!(device_start_body(None), serde_json::json!({}));
        assert_eq!(
            device_start_body(Some("anon:6ba7b810-9dad-41d1-80b4-00c04fd430c8")),
            serde_json::json!({ "telemetry_anon_id": "anon:6ba7b810-9dad-41d1-80b4-00c04fd430c8" })
        );
    }

    /// A cert that was REMOVED and could not be put back is a lost device
    /// binding, and the remedy differs: the user must sign in again to be
    /// re-certified rather than delete a file that is already gone. Telling them
    /// the previous sign-in is "left in place" there sends them nowhere.
    #[test]
    fn the_refusal_only_claims_the_previous_sign_in_survived_when_it_did() {
        let intact = stale_cert_error(
            &auth::ClearCertError::for_test("/home/x/.cerulion/device.cert (busy)", Vec::new()),
            &[],
            true,
        )
        .to_string();
        assert!(
            intact.contains("left in place, exactly as it was"),
            "a clear that changed nothing says so: {intact}"
        );

        let lost = ["/srv/certs/desk.cert (read-only)".to_string()];
        let msg = stale_cert_error(
            &auth::ClearCertError::for_test("/home/x/.cerulion/device.cert (busy)", lost.to_vec()),
            &lost,
            true,
        )
        .to_string();
        assert!(
            !msg.contains("left in place")
                && msg.contains("device binding is gone")
                && msg.contains("/srv/certs/desk.cert")
                && msg.contains("`cerulion login` again"),
            "a lost binding names the path and the only recovery there is: {msg}"
        );
    }

    /// The CAUSE clause is the user's diagnosis, and the two causes have
    /// different fixes: an issuer that certifies nothing needs the stale file
    /// deleted for good, while a certifying one that moved this machine to
    /// another account will re-certify it the moment the old cert is gone.
    /// Telling either user the other's story sends them to the wrong service.
    #[test]
    fn the_refusal_names_which_kind_of_login_the_stale_cert_blocked() {
        let err = || auth::ClearCertError::for_test("/home/x/.cerulion/device.cert", Vec::new());
        let identity_only = stale_cert_error(&err(), &[], true).to_string();
        let certifying = stale_cert_error(&err(), &[], false).to_string();
        assert!(
            identity_only.contains("issues no device certificate")
                && !identity_only.contains("certified for a different account"),
            "the identity-only refusal blames the service's missing surface: {identity_only}"
        );
        assert!(
            certifying.contains("certified for a different account")
                && !certifying.contains("issues no device certificate"),
            "a certifying issuer must not be described as issuing nothing: {certifying}"
        );
    }

    struct EnvGuard(&'static str, Option<String>);
    impl EnvGuard {
        fn set(key: &'static str, val: &str) -> Self {
            let prev = std::env::var(key).ok();
            std::env::set_var(key, val);
            EnvGuard(key, prev)
        }
        fn unset(key: &'static str) -> Self {
            let prev = std::env::var(key).ok();
            std::env::remove_var(key);
            EnvGuard(key, prev)
        }
    }
    impl Drop for EnvGuard {
        fn drop(&mut self) {
            match &self.1 {
                Some(v) => std::env::set_var(self.0, v),
                None => std::env::remove_var(self.0),
            }
        }
    }

    // Env-mutating tests share ONE process env across the whole lib test binary →
    // serialize on the crate-wide lock, not a per-file one (see `crate::test_env`).
    fn env_lock() -> std::sync::MutexGuard<'static, ()> {
        crate::test_env::env_lock()
    }

    #[test]
    fn account_service_base_defaults_to_production() {
        let _g = env_lock();
        let _e = EnvGuard::unset(ACCOUNT_SERVICE_ENV);
        assert_eq!(account_service_base(), DEFAULT_ACCOUNT_SERVICE);
    }

    #[test]
    fn account_service_base_env_override_wins_and_trims_slash() {
        let _g = env_lock();
        let _e = EnvGuard::set(ACCOUNT_SERVICE_ENV, "http://127.0.0.1:8787/");
        assert_eq!(account_service_base(), "http://127.0.0.1:8787");
    }

    #[test]
    fn empty_account_service_env_falls_back_to_default() {
        let _g = env_lock();
        let _e = EnvGuard::set(ACCOUNT_SERVICE_ENV, "   ");
        assert_eq!(account_service_base(), DEFAULT_ACCOUNT_SERVICE);
    }

    #[test]
    fn the_non_interactive_refusal_is_two_lines_naming_service_and_both_fixes() {
        // Hand oracle. The first line names the account service and states the
        // condition; the second says what to do about it on BOTH sides (a
        // person at a terminal, and automation).
        let lines: Vec<&str> = NON_INTERACTIVE_REFUSAL.lines().collect();
        assert_eq!(lines.len(), 2, "{NON_INTERACTIVE_REFUSAL}");
        assert_eq!(
            lines[0],
            "This command requires the Cerulion account service (https://app.cerulion.com), and this machine has never signed in."
        );
        assert_eq!(
            lines[1],
            "Run `cerulion login` once in a terminal, or for automation set CERULION_TOKEN (or point CERULION_HOME at a signed-in config directory)."
        );
        assert_eq!(
            NON_INTERACTIVE_REFUSAL,
            non_interactive_refusal(DEFAULT_ACCOUNT_SERVICE)
        );
        assert!(
            !NON_INTERACTIVE_REFUSAL.contains("CERULION_LOGIN_GATE"),
            "the refusal must not name the internal test variable"
        );

        let signed_out_lines: Vec<&str> = SIGNED_OUT_REFUSAL.lines().collect();
        assert_eq!(signed_out_lines.len(), 2, "{SIGNED_OUT_REFUSAL}");
        assert_eq!(
            signed_out_lines[0],
            "This command requires the Cerulion account service (https://app.cerulion.com), and this machine is signed out."
        );
        assert_eq!(
            signed_out_lines[1],
            "Run `cerulion login` in a terminal to sign in again."
        );
        assert_eq!(
            SIGNED_OUT_REFUSAL,
            signed_out_refusal(DEFAULT_ACCOUNT_SERVICE)
        );
    }

    #[test]
    fn only_the_exact_value_off_switches_the_gate_off() {
        // Hand oracle. One spelling, matched byte for byte: a variable somebody
        // set to `0`, `false` or `OFF` reads as a guess at a switch that is not
        // documented, and a guess must not work. `off ` and `off\n` are here
        // because a value written by a careless shell line is the likeliest way
        // to arrive at an almost-right value.
        let _g = env_lock();
        {
            let _e = EnvGuard::unset(LOGIN_GATE_ENV);
            assert!(!gate_switched_off(), "unset leaves the gate on");
        }
        {
            let _e = EnvGuard::set(LOGIN_GATE_ENV, "off");
            assert!(gate_switched_off(), "off is the one value that works");
        }
        for v in [
            "", "0", "1", "no", "yes", "on", "true", "false", "OFF", "Off", "oFf", " off", "off ",
            "off\n", "disabled", "none",
        ] {
            let _e = EnvGuard::set(LOGIN_GATE_ENV, v);
            assert!(!gate_switched_off(), "{v:?} must leave the gate on");
        }
    }

    #[test]
    fn the_switch_is_read_by_the_gate_itself_and_returns_before_any_dial() {
        // The wiring pin. Without it the predicate above could be correct and
        // unreachable. An empty CERULION_HOME has never signed in and the
        // account service is a reserved dead port, so a gate that did not
        // return on the switch would either refuse or fail on the connection.
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, "http://127.0.0.1:1");
        let _e = EnvGuard::set(LOGIN_GATE_ENV, "off");
        let mut out = Vec::new();
        ensure_login_gate(&mut out).expect("a run with the switch set proceeds");
        assert!(
            out.is_empty(),
            "the switch prints nothing to the command's stream: {}",
            String::from_utf8_lossy(&out)
        );
    }

    #[test]
    fn never_signed_in_without_a_terminal_refuses_at_once_and_dials_nothing() {
        // The CI / script / service arm. An empty CERULION_HOME is never signed
        // in, and the account service is a reserved dead port that MUST NOT be
        // dialled: a run that started the device flow would either error on the
        // connection or sit in the poll loop, and either way it would not return
        // the refusal below.
        let _g = env_lock();
        let _tok = EnvGuard::unset(auth::TOKEN_ENV);
        let dir = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, "http://127.0.0.1:1");
        let mut out = Vec::new();
        let started = std::time::Instant::now();
        let err = ensure_login_gate_with(&mut out, false)
            .expect_err("a never-signed-in machine with no terminal is refused");
        assert_eq!(
            err.to_string(),
            "This command requires the Cerulion account service (http://127.0.0.1:1), and this machine has never signed in.\nRun `cerulion login` once in a terminal, or for automation set CERULION_TOKEN (or point CERULION_HOME at a signed-in config directory)."
        );
        // Determinism: a second call returns byte-identical refusal text.
        let err2 = ensure_login_gate_with(&mut out, false)
            .expect_err("a never-signed-in machine with no terminal is refused deterministically");
        assert_eq!(err.to_string(), err2.to_string());
        // With CERULION_ACCOUNT_SERVICE unset, the refusal names the production default.
        drop(_svc);
        let _unset_svc = EnvGuard::unset(ACCOUNT_SERVICE_ENV);
        let default_err = ensure_login_gate_with(&mut out, false)
            .expect_err("unset account service still refuses with default URL");
        assert_eq!(default_err.to_string(), NON_INTERACTIVE_REFUSAL);
        // Corrupt auth.json refuses with the same never-signed-in message (no dial).
        std::fs::write(dir.path().join("auth.json"), "{not-json").unwrap();
        let corrupt_err = ensure_login_gate_with(&mut out, false)
            .expect_err("corrupt auth.json refuses non-interactively");
        assert_eq!(corrupt_err.to_string(), NON_INTERACTIVE_REFUSAL);
        // Signed-out auth.json refuses with the signed-out message naming the account service.
        std::fs::write(
            dir.path().join("auth.json"),
            r#"{"account_id":"acct","logged_in_ever":true,"signed_out":true}"#,
        )
        .unwrap();
        let signed_out_err = ensure_login_gate_with(&mut out, false)
            .expect_err("signed-out machine refuses non-interactively");
        assert_eq!(signed_out_err.to_string(), SIGNED_OUT_REFUSAL);
        assert!(
            out.is_empty(),
            "the refusal is the returned error, not a prompt: {}",
            String::from_utf8_lossy(&out)
        );
        // Generous, and still orders of magnitude under the poll loop's cap.
        assert!(
            started.elapsed() < std::time::Duration::from_secs(5),
            "the refusal must be immediate, not a poll"
        );
    }

    #[test]
    fn refusal_and_prompt_redact_credentials_and_query_from_account_url() {
        let _g = env_lock();
        let _tok = EnvGuard::unset(auth::TOKEN_ENV);
        let dir = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let secret_url = "http://alice:s3cr3t@127.0.0.1:1/api?token=topsecret#frag";
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, secret_url);

        // 1. Never-signed-in non-interactive refusal.
        let mut out = Vec::new();
        let err = ensure_login_gate_with(&mut out, false)
            .expect_err("never-signed-in non-interactive must refuse")
            .to_string();
        assert_eq!(
            err,
            "This command requires the Cerulion account service (http://127.0.0.1:1/api), and this machine has never signed in.\nRun `cerulion login` once in a terminal, or for automation set CERULION_TOKEN (or point CERULION_HOME at a signed-in config directory)."
        );
        for secret in ["alice", "s3cr3t", "topsecret", "frag"] {
            assert!(!err.contains(secret), "refusal leaked {secret:?}: {err}");
        }

        // 2. Signed-out non-interactive refusal.
        std::fs::write(
            dir.path().join("auth.json"),
            r#"{"account_id":"acct","logged_in_ever":true,"signed_out":true}"#,
        )
        .unwrap();
        let signed_out = ensure_login_gate_with(&mut out, false)
            .expect_err("signed-out non-interactive must refuse")
            .to_string();
        assert_eq!(
            signed_out,
            "This command requires the Cerulion account service (http://127.0.0.1:1/api), and this machine is signed out.\nRun `cerulion login` in a terminal to sign in again."
        );
        for secret in ["alice", "s3cr3t", "topsecret", "frag"] {
            assert!(
                !signed_out.contains(secret),
                "signed-out refusal leaked {secret:?}: {signed_out}"
            );
        }

        // 3. Interactive prompt and unreachable error redact credentials too.
        let mut prompt_out = Vec::new();
        let interactive_err = ensure_login_gate_with(&mut prompt_out, true)
            .expect_err("closed loopback port must fail login start")
            .to_string();
        let prompt = String::from_utf8_lossy(&prompt_out);
        assert!(
            prompt.contains("(http://127.0.0.1:1/api)"),
            "prompt must name redacted service: {prompt}"
        );
        for secret in ["alice", "s3cr3t", "topsecret", "frag"] {
            assert!(
                !prompt.contains(secret),
                "interactive prompt leaked {secret:?}: {prompt}"
            );
            assert!(
                !interactive_err.contains(secret),
                "unreachable error leaked {secret:?}: {interactive_err}"
            );
        }

        // 4. Malformed URL fails closed without echoing raw text.
        drop(_svc);
        let _bad = EnvGuard::set(
            ACCOUNT_SERVICE_ENV,
            "not-a-url alice:badpass?api_key=leakme",
        );
        let bad_err = ensure_login_gate_with(&mut out, false)
            .expect_err("malformed URL still refuses")
            .to_string();
        for secret in ["alice", "badpass", "leakme", "not-a-url"] {
            assert!(
                !bad_err.contains(secret),
                "malformed URL refusal leaked {secret:?}: {bad_err}"
            );
        }
    }

    #[test]
    fn a_signed_in_machine_proceeds_with_zero_network_at_a_terminal_or_not() {
        // fires-once-then-zero-network: with a seeded auth.json the gate proceeds
        // WITHOUT dialing the service (dead endpoint MUST NOT be hit), and the
        // terminal question never arises: both values of `interactive` proceed.
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        auth::seed_logged_in_at(dir.path(), "acct-xyz").unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, "http://127.0.0.1:1");
        for interactive in [false, true] {
            let mut out = Vec::new();
            ensure_login_gate_with(&mut out, interactive).expect("seeded ⇒ proceed, zero network");
            assert!(
                out.is_empty(),
                "no prompt when already signed in (interactive={interactive})"
            );
        }
    }

    #[test]
    fn cerulion_token_short_circuits_login_gate_with_zero_disk_writes() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, "http://127.0.0.1:1");
        let _tok = EnvGuard::set(auth::TOKEN_ENV, "  cer_sa_ci_token  ");

        for interactive in [false, true] {
            let mut out = Vec::new();
            let outcome = gate_with(&mut out, interactive, || None)
                .expect("CERULION_TOKEN must pass the login gate without dialing");
            assert!(outcome.is_none());
            assert!(out.is_empty());
        }
        assert!(
            std::fs::read_dir(dir.path()).unwrap().next().is_none(),
            "CERULION_TOKEN must write zero files under CERULION_HOME"
        );

        // Whitespace-only CERULION_TOKEN counts as unset and still refuses non-interactively.
        drop(_tok);
        let _blank = EnvGuard::set(auth::TOKEN_ENV, "   \t  ");
        let mut out = Vec::new();
        let err = ensure_login_gate_with(&mut out, false)
            .expect_err("whitespace-only CERULION_TOKEN must still refuse");
        assert!(err.to_string().contains("CERULION_TOKEN"), "{err}");
    }

    #[test]
    fn validate_token_transport_url_allows_https_and_loopback_and_refuses_cleartext_remote() {
        for ok in [
            "https://app.cerulion.com",
            "https://accounts.example.com:8443/v1",
            "http://127.0.0.1:8787",
            "http://127.0.0.2:8080",
            "http://localhost:8787",
            "http://[::1]:8787",
        ] {
            validate_token_transport_url(ok).unwrap_or_else(|e| panic!("{ok} should pass: {e}"));
        }

        for bad in [
            "http://app.cerulion.com",
            "http://192.0.2.1:8787",
            "http://10.0.0.5:8787",
            "ftp://accounts.example.com",
            "https://alice:s3cr3t@app.cerulion.com",
            "https://app.cerulion.com?token=leak",
            "https://app.cerulion.com#frag",
            "not-a-url",
        ] {
            let err = validate_token_transport_url(bad)
                .expect_err(&format!("{bad} must be refused"))
                .to_string();
            assert!(err.contains("CERULION_TOKEN"), "{bad}: {err}");
            assert!(!err.contains("s3cr3t"), "leaked password: {err}");
            assert!(!err.contains("leak"), "leaked query: {err}");
        }
    }

    #[test]
    fn device_key_seed_is_created_0600_then_reused() {
        let dir = tempfile::tempdir().unwrap();
        let layout = cerulion_pairing::identity::IdentityLayout::at(dir.path());
        let s1 = ensure_device_key_seed_in(&layout).unwrap();
        let path = layout.device_key_path();
        assert_eq!(std::fs::read(&path).unwrap(), s1);
        assert_eq!(std::fs::read(layout.legacy_desk_key_path()).unwrap(), s1);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(&path).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode, 0o600);
        }
        // Second call REUSES the existing key (never regenerates).
        let s2 = ensure_device_key_seed_in(&layout).unwrap();
        assert_eq!(
            s1, s2,
            "an existing device key is reused, never regenerated"
        );
    }

    #[cfg(unix)]
    #[test]
    fn device_key_path_creates_fresh_config_dir_0700() {
        // The device-key seed can be the FIRST thing to create ~/.cerulion (before
        // any auth.json / device.cert write), so it MUST create the parent at 0700
        // (not the umask default 0755), since that dir also holds the 0600 secrets
        // whose filenames would otherwise be world-listable.
        use std::os::unix::fs::PermissionsExt;
        let base = tempfile::tempdir().unwrap();
        let cfg_dir = base.path().join("nested").join(".cerulion");
        assert!(!cfg_dir.exists(), "precondition: parent must not pre-exist");
        let layout = cerulion_pairing::identity::IdentityLayout::at(&cfg_dir);
        ensure_device_key_seed_in(&layout).unwrap();
        for dir in [cfg_dir.clone(), layout.identity_dir()] {
            let mode = std::fs::metadata(&dir).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode, 0o700, "{} must be owner-only (0700)", dir.display());
        }
    }

    #[test]
    fn wrong_size_device_key_is_a_loud_error() {
        let dir = tempfile::tempdir().unwrap();
        let layout = cerulion_pairing::identity::IdentityLayout::at(dir.path());
        std::fs::write(layout.legacy_desk_key_path(), b"too short").unwrap();
        let err = ensure_device_key_seed_in(&layout).unwrap_err();
        assert!(matches!(err, CliError::Login(_)));
        assert!(err.to_string().contains("not 32"), "{err}");
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            b"too short",
            "a wrong-size key is never regenerated in place"
        );
    }

    #[test]
    fn refresh_is_noop_and_zero_network_when_never_logged_in() {
        // Never logged in ⇒ nothing to refresh: the dead endpoint MUST NOT be
        // dialed (a network call would hang/error on 127.0.0.1:1).
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, "http://127.0.0.1:1");
        assert!(super::refresh_session_if_stale().unwrap().is_none());
    }

    #[test]
    fn refresh_is_noop_and_zero_network_when_session_valid() {
        // A seeded VALID session ⇒ no refresh, no cloud call (dead endpoint MUST
        // NOT be dialed).
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        auth::seed_logged_in_at(dir.path(), "acct").unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, "http://127.0.0.1:1");
        assert!(super::refresh_session_if_stale().unwrap().is_none());
    }

    #[test]
    fn a_tiny_refresh_budget_sends_no_request_and_preserves_the_single_use_token() {
        let _environment = env_lock();
        let directory = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", directory.path().to_str().unwrap());
        auth::seed_logged_in_at(directory.path(), "account").unwrap();
        let path = directory.path().join("auth.json");
        let mut stale = auth::load_from(&path).state().unwrap().clone();
        stale.expires_at_ns = 1;
        auth::write_to(&path, &stale).unwrap();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let _service = EnvGuard::set(
            ACCOUNT_SERVICE_ENV,
            &format!("http://{}", listener.local_addr().unwrap()),
        );
        let error = refresh_session_if_stale_within(Duration::from_millis(100)).unwrap_err();
        assert_eq!(
            error.to_string(),
            "session refresh exceeded its time budget"
        );
        assert_eq!(
            listener.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
        assert_eq!(auth::load_from(&path).state().unwrap(), &stale);
    }

    #[test]
    fn a_stopping_process_sends_no_refresh_and_keeps_the_single_use_token() {
        use std::sync::atomic::AtomicBool;
        let _environment = env_lock();
        let directory = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", directory.path().to_str().unwrap());
        auth::seed_logged_in_at(directory.path(), "account").unwrap();
        let path = directory.path().join("auth.json");
        let mut stale = auth::load_from(&path).state().unwrap().clone();
        stale.expires_at_ns = 1;
        auth::write_to(&path, &stale).unwrap();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let _service = EnvGuard::set(
            ACCOUNT_SERVICE_ENV,
            &format!("http://{}", listener.local_addr().unwrap()),
        );
        let stopping = AtomicBool::new(true);
        for budget in [Some(Duration::from_secs(5)), None] {
            let error = refresh_session_if_stale_unless_stopping(budget, &stopping).unwrap_err();
            assert_eq!(
                error.to_string(),
                "the session was not refreshed: this process is stopping"
            );
        }
        assert_eq!(
            listener.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
        assert_eq!(auth::load_from(&path).state().unwrap(), &stale);
        // A stop that lands while the refresh waits for its lock: the second
        // read, right before the exchange, sends nothing either.
        let reads = std::cell::Cell::new(0);
        let lands_after_the_lock = || {
            reads.set(reads.get() + 1);
            if reads.get() == 2 {
                // The second read runs with the refresh lock held.
                let held = std::thread::scope(|s| {
                    s.spawn(|| auth::hold_refresh_lock_within(&path, Duration::ZERO).is_err())
                        .join()
                        .unwrap()
                });
                assert!(held, "the second read runs under the refresh lock");
            }
            reads.get() > 1
        };
        let error = refresh_session_with_settlement(
            Some(std::time::Instant::now() + Duration::from_secs(5)),
            &std::time::Instant::now,
            REFRESH_SETTLEMENT_BUDGET,
            Some(&lands_after_the_lock),
        )
        .unwrap_err();
        assert_eq!(
            error.to_string(),
            "the session was not refreshed: this process is stopping"
        );
        assert_eq!(reads.get(), 2);
        assert_eq!(
            listener.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
        assert_eq!(auth::load_from(&path).state().unwrap(), &stale);
        // A session that is still fresh needs no exchange, stopping or not.
        let mut fresh = stale.clone();
        fresh.expires_at_ns = u64::MAX;
        auth::write_to(&path, &fresh).unwrap();
        assert!(refresh_session_if_stale_unless_stopping(None, &stopping)
            .unwrap()
            .is_none());
    }

    #[test]
    #[cfg(unix)]
    fn bounded_refresh_does_not_wait_thirty_seconds_on_a_peer_exchange() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        auth::seed_logged_in_at(dir.path(), "acct").unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let _svc = EnvGuard::set(
            ACCOUNT_SERVICE_ENV,
            &format!("http://{}", listener.local_addr().unwrap()),
        );
        let path = dir.path().join("auth.json");
        let mut state = auth::load_from(&path).state().unwrap().clone();
        state.expires_at_ns = 1;
        auth::write_to(&path, &state).unwrap();
        let _held = auth::hold_refresh_lock(&path).unwrap();
        let budget = Duration::from_millis(50);
        let started = std::time::Instant::now();
        let error = refresh_session_if_stale_within(budget).unwrap_err();
        let elapsed = started.elapsed();
        let error_text = error.to_string();
        let prefix = format!(
            "could not refresh the session: another Cerulion process is refreshing the session in {} and did not finish within ",
            path.display()
        );
        // Setup spends part of the nominal budget; the diagnostic reports its
        // remaining lock budget rounded down to whole milliseconds.
        let reported_ms: u128 = error_text
            .strip_prefix(&prefix)
            .and_then(|text| text.strip_suffix("ms"))
            .expect("the held refresh lock must cause the refusal")
            .parse()
            .unwrap();
        assert!((1..=budget.as_millis()).contains(&reported_ms), "{error}");
        assert!(elapsed >= budget, "the lock wait ended early: {elapsed:?}");
        assert!(elapsed < Duration::from_millis(250), "{elapsed:?}");
        assert_eq!(auth::load_from(&path).state().unwrap(), &state);
        assert_eq!(
            listener.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock,
            "the held refresh lock must prevent any account-service connection"
        );
    }

    #[test]
    #[cfg(unix)]
    fn bounded_refresh_waits_for_a_peer_and_uses_the_persisted_session() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        auth::seed_logged_in_at(dir.path(), "acct").unwrap();
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let _svc = EnvGuard::set(
            ACCOUNT_SERVICE_ENV,
            &format!("http://{}", listener.local_addr().unwrap()),
        );
        let path = dir.path().join("auth.json");
        let mut state = auth::load_from(&path).state().unwrap().clone();
        state.expires_at_ns = 1;
        auth::write_to(&path, &state).unwrap();
        let mut fresh = state.clone();
        fresh.session_token = "peer-fresh-session".into();
        fresh.refresh_token = "peer-fresh-refresh".into();
        fresh.expires_at_ns = auth::now_unix_ns().saturating_add(60_000_000_000);
        let expected = fresh.clone();
        let held = auth::hold_refresh_lock(&path).unwrap();
        let peer_path = path.clone();
        let (start, started) = std::sync::mpsc::channel();
        let peer_hold = Duration::from_millis(100);
        let peer = std::thread::spawn(move || {
            started.recv().unwrap();
            std::thread::sleep(peer_hold);
            auth::write_to(&peer_path, &fresh).unwrap();
            drop(held);
        });
        let began = std::time::Instant::now();
        start.send(()).unwrap();
        let refreshed = refresh_session_if_stale_within(Duration::from_secs(2));
        let elapsed = began.elapsed();
        peer.join().unwrap();
        assert!(refreshed.unwrap().is_none(), "the peer already refreshed");
        assert!(elapsed >= peer_hold, "{elapsed:?}");
        assert!(elapsed < Duration::from_secs(2), "{elapsed:?}");
        assert_eq!(auth::load_from(&path).state().unwrap(), &expected);
        assert_eq!(
            listener.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock,
            "waiting for the peer must not spend another refresh token"
        );
    }

    #[cfg(unix)]
    struct BusyRefreshResult {
        refreshed: CliResult<Option<AuthState>>,
        stored: AuthState,
        /// The account service operations the fake service answered, in order.
        served: Vec<&'static str>,
        auth_path: std::path::PathBuf,
    }

    /// When the peer in [`refresh_after_busy_store`] releases the store.
    #[cfg(unix)]
    enum StoreRelease {
        /// Once the account service has answered the refresh.
        AfterRotation,
        /// Once the refresh call has returned.
        AfterReturn,
    }

    /// The refresh the client in [`refresh_after_busy_store`] runs.
    #[cfg(unix)]
    enum BusyRefresh {
        /// [`refresh_session_with_settlement`] with this settlement window,
        /// bounded at [`FIXTURE_CEILING`] on the moved clock.
        Settling(Duration),
        /// [`refresh_session_with_settlement`] with this settlement window,
        /// bounded at [`FIXTURE_CEILING`] on the real monotonic clock (the
        /// request budget remains open after `settlement` elapses).
        BoundedWithinBudget(Duration),
        /// [`refresh_session_until`], the entry both public wrappers call,
        /// bounded at [`FIXTURE_CEILING`] on the moved clock. It picks the
        /// settlement budget itself.
        Shipped,
        /// The public [`refresh_session_if_stale`]: no request deadline, on the
        /// monotonic clock.
        Unbounded,
    }

    /// How the fake account service answers `POST /v1/auth/revoke`.
    #[cfg(unix)]
    enum RevokeReply {
        Ok,
        Error {
            status: &'static str,
            body: &'static str,
        },
    }

    /// The stale pair the busy-store fixture seeds: its refresh token is the
    /// single-use one the fake account service accepts.
    #[cfg(unix)]
    fn busy_store_seeded_pair() -> AuthState {
        AuthState {
            account_id: "publication-account".into(),
            session_token: "original-session".into(),
            refresh_token: "single-use-refresh".into(),
            expires_at_ns: 1,
            logged_in_ever: true,
            role: None,
        }
    }

    /// The bound on every wait in the busy-store fixture. Each step ends on a
    /// signal from the step before it, so only a wedged step reaches this.
    #[cfg(unix)]
    const FIXTURE_CEILING: Duration = Duration::from_secs(30);

    /// How far the fake account service moves the refresh's clock while it
    /// answers the exchange: past the request deadline and past any
    /// settlement window opened before the move.
    #[cfg(unix)]
    const CLOCK_JUMP: Duration = Duration::from_secs(3_600);

    /// Runs `refresh` on a stale session while a peer holds the credential
    /// store. A bounded refresh reads a clock the fake account service moves
    /// forward by [`CLOCK_JUMP`] before it sends the rotated pair, so the
    /// request deadline has passed when the client publishes or retires that
    /// pair. The peer writes `replacement`, if any, once the service has
    /// answered, and releases the store as `release` says.
    #[cfg(unix)]
    fn refresh_after_busy_store(
        replacement: Option<AuthState>,
        refresh: BusyRefresh,
        release: StoreRelease,
    ) -> BusyRefreshResult {
        refresh_after_busy_store_with_revoke(replacement, refresh, release, RevokeReply::Ok)
    }

    #[cfg(unix)]
    fn refresh_after_busy_store_with_revoke(
        replacement: Option<AuthState>,
        refresh: BusyRefresh,
        release: StoreRelease,
        revoke_reply: RevokeReply,
    ) -> BusyRefreshResult {
        use std::io::{BufRead, BufReader, Read, Write};
        use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
        use std::sync::Arc;
        let _environment = env_lock();
        let directory = tempfile::tempdir().unwrap();
        let _home = EnvGuard::set("CERULION_HOME", directory.path().to_str().unwrap());
        let path = directory.path().join("auth.json");
        auth::write_to(&path, &busy_store_seeded_pair()).unwrap();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let _service = EnvGuard::set(
            ACCOUNT_SERVICE_ENV,
            &format!("http://{}", listener.local_addr().unwrap()),
        );
        listener.set_nonblocking(true).unwrap();
        let clock_jump_secs = Arc::new(AtomicU64::new(0));
        let client_returned = Arc::new(AtomicBool::new(false));
        let (held, holding) = std::sync::mpsc::channel();
        let (rotated, rotation) = std::sync::mpsc::channel();
        let (returned, returning) = std::sync::mpsc::channel();
        let (published, publication) = std::sync::mpsc::channel();
        // A peer that keeps the store past the client's return and publishes a
        // replacement there must have finished that write before the client
        // sees the refresh reply. Otherwise the client can spend its whole
        // settlement budget before the peer is scheduled, time out, and read
        // the store before the replacement lands.
        let publish_before_reply =
            replacement.is_some() && matches!(release, StoreRelease::AfterReturn);
        let peer_path = path.clone();
        let peer = std::thread::spawn(move || {
            auth::with_store_lock(&peer_path, || {
                held.send(()).unwrap();
                rotation
                    .recv_timeout(FIXTURE_CEILING)
                    .expect("the account service never answered the refresh");
                if let Some(replacement) = replacement {
                    auth::write_to(&peer_path, &replacement)?;
                }
                // Dropped unread when the service did not wait for it.
                let _ = published.send(());
                if let StoreRelease::AfterReturn = release {
                    returning
                        .recv_timeout(FIXTURE_CEILING)
                        .expect("the refresh never returned");
                }
                Ok(())
            })
            .unwrap();
        });
        holding
            .recv_timeout(FIXTURE_CEILING)
            .expect("the peer never took the store lock");
        let service_clock = Arc::clone(&clock_jump_secs);
        let service_saw_return = Arc::clone(&client_returned);
        let server = std::thread::spawn(move || {
            let mut served = Vec::new();
            let ceiling = std::time::Instant::now() + FIXTURE_CEILING;
            loop {
                // Read before the accept: a request the client sent before it
                // returned is already queued, so the loop serves it first.
                let returned = service_saw_return.load(Ordering::Acquire);
                let mut stream = match listener.accept() {
                    Ok((stream, _)) => stream,
                    Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {
                        if returned {
                            return served;
                        }
                        assert!(
                            std::time::Instant::now() < ceiling,
                            "no further POST /v1/auth request reached the account service \
                             and the refresh did not return; served {served:?}"
                        );
                        std::thread::sleep(Duration::from_millis(5));
                        continue;
                    }
                    Err(error) => panic!("account service accept failed: {error}"),
                };
                stream.set_nonblocking(false).unwrap();
                stream.set_read_timeout(Some(FIXTURE_CEILING)).unwrap();
                let mut reader = BufReader::new(&mut stream);
                let mut first = String::new();
                assert_ne!(reader.read_line(&mut first).unwrap(), 0);
                let operation = ["refresh", "revoke"]
                    .into_iter()
                    .find(|operation| first.starts_with(&format!("POST /v1/auth/{operation} ")))
                    .unwrap_or_else(|| panic!("unexpected account service request: {first:?}"));
                let mut length = 0;
                let mut protocol = false;
                let mut authorized_rotation = false;
                loop {
                    let mut header = String::new();
                    assert_ne!(reader.read_line(&mut header).unwrap(), 0);
                    if header == "\r\n" {
                        break;
                    }
                    let lower = header.to_ascii_lowercase();
                    if let Some(value) = lower.strip_prefix("content-length:") {
                        length = value.trim().parse::<usize>().unwrap();
                    }
                    protocol |= lower.trim() == "cerulion-pairing-protocol: 1";
                    authorized_rotation |= lower.trim() == "authorization: bearer rotated-session";
                }
                assert!(protocol);
                let mut body = vec![0; length];
                reader.read_exact(&mut body).unwrap();
                drop(reader);
                let body: serde_json::Value = serde_json::from_slice(&body).unwrap();
                if operation == "refresh" && publish_before_reply {
                    rotated
                        .send(())
                        .expect("the peer holding the store exited early");
                    publication
                        .recv_timeout(FIXTURE_CEILING)
                        .expect("the peer never published its replacement");
                }
                let (status_line, reply) = if operation == "refresh" {
                    assert!(
                        served.is_empty(),
                        "a refresh arrived after {served:?}; the single-use token is exchanged once"
                    );
                    assert_eq!(
                        body,
                        serde_json::json!({"refresh_token":"single-use-refresh"})
                    );
                    // The client reads its clock again only after this reply.
                    service_clock.fetch_add(CLOCK_JUMP.as_secs(), Ordering::SeqCst);
                    (
                        "200 OK",
                        r#"{"session_token":"rotated-session","refresh_token":"rotated-refresh","expires_in":60}"#,
                    )
                } else {
                    assert!(authorized_rotation);
                    assert_eq!(
                        body,
                        serde_json::json!({"refresh_token":"rotated-refresh", "token":"rotated-refresh"})
                    );
                    match revoke_reply {
                        RevokeReply::Ok => ("200 OK", "{}"),
                        RevokeReply::Error { status, body } => (status, body),
                    }
                };
                write!(stream, "HTTP/1.1 {status_line}\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: {}\r\n\r\n{reply}", reply.len()).unwrap();
                if operation == "refresh" && !publish_before_reply {
                    rotated.send(()).unwrap();
                }
                served.push(operation);
            }
        });
        let client_clock = Arc::clone(&clock_jump_secs);
        let now = move || {
            std::time::Instant::now() + Duration::from_secs(client_clock.load(Ordering::SeqCst))
        };
        let deadline = now() + FIXTURE_CEILING;
        let refreshed = match refresh {
            BusyRefresh::Settling(settlement) => {
                refresh_session_with_settlement(Some(deadline), &now, settlement, None)
            }
            BusyRefresh::BoundedWithinBudget(settlement) => refresh_session_with_settlement(
                Some(std::time::Instant::now() + FIXTURE_CEILING),
                &std::time::Instant::now,
                settlement,
                None,
            ),
            BusyRefresh::Shipped => refresh_session_until(Some(deadline), &now),
            BusyRefresh::Unbounded => refresh_session_if_stale(),
        };
        client_returned.store(true, Ordering::Release);
        // A peer that released the store at the rotation has dropped its receiver.
        let _ = returned.send(());
        let server = server.join();
        let peer = peer.join();
        assert!(
            peer.is_ok(),
            "the peer holding the store failed; the refresh returned {refreshed:?}"
        );
        let Ok(served) = server else {
            panic!("the fake account service failed; the refresh returned {refreshed:?}");
        };
        BusyRefreshResult {
            refreshed,
            stored: auth::load_from(&path).state().unwrap().clone(),
            served,
            auth_path: path,
        }
    }

    /// The request deadline passes while the exchange is in flight, and the
    /// rotated pair is still returned and stored.
    #[test]
    #[cfg(unix)]
    fn a_successful_bounded_refresh_persists_rotated_tokens_after_the_request_deadline() {
        let result = refresh_after_busy_store(
            None,
            BusyRefresh::Settling(FIXTURE_CEILING),
            StoreRelease::AfterRotation,
        );
        let refreshed = result
            .refreshed
            .unwrap()
            .expect("a spent refresh token's replacement must be persisted");
        assert_eq!(
            refreshed, result.stored,
            "the stored pair is the returned one"
        );
        assert_eq!(result.stored.account_id, "publication-account");
        assert_eq!(result.stored.session_token, "rotated-session");
        assert_eq!(result.stored.refresh_token, "rotated-refresh");
        assert!(result.stored.session_is_valid(auth::now_unix_ns()));
        assert!(result.stored.logged_in_ever);
        assert_eq!(result.stored.role, None);
        assert_eq!(result.served, ["refresh"]);
    }

    /// The revoke budget comes from the settlement window opened at the reply.
    /// One taken from the passed request deadline is zero, which skips the
    /// revoke and leaves `served` at `["refresh"]`.
    #[test]
    #[cfg(unix)]
    fn a_superseded_bounded_refresh_retires_its_pair_after_the_request_deadline() {
        let signed_out = AuthState {
            account_id: "publication-account".into(),
            session_token: String::new(),
            refresh_token: String::new(),
            expires_at_ns: 0,
            logged_in_ever: true,
            role: None,
        };
        let result = refresh_after_busy_store(
            Some(signed_out.clone()),
            BusyRefresh::Settling(FIXTURE_CEILING),
            StoreRelease::AfterRotation,
        );
        assert_eq!(result.refreshed.unwrap(), None);
        assert_eq!(
            result.stored, signed_out,
            "a concurrent sign-out must never be overwritten"
        );
        assert_eq!(
            result.served,
            ["refresh", "revoke"],
            "the unpublished rotated pair must be revoked"
        );
    }

    /// While a peer holds the store past the settlement budget, the store wait
    /// of the entry both public wrappers call ends at that budget. The wait is
    /// measured from the reply: a zero wait, or one taken from the passed
    /// request deadline, reports 0ms, and one longer than the shipped budget
    /// reports more than 1000ms. Because the request deadline already passed,
    /// no revoke is sent and the error reports the budget exhaustion. The
    /// original pair stays.
    #[test]
    #[cfg(unix)]
    fn a_bounded_refresh_stops_waiting_for_a_busy_store_at_the_settlement_budget() {
        let result =
            refresh_after_busy_store(None, BusyRefresh::Shipped, StoreRelease::AfterReturn);
        let error = result
            .refreshed
            .expect_err("a store held past the settlement budget refuses the publication")
            .to_string();
        let prefix = format!(
            "could not persist the refreshed session: another Cerulion process is writing {} and did not finish within ",
            result.auth_path.display()
        );
        let suffix =
            "ms; revoking the rotated session also failed: session refresh exceeded its time budget";
        let waited_ms: u128 = error
            .strip_prefix(&prefix)
            .and_then(|text| text.strip_suffix(suffix))
            .unwrap_or_else(|| panic!("the busy store must end the refresh: {error}"))
            .parse()
            .unwrap();
        assert!((1..=1_000).contains(&waited_ms), "{error}");
        assert_eq!(result.stored, busy_store_seeded_pair());
        assert_eq!(
            result.served,
            ["refresh"],
            "the passed request budget skips the revoke without hanging"
        );
    }

    /// While a peer holds the store, the public unbounded refresh waits for it
    /// exactly the settlement budget, then revokes the unpersisted rotated pair
    /// at the account service and says so in the error. The original pair stays.
    #[test]
    #[cfg(unix)]
    fn an_unbounded_refresh_stops_waiting_for_a_busy_store_at_the_settlement_budget() {
        let result =
            refresh_after_busy_store(None, BusyRefresh::Unbounded, StoreRelease::AfterReturn);
        let error = result
            .refreshed
            .expect_err("a store held past the settlement budget refuses the publication")
            .to_string();
        assert_eq!(
            error,
            format!(
                "could not persist the refreshed session: another Cerulion process is writing {} and did not finish within 1000ms; the rotated session was revoked",
                result.auth_path.display()
            )
        );
        assert_eq!(result.stored, busy_store_seeded_pair());
        assert_eq!(
            result.served,
            ["refresh", "revoke"],
            "the unpersisted rotated pair must be revoked at the account service"
        );
    }

    /// When a bounded refresh times out waiting for the store lock while time
    /// remains in the request budget, it revokes the unpersisted rotated pair
    /// within that remaining budget and says so in the error.
    #[test]
    #[cfg(unix)]
    fn a_bounded_refresh_with_remaining_budget_revokes_the_rotated_session_on_store_lock_timeout() {
        let result = refresh_after_busy_store(
            None,
            BusyRefresh::BoundedWithinBudget(Duration::from_millis(50)),
            StoreRelease::AfterReturn,
        );
        let error = result
            .refreshed
            .expect_err("a store held past the settlement budget refuses the publication")
            .to_string();
        let prefix = format!(
            "could not persist the refreshed session: another Cerulion process is writing {} and did not finish within ",
            result.auth_path.display()
        );
        let waited_ms: u128 = error
            .strip_prefix(&prefix)
            .and_then(|text| text.strip_suffix("ms; the rotated session was revoked"))
            .unwrap_or_else(|| panic!("expected revoke confirmation in error: {error}"))
            .parse()
            .unwrap();
        assert!((1..=50).contains(&waited_ms), "{error}");
        assert_eq!(result.stored, busy_store_seeded_pair());
        assert_eq!(
            result.served,
            ["refresh", "revoke"],
            "the unpersisted rotated pair must be revoked within the remaining request budget"
        );
    }

    /// When the revoke endpoint fails after a store-lock timeout, the error
    /// reports the revoke failure rather than claiming the session was revoked.
    #[test]
    #[cfg(unix)]
    fn a_failed_revoke_after_store_lock_timeout_reports_the_revoke_failure() {
        let result = refresh_after_busy_store_with_revoke(
            None,
            BusyRefresh::BoundedWithinBudget(Duration::from_millis(50)),
            StoreRelease::AfterReturn,
            RevokeReply::Error {
                status: "500 Internal Server Error",
                body: r#"{"error":"server_error","error_description":"revoke backend unavailable"}"#,
            },
        );
        let error = result
            .refreshed
            .expect_err("a store held past the settlement budget refuses the publication")
            .to_string();
        assert!(
            error.starts_with("could not persist the refreshed session:"),
            "{error}"
        );
        assert!(
            error.ends_with(
                "; revoking the rotated session also failed: /v1/auth/revoke refused (500 Internal Server Error): revoke backend unavailable"
            ),
            "{error}"
        );
        assert!(
            !error.contains("the rotated session was revoked"),
            "{error}"
        );
        assert_eq!(result.stored, busy_store_seeded_pair());
        assert_eq!(result.served, ["refresh", "revoke"]);
    }

    /// When a peer holds the store lock past the settlement budget after
    /// already publishing the same rotated pair (service reuse window), the
    /// lock-timeout path must keep that saved pair instead of revoking it.
    #[test]
    #[cfg(unix)]
    fn a_store_lock_timeout_does_not_revoke_a_rotated_pair_already_saved_by_the_lock_holder() {
        let already_saved = AuthState {
            account_id: "publication-account".into(),
            session_token: "rotated-session".into(),
            refresh_token: "rotated-refresh".into(),
            expires_at_ns: auth::now_unix_ns().saturating_add(60_000_000_000),
            logged_in_ever: true,
            role: None,
        };
        let result = refresh_after_busy_store(
            Some(already_saved.clone()),
            BusyRefresh::BoundedWithinBudget(Duration::from_millis(50)),
            StoreRelease::AfterReturn,
        );
        let returned = result
            .refreshed
            .unwrap()
            .expect("the rotated pair already saved by the lock holder must be kept");
        assert_eq!(returned.session_token, "rotated-session");
        assert_eq!(returned.refresh_token, "rotated-refresh");
        assert_eq!(result.stored, already_saved);
        assert_eq!(
            result.served,
            ["refresh"],
            "a rotated pair already saved in auth.json must not be revoked"
        );
    }

    #[test]
    fn challenge_response_parses_and_decodes_the_bound_account() {
        // The challenge DTO (shared by the device + robot PoP paths) deserializes a
        // SERVER-shaped body and the account_id decodes back to the exact 32 bytes the
        // client signs the PoP over: a mismatch here would make the client sign the
        // wrong message and fail verify.
        let account_bytes = [0x33u8; 32];
        let account_b64 = URL_SAFE_NO_PAD.encode(account_bytes);
        let json = serde_json::json!({
            "challenge": "Y2hhbGxlbmdlLWJlYXJlcg",
            "account_id": account_b64,
            "expires_in": 300u64,
        })
        .to_string();
        let ch: ChallengeResponse = serde_json::from_str(&json).unwrap();
        assert_eq!(ch.challenge, "Y2hhbGxlbmdlLWJlYXJlcg");
        let decoded: [u8; 32] = URL_SAFE_NO_PAD
            .decode(&ch.account_id)
            .unwrap()
            .try_into()
            .unwrap();
        assert_eq!(decoded, account_bytes);

        // A signature built from the decoded account round-trips through verify:
        // proving the client half signs exactly what the issuer half rebuilds (the
        // device-registration purpose here; the robot purpose is the same shape).
        let sk = ed25519_dalek::SigningKey::from_bytes(&[9u8; 32]);
        let pk = sk.verifying_key().to_bytes();
        let sig = sign_pop(
            &sk,
            PURPOSE_DEVICE_REGISTRATION,
            &decoded,
            &pk,
            &ch.challenge,
        );
        assert_eq!(
            cerulion_pairing::pop::verify_pop(
                &cerulion_pairing::format::PublicKey(pk),
                PURPOSE_DEVICE_REGISTRATION,
                &decoded,
                &ch.challenge,
                &sig,
            ),
            cerulion_pairing::pop::PopVerification::Ok
        );
    }

    /// Two pins cover the TLS-less reqwest build (the production default
    /// account service is HTTPS, so `http_client` MUST carry a TLS backend):
    /// building the client at all, and the manifest declaration. A runtime
    /// request probe cannot discriminate here: `is_connect()` is true for
    /// both a refused CONNECT (TLS present) and hyper-util's https-scheme
    /// refusal (TLS absent).
    ///
    /// Pin one, behavioural: the lib-test build dev-depends on
    /// `cerulion_accountd`, whose reqwest `rustls` feature unifies aws-lc-rs
    /// alongside our ring, so the build below panics inside
    /// `ClientConfig::builder()` ("Could not automatically determine the
    /// process-level CryptoProvider") the moment `http_client`'s provider
    /// install is removed.
    ///
    /// Pin two, structural: the lib tests can never be TLS-less (that same
    /// unification always supplies a backend), so only the manifest assertion
    /// catches a TLS-less `cargo build -p cerulion_cli`.
    #[test]
    fn reqwest_declares_a_tls_backend_and_the_client_builds_under_unified_providers() {
        let _environment = crate::test_env::env_lock();
        let _client = http_client().expect(
            "the client builds under unified aws-lc-rs + ring providers: \
             without `http_client`'s ring install this panics in \
             ClientConfig::builder()",
        );

        let manifest = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/Cargo.toml"))
            .expect("the crate manifest reads");
        let reqwest_decl = manifest
            .split("reqwest = ")
            .nth(1)
            .and_then(|rest| rest.split(']').next())
            .expect("the reqwest dependency declaration");
        assert!(
            reqwest_decl.contains("rustls"),
            "cerulion_cli_engine's own reqwest declaration must enable a TLS \
             backend: the HTTPS default cannot rely on another crate's \
             feature unification: {reqwest_decl}"
        );
    }

    // Structural pin for the same finding: a second `Client::builder()`
    // anywhere in the crate skips the provider install in `http_client` and
    // panics in two-provider builds (aws-lc-rs + ring unified). The behavioural
    // pin is `reqwest_declares_a_tls_backend_and_the_client_builds_under_unified_providers`
    // above: the lib-test build unifies both providers, so it panics the
    // moment the install is dropped.
    #[test]
    fn every_reqwest_client_in_the_crate_is_built_through_http_client() {
        fn rs_files(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
            for entry in std::fs::read_dir(dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    rs_files(&path, out);
                } else if path.extension().is_some_and(|e| e == "rs") {
                    out.push(path);
                }
            }
        }
        let mut files = Vec::new();
        rs_files(
            std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/src")),
            &mut files,
        );
        let mut builders = Vec::new();
        for file in &files {
            let text = std::fs::read_to_string(file).unwrap();
            if text.contains("reqwest::blocking::Client::builder()") {
                builders.push(file.file_name().unwrap().to_string_lossy().into_owned());
            }
        }
        assert_eq!(
            builders,
            ["login_cmd.rs"],
            "a second reqwest::blocking::Client::builder() skips the ring \
             provider install in login_cmd::http_client and panics \
             ClientConfig::builder() in two-provider builds: build through \
             http_client instead; found builders in: {builders:?}"
        );
    }

    #[test]
    fn revoked_device_conflict_classifier_distinguishes_revoked_from_other_conflicts() {
        let conflict = reqwest::StatusCode::CONFLICT;
        assert!(is_revoked_device_conflict(
            conflict,
            &ErrorBody {
                error: "conflict".into(),
                error_description: "this device key is REVOKED and cannot obtain a new device cert"
                    .into(),
            }
        ));
        assert!(is_revoked_device_conflict(
            conflict,
            &ErrorBody {
                error: "device_revoked".into(),
                error_description: String::new(),
            }
        ));
        assert!(!is_revoked_device_conflict(
            conflict,
            &ErrorBody {
                error: "conflict".into(),
                error_description: "this device key is registered to a different account".into(),
            }
        ));
        assert!(!is_revoked_device_conflict(
            conflict,
            &ErrorBody {
                error: "other_owner".into(),
                error_description: "this device key is registered to a different account".into(),
            }
        ));
        assert!(!is_revoked_device_conflict(
            reqwest::StatusCode::INTERNAL_SERVER_ERROR,
            &ErrorBody {
                error: "device_revoked".into(),
                error_description: "this device key is REVOKED".into(),
            }
        ));
    }

    #[derive(Clone)]
    struct MockDeviceReply {
        status: &'static str,
        body: String,
    }

    fn spawn_login_mock_server(
        device_replies: Vec<MockDeviceReply>,
    ) -> (
        String,
        std::sync::Arc<std::sync::Mutex<Vec<String>>>,
        std::thread::JoinHandle<()>,
    ) {
        spawn_login_mock_server_with_hooks(
            device_replies,
            (
                "200 OK",
                serde_json::json!({ "account_id": "acct-1" }).to_string(),
            ),
            None,
            None,
        )
    }

    fn spawn_login_mock_server_with_hooks(
        device_replies: Vec<MockDeviceReply>,
        me_reply: (&'static str, String),
        mut on_first_device: Option<Box<dyn FnOnce() + Send>>,
        mut on_me: Option<Box<dyn FnOnce() + Send>>,
    ) -> (
        String,
        std::sync::Arc<std::sync::Mutex<Vec<String>>>,
        std::thread::JoinHandle<()>,
    ) {
        use std::io::{Read as _, Write as _};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(false).expect("blocking listener");
        let port = listener.local_addr().unwrap().port();
        let base = format!("http://127.0.0.1:{port}");
        let seen_pubkeys = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let seen_clone = std::sync::Arc::clone(&seen_pubkeys);
        let account_b64 = URL_SAFE_NO_PAD.encode([0x11u8; 32]);
        let handle = std::thread::spawn(move || {
            let mut reply_iter = device_replies.into_iter();
            let mut done = false;
            listener.set_nonblocking(false).expect("blocking listener");
            while !done {
                let Ok((mut stream, _)) = listener.accept() else {
                    break;
                };
                let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
                let mut raw = Vec::new();
                let mut buf = [0u8; 4096];
                let mut header_end = None;
                let mut content_len = 0usize;
                while let Ok(n) = stream.read(&mut buf) {
                    if n == 0 {
                        break;
                    }
                    raw.extend_from_slice(&buf[..n]);
                    if header_end.is_none() {
                        if let Some(pos) = raw.windows(4).position(|w| w == b"\r\n\r\n") {
                            header_end = Some(pos + 4);
                            let headers = String::from_utf8_lossy(&raw[..pos]);
                            for line in headers.lines() {
                                if let Some((k, v)) = line.split_once(':') {
                                    if k.trim().eq_ignore_ascii_case("content-length") {
                                        content_len = v.trim().parse().unwrap_or(0);
                                    }
                                }
                            }
                        }
                    }
                    if let Some(end) = header_end {
                        if raw.len() >= end + content_len {
                            break;
                        }
                    }
                }
                let head_end = header_end.unwrap_or(raw.len());
                let head = String::from_utf8_lossy(&raw[..head_end]);
                let first_line = head.lines().next().unwrap_or("");
                let path = first_line.split_whitespace().nth(1).unwrap_or("");
                let body_bytes = &raw[head_end..raw.len().min(head_end + content_len)];

                let (status, resp_body) = match path {
                    "/v1/auth/device/start" => (
                        "200 OK",
                        serde_json::json!({
                            "device_code": "dc-1",
                            "user_code": "ABCD-EFGH",
                            "verification_uri": format!("http://127.0.0.1:{port}/verify"),
                            "verification_uri_complete": format!("http://127.0.0.1:{port}/verify?code=ABCD-EFGH"),
                            "expires_in": 60,
                            "interval": 0
                        })
                        .to_string(),
                    ),
                    "/v1/auth/device/poll" => (
                        "200 OK",
                        serde_json::json!({
                            "session_token": "sess-1",
                            "refresh_token": "ref-1",
                            "expires_in": 3600
                        })
                        .to_string(),
                    ),
                    "/v1/devices/challenge" => (
                        "200 OK",
                        serde_json::json!({
                            "challenge": "chal-1",
                            "account_id": account_b64,
                            "expires_in": 300
                        })
                        .to_string(),
                    ),
                    "/v1/devices" => {
                        if let Ok(v) = serde_json::from_slice::<serde_json::Value>(body_bytes) {
                            if let Some(pk) = v.get("public_key").and_then(|p| p.as_str()) {
                                seen_clone.lock().unwrap().push(pk.to_string());
                            }
                        }
                        if let Some(hook) = on_first_device.take() {
                            hook();
                        }
                        if let Some(next) = reply_iter.next() {
                            (next.status, next.body)
                        } else {
                            (
                                "500 Internal Server Error",
                                r#"{"error":"unexpected","error_description":"unexpected extra /v1/devices call"}"#.to_string(),
                            )
                        }
                    }
                    "/v1/me" => {
                        if let Some(hook) = on_me.take() {
                            hook();
                        }
                        done = true;
                        (me_reply.0, me_reply.1.clone())
                    }
                    "/__shutdown" => {
                        done = true;
                        ("200 OK", "{}".to_string())
                    }
                    _ => ("404 Not Found", "{}".to_string()),
                };

                let response = format!(
                    "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp_body}",
                    resp_body.len()
                );
                let _ = stream.write_all(response.as_bytes());
                let _ = stream.flush();
            }
        });
        (base, seen_pubkeys, handle)
    }

    fn shutdown_mock_server(base: &str, handle: std::thread::JoinHandle<()>) {
        let _ = http_client()
            .unwrap()
            .get(format!("{base}/__shutdown"))
            .send();
        let _ = handle.join();
    }

    fn seed_home_with_key_and_team(
        home: &Path,
    ) -> (
        cerulion_pairing::identity::IdentityLayout,
        [u8; 32],
        String,
        cerulion_pairing::identity::TeamDirName,
    ) {
        let layout = cerulion_pairing::identity::IdentityLayout::at(home);
        let (key, _) = layout.load_or_create_machine_key().unwrap();
        let old_seed = *key.seed();
        let old_fp = key.short_fingerprint();
        let team = cerulion_pairing::identity::TeamDirName::new("acme").unwrap();
        layout.set_active_team(&team).unwrap();
        std::fs::create_dir_all(layout.team_dir(&team)).unwrap();
        std::fs::write(layout.leaf_path(&team), b"old-leaf").unwrap();
        std::fs::write(layout.bundle_path(&team), b"old-bundle").unwrap();
        layout
            .raise_high_water(
                &team,
                &key,
                cerulion_pairing::identity::HighWater {
                    clock_unix_s: 123,
                    bundle_generation: 2,
                    status_seq: 4,
                },
            )
            .unwrap();
        (layout, old_seed, old_fp, team)
    }

    #[test]
    fn login_rotates_revoked_device_key_clears_team_state_retries_once_and_succeeds() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, old_fp, team) = seed_home_with_key_and_team(dir.path());
        let (base, seen_pubkeys, handle) = spawn_login_mock_server(vec![
            MockDeviceReply {
                status: "409 Conflict",
                body: serde_json::json!({
                    "error": "conflict",
                    "error_description": "this device key is REVOKED and cannot obtain a new device cert"
                })
                .to_string(),
            },
            MockDeviceReply {
                status: "200 OK",
                body: serde_json::json!({
                    "device_id": "dev-new",
                    "device_cert": "cert-new",
                    "intermediate": "inter-new",
                    "account_id": "acct-1"
                })
                .to_string(),
            },
        ]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        let state = result.expect("login must succeed after rotating revoked key");

        assert_eq!(state.account_id, "acct-1");
        let seen = seen_pubkeys.lock().unwrap().clone();
        assert_eq!(seen.len(), 2, "must attempt registration exactly twice");
        assert_ne!(seen[0], seen[1], "retry must present the rotated key");

        let new_seed = std::fs::read(layout.device_key_path()).unwrap();
        assert_ne!(new_seed.as_slice(), &old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            new_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(!layout.leaf_path(&team).exists());
        assert!(!layout.bundle_path(&team).exists());
        assert!(!layout.high_water_path(&team).exists());
        assert!(
            layout.team_dir(&team).join("high_water.lock").exists(),
            "high_water.lock must never be unlinked during rotation"
        );

        let new_key = layout.load_machine_key().unwrap().unwrap();
        let new_fp = new_key.short_fingerprint();
        let output = String::from_utf8(out).unwrap();
        assert!(
            output.contains(&old_fp)
                && output.contains(&new_fp)
                && output.contains("cleared local team credentials")
                && output.contains("re-registered"),
            "login output must report rotation details: {output}"
        );
    }

    #[test]
    fn login_rolls_back_revoked_key_rotation_on_retry_failure_and_retries_only_once() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let (base, seen_pubkeys, handle) = spawn_login_mock_server(vec![
            MockDeviceReply {
                status: "409 Conflict",
                body: serde_json::json!({
                    "error": "device_revoked",
                    "error_description": "device key revoked"
                })
                .to_string(),
            },
            MockDeviceReply {
                status: "503 Service Unavailable",
                body: serde_json::json!({
                    "error": "unavailable",
                    "error_description": "backend down during retry"
                })
                .to_string(),
            },
        ]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let err = waits
            .shorten_during(|| run_login(&mut out))
            .expect_err("retry failure must fail login");
        shutdown_mock_server(&base, handle);

        let msg = err.to_string();
        assert!(
            msg.contains("re-registering rotated device key failed")
                && msg.contains("restored the previous device key"),
            "error must name failed step and rollback: {msg}"
        );
        assert_eq!(
            seen_pubkeys.lock().unwrap().len(),
            2,
            "must retry only once"
        );
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(layout.leaf_path(&team).exists());
        assert!(layout.bundle_path(&team).exists());
        assert!(layout.high_water_path(&team).exists());
    }

    #[test]
    fn login_does_not_rotate_on_other_owner_409_conflict() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let (base, seen_pubkeys, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "409 Conflict",
            body: serde_json::json!({
                "error": "other_owner",
                "error_description": "this device key is registered to a different account"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let err = waits
            .shorten_during(|| run_login(&mut out))
            .expect_err("other_owner 409 must fail without rotating");
        shutdown_mock_server(&base, handle);

        assert!(
            err.to_string()
                .contains("this device key is registered to a different account"),
            "unexpected error: {err}"
        );
        assert_eq!(
            seen_pubkeys.lock().unwrap().len(),
            1,
            "must not retry on other_owner conflict"
        );
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert!(layout.leaf_path(&team).exists());
        assert!(layout.bundle_path(&team).exists());
        assert!(layout.high_water_path(&team).exists());
    }

    #[test]
    fn login_refuses_rotation_when_robot_registration_json_shares_machine_key() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let robot_state = dir.path().join("robot-state");
        std::fs::create_dir_all(&robot_state).unwrap();
        std::fs::write(
            robot_state.join("robot-registration.json"),
            serde_json::json!({
                "version": 1,
                "device_key_file": layout.device_key_path()
            })
            .to_string(),
        )
        .unwrap();

        let (base, seen_pubkeys, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "409 Conflict",
            body: serde_json::json!({
                "error": "conflict",
                "error_description": "this device key is REVOKED"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let err = waits
            .shorten_during(|| run_login(&mut out))
            .expect_err("robot-computer sharing machine key must refuse rotation");
        shutdown_mock_server(&base, handle);

        let msg = err.to_string();
        assert!(
            msg.contains("checking robot state")
                && msg.contains("new key alone will not restore robot access")
                && msg.contains("robot must be paired again"),
            "refusal message must name step and pairing requirement: {msg}"
        );
        assert_eq!(seen_pubkeys.lock().unwrap().len(), 1);
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(layout.leaf_path(&team).exists());
        assert!(layout.bundle_path(&team).exists());
        assert!(layout.high_water_path(&team).exists());
    }

    #[test]
    fn login_refuses_rotation_when_remoted_device_key_shares_machine_key() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let remoted_dir = dir.path().join("robot-state").join("remoted");
        std::fs::create_dir_all(&remoted_dir).unwrap();
        std::fs::write(remoted_dir.join("device_key"), old_seed).unwrap();

        let (base, seen_pubkeys, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "409 Conflict",
            body: serde_json::json!({
                "error": "conflict",
                "error_description": "this device key is REVOKED"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let err = waits
            .shorten_during(|| run_login(&mut out))
            .expect_err("robot-state/remoted/device_key sharing machine key must refuse rotation");
        shutdown_mock_server(&base, handle);

        let msg = err.to_string();
        assert!(
            msg.contains("checking robot state")
                && msg.contains("new key alone will not restore robot access")
                && msg.contains("robot must be paired again"),
            "refusal message must name step and pairing requirement: {msg}"
        );
        assert_eq!(seen_pubkeys.lock().unwrap().len(), 1);
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(layout.leaf_path(&team).exists());
        assert!(layout.bundle_path(&team).exists());
        assert!(layout.high_water_path(&team).exists());
    }

    #[test]
    fn login_refuses_rotation_when_cerulion_state_root_points_to_robot_elsewhere() {
        let _g = env_lock();
        let home_dir = tempfile::tempdir().unwrap();
        let state_dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(home_dir.path());
        std::fs::write(
            state_dir.path().join("robot-registration.json"),
            serde_json::json!({
                "version": 1,
                "robot_id": "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff",
                "owner_account": "acct-1",
                "device_key_file": layout.device_key_path(),
                "root_set_postcard": "root",
                "intermediate_postcard": "inter",
                "device_cert_postcard": "cert",
                "owner_grant_postcard": "grant"
            })
            .to_string(),
        )
        .unwrap();

        let (base, seen_pubkeys, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "409 Conflict",
            body: serde_json::json!({
                "error": "conflict",
                "error_description": "this device key is REVOKED"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", home_dir.path().to_str().unwrap());
        let _state = EnvGuard::set("CERULION_STATE_ROOT", state_dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let err = waits
            .shorten_during(|| run_login(&mut out))
            .expect_err("robot under CERULION_STATE_ROOT sharing key must refuse rotation");
        shutdown_mock_server(&base, handle);

        let msg = err.to_string();
        assert!(
            msg.contains("checking robot state") && msg.contains("robot must be paired again"),
            "unexpected error: {msg}"
        );
        assert_eq!(seen_pubkeys.lock().unwrap().len(), 1);
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert!(layout.leaf_path(&team).exists());
    }

    #[test]
    fn robot_guard_parses_full_registration_bundle_and_allows_unrelated_key() {
        let _g = env_lock();
        let home_dir = tempfile::tempdir().unwrap();
        let state_dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(home_dir.path());
        let other_key_path = state_dir.path().join("other_robot.key");
        let other_seed = [0xABu8; 32];
        assert_ne!(other_seed, old_seed);
        std::fs::write(&other_key_path, other_seed).unwrap();
        std::fs::write(
            state_dir.path().join("robot-registration.json"),
            serde_json::json!({
                "version": 1,
                "robot_id": "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff",
                "owner_account": "acct-1",
                "device_key_file": other_key_path,
                "root_set_postcard": "root",
                "intermediate_postcard": "inter",
                "device_cert_postcard": "cert",
                "owner_grant_postcard": "grant"
            })
            .to_string(),
        )
        .unwrap();

        let _state = EnvGuard::set("CERULION_STATE_ROOT", state_dir.path().to_str().unwrap());
        ensure_not_shared_with_robot(&layout, &old_seed)
            .expect("full RegistrationBundle pointing at a different key must allow rotation");
    }

    #[test]
    fn robot_guard_accepts_registration_between_64k_and_256k_and_refuses_above_limit() {
        let _g = env_lock();
        let home_dir = tempfile::tempdir().unwrap();
        let state_dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(home_dir.path());
        let other_key_path = state_dir.path().join("other_robot.key");
        let other_seed = [0xCDu8; 32];
        assert_ne!(other_seed, old_seed);
        std::fs::write(&other_key_path, other_seed).unwrap();

        let reg_path = state_dir.path().join("robot-registration.json");
        let _state = EnvGuard::set("CERULION_STATE_ROOT", state_dir.path().to_str().unwrap());

        // Valid registration > 64 KiB and <= MAX_ROBOT_REGISTRATION_BYTES (256 KiB)
        // with an unrelated device key must not refuse rotation.
        let large_bundle = serde_json::json!({
            "version": 1,
            "robot_id": "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff",
            "owner_account": "acct-1",
            "device_key_file": other_key_path,
            "root_set_postcard": "a".repeat(80 * 1024),
            "intermediate_postcard": "inter",
            "device_cert_postcard": "cert",
            "owner_grant_postcard": "grant"
        })
        .to_string();
        assert!(large_bundle.len() > 64 * 1024);
        assert!(large_bundle.len() <= 256 * 1024);
        std::fs::write(&reg_path, &large_bundle).unwrap();
        ensure_not_shared_with_robot(&layout, &old_seed).expect(
            "valid robot registration over 64 KiB within 256 KiB limit must allow rotation",
        );

        // Registration over MAX_ROBOT_REGISTRATION_BYTES (256 KiB) is still refused.
        let oversized = serde_json::json!({
            "device_key_file": other_key_path,
            "root_set_postcard": "a".repeat(256 * 1024 + 1)
        })
        .to_string();
        assert!(oversized.len() > 256 * 1024);
        std::fs::write(&reg_path, &oversized).unwrap();
        let err = ensure_not_shared_with_robot(&layout, &old_seed)
            .expect_err("robot registration exceeding 256 KiB limit must still be refused");
        assert!(
            err.to_string().contains("byte limit"),
            "unexpected oversized robot registration error: {err}"
        );
    }

    #[test]
    fn commit_refuses_peer_partial_prepared_rotation_and_keeps_backup_and_team_creds() {
        let dir = tempfile::tempdir().unwrap();
        let (layout, _k0_seed, _k0_fp, team) = seed_home_with_key_and_team(dir.path());
        // Login A rotates K0 -> K1 and pauses before committing.
        let rotation_a = MachineKeyRotation::begin(&layout).unwrap();
        let k1_seed = *rotation_a.new_key().seed();
        // Login B commits rotation A, then new team creds are issued for K1.
        rotation_a_commit_by_peer(&layout);
        std::fs::write(layout.leaf_path(&team), b"k1-leaf").unwrap();
        std::fs::write(layout.bundle_path(&team), b"k1-bundle").unwrap();
        // Login C starts rotating K1 -> K2 and fails after writing device.key
        // and before writing desk.key, leaving prepared + backup K1 + split keys.
        let k2_seed = [0x91u8; 32];
        assert_ne!(k2_seed, k1_seed);
        write_private_atomic(&rotation_backup_path(&layout), &k1_seed, "peer backup").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_PREPARED,
            "peer prepared",
        )
        .unwrap();
        write_private_atomic(&layout.device_key_path(), &k2_seed, "peer split device.key").unwrap();

        let err = rotation_a
            .commit()
            .expect_err("commit must refuse a peer's partial prepared journal");
        assert!(
            err.to_string().contains("prepared phase"),
            "unexpected commit refusal: {err}"
        );
        assert_eq!(
            std::fs::read(rotation_state_path(&layout)).unwrap(),
            ROTATION_PHASE_PREPARED,
            "commit refusal must keep the peer's prepared journal intact"
        );
        assert_eq!(
            std::fs::read(rotation_backup_path(&layout)).unwrap(),
            k1_seed,
            "commit refusal must keep the peer's backup key intact"
        );
        assert_eq!(
            std::fs::read(layout.leaf_path(&team)).unwrap(),
            b"k1-leaf",
            "commit refusal must not delete team credentials"
        );
        assert_eq!(
            std::fs::read(layout.bundle_path(&team)).unwrap(),
            b"k1-bundle"
        );

        // Locked repair restores both key names cleanly back to K1.
        repair_pending_rotation_locked(&layout).unwrap();
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), k1_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            k1_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
    }

    #[test]
    fn login_refuses_to_publish_when_peer_fails_mid_begin_between_key_writes() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, _k0_seed, _k0_fp, team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        let cert_path = dir.path().join("device.cert");
        let k2_seed = [0x92u8; 32];

        // Login A rotates K0 -> K1 and registers K1. While Login A is calling
        // /v1/me (outside the store lock), Login B commits rotation A and then
        // Login C crashes mid-begin (K1 -> K2) between device.key and desk.key.
        let layout_for_me = layout.clone();
        let team_for_me = team.clone();
        let (base, seen_pubkeys, handle) = spawn_login_mock_server_with_hooks(
            vec![
                MockDeviceReply {
                    status: "409 Conflict",
                    body: serde_json::json!({
                        "error": "device_revoked",
                        "error_description": "device key revoked"
                    })
                    .to_string(),
                },
                MockDeviceReply {
                    status: "200 OK",
                    body: serde_json::json!({
                        "device_id": "dev-k1",
                        "device_cert": "cert-k1",
                        "intermediate": "inter-k1",
                        "account_id": "acct-1"
                    })
                    .to_string(),
                },
            ],
            (
                "200 OK",
                serde_json::json!({ "account_id": "acct-1" }).to_string(),
            ),
            None,
            Some(Box::new(move || {
                let k1_seed = std::fs::read(layout_for_me.device_key_path()).unwrap();
                rotation_a_commit_by_peer(&layout_for_me);
                std::fs::write(layout_for_me.leaf_path(&team_for_me), b"k1-leaf").unwrap();
                write_private_atomic(
                    &rotation_backup_path(&layout_for_me),
                    &k1_seed,
                    "peer backup k1",
                )
                .unwrap();
                write_private_atomic(
                    &rotation_state_path(&layout_for_me),
                    ROTATION_PHASE_PREPARED,
                    "peer prepared",
                )
                .unwrap();
                write_private_atomic(
                    &layout_for_me.device_key_path(),
                    &k2_seed,
                    "peer split device.key",
                )
                .unwrap();
            })),
        );
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);

        let err = result.expect_err(
            "login must refuse to publish against the backup key of a peer's partial prepared rotation",
        );
        assert!(
            err.to_string().contains("prepared"),
            "unexpected error: {err}"
        );
        assert_eq!(seen_pubkeys.lock().unwrap().len(), 2);
        assert!(!auth_path.exists(), "auth.json must not be published");
        assert!(!cert_path.exists(), "device.cert must not be published");
        assert!(
            !rotation_publishing_path(&layout).exists(),
            "publishing marker must not be created over a peer's prepared journal"
        );
        assert_eq!(
            std::fs::read(rotation_state_path(&layout)).unwrap(),
            ROTATION_PHASE_PREPARED,
            "peer's prepared journal must be left intact"
        );
        let backup_k1 = std::fs::read(rotation_backup_path(&layout)).unwrap();
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            backup_k1
        );
        assert_eq!(
            std::fs::read(layout.device_key_path()).unwrap(),
            k2_seed,
            "split device.key must remain guarded by the prepared journal until repair"
        );
        assert_eq!(
            std::fs::read(layout.leaf_path(&team)).unwrap(),
            b"k1-leaf",
            "team credentials must not be cleared"
        );

        // Next locked repair recovers both key names back to K1.
        repair_pending_rotation_locked(&layout).unwrap();
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), backup_k1);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            backup_k1
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
    }

    #[test]
    fn login_finishes_pending_replaced_rotation_after_crash_and_clears_team_state() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let new_seed = [0x77u8; 32];
        assert_ne!(new_seed, old_seed);
        // Reconstruct on-disk state after a crash in the `replaced` phase.
        write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();
        write_private_atomic(&layout.device_key_path(), &new_seed, "test new key").unwrap();
        write_private_atomic(&layout.legacy_desk_key_path(), &new_seed, "test new desk").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_REPLACED,
            "test replaced marker",
        )
        .unwrap();

        let (base, seen_pubkeys, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "200 OK",
            body: serde_json::json!({
                "device_id": "dev-new",
                "device_cert": "cert-new",
                "intermediate": "inter-new",
                "account_id": "acct-1"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        let state =
            result.expect("login after replaced crash must register new key and finish commit");

        assert_eq!(state.account_id, "acct-1");
        assert_eq!(seen_pubkeys.lock().unwrap().len(), 1);
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), new_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            new_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(!layout.leaf_path(&team).exists());
        assert!(!layout.bundle_path(&team).exists());
        assert!(!layout.high_water_path(&team).exists());
        assert!(layout.team_dir(&team).join("high_water.lock").exists());
    }

    /// Test hook between the durable auth.json write and the rotation commit,
    /// so a test can run another login's failed rollback exactly there.
    #[cfg(test)]
    pub(super) mod publish_commit_barrier {
        use std::path::{Path, PathBuf};
        use std::sync::Mutex;

        struct Armed {
            auth_path: PathBuf,
            action: Box<dyn FnOnce() + Send>,
        }

        static ARMED: Mutex<Option<Armed>> = Mutex::new(None);

        pub(in crate::login_cmd) fn pause_if_armed(auth_path: &Path) {
            let armed = {
                let mut slot = ARMED.lock().unwrap();
                match slot.as_ref() {
                    Some(a) if a.auth_path == auth_path => slot.take(),
                    _ => None,
                }
            };
            if let Some(armed) = armed {
                (armed.action)();
            }
        }

        pub(super) fn arm(auth_path: &Path, action: Box<dyn FnOnce() + Send>) {
            *ARMED.lock().unwrap() = Some(Armed {
                auth_path: auth_path.to_path_buf(),
                action,
            });
        }
    }

    #[test]
    fn failed_login_rollback_between_peer_publish_and_commit_keeps_peer_key() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        // Login A rotated the revoked key and registered the new key, then
        // released the store lock before its own later steps.
        let rotation_a = MachineKeyRotation::begin(&layout).unwrap();
        let new_seed = *rotation_a.new_key().seed();
        assert_ne!(new_seed, old_seed);
        let auth_path = dir.path().join("auth.json");

        let (base, _seen, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "200 OK",
            body: serde_json::json!({
                "device_id": "dev-new",
                "device_cert": "cert-new",
                "intermediate": "inter-new",
                "account_id": "acct-1"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        // Login B loads the rotated key and registers it. Right after B writes
        // auth.json and before B commits the pending rotation, login A fails
        // (for example its /v1/me request) and rolls back. This is the state
        // left when B stops between those two steps and releases the lock.
        let fired = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fired_hook = std::sync::Arc::clone(&fired);
        let observed = std::sync::Arc::new(std::sync::Mutex::new(None));
        let observed_hook = std::sync::Arc::clone(&observed);
        let layout_hook = layout.clone();
        let auth_hook = auth_path.clone();
        publish_commit_barrier::arm(
            &auth_path,
            Box::new(move || {
                assert!(auth_hook.exists(), "login B must have published auth.json");
                let err = rollback_pending_rotation_on_error(
                    Some(&auth_hook),
                    PendingLoginRotation::Rotated(rotation_a),
                    CliError::Login("login A failed after registering".into()),
                );
                assert!(err.to_string().contains("login A failed"));
                *observed_hook.lock().unwrap() = Some((
                    std::fs::read(layout_hook.device_key_path()).unwrap(),
                    std::fs::read(layout_hook.legacy_desk_key_path()).unwrap(),
                ));
                fired_hook.store(true, std::sync::atomic::Ordering::SeqCst);
            }),
        );

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        result.expect("login B must succeed");
        assert!(
            fired.load(std::sync::atomic::Ordering::SeqCst),
            "the publish/commit hook must have run"
        );
        let (key_after_a, legacy_after_a) = observed.lock().unwrap().clone().unwrap();

        assert_eq!(
            key_after_a, new_seed,
            "login A's failed rollback must not restore the revoked key under login B's published login"
        );
        assert_eq!(legacy_after_a, new_seed);
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), new_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            new_seed
        );
    }

    #[test]
    fn peer_rollback_between_own_rotation_publish_and_commit_keeps_new_key() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");

        // Login A finds its key revoked, rotates it, and registers the new key.
        let (base, seen, handle) = spawn_login_mock_server(vec![
            MockDeviceReply {
                status: "409 Conflict",
                body: serde_json::json!({
                    "error": "device_revoked",
                    "error_description": "device key revoked"
                })
                .to_string(),
            },
            MockDeviceReply {
                status: "200 OK",
                body: serde_json::json!({
                    "device_id": "dev-new",
                    "device_cert": "cert-new",
                    "intermediate": "inter-new",
                    "account_id": "acct-1"
                })
                .to_string(),
            },
        ]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        // Right after login A writes auth.json and before A commits its own
        // rotation, a peer login's failed rollback runs. This is the state left
        // when A stops between those two steps, or its commit fails before
        // recording the registered phase, and releases the lock.
        let fired = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fired_hook = std::sync::Arc::clone(&fired);
        let observed = std::sync::Arc::new(std::sync::Mutex::new(None));
        let observed_hook = std::sync::Arc::clone(&observed);
        let layout_hook = layout.clone();
        let auth_hook = auth_path.clone();
        publish_commit_barrier::arm(
            &auth_path,
            Box::new(move || {
                assert!(auth_hook.exists(), "login A must have published auth.json");
                let rotation_peer = MachineKeyRotation {
                    layout: layout_hook.clone(),
                    old_key: cerulion_pairing::identity::read_key_file(&rotation_backup_path(
                        &layout_hook,
                    ))
                    .unwrap(),
                    new_key: cerulion_pairing::identity::read_key_file(
                        &layout_hook.device_key_path(),
                    )
                    .unwrap(),
                };
                let err = rollback_pending_rotation_on_error(
                    Some(&auth_hook),
                    PendingLoginRotation::Rotated(rotation_peer),
                    CliError::Login("peer login failed after registering".into()),
                );
                assert!(err.to_string().contains("peer login failed"));
                *observed_hook.lock().unwrap() = Some((
                    std::fs::read(layout_hook.device_key_path()).unwrap(),
                    std::fs::read(layout_hook.legacy_desk_key_path()).unwrap(),
                ));
                fired_hook.store(true, std::sync::atomic::Ordering::SeqCst);
            }),
        );

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        result.expect("login A must succeed");
        assert_eq!(
            seen.lock().unwrap().len(),
            2,
            "login A must rotate and retry"
        );
        assert!(
            fired.load(std::sync::atomic::Ordering::SeqCst),
            "the publish/commit hook must have run"
        );
        let (key_after_peer, legacy_after_peer) = observed.lock().unwrap().clone().unwrap();
        assert_ne!(
            key_after_peer, old_seed,
            "a peer rollback must not restore the revoked key under login A's published login"
        );
        assert_ne!(legacy_after_peer, old_seed);
        let final_key = std::fs::read(layout.device_key_path()).unwrap();
        assert_ne!(final_key, old_seed);
        assert_eq!(key_after_peer, final_key);
        assert_eq!(legacy_after_peer, final_key);
    }

    #[test]
    fn failed_auth_write_after_own_rotation_rolls_back_and_keeps_team_state() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        let prior_state = AuthState {
            account_id: "acct-prior".to_string(),
            session_token: "prior-sess".to_string(),
            refresh_token: "prior-ref".to_string(),
            expires_at_ns: 99999,
            logged_in_ever: true,
            role: None,
        };
        auth::write_to(&auth_path, &prior_state).unwrap();
        std::fs::write(dir.path().join("device.cert"), "prior-cert").unwrap();
        // The auth.json staging file name is a directory, so staging the
        // auth.json write fails after the rotation registered its new key.
        let blocker = dir
            .path()
            .join(format!(".auth.json.{}.tmp", std::process::id()));
        std::fs::create_dir(&blocker).unwrap();

        let (base, seen, handle) = spawn_login_mock_server(vec![
            MockDeviceReply {
                status: "409 Conflict",
                body: serde_json::json!({
                    "error": "device_revoked",
                    "error_description": "device key revoked"
                })
                .to_string(),
            },
            MockDeviceReply {
                status: "200 OK",
                body: serde_json::json!({
                    "device_id": "dev-new",
                    "device_cert": "cert-new",
                    "intermediate": "inter-new",
                    "account_id": "acct-1"
                })
                .to_string(),
            },
        ]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        let err = result.expect_err("a failed auth.json write must fail login");
        assert!(
            err.to_string().contains("could not write"),
            "unexpected error: {err}"
        );
        assert_eq!(seen.lock().unwrap().len(), 2, "login must rotate and retry");
        assert_eq!(auth::load_from(&auth_path).state(), Some(&prior_state));
        assert_eq!(
            std::fs::read(layout.device_key_path()).unwrap(),
            old_seed,
            "a login that never published must roll its own rotation back"
        );
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert_eq!(
            std::fs::read_to_string(dir.path().join("device.cert")).unwrap(),
            "prior-cert"
        );

        std::fs::remove_dir(&blocker).unwrap();
        repair_pending_rotation_locked(&layout).unwrap();
        assert!(
            layout.leaf_path(&team).exists()
                && layout.bundle_path(&team).exists()
                && layout.high_water_path(&team).exists(),
            "repair after a login that never published must keep team credentials"
        );
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
    }

    fn block_pre_publish_marker(layout: &cerulion_pairing::identity::IdentityLayout) {
        std::fs::create_dir(rotation_publishing_path(layout)).unwrap();
    }

    fn unblock_pre_publish_marker(layout: &cerulion_pairing::identity::IdentityLayout) {
        let _ = std::fs::remove_dir(rotation_publishing_path(layout));
    }

    #[test]
    fn failed_marker_write_before_publish_puts_cleared_device_cert_back() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        let prior_state = AuthState {
            account_id: "acct-prior".to_string(),
            session_token: "prior-sess".to_string(),
            refresh_token: "prior-ref".to_string(),
            expires_at_ns: 99999,
            logged_in_ever: true,
            role: None,
        };
        auth::write_to(&auth_path, &prior_state).unwrap();
        std::fs::write(dir.path().join("device.cert"), "prior-cert").unwrap();
        // A rotation another login left in the `replaced` phase.
        let new_seed = [0x77u8; 32];
        write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();
        write_private_atomic(&layout.device_key_path(), &new_seed, "test new key").unwrap();
        write_private_atomic(&layout.legacy_desk_key_path(), &new_seed, "test new desk").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_REPLACED,
            "test replaced marker",
        )
        .unwrap();
        // Make the pre-publish marker write fail after the stale device cert
        // was moved aside.
        block_pre_publish_marker(&layout);

        let (base, seen, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "200 OK",
            body: serde_json::json!({
                "device_id": "dev-new",
                "device_cert": "cert-new",
                "intermediate": "inter-new",
                "account_id": "acct-1"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        unblock_pre_publish_marker(&layout);
        result.expect_err("a failed pre-publish marker write must fail login");
        assert_eq!(seen.lock().unwrap().len(), 1);
        assert_eq!(auth::load_from(&auth_path).state(), Some(&prior_state));
        assert_eq!(
            std::fs::read_to_string(dir.path().join("device.cert"))
                .ok()
                .as_deref(),
            Some("prior-cert"),
            "a failed pre-publish marker write must put the cleared device cert back"
        );
    }

    #[test]
    fn failed_auth_write_while_finishing_pending_rotation_keeps_team_state_for_repair() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        let prior_state = AuthState {
            account_id: "acct-prior".to_string(),
            session_token: "prior-sess".to_string(),
            refresh_token: "prior-ref".to_string(),
            expires_at_ns: 99999,
            logged_in_ever: true,
            role: None,
        };
        auth::write_to(&auth_path, &prior_state).unwrap();
        let new_seed = [0x77u8; 32];
        write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();
        write_private_atomic(&layout.device_key_path(), &new_seed, "test new key").unwrap();
        write_private_atomic(&layout.legacy_desk_key_path(), &new_seed, "test new desk").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_REPLACED,
            "test replaced marker",
        )
        .unwrap();
        let blocker = dir
            .path()
            .join(format!(".auth.json.{}.tmp", std::process::id()));
        std::fs::create_dir(&blocker).unwrap();

        let (base, _seen, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "200 OK",
            body: serde_json::json!({
                "device_id": "dev-new",
                "device_cert": "cert-new",
                "intermediate": "inter-new",
                "account_id": "acct-1"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        result.expect_err("a failed auth.json write must fail login");
        assert_eq!(auth::load_from(&auth_path).state(), Some(&prior_state));

        std::fs::remove_dir(&blocker).unwrap();
        repair_pending_rotation_locked(&layout).unwrap();
        assert!(
            layout.leaf_path(&team).exists()
                && layout.bundle_path(&team).exists()
                && layout.high_water_path(&team).exists(),
            "repair after a login that never published must keep team credentials"
        );
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), new_seed);
    }

    #[test]
    fn failed_auth_write_keeps_publishing_marker_left_by_peer_publish() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        // Login B published auth.json for the rotated key and stopped before
        // its commit: journal `replaced`, publishing marker present.
        let new_seed = [0x77u8; 32];
        write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();
        write_private_atomic(&layout.device_key_path(), &new_seed, "test new key").unwrap();
        write_private_atomic(&layout.legacy_desk_key_path(), &new_seed, "test new desk").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_REPLACED,
            "test replaced marker",
        )
        .unwrap();
        write_private_atomic(
            &rotation_publishing_path(&layout),
            b"publishing\n",
            "test publishing marker",
        )
        .unwrap();
        let blocker = dir
            .path()
            .join(format!(".auth.json.{}.tmp", std::process::id()));
        std::fs::create_dir(&blocker).unwrap();

        let (base, _seen, handle) = spawn_login_mock_server(vec![MockDeviceReply {
            status: "200 OK",
            body: serde_json::json!({
                "device_id": "dev-new",
                "device_cert": "cert-new",
                "intermediate": "inter-new",
                "account_id": "acct-1"
            })
            .to_string(),
        }]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        result.expect_err("a failed auth.json write must fail login");
        std::fs::remove_dir(&blocker).unwrap();
        assert!(
            rotation_publishing_path(&layout).exists(),
            "a failed login must keep the publishing marker left by a peer that published"
        );

        // The login that started the rotation fails later and rolls back.
        let rotation_a = MachineKeyRotation {
            layout: layout.clone(),
            old_key: cerulion_pairing::identity::read_key_file(&rotation_backup_path(&layout))
                .unwrap(),
            new_key: cerulion_pairing::identity::read_key_file(&layout.device_key_path()).unwrap(),
        };
        let err = rollback_pending_rotation_on_error(
            Some(&auth_path),
            PendingLoginRotation::Rotated(rotation_a),
            CliError::Login("peer login failed after registering".into()),
        );
        assert!(err.to_string().contains("peer login failed"));
        assert_eq!(
            std::fs::read(layout.device_key_path()).unwrap(),
            new_seed,
            "a rollback must not restore the revoked key under the peer's published login"
        );
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            new_seed
        );
    }

    #[cfg(unix)]
    #[test]
    fn repair_and_robot_guard_reject_fifo_files_without_blocking() {
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let state_path = rotation_state_path(&layout);
        let c_state = std::ffi::CString::new(state_path.to_str().unwrap()).unwrap();
        assert_eq!(unsafe { libc::mkfifo(c_state.as_ptr(), 0o600) }, 0);

        let err = repair_pending_rotation_locked(&layout)
            .expect_err("repair must reject a FIFO rotation state without blocking");
        assert!(
            err.to_string().contains("regular file"),
            "unexpected repair FIFO error: {err}"
        );
        std::fs::remove_file(&state_path).unwrap();

        let state_root = tempfile::tempdir().unwrap();
        let reg_path = state_root.path().join("robot-registration.json");
        let c_reg = std::ffi::CString::new(reg_path.to_str().unwrap()).unwrap();
        assert_eq!(unsafe { libc::mkfifo(c_reg.as_ptr(), 0o600) }, 0);
        let _g = env_lock();
        let _root = EnvGuard::set("CERULION_STATE_ROOT", state_root.path().to_str().unwrap());
        let err = ensure_not_shared_with_robot(&layout, &old_seed)
            .expect_err("robot guard must reject a FIFO robot-registration.json without blocking");
        assert!(
            err.to_string().contains("regular file"),
            "unexpected robot guard FIFO error: {err}"
        );
    }

    #[test]
    fn r7_delayed_commit_keeps_team_credentials_after_peer_committed() {
        let dir = tempfile::tempdir().unwrap();
        let (layout, _old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        // Login A rotated the key and registered it, then paused.
        let rotation_a = MachineKeyRotation::begin(&layout).unwrap();
        // Login B finishes the same rotation and commits it.
        rotation_a_commit_by_peer(&layout);
        assert!(!rotation_state_path(&layout).exists());
        // The user joins a team with the new key.
        std::fs::write(layout.leaf_path(&team), b"new-leaf").unwrap();
        std::fs::write(layout.bundle_path(&team), b"new-bundle").unwrap();
        // Login A resumes and commits.
        rotation_a.commit().unwrap();
        assert_eq!(
            std::fs::read(layout.leaf_path(&team)).ok().as_deref(),
            Some(&b"new-leaf"[..]),
            "a delayed commit must not delete team credentials issued after the rotation committed"
        );
        assert!(!rotation_state_path(&layout).exists());
    }

    #[test]
    fn r12_finish_rejects_unknown_rotation_phase_and_keeps_files() {
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let new_seed = [0x43u8; 32];
        write_private_atomic(&layout.device_key_path(), &new_seed, "test key").unwrap();
        write_private_atomic(&layout.legacy_desk_key_path(), &new_seed, "test key").unwrap();
        write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();
        for phase in [&b""[..], &b"bogus\n"[..]] {
            std::fs::write(rotation_state_path(&layout), phase).unwrap();
            let err = finish_pending_replaced_rotation(&layout)
                .expect_err("an unknown rotation phase must be rejected");
            assert!(
                err.to_string().contains("unrecognized rotation phase"),
                "unexpected error: {err}"
            );
            assert!(
                rotation_state_path(&layout).exists(),
                "journal must be kept"
            );
            assert!(
                rotation_backup_path(&layout).exists(),
                "backup must be kept"
            );
        }
    }

    fn rotation_a_commit_by_peer(layout: &cerulion_pairing::identity::IdentityLayout) {
        for p in [rotation_backup_path(layout), rotation_state_path(layout)] {
            let _ = std::fs::remove_file(p);
        }
    }

    #[cfg(unix)]
    #[test]
    fn r5_robot_guard_rejects_fifo_robot_key_files_without_blocking() {
        // Runs `f` on a helper thread, which a blocking FIFO read needs, and
        // always joins it before returning. If `f` has not finished within
        // 10 s, the FIFO is opened read-write so a blocked open or read
        // returns, the worker is joined, and the test fails.
        fn within<T: Send + 'static>(fifo: &Path, f: impl FnOnce() -> T + Send + 'static) -> T {
            let (tx, rx) = std::sync::mpsc::channel();
            let worker = std::thread::spawn(move || {
                let _ = tx.send(f());
            });
            let outcome = rx.recv_timeout(std::time::Duration::from_secs(10));
            if outcome.is_err() {
                let c = std::ffi::CString::new(fifo.to_str().unwrap()).unwrap();
                let fd = unsafe { libc::open(c.as_ptr(), libc::O_RDWR | libc::O_NONBLOCK) };
                if fd >= 0 {
                    unsafe { libc::close(fd) };
                }
            }
            worker.join().expect("robot guard worker panicked");
            outcome.expect("robot guard did not return within 10 s: it blocked on a robot key file")
        }
        fn mkfifo(path: &Path) {
            let c = std::ffi::CString::new(path.to_str().unwrap()).unwrap();
            assert_eq!(unsafe { libc::mkfifo(c.as_ptr(), 0o600) }, 0);
        }

        // remoted/device_key is a FIFO.
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let state_root = tempfile::tempdir().unwrap();
        let remoted = state_root.path().join("remoted");
        std::fs::create_dir_all(&remoted).unwrap();
        mkfifo(&remoted.join("device_key"));
        let root = state_root.path().to_path_buf();
        let layout2 = layout.clone();
        let _g = env_lock();
        let _root = EnvGuard::set("CERULION_STATE_ROOT", root.to_str().unwrap());
        let err = within(&remoted.join("device_key"), move || {
            ensure_not_shared_with_robot(&layout2, &old_seed).map_err(|e| e.to_string())
        })
        .expect_err("a FIFO remoted/device_key must be refused");
        assert!(err.contains("regular file"), "unexpected error: {err}");

        // The key named by robot-registration.json is a FIFO.
        let state_root = tempfile::tempdir().unwrap();
        let robot_key = state_root.path().join("robot.key");
        mkfifo(&robot_key);
        std::fs::write(
            state_root.path().join("robot-registration.json"),
            serde_json::json!({ "device_key_file": "robot.key" }).to_string(),
        )
        .unwrap();
        let root = state_root.path().to_path_buf();
        let layout3 = layout.clone();
        let _root = EnvGuard::set("CERULION_STATE_ROOT", root.to_str().unwrap());
        let err = within(&robot_key, move || {
            ensure_not_shared_with_robot(&layout3, &old_seed).map_err(|e| e.to_string())
        })
        .expect_err("a FIFO robot key named by robot-registration.json must be refused");
        assert!(err.contains("regular file"), "unexpected error: {err}");
    }

    #[test]
    fn repair_removes_publishing_marker_left_without_rotation_files() {
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        // A publishing marker left behind with no backup or journal (for
        // example from an older build or manual cleanup).
        write_private_atomic(
            &rotation_publishing_path(&layout),
            b"publishing\n",
            "test publishing marker",
        )
        .unwrap();
        repair_pending_rotation_locked(&layout).unwrap();
        assert!(
            !rotation_publishing_path(&layout).exists(),
            "repair must remove a publishing marker whose rotation files are gone"
        );
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);

        // A later rotation that fails must still be able to roll back.
        let rotation = MachineKeyRotation::begin(&layout).unwrap();
        let new_seed = *rotation.new_key().seed();
        assert_ne!(new_seed, old_seed);
        rotation.rollback().unwrap();
        assert_eq!(
            std::fs::read(layout.device_key_path()).unwrap(),
            old_seed,
            "a leftover publishing marker must not stop a later rotation's rollback"
        );
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
    }

    #[test]
    fn machine_key_rotation_commit_rollback_and_missing_key_behaviour() {
        let dir = tempfile::tempdir().unwrap();
        let layout = cerulion_pairing::identity::IdentityLayout::at(dir.path());
        let missing = MachineKeyRotation::begin(&layout)
            .err()
            .expect("rotation without an existing key must fail");
        assert!(
            missing
                .to_string()
                .contains("reading existing machine key before rotation"),
            "unexpected error: {missing}"
        );

        let (old_key, _) = layout.load_or_create_machine_key().unwrap();
        let old_seed = *old_key.seed();
        let acme = cerulion_pairing::identity::TeamDirName::new("acme").unwrap();
        std::fs::create_dir_all(layout.team_dir(&acme)).unwrap();
        std::fs::write(layout.leaf_path(&acme), b"leaf").unwrap();
        std::fs::write(layout.bundle_path(&acme), b"bundle").unwrap();
        layout
            .raise_high_water(
                &acme,
                &old_key,
                cerulion_pairing::identity::HighWater {
                    clock_unix_s: 10,
                    bundle_generation: 1,
                    status_seq: 2,
                },
            )
            .unwrap();

        let rot1 = MachineKeyRotation::begin(&layout).unwrap();
        assert!(rotation_backup_path(&layout).exists());
        assert_eq!(
            std::fs::read(rotation_state_path(&layout)).unwrap(),
            ROTATION_PHASE_REPLACED
        );
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = |p: &Path| std::fs::metadata(p).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode(&rotation_backup_path(&layout)), 0o600);
            assert_eq!(mode(&rotation_state_path(&layout)), 0o600);
            assert_eq!(mode(&layout.device_key_path()), 0o600);
            assert_eq!(mode(&layout.legacy_desk_key_path()), 0o600);
        }
        rot1.rollback().unwrap();
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(layout.leaf_path(&acme).exists());

        let rot2 = MachineKeyRotation::begin(&layout).unwrap();
        let new_seed = *rot2.new_key().seed();
        assert_ne!(new_seed, old_seed);
        rot2.commit().unwrap();
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), new_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            new_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(!layout.leaf_path(&acme).exists());
        assert!(!layout.bundle_path(&acme).exists());
        assert!(!layout.high_water_path(&acme).exists());
        assert!(layout.team_dir(&acme).join("high_water.lock").exists());
    }

    #[test]
    fn lockless_readers_never_mutate_pending_rotation_and_locked_repair_finishes_each_phase() {
        fn snapshot_tree(root: &Path) -> std::collections::BTreeMap<PathBuf, Vec<u8>> {
            fn walk(
                root: &Path,
                dir: &Path,
                out: &mut std::collections::BTreeMap<PathBuf, Vec<u8>>,
            ) {
                for entry in std::fs::read_dir(dir).unwrap() {
                    let entry = entry.unwrap();
                    let path = entry.path();
                    let ft = entry.file_type().unwrap();
                    if ft.is_dir() {
                        walk(root, &path, out);
                    } else {
                        let rel = path.strip_prefix(root).unwrap().to_path_buf();
                        out.insert(rel, std::fs::read(&path).unwrap());
                    }
                }
            }
            let mut out = std::collections::BTreeMap::new();
            walk(root, root, &mut out);
            out
        }

        #[derive(Clone, Copy)]
        enum PhaseCase {
            PreparedBeforeDeviceKeyWrite,
            PreparedAfterDeviceKeyWriteSplit,
            PreparedAfterBothWrites,
            Replaced,
            Registered,
            MidTeamStateClearing,
        }

        let cases = [
            PhaseCase::PreparedBeforeDeviceKeyWrite,
            PhaseCase::PreparedAfterDeviceKeyWriteSplit,
            PhaseCase::PreparedAfterBothWrites,
            PhaseCase::Replaced,
            PhaseCase::Registered,
            PhaseCase::MidTeamStateClearing,
        ];

        for case in cases {
            let dir = tempfile::tempdir().unwrap();
            let (layout, old_seed, _old_fp, acme) = seed_home_with_key_and_team(dir.path());
            let beta = cerulion_pairing::identity::TeamDirName::new("beta").unwrap();
            let old_key = cerulion_pairing::identity::MachineKey::from_seed(old_seed);
            std::fs::create_dir_all(layout.team_dir(&beta)).unwrap();
            std::fs::write(layout.leaf_path(&beta), b"leaf-beta").unwrap();
            std::fs::write(layout.bundle_path(&beta), b"bundle-beta").unwrap();
            layout
                .raise_high_water(
                    &beta,
                    &old_key,
                    cerulion_pairing::identity::HighWater {
                        clock_unix_s: 20,
                        bundle_generation: 2,
                        status_seq: 4,
                    },
                )
                .unwrap();

            let new_seed = [0x88u8; 32];
            assert_ne!(new_seed, old_seed);
            write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();

            match case {
                PhaseCase::PreparedBeforeDeviceKeyWrite => {
                    write_private_atomic(
                        &rotation_state_path(&layout),
                        ROTATION_PHASE_PREPARED,
                        "test prepared",
                    )
                    .unwrap();
                }
                PhaseCase::PreparedAfterDeviceKeyWriteSplit => {
                    write_private_atomic(
                        &rotation_state_path(&layout),
                        ROTATION_PHASE_PREPARED,
                        "test prepared",
                    )
                    .unwrap();
                    write_private_atomic(&layout.device_key_path(), &new_seed, "test new device")
                        .unwrap();
                }
                PhaseCase::PreparedAfterBothWrites => {
                    write_private_atomic(
                        &rotation_state_path(&layout),
                        ROTATION_PHASE_PREPARED,
                        "test prepared",
                    )
                    .unwrap();
                    write_private_atomic(&layout.device_key_path(), &new_seed, "test new device")
                        .unwrap();
                    write_private_atomic(
                        &layout.legacy_desk_key_path(),
                        &new_seed,
                        "test new desk",
                    )
                    .unwrap();
                }
                PhaseCase::Replaced => {
                    write_private_atomic(&layout.device_key_path(), &new_seed, "test new device")
                        .unwrap();
                    write_private_atomic(
                        &layout.legacy_desk_key_path(),
                        &new_seed,
                        "test new desk",
                    )
                    .unwrap();
                    write_private_atomic(
                        &rotation_state_path(&layout),
                        ROTATION_PHASE_REPLACED,
                        "test replaced",
                    )
                    .unwrap();
                }
                PhaseCase::Registered => {
                    write_private_atomic(&layout.device_key_path(), &new_seed, "test new device")
                        .unwrap();
                    write_private_atomic(
                        &layout.legacy_desk_key_path(),
                        &new_seed,
                        "test new desk",
                    )
                    .unwrap();
                    write_private_atomic(
                        &rotation_state_path(&layout),
                        ROTATION_PHASE_REGISTERED,
                        "test registered",
                    )
                    .unwrap();
                }
                PhaseCase::MidTeamStateClearing => {
                    write_private_atomic(&layout.device_key_path(), &new_seed, "test new device")
                        .unwrap();
                    write_private_atomic(
                        &layout.legacy_desk_key_path(),
                        &new_seed,
                        "test new desk",
                    )
                    .unwrap();
                    write_private_atomic(
                        &rotation_state_path(&layout),
                        ROTATION_PHASE_REGISTERED,
                        "test registered",
                    )
                    .unwrap();
                    std::fs::remove_file(layout.leaf_path(&acme)).unwrap();
                }
            }

            // Lockless readers must never modify any file on disk.
            let before = snapshot_tree(dir.path());
            let loaded = layout.load_machine_key().unwrap().unwrap();
            let (loaded_or_created, _) = layout.load_or_create_machine_key().unwrap();
            let after = snapshot_tree(dir.path());
            assert_eq!(after, before, "lockless reader modified files on disk");

            let expect_new = matches!(
                case,
                PhaseCase::Replaced | PhaseCase::Registered | PhaseCase::MidTeamStateClearing
            );
            if expect_new {
                assert_eq!(loaded.seed(), &new_seed);
                assert_ne!(loaded.seed(), &old_seed);
                assert_eq!(loaded_or_created.seed(), &new_seed);
            } else {
                assert_eq!(loaded.seed(), &old_seed);
                assert_eq!(loaded_or_created.seed(), &old_seed);
            }

            // Locked repair produces the documented end state for every phase.
            let auth_path = dir.path().join("auth.json");
            auth::with_store_lock(&auth_path, || Ok(repair_pending_rotation_locked(&layout)))
                .unwrap()
                .unwrap();

            match case {
                PhaseCase::PreparedBeforeDeviceKeyWrite
                | PhaseCase::PreparedAfterDeviceKeyWriteSplit
                | PhaseCase::PreparedAfterBothWrites => {
                    assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
                    assert_eq!(
                        std::fs::read(layout.legacy_desk_key_path()).unwrap(),
                        old_seed
                    );
                    assert!(!rotation_backup_path(&layout).exists());
                    assert!(!rotation_state_path(&layout).exists());
                    for t in [&acme, &beta] {
                        assert!(layout.leaf_path(t).exists());
                        assert!(layout.bundle_path(t).exists());
                        assert!(layout.high_water_path(t).exists());
                        assert!(layout.team_dir(t).join("high_water.lock").exists());
                    }
                }
                PhaseCase::Replaced => {
                    assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), new_seed);
                    assert_eq!(
                        std::fs::read(layout.legacy_desk_key_path()).unwrap(),
                        new_seed
                    );
                    assert!(rotation_backup_path(&layout).exists());
                    assert!(rotation_state_path(&layout).exists());
                    for t in [&acme, &beta] {
                        assert!(layout.leaf_path(t).exists());
                        assert!(layout.bundle_path(t).exists());
                        assert!(layout.high_water_path(t).exists());
                    }
                }
                PhaseCase::Registered | PhaseCase::MidTeamStateClearing => {
                    assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), new_seed);
                    assert_eq!(
                        std::fs::read(layout.legacy_desk_key_path()).unwrap(),
                        new_seed
                    );
                    assert!(!rotation_backup_path(&layout).exists());
                    assert!(!rotation_state_path(&layout).exists());
                    for t in [&acme, &beta] {
                        assert!(!layout.leaf_path(t).exists());
                        assert!(!layout.bundle_path(t).exists());
                        assert!(!layout.high_water_path(t).exists());
                        assert!(
                            layout.team_dir(t).join("high_water.lock").exists(),
                            "high_water.lock must never be unlinked"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn login_does_not_rotate_fresh_key_when_disk_key_changes_before_rotation_lock() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let fresh_seed = [0x5Au8; 32];
        assert_ne!(fresh_seed, old_seed);
        let fresh_pubkey_b64 = URL_SAFE_NO_PAD
            .encode(cerulion_pairing::identity::MachineKey::from_seed(fresh_seed).public_key());

        let dev_path = layout.device_key_path();
        let leg_path = layout.legacy_desk_key_path();
        let on_first_device: Box<dyn FnOnce() + Send> = Box::new(move || {
            // Simulate an overlapping login rotating the key on disk before
            // this login acquires the rotation lock.
            write_private_atomic(&dev_path, &fresh_seed, "test concurrent device key").unwrap();
            write_private_atomic(&leg_path, &fresh_seed, "test concurrent desk key").unwrap();
        });

        let (base, seen_pubkeys, handle) = spawn_login_mock_server_with_hooks(
            vec![
                MockDeviceReply {
                    status: "409 Conflict",
                    body: serde_json::json!({
                        "error": "device_revoked",
                        "error_description": "device key revoked"
                    })
                    .to_string(),
                },
                MockDeviceReply {
                    status: "200 OK",
                    body: serde_json::json!({
                        "device_id": "dev-fresh",
                        "device_cert": "cert-fresh",
                        "intermediate": "inter-fresh",
                        "account_id": "acct-1"
                    })
                    .to_string(),
                },
            ],
            (
                "200 OK",
                serde_json::json!({ "account_id": "acct-1" }).to_string(),
            ),
            Some(on_first_device),
            None,
        );
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        let state =
            result.expect("login must register the freshly rotated key without re-rotating");

        assert_eq!(state.account_id, "acct-1");
        let seen = seen_pubkeys.lock().unwrap().clone();
        assert_eq!(seen.len(), 2);
        assert_eq!(seen[1], fresh_pubkey_b64);
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), fresh_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            fresh_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(
            layout.leaf_path(&team).exists(),
            "team credentials must not be cleared when this login did not rotate"
        );
        let output = String::from_utf8(out).unwrap();
        assert!(!output.contains("Rotated revoked device key"));
    }

    #[test]
    fn login_refuses_to_publish_when_disk_key_changes_before_final_store_lock() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        let prior_state = AuthState {
            account_id: "acct-prior".to_string(),
            session_token: "prior-sess".to_string(),
            refresh_token: "prior-ref".to_string(),
            expires_at_ns: 12345,
            logged_in_ever: true,
            role: None,
        };
        auth::write_to(&auth_path, &prior_state).unwrap();
        std::fs::write(dir.path().join("device.cert"), "prior-cert").unwrap();

        let other_seed = [0xC3u8; 32];
        assert_ne!(other_seed, old_seed);
        let dev_path = layout.device_key_path();
        let leg_path = layout.legacy_desk_key_path();
        let on_me: Box<dyn FnOnce() + Send> = Box::new(move || {
            // Simulate a concurrent writer replacing the key on disk right
            // before this login enters the final publication lock.
            write_private_atomic(&dev_path, &other_seed, "test concurrent device key").unwrap();
            write_private_atomic(&leg_path, &other_seed, "test concurrent desk key").unwrap();
        });

        let (base, _seen_pubkeys, handle) = spawn_login_mock_server_with_hooks(
            vec![MockDeviceReply {
                status: "200 OK",
                body: serde_json::json!({
                    "device_id": "dev-1",
                    "device_cert": "cert-new",
                    "intermediate": "inter-new",
                    "account_id": "acct-1"
                })
                .to_string(),
            }],
            (
                "200 OK",
                serde_json::json!({ "account_id": "acct-1" }).to_string(),
            ),
            None,
            Some(on_me),
        );
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        let err = result.expect_err("login must refuse to publish when machine key changed");

        assert!(
            err.to_string()
                .contains("verifying machine key before publishing login state"),
            "unexpected error: {err}"
        );
        assert_eq!(auth::load_from(&auth_path).state(), Some(&prior_state));
        assert_eq!(
            std::fs::read_to_string(dir.path().join("device.cert")).unwrap(),
            "prior-cert"
        );
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), other_seed);
    }

    #[test]
    fn split_prepared_rotation_with_backup_is_repaired_back_to_old_key() {
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let uncommitted_seed = [0x6Bu8; 32];
        assert_ne!(uncommitted_seed, old_seed);

        // Leave a split state as would occur if writing desk.key or replaced
        // failed after device.key was written with .bak + prepared intact.
        write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_PREPARED,
            "test prepared",
        )
        .unwrap();
        write_private_atomic(&layout.device_key_path(), &uncommitted_seed, "test split").unwrap();

        assert_eq!(
            layout.load_machine_key().unwrap().unwrap().seed(),
            &old_seed,
            "lockless reader must observe old_seed during split prepared state"
        );

        let auth_path = dir.path().join("auth.json");
        auth::with_store_lock(&auth_path, || Ok(repair_pending_rotation_locked(&layout)))
            .unwrap()
            .unwrap();

        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(layout.leaf_path(&team).exists());
        assert!(layout.bundle_path(&team).exists());
        assert!(layout.high_water_path(&team).exists());
    }

    #[test]
    fn login_rolls_back_rotation_and_preserves_team_state_when_me_fails_after_retry() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        let prior_state = AuthState {
            account_id: "acct-prior".to_string(),
            session_token: "prior-sess".to_string(),
            refresh_token: "prior-ref".to_string(),
            expires_at_ns: 99999,
            logged_in_ever: true,
            role: None,
        };
        auth::write_to(&auth_path, &prior_state).unwrap();
        std::fs::write(dir.path().join("device.cert"), "prior-cert").unwrap();

        let (base, seen_pubkeys, handle) = spawn_login_mock_server_with_hooks(
            vec![
                MockDeviceReply {
                    status: "409 Conflict",
                    body: serde_json::json!({
                        "error": "device_revoked",
                        "error_description": "device key revoked"
                    })
                    .to_string(),
                },
                MockDeviceReply {
                    status: "200 OK",
                    body: serde_json::json!({
                        "device_id": "dev-new",
                        "device_cert": "cert-new",
                        "intermediate": "inter-new",
                        "account_id": "acct-1"
                    })
                    .to_string(),
                },
            ],
            (
                "500 Internal Server Error",
                serde_json::json!({
                    "error": "server_error",
                    "error_description": "me endpoint failed"
                })
                .to_string(),
            ),
            None,
            None,
        );
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        assert!(result.is_err(), "/v1/me 500 must fail login");

        assert_eq!(seen_pubkeys.lock().unwrap().len(), 2);
        assert_eq!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read(layout.legacy_desk_key_path()).unwrap(),
            old_seed
        );
        assert!(!rotation_backup_path(&layout).exists());
        assert!(!rotation_state_path(&layout).exists());
        assert!(layout.leaf_path(&team).exists());
        assert!(layout.bundle_path(&team).exists());
        assert!(layout.high_water_path(&team).exists());
        assert_eq!(auth::load_from(&auth_path).state(), Some(&prior_state));
        assert_eq!(
            std::fs::read_to_string(dir.path().join("device.cert")).unwrap(),
            "prior-cert"
        );
    }

    #[test]
    fn login_same_account_key_rotation_updates_netd_device_cert_override() {
        let _g = env_lock();
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let auth_path = dir.path().join("auth.json");
        let prior_state = AuthState {
            account_id: "acct-1".to_string(),
            session_token: "prior-sess".to_string(),
            refresh_token: "prior-ref".to_string(),
            expires_at_ns: 99999,
            logged_in_ever: true,
            role: None,
        };
        auth::write_to(&auth_path, &prior_state).unwrap();
        std::fs::write(dir.path().join("device.cert"), "old-default-cert").unwrap();
        let custom_cert = dir.path().join("custom-netd-device.cert");
        std::fs::write(&custom_cert, "old-custom-cert").unwrap();

        let (base, _seen_pubkeys, handle) = spawn_login_mock_server(vec![
            MockDeviceReply {
                status: "409 Conflict",
                body: serde_json::json!({
                    "error": "device_revoked",
                    "error_description": "device key revoked"
                })
                .to_string(),
            },
            MockDeviceReply {
                status: "200 OK",
                body: serde_json::json!({
                    "device_id": "dev-new",
                    "device_cert": "cert-rotated-same-acct",
                    "intermediate": "inter-new",
                    "account_id": "acct-1"
                })
                .to_string(),
            },
        ]);
        let _home = EnvGuard::set("CERULION_HOME", dir.path().to_str().unwrap());
        let _netd_cert = EnvGuard::set("CERULION_NETD_DEVICE_CERT", custom_cert.to_str().unwrap());
        let _svc = EnvGuard::set(ACCOUNT_SERVICE_ENV, &base);

        let mut out = Vec::new();
        let waits = PollWaitLog::default();
        let result = waits.shorten_during(|| run_login(&mut out));
        shutdown_mock_server(&base, handle);
        let state = result.expect("same-account rotation must succeed");

        assert_eq!(state.account_id, "acct-1");
        assert_ne!(std::fs::read(layout.device_key_path()).unwrap(), old_seed);
        assert_eq!(
            std::fs::read_to_string(dir.path().join("device.cert")).unwrap(),
            "cert-rotated-same-acct"
        );
        assert_eq!(
            std::fs::read_to_string(&custom_cert).unwrap(),
            "cert-rotated-same-acct"
        );
    }

    #[test]
    fn concurrent_readers_observe_consistent_keys_without_mutating_disk_during_rotation() {
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::Arc;

        fn snapshot_tree(root: &Path) -> std::collections::BTreeMap<PathBuf, Vec<u8>> {
            fn walk(
                root: &Path,
                dir: &Path,
                out: &mut std::collections::BTreeMap<PathBuf, Vec<u8>>,
            ) {
                for entry in std::fs::read_dir(dir).unwrap() {
                    let entry = entry.unwrap();
                    let path = entry.path();
                    if entry.file_type().unwrap().is_dir() {
                        walk(root, &path, out);
                    } else {
                        let rel = path.strip_prefix(root).unwrap().to_path_buf();
                        out.insert(rel, std::fs::read(&path).unwrap());
                    }
                }
            }
            let mut out = std::collections::BTreeMap::new();
            walk(root, root, &mut out);
            out
        }

        fn run_four_readers(
            layout: &cerulion_pairing::identity::IdentityLayout,
            expected_seed: [u8; 32],
            forbid_seed: Option<[u8; 32]>,
        ) {
            let mut handles = Vec::new();
            for _ in 0..4 {
                let l = layout.clone();
                handles.push(std::thread::spawn(move || {
                    for _ in 0..25 {
                        let k1 = l
                            .load_machine_key()
                            .expect("load_machine_key must not fail");
                        let s1 = *k1.expect("machine key must exist").seed();
                        let (k2, origin) = l
                            .load_or_create_machine_key()
                            .expect("load_or_create_machine_key must not fail");
                        assert_eq!(origin, cerulion_pairing::identity::KeyOrigin::Existing);
                        let s2 = *k2.seed();
                        assert_eq!(s1, expected_seed);
                        assert_eq!(s2, expected_seed);
                        if let Some(forbidden) = forbid_seed {
                            assert_ne!(s1, forbidden);
                            assert_ne!(s2, forbidden);
                        }
                    }
                }));
            }
            for h in handles {
                h.join().expect("reader thread panicked");
            }
        }

        // Part 1: Phase-by-phase synchronized checks across prepared -> replaced
        // -> registered -> committed, asserting zero disk mutation by readers.
        let dir = tempfile::tempdir().unwrap();
        let (layout, old_seed, _old_fp, _team) = seed_home_with_key_and_team(dir.path());
        let new_seed = [0x91u8; 32];
        assert_ne!(new_seed, old_seed);

        // prepared (with split device.key already written)
        write_private_atomic(&rotation_backup_path(&layout), &old_seed, "test backup").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_PREPARED,
            "test prepared",
        )
        .unwrap();
        write_private_atomic(&layout.device_key_path(), &new_seed, "test split key").unwrap();
        let before = snapshot_tree(dir.path());
        run_four_readers(&layout, old_seed, None);
        assert_eq!(snapshot_tree(dir.path()), before);

        // replaced
        write_private_atomic(&layout.legacy_desk_key_path(), &new_seed, "test desk key").unwrap();
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_REPLACED,
            "test replaced",
        )
        .unwrap();
        let before = snapshot_tree(dir.path());
        run_four_readers(&layout, new_seed, Some(old_seed));
        assert_eq!(snapshot_tree(dir.path()), before);

        // registered
        write_private_atomic(
            &rotation_state_path(&layout),
            ROTATION_PHASE_REGISTERED,
            "test registered",
        )
        .unwrap();
        let before = snapshot_tree(dir.path());
        run_four_readers(&layout, new_seed, Some(old_seed));
        assert_eq!(snapshot_tree(dir.path()), before);

        // committed (via locked repair of registered)
        let auth_path = dir.path().join("auth.json");
        auth::with_store_lock(&auth_path, || Ok(repair_pending_rotation_locked(&layout)))
            .unwrap()
            .unwrap();
        let before = snapshot_tree(dir.path());
        run_four_readers(&layout, new_seed, Some(old_seed));
        assert_eq!(snapshot_tree(dir.path()), before);

        // Part 2: Unsynchronized continuous pass during MachineKeyRotation::begin + commit.
        // Synchronize on per-reader observation counts so every reader samples
        // before begin, during the replaced phase, and after commit.
        let dir2 = tempfile::tempdir().unwrap();
        let (layout2, old_seed2, _old_fp2, _team2) = seed_home_with_key_and_team(dir2.path());
        let stop = Arc::new(AtomicBool::new(false));
        let reader_exited = Arc::new(AtomicBool::new(false));
        let counts: Arc<[std::sync::atomic::AtomicUsize; 4]> = Arc::new([
            std::sync::atomic::AtomicUsize::new(0),
            std::sync::atomic::AtomicUsize::new(0),
            std::sync::atomic::AtomicUsize::new(0),
            std::sync::atomic::AtomicUsize::new(0),
        ]);
        let mut readers = Vec::new();
        for idx in 0..4 {
            let l = layout2.clone();
            let stop_flag = Arc::clone(&stop);
            let exited_flag = Arc::clone(&reader_exited);
            let counts_ref = Arc::clone(&counts);
            readers.push(std::thread::spawn(move || {
                struct ExitGuard(Arc<AtomicBool>);
                impl Drop for ExitGuard {
                    fn drop(&mut self) {
                        self.0.store(true, Ordering::Release);
                    }
                }
                let _guard = ExitGuard(exited_flag);
                let mut observed = Vec::new();
                while !stop_flag.load(Ordering::Acquire) {
                    let k1 = l.load_machine_key().expect("concurrent load_machine_key");
                    let s1 = *k1.expect("key must remain present").seed();
                    let (k2, origin) = l
                        .load_or_create_machine_key()
                        .expect("concurrent load_or_create_machine_key");
                    assert_eq!(origin, cerulion_pairing::identity::KeyOrigin::Existing);
                    observed.push(s1);
                    observed.push(*k2.seed());
                    counts_ref[idx].fetch_add(1, Ordering::Release);
                }
                observed
            }));
        }

        let wait_all_advance = |targets: [usize; 4]| {
            let deadline = std::time::Instant::now() + Duration::from_secs(10);
            while counts
                .iter()
                .zip(targets.iter())
                .any(|(c, target)| c.load(Ordering::Acquire) < *target)
            {
                if reader_exited.load(Ordering::Acquire) || std::time::Instant::now() >= deadline {
                    break;
                }
                std::thread::yield_now();
            }
        };

        // Ensure every reader has sampled at least once before begin starts.
        wait_all_advance([1, 1, 1, 1]);

        let auth_path2 = dir2.path().join("auth.json");
        let rotation_result = auth::with_store_lock(&auth_path2, || {
            Ok((|| -> CliResult<[u8; 32]> {
                let rot = MachineKeyRotation::begin(&layout2)?;
                let new_s = *rot.new_key().seed();
                // Wait for every reader to observe while the rotation is live.
                let mid_targets = [
                    counts[0].load(Ordering::Acquire) + 1,
                    counts[1].load(Ordering::Acquire) + 1,
                    counts[2].load(Ordering::Acquire) + 1,
                    counts[3].load(Ordering::Acquire) + 1,
                ];
                wait_all_advance(mid_targets);
                rot.commit()?;
                Ok(new_s)
            })())
        });

        let post_targets = [
            counts[0].load(Ordering::Acquire) + 1,
            counts[1].load(Ordering::Acquire) + 1,
            counts[2].load(Ordering::Acquire) + 1,
            counts[3].load(Ordering::Acquire) + 1,
        ];
        wait_all_advance(post_targets);

        stop.store(true, Ordering::Release);
        // Join all reader threads before asserting so a failure never leaks threads.
        let joined: Vec<_> = readers.into_iter().map(|h| h.join()).collect();
        let committed_seed = rotation_result.unwrap().unwrap();
        assert_ne!(committed_seed, old_seed2);

        for (idx, res) in joined.into_iter().enumerate() {
            let observed = res.expect("continuous reader panicked");
            assert!(
                !observed.is_empty(),
                "reader {idx} must observe at least once during rotation"
            );
            assert!(
                observed.contains(&old_seed2),
                "reader {idx} must observe the pre-rotation key before begin"
            );
            assert!(
                observed.contains(&committed_seed),
                "reader {idx} must observe the rotated key during/after rotation"
            );
            for s in observed {
                assert!(
                    s == old_seed2 || s == committed_seed,
                    "concurrent reader observed unexpected seed"
                );
            }
        }
        run_four_readers(&layout2, committed_seed, Some(old_seed2));
    }
}
