// SPDX-License-Identifier: AGPL-3.0-only
//! The pairing/claim BOOTSTRAP verbs + the e-stop floor verb.
//!
//! These are `cerud` [`VerbHandler`]s that live HERE (not in `cerud`) because
//! their proof is bound to the trust state — the [`SharedTrust`] and the pairing
//! crypto both live robot-side in `cerulion_remoted`, and `cerud` stays
//! deliberately dumb (no `cerulion_pairing` type leaks into its core protocol).
//! The seam is the generic caller-aware [`VerbHandler::execute_with_caller`]: the
//! ops server dispatches every verb through it, so a verb whose proof IS the
//! transport-authenticated device key (all of these) reads the caller identity.
//!
//! ## Self-gating (exempt from the access list)
//!
//! The [`crate::authorizer::PairingAuthorizer`] classifies `claim` / `pair` /
//! `code-pair-*` as bootstrap → Allow (an UNPAIRED but TLS-authed key reaches
//! ONLY these; an UNCLAIMED robot reaches ONLY `claim`). Each verb then self-gates
//! on its OWN proof: the chassis secret (`claim`), an offline cert chain
//! (`pair`), or an unforgeable `CpaceConfirmed` witness (`code-pair`). None trusts
//! a bare account id — the proof binds the account.
//!
//! ## The authenticated device key is the pairing subject
//!
//! Every verb binds the TLS-authenticated `remote_id` (the caller's device key) as
//! the pairing subject — for `pair` it is the `authenticated_peer_key` the cert
//! chain is asserted against; for `claim`/`code-pair` it is the key bound to the
//! account in the side-map. The device key is NEVER read from client args.
//!
//! ## Trusted clock
//!
//! Certificate validity, anti-rollback, and the CPace TTL are evaluated against
//! [`RemotedClock`], the robot's trusted clock — never a client-supplied time.

use std::collections::HashMap;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};

use cerud::error::{CerudError, CerudResult};
use cerud::transport::CallerIdentity;
use cerud::verbs::VerbHandler;

use cerulion_pairing::format::{
    AccountId, Delegation, PrincipalKind, PublicKey, SignedDeviceCert, SignedGrant,
    SignedIntermediateCert,
};
use cerulion_pairing::pake::{CeremonyConfig, CpaceConfirmed, CpaceResponder, PakeIdentities};
use cerulion_pairing::verify::{
    OwnerCertificatePresentationWire, OwnerGrantPresentation, PairingPresentation,
};
use cerulion_pairing::PairingError;

use crate::clock::RemotedClock;
use crate::error::RemotedError;
use crate::estop_lease::EstopLease;
use crate::flashback::{EstopCaptureAsk, TransportAsk};
use crate::rcp::RcpdEstop;
use crate::trust::{SharedTrust, CODE_PAIR_SCOPE};

// ── verb-name constants (mirror `crate::verbs`) ─────────────────────────────

use crate::verbs;

// ── wire helpers ────────────────────────────────────────────────────────────

/// Extract the transport-authenticated 32-byte device key from a caller. The
/// authorizer already gated bootstrap verbs on this, so a failure here is
/// defense-in-depth (a loud, fail-closed refusal), never a production path.
pub(crate) fn caller_device_key(caller: &CallerIdentity) -> CerudResult<[u8; 32]> {
    if !caller.authenticated {
        return Err(CerudError::Verb(
            "pairing verb reached without a transport-authenticated caller (the remote \
             plane admits only TLS-authed iroh peers)"
                .to_string(),
        ));
    }
    let bytes = hex::decode(&caller.id)
        .map_err(|e| CerudError::Verb(format!("caller id is not valid hex: {e}")))?;
    bytes.try_into().map_err(|v: Vec<u8>| {
        CerudError::Verb(format!(
            "caller id is {} bytes, not a 32-byte device key",
            v.len()
        ))
    })
}

/// Decode a hex-encoded 32-byte value from a required JSON string field.
fn hex32_field(args: &serde_json::Value, field: &str) -> CerudResult<[u8; 32]> {
    let s = args
        .get(field)
        .and_then(|v| v.as_str())
        .ok_or_else(|| CerudError::Verb(format!("missing required string field '{field}'")))?;
    let bytes = hex::decode(s)
        .map_err(|e| CerudError::Verb(format!("field '{field}' is not valid hex: {e}")))?;
    bytes.try_into().map_err(|v: Vec<u8>| {
        CerudError::Verb(format!("field '{field}' is {} bytes, expected 32", v.len()))
    })
}

/// Decode a hex-encoded byte string from a required JSON string field.
fn hex_bytes_field(args: &serde_json::Value, field: &str) -> CerudResult<Vec<u8>> {
    let s = args
        .get(field)
        .and_then(|v| v.as_str())
        .ok_or_else(|| CerudError::Verb(format!("missing required string field '{field}'")))?;
    hex::decode(s).map_err(|e| CerudError::Verb(format!("field '{field}' is not valid hex: {e}")))
}

/// A required JSON string field.
fn str_field(args: &serde_json::Value, field: &str) -> CerudResult<String> {
    args.get(field)
        .and_then(|v| v.as_str())
        .map(|s| s.to_string())
        .ok_or_else(|| CerudError::Verb(format!("missing required string field '{field}'")))
}

/// Parse an optional `principal_kind` string (`"human"` / `"machine"`), defaulting
/// to [`PrincipalKind::Human`].
fn principal_kind_field(args: &serde_json::Value) -> CerudResult<PrincipalKind> {
    match args.get("principal_kind").and_then(|v| v.as_str()) {
        None | Some("human") => Ok(PrincipalKind::Human),
        Some("machine") => Ok(PrincipalKind::Machine),
        Some(other) => Err(CerudError::Verb(format!(
            "principal_kind '{other}' is not 'human' or 'machine'"
        ))),
    }
}

/// The loud, fail-closed error returned by a bootstrap verb's caller-less
/// [`VerbHandler::execute`]. These verbs are DISPATCHED via
/// [`VerbHandler::execute_with_caller`] (the ops server always uses it), so this
/// is unreachable in production; it exists so a future code path that called
/// `execute` directly fails LOUDLY rather than running without the authenticated
/// device key it needs.
fn requires_caller(verb: &str) -> CerudError {
    CerudError::Verb(format!(
        "verb '{verb}' is a caller-bound bootstrap verb and must be dispatched with the \
         authenticated peer identity (via execute_with_caller); it cannot run without it"
    ))
}

// ── the strong-path presentation wire shape ─────────────────────────────────

/// The serde-transportable `pair` argument: a [`PairingPresentation`]'s four
/// fields. Kept a `cerulion_remoted`-local shape so the wire form is owned here
/// and `cerulion_pairing` needs no change.
///
/// It rides a **postcard** blob (hex-encoded in the JSON arg), NOT raw JSON: the
/// pairing crate's cert/grant/`Signature` types are BYTE-oriented serde (an
/// ed25519 `Signature` (de)serializes as raw bytes) and do NOT round-trip through
/// serde_json (no native bytes type). Postcard is the deterministic, compact
/// format the trust store itself persists.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct PresentationWire {
    /// The root-signed intermediate certificate.
    pub intermediate: SignedIntermediateCert,
    /// The device certificate (its key must equal the authenticated peer key).
    pub device_cert: SignedDeviceCert,
    /// The access grant for this robot.
    pub grant: SignedGrant,
    /// Present only for a depth-1 (delegated) grant.
    #[serde(default)]
    pub delegation: Option<Delegation>,
}

impl PresentationWire {
    /// Reconstruct the pairing crate's [`PairingPresentation`].
    pub fn into_presentation(self) -> PairingPresentation {
        PairingPresentation {
            intermediate: self.intermediate,
            device_cert: self.device_cert,
            grant: self.grant,
            delegation: self.delegation,
        }
    }

    /// Encode this presentation as a postcard blob, hex-encoded — the exact
    /// `presentation_postcard` value the `pair` verb decodes. (The desk client +
    /// the tests build a presentation and hand it to `pair` via this.)
    pub fn to_postcard_hex(&self) -> Result<String, CerudError> {
        let bytes = postcard::to_stdvec(self)
            .map_err(|e| CerudError::Verb(format!("encoding the presentation failed: {e}")))?;
        Ok(hex::encode(bytes))
    }

    /// Decode a `presentation_postcard` hex blob into a [`PairingPresentation`],
    /// erroring loudly (never fail-open) on bad hex or a malformed blob.
    pub fn from_postcard_hex(s: &str) -> Result<PairingPresentation, CerudError> {
        let bytes = hex::decode(s).map_err(|e| {
            CerudError::Verb(format!("presentation_postcard is not valid hex: {e}"))
        })?;
        let wire: PresentationWire = postcard::from_bytes(&bytes).map_err(|e| {
            CerudError::Verb(format!("presentation did not decode (postcard): {e}"))
        })?;
        Ok(wire.into_presentation())
    }
}

// ── the owner-signed access grant wire shape ─────────────────────────────────

/// The `present-grant` argument shape. The CANONICAL serde struct lives in
/// `cerulion_pairing` ([`cerulion_pairing::verify::OwnerGrantPresentationWire`]) so
/// the desk carriage (`cerulion_wireclient`) and this robot-side verb share ONE byte
/// layout with no package cycle — this is a re-export, NOT a second (drift-prone)
/// definition.
pub use cerulion_pairing::verify::OwnerGrantPresentationWire as OwnerGrantWire;

/// Decode a `grant_postcard` hex blob into an [`OwnerGrantPresentation`], erroring
/// loudly (never fail-open) on bad hex or a malformed blob. Wraps the shared
/// [`OwnerGrantWire::from_postcard`] with the verb's `CerudError` shape.
fn owner_grant_from_postcard_hex(s: &str) -> Result<OwnerGrantPresentation, CerudError> {
    let bytes = hex::decode(s)
        .map_err(|e| CerudError::Verb(format!("grant_postcard is not valid hex: {e}")))?;
    OwnerGrantWire::from_postcard(&bytes).map_err(|e| {
        CerudError::Verb(format!(
            "owner-grant presentation did not decode (postcard): {e}"
        ))
    })
}

// ── the CPace fallback session store ────────────────────────────────────────

/// A shared, mutex-guarded store of in-flight CPace ceremonies, keyed by the
/// initiator's (guest's) device key, plus the currently-armed guest code.
///
/// **Bounded attempts / code-burn / TTL are enforced PER initiator device key** by
/// the reused [`CpaceResponder`]: `code-pair-start` reuses the initiator's live
/// responder (so retries accumulate attempts on ONE responder → burn), creating a
/// fresh one from the armed code only when none exists. A successful finish is
/// terminal (single session) and removes the entry.
///
/// **Limitation:** the code-burn is per-initiator, so a global
/// rate limit across DISTINCT guest keys is not enforced; the short armed-code
/// TTL bounds the exposure window.
#[derive(Default)]
pub struct CodePairSessions {
    armed: Option<ArmedCode>,
    sessions: HashMap<[u8; 32], CpaceResponder>,
}

/// The owner-armed guest code + its ceremony policy.
struct ArmedCode {
    code: String,
    config: CeremonyConfig,
}

/// A cloneable handle to the shared CPace session store.
#[derive(Clone, Default)]
pub struct SharedCodePairSessions(Arc<Mutex<CodePairSessions>>);

impl SharedCodePairSessions {
    /// A fresh, un-armed session store.
    pub fn new() -> Self {
        SharedCodePairSessions::default()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, CodePairSessions> {
        self.0.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// Arm a guest code + its ceremony policy (the OWNER-side action; a claimed
    /// owner "begins code pairing", which the guest then completes). Replaces any
    /// previously-armed code and clears in-flight sessions (a fresh code).
    pub fn arm(&self, code: impl Into<String>, config: CeremonyConfig) {
        let mut guard = self.lock();
        guard.armed = Some(ArmedCode {
            code: code.into(),
            config,
        });
        guard.sessions.clear();
    }

    /// Run the responder's step-2 for `initiator`'s `msg1`, consuming one attempt.
    /// Reuses the initiator's live responder (retries accumulate → burn) or creates
    /// one from the armed code. Errors loudly if no code is armed.
    pub fn start(
        &self,
        initiator: [u8; 32],
        responder_key: PublicKey,
        msg1: &[u8],
        now_ns: u64,
    ) -> CerudResult<(Vec<u8>, [u8; 32])> {
        let mut guard = self.lock();
        let (code, config) = {
            let armed = guard.armed.as_ref().ok_or_else(|| {
                CerudError::Verb(
                    "no code pairing is armed on this robot; an owner must arm a guest code \
                     first (begin code pairing)"
                        .to_string(),
                )
            })?;
            (armed.code.clone(), armed.config)
        };
        let responder = guard.sessions.entry(initiator).or_insert_with(|| {
            let identities = PakeIdentities::new(PublicKey(initiator), responder_key, Vec::new());
            CpaceResponder::new(code, identities, config, now_ns)
        });
        let resp = responder.respond(msg1, now_ns).map_err(map_pake)?;
        Ok((resp.msg2, resp.responder_confirm))
    }

    /// Verify the initiator's confirmation tag and mint the [`CpaceConfirmed`]
    /// witness bound to `account`. A success removes the (single-session)
    /// responder; a wrong-code failure leaves it so retries still burn.
    pub fn finish(
        &self,
        initiator: [u8; 32],
        initiator_confirm: &[u8],
        account: AccountId,
        principal_kind: PrincipalKind,
        now_ns: u64,
    ) -> CerudResult<CpaceConfirmed> {
        let mut guard = self.lock();
        let responder = guard.sessions.get_mut(&initiator).ok_or_else(|| {
            CerudError::Verb(
                "no code-pairing session is in progress for this device; call \
                 code-pair-start first"
                    .to_string(),
            )
        })?;
        let confirmed = responder
            .finish(initiator_confirm, now_ns, account, principal_kind)
            .map_err(map_pake)?;
        guard.sessions.remove(&initiator);
        Ok(confirmed)
    }
}

/// Map a CPace [`PairingError`] to a client-facing verb error (a code-pairing
/// rejection — wrong code, exhausted attempts, expired TTL — is a verb failure,
/// never fail-open).
fn map_pake(e: PairingError) -> CerudError {
    CerudError::Verb(format!("code pairing rejected: {e}"))
}

// ── the verb handlers ────────────────────────────────────────────────────────

/// `claim` — physical-possession claim of an UNCLAIMED robot (chassis secret).
pub struct ClaimVerb {
    shared: SharedTrust,
    clock: RemotedClock,
}

impl ClaimVerb {
    /// Build the claim verb over the live trust state + the robot's trusted clock.
    pub fn new(shared: SharedTrust, clock: RemotedClock) -> Self {
        ClaimVerb { shared, clock }
    }
}

impl VerbHandler for ClaimVerb {
    fn name(&self) -> &'static str {
        verbs::CLAIM
    }
    fn is_mutating(&self) -> bool {
        true // writes the owner row + side-map; intent-receipt-before-effect
    }
    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(requires_caller(verbs::CLAIM))
    }
    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        let device_key = caller_device_key(caller)?;
        let account = AccountId(hex32_field(args, "account")?);
        let chassis = hex_bytes_field(args, "chassis_secret")?;
        let principal_kind = principal_kind_field(args)?;
        self.shared
            .claim(
                &device_key,
                account,
                &chassis,
                principal_kind,
                self.clock.now_ns(),
            )
            .map_err(|e| CerudError::Verb(format!("claim failed: {e}")))?;
        Ok(serde_json::json!({
            "claimed": true,
            "account": hex::encode(account.0),
        }))
    }
}

/// `pair` — strong-path new pairing from an offline-verifiable cert chain.
pub struct PairVerb {
    shared: SharedTrust,
    clock: RemotedClock,
}

impl PairVerb {
    /// Build the pair verb over the live trust state + the robot's trusted clock.
    pub fn new(shared: SharedTrust, clock: RemotedClock) -> Self {
        PairVerb { shared, clock }
    }
}

impl VerbHandler for PairVerb {
    fn name(&self) -> &'static str {
        verbs::PAIR
    }
    fn is_mutating(&self) -> bool {
        true // establishes an access row + side-map; intent-receipt-before-effect
    }
    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(requires_caller(verbs::PAIR))
    }
    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        let device_key = caller_device_key(caller)?;
        let account = match (
            args.get("presentation_postcard"),
            args.get("owner_certificate_postcard"),
        ) {
            (Some(_), None) => {
                let blob = str_field(args, "presentation_postcard")?;
                let presentation = PresentationWire::from_postcard_hex(&blob)?;
                let name = args.get("name").and_then(|v| v.as_str()).map(str::to_owned);
                self.shared.verify_and_establish(
                    &presentation,
                    &device_key,
                    name,
                    self.clock.now_ns(),
                )
            }
            (None, Some(_)) => {
                let blob = str_field(args, "owner_certificate_postcard")?;
                let bytes = hex::decode(&blob).map_err(|_| {
                    CerudError::Verb("owner_certificate_postcard is not valid hex".into())
                })?;
                let presentation = OwnerCertificatePresentationWire::from_postcard(&bytes)
                    .map_err(|e| {
                        CerudError::Verb(format!("owner certificate could not be decoded: {e}"))
                    })?;
                self.shared.verify_owner_certificate_and_establish(
                    &presentation,
                    &device_key,
                    self.clock.now_ns(),
                )
            }
            _ => return Err(CerudError::Verb(
                "pair requires exactly one of presentation_postcard or owner_certificate_postcard"
                    .into(),
            )),
        }
        .map_err(|e| CerudError::Verb(format!("pairing failed: {e}")))?;
        Ok(serde_json::json!({
            "paired": true,
            "account": hex::encode(account.0),
            "source": "strong_chain",
        }))
    }
}

/// `present-grant`: establish access from a desk-carried,
/// OWNER-SIGNED access grant, verified offline against the robot's own owner.
///
/// The subject desk carries the grant its owner signed (bundled with the owner's
/// device cert + the intermediate) and presents it here with its OWN subject device
/// cert; the robot verifies the whole chain against its claimed owner and writes a
/// [`crate::trust::SharedTrust::establish_owner_grant`] row. Self-gating (the proof is
/// the owner's signature); the authorizer classifies it bootstrap so a not-yet-paired
/// but authed desk can reach it (an UNCLAIMED robot still admits only `claim`).
pub struct PresentGrantVerb {
    shared: SharedTrust,
    clock: RemotedClock,
}

impl PresentGrantVerb {
    /// Build the present-grant verb over the live trust state + the robot's trusted clock.
    pub fn new(shared: SharedTrust, clock: RemotedClock) -> Self {
        PresentGrantVerb { shared, clock }
    }
}

impl VerbHandler for PresentGrantVerb {
    fn name(&self) -> &'static str {
        verbs::PRESENT_GRANT
    }
    fn is_mutating(&self) -> bool {
        true // establishes an access row + side-map; intent-receipt-before-effect
    }
    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(requires_caller(verbs::PRESENT_GRANT))
    }
    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        let device_key = caller_device_key(caller)?;
        let blob = str_field(args, "grant_postcard")?;
        let presentation = owner_grant_from_postcard_hex(&blob)?;
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .map(|s| s.to_string());
        let account = self
            .shared
            .establish_owner_grant(&presentation, &device_key, name, self.clock.now_ns())
            .map_err(|e| CerudError::Verb(format!("owner-grant presentation rejected: {e}")))?;
        Ok(serde_json::json!({
            "paired": true,
            "account": hex::encode(account.0),
            "source": "owner_signed_grant",
        }))
    }
}

/// `code-pair-start` — CPace step-2: consume the guest's `msg1`, reply `msg2` +
/// the responder confirmation tag. NOT mutating (no durable trust write; the row
/// persists at `code-pair-finish`).
pub struct CodePairStartVerb {
    shared: SharedTrust,
    sessions: SharedCodePairSessions,
    clock: RemotedClock,
}

impl CodePairStartVerb {
    /// Build the code-pair-start verb.
    pub fn new(shared: SharedTrust, sessions: SharedCodePairSessions, clock: RemotedClock) -> Self {
        CodePairStartVerb {
            shared,
            sessions,
            clock,
        }
    }
}

impl VerbHandler for CodePairStartVerb {
    fn name(&self) -> &'static str {
        verbs::CODE_PAIR_START
    }
    fn is_mutating(&self) -> bool {
        false // a PAKE round; the durable row is written at code-pair-finish
    }
    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(requires_caller(verbs::CODE_PAIR_START))
    }
    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        let initiator = caller_device_key(caller)?;
        let responder_key = self.shared.robot_transport_key();
        let msg1 = hex_bytes_field(args, "msg1")?;
        let (msg2, responder_confirm) =
            self.sessions
                .start(initiator, responder_key, &msg1, self.clock.now_ns())?;
        Ok(serde_json::json!({
            "msg2": hex::encode(msg2),
            "responder_confirm": hex::encode(responder_confirm),
        }))
    }
}

/// `code-pair-finish` — verify the initiator's confirmation tag and persist a
/// code-paired access row for the authenticated device's self-account.
/// A code does not prove membership of a supplied cloud account. Mutating.
pub struct CodePairFinishVerb {
    shared: SharedTrust,
    sessions: SharedCodePairSessions,
    clock: RemotedClock,
}

impl CodePairFinishVerb {
    /// Build the code-pair-finish verb.
    pub fn new(shared: SharedTrust, sessions: SharedCodePairSessions, clock: RemotedClock) -> Self {
        CodePairFinishVerb {
            shared,
            sessions,
            clock,
        }
    }
}

impl VerbHandler for CodePairFinishVerb {
    fn name(&self) -> &'static str {
        verbs::CODE_PAIR_FINISH
    }
    fn is_mutating(&self) -> bool {
        true // persists the code-paired row; intent-receipt-before-effect
    }
    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(requires_caller(verbs::CODE_PAIR_FINISH))
    }
    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        let device_key = caller_device_key(caller)?;
        let account = AccountId(device_key);
        if AccountId(hex32_field(args, "account")?) != account {
            return Err(CerudError::Verb(
                "code pairing accepts only the self-account derived from the authenticated device key; use a verified certificate chain for a cloud account"
                    .into(),
            ));
        }
        let name = str_field(args, "name")?;
        let principal_kind = principal_kind_field(args)?;
        let initiator_confirm = hex_bytes_field(args, "initiator_confirm")?;
        let now = self.clock.now_ns();
        let confirmed =
            self.sessions
                .finish(device_key, &initiator_confirm, account, principal_kind, now)?;
        self.shared
            .establish_code_pairing(&confirmed, &device_key, account, name, CODE_PAIR_SCOPE, now)
            .map_err(|e| CerudError::Verb(format!("code pairing failed: {e}")))?;
        Ok(serde_json::json!({
            "paired": true,
            "account": hex::encode(account.0),
            "source": "code_paired",
        }))
    }
}

/// `engage-estop` — the safety permission floor: any PAIRED account engages it,
/// regardless of scope. Deliberately NOT mutating: e-stop must NEVER be blocked by
/// a receipt-write failure (the intent-before-effect gate is fail-CLOSED, and
/// fail-closing the SAFETY floor would be unsafe), so the effect runs first and
/// the OUTCOME receipt still records who engaged it.
///
/// ## Session token = the STABLE per-pairing device key (lease over reconnects)
///
/// The engager recorded in the lease is `caller.id` — the TLS-authenticated
/// device key hex, which is STABLE per pairing (a reconnect from the same paired
/// device presents the SAME key), NEVER the ephemeral QUIC connection id. So the
/// [`ControlLease`](cerud::lease::ControlLease) session token survives a WAN
/// drop + reopen: within the deadman
/// window a reconnect re-presents the same token, and `engage_estop` is idempotent
/// (it keeps the ORIGINAL engager). E-stop is robot STATE (`EstopState::Engaged`)
/// that persists across reconnects until cleared — a transient reconnect never
/// drops the floor, and a DIFFERENT paired device key's engage cannot take the
/// floor from the first engager. (The Remote Plane design record,
/// §Q6; pinned by
/// `cerud/tests/lease_test.rs` + `cerulion_remoted/tests/estop_starvation_test.rs`.)
///
/// ## The robot's rcpd
///
/// On the `cerulion-remoted` daemon each engage also sends an `estop` tool
/// call to the robot's `cerulion-rcpd`, which closes rcpd's own latch, and
/// sends it again until rcpd answers that it did ([`crate::rcp`]). The
/// engage is counted with `RcpdEstop::send` after the lease has flipped and
/// before the verb writes its `e-stop ENGAGED` line; the delivery runs on a
/// task of its own, and the verb answers without waiting for it. An engage
/// while a delivery runs starts none: that delivery covers it, and sends
/// once more when the engage came after the attempt rcpd answers began. An
/// engager that is not a device key sends nothing, and that is logged at
/// warn.
pub struct EngageEstopVerb {
    lease: EstopLease,
    /// Who to tell that an incident was declared.
    ///
    /// NOT an `Option`. A verb built by the only constructor a production build
    /// can reach always has a real ask, so "the e-stop silently captures
    /// nothing" is not a state this type can be in — see
    /// [`EngageEstopVerb::with_capture_ask`], which is the ONLY way to substitute
    /// one and is compiled out of a plain `cargo build`.
    capture: Arc<dyn EstopCaptureAsk>,
    /// The robot's rcpd, sent an `estop` after each engage until it answers;
    /// `None` unless the daemon wired its rcp link in.
    rcpd: Option<Arc<RcpdEstop>>,
    /// Optional embedded host notifier synchronized with live lease state.
    estop_notifier: Option<Arc<crate::host::EmbeddedEstopNotifier>>,
}

impl EngageEstopVerb {
    /// Build the e-stop verb over the shared control lease. It engages
    /// through [`EstopLease::engage`], which counts the engage in before it
    /// waits for the lease's lock; the act verbs built from clones of the
    /// same `lease` send nothing while it is counted.
    ///
    /// Wires the PRODUCTION capture ask. It opens no transport here and none at
    /// rest — only an actual engage reaches iceoryx2, on a detached thread (see
    /// [`crate::flashback`]).
    pub fn new(lease: EstopLease) -> Self {
        EngageEstopVerb {
            lease,
            capture: Arc::new(TransportAsk::new()),
            rcpd: None,
            estop_notifier: None,
        }
    }

    /// Build the verb over an EXPLICIT capture ask.
    ///
    /// **Test-only, and the gating is the no-inert-shipping guarantee rather
    /// than tidiness.** If a production build could substitute the ask, a single
    /// edit could leave the verb wired to a do-nothing double and every
    /// behavioural test in this crate would stay green. Because this constructor
    /// does not exist in a plain build, the only reachable wiring is
    /// [`EngageEstopVerb::new`]'s.
    #[doc(hidden)]
    #[cfg(any(test, feature = "test-seam"))]
    pub fn with_capture_ask(
        lease: impl Into<EstopLease>,
        capture: Arc<dyn EstopCaptureAsk>,
    ) -> Self {
        EngageEstopVerb {
            lease: lease.into(),
            capture,
            rcpd: None,
            estop_notifier: None,
        }
    }

    /// The verb that also sends an `estop` to the robot's rcpd through `rcpd`
    /// after each engage, until rcpd answers ([`crate::rcp`]). Only the
    /// daemon's serving core, which holds the rcp link, builds one.
    pub(crate) fn with_rcpd_estop(mut self, rcpd: Arc<RcpdEstop>) -> Self {
        self.rcpd = Some(rcpd);
        self
    }

    /// Wire a synchronized embedded host e-stop notifier.
    pub(crate) fn with_estop_notifier(
        mut self,
        notifier: Arc<crate::host::EmbeddedEstopNotifier>,
    ) -> Self {
        self.estop_notifier = Some(notifier);
        self
    }
}

impl VerbHandler for EngageEstopVerb {
    fn name(&self) -> &'static str {
        verbs::ENGAGE_ESTOP
    }
    fn is_mutating(&self) -> bool {
        false // safety floor — never fail-close the e-stop on a receipt write
    }
    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(requires_caller(verbs::ENGAGE_ESTOP))
    }
    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        let reason = args
            .get("reason")
            .and_then(serde_json::Value::as_str)
            .filter(|text| !text.trim().is_empty())
            .unwrap_or("ops e-stop engaged");
        // 1. Flip the in-memory latch immediately with zero disk I/O so Act
        //    verbs and RCP calls stop at once and we obtain a monotonic
        //    generation that orders downstream rcpd delivery against clears.
        let (safe, engage_gen) = self.lease.engage_in_memory(&caller.id);
        if let Some(notifier) = &self.estop_notifier {
            notifier.sync();
        }
        // 2. Dispatch e-stop delivery to rcpd BEFORE any disk write/fsync so a
        //    stalled disk never delays the graph's stop frame.
        if let Some(rcpd) = &self.rcpd {
            match caller_device_key(caller) {
                Ok(engager) => {
                    rcpd.send_for_generation(&engager, engage_gen);
                }
                Err(e) => tracing::warn!(
                    by = %caller.id,
                    error = %e,
                    "cerulion_remoted: no estop sent to rcpd: the engager is not a device key"
                ),
            }
        }
        tracing::warn!(by = %caller.id, "cerulion_remoted: e-stop ENGAGED (safety floor)");
        // 3. Ask Flashback on a detached thread (non-blocking, best-effort).
        self.capture.ask(&caller.id);
        // 4. Persist `<data_dir>/estop.latch` atomically before answering so
        //    crash durability holds once the verb returns, without ever
        //    delaying step 1 or step 2. Report any write failure loudly so
        //    callers never mistake a memory-only stop for a durable latch.
        if let Err(err) = self
            .lease
            .persist_engaged_result(&caller.id, reason, engage_gen)
        {
            let detail = if self.rcpd.is_some() {
                format!(
                    "e-stop engaged in memory and forwarded to rcpd, but failed to persist estop.latch: {err}"
                )
            } else {
                format!("e-stop engaged in memory, but failed to persist estop.latch: {err}")
            };
            return Err(CerudError::Verb(
                cerulion_msgio::text::VerbError::Internal(detail).to_classed(),
            ));
        }
        Ok(serde_json::json!({
            "engaged": true,
            "by": caller.id,
            "safe_frame": safe.description,
            "latch_persisted": self.lease.latch_file().is_some(),
        }))
    }
}

#[cfg(test)]
type CommitDirSyncHook = Arc<dyn Fn(&std::path::Path) -> std::io::Result<()> + Send + Sync>;

/// `clear-estop`: clears the daemon's persisted e-stop latch and removes
/// `<data_dir>/estop.latch` atomically (with parent directory fsync), then
/// syncs the clear to `cerulion-rcpd` when wired.
///
/// Mutating: `cerud::OpsServer` writes a durable intent receipt before
/// execution and fails closed if the audit receipt cannot be recorded.
/// Authorization is enforced by [`crate::authorizer::PairingAuthorizer`]:
/// requires role `OPERATOR` or higher from a non-cloud device.
pub struct ClearEstopVerb {
    lease: EstopLease,
    rcpd: Option<Arc<RcpdEstop>>,
    estop_notifier: Option<Arc<crate::host::EmbeddedEstopNotifier>>,
    shutdown: Option<Arc<AtomicBool>>,
    #[cfg(test)]
    on_before_sync: Option<Arc<dyn Fn() + Send + Sync>>,
    #[cfg(test)]
    on_commit_dir_sync: Option<CommitDirSyncHook>,
}

impl ClearEstopVerb {
    /// Build `clear-estop` over the shared daemon e-stop lease.
    pub fn new(lease: EstopLease) -> Self {
        ClearEstopVerb {
            lease,
            rcpd: None,
            estop_notifier: None,
            shutdown: None,
            #[cfg(test)]
            on_before_sync: None,
            #[cfg(test)]
            on_commit_dir_sync: None,
        }
    }

    /// Wire the daemon's rcpd e-stop coordinator so clearing the ops latch also
    /// cancels any pre-clear `estop` retries and sends `estop_clear` to rcpd.
    pub(crate) fn with_rcpd_estop(mut self, rcpd: Arc<RcpdEstop>) -> Self {
        self.rcpd = Some(rcpd);
        self
    }

    /// Wire a synchronized embedded host e-stop notifier.
    pub(crate) fn with_estop_notifier(
        mut self,
        notifier: Arc<crate::host::EmbeddedEstopNotifier>,
    ) -> Self {
        self.estop_notifier = Some(notifier);
        self
    }

    /// Wire a host shutdown flag; once set, `clear-estop` is refused before
    /// modifying the latch or syncing downstream targets.
    pub(crate) fn with_shutdown_flag(mut self, shutdown: Arc<AtomicBool>) -> Self {
        self.shutdown = Some(shutdown);
        self
    }

    #[cfg(test)]
    pub(crate) fn with_on_before_sync_for_test(
        mut self,
        hook: impl Fn() + Send + Sync + 'static,
    ) -> Self {
        self.on_before_sync = Some(Arc::new(hook));
        self
    }

    #[cfg(test)]
    pub(crate) fn with_on_commit_dir_sync_for_test(
        mut self,
        hook: impl Fn(&std::path::Path) -> std::io::Result<()> + Send + Sync + 'static,
    ) -> Self {
        self.on_commit_dir_sync = Some(Arc::new(hook));
        self
    }

    fn reengage_memory_and_downstream(
        &self,
        staged: &crate::estop_lease::StagedClear,
    ) -> Option<u64> {
        if !staged.outcome.was_engaged && !staged.has_recovery_bytes() {
            return None;
        }
        let actor = staged
            .outcome
            .previous_by
            .as_deref()
            .unwrap_or("persisted-latch:shutdown-rollback");
        let (_, engage_gen) = self.lease.engage_in_memory(actor);
        // Notify the embedded safety-gate hook and rcpd before disk I/O so
        // the restored stop is delivered immediately while preserving
        // latch_io -> lease lock ordering.
        if let Some(notifier) = &self.estop_notifier {
            notifier.sync();
        }
        if let Some(rcpd) = &self.rcpd {
            rcpd.send_startup(actor, engage_gen);
        }
        Some(engage_gen)
    }

    fn abort_staged_clear(&self, staged: &crate::estop_lease::StagedClear) -> CerudError {
        if let Some(engage_gen) = self.reengage_memory_and_downstream(staged) {
            if let Err(err) = self.lease.restore_staged_latch(staged, engage_gen) {
                return CerudError::Verb(
                    cerulion_msgio::text::VerbError::Internal(format!(
                        "the host is shutting down; refusing clear-estop, and failed to persist restored e-stop latch: {err}"
                    ))
                    .to_classed(),
                );
            }
        }
        crate::act_verbs::shutdown_refusal(verbs::CLEAR_ESTOP)
    }
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct ClearEstopArgs {
    reason: Option<String>,
}

impl VerbHandler for ClearEstopVerb {
    fn name(&self) -> &'static str {
        verbs::CLEAR_ESTOP
    }

    fn is_mutating(&self) -> bool {
        true
    }

    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(requires_caller(verbs::CLEAR_ESTOP))
    }

    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
            return Err(crate::act_verbs::shutdown_refusal(verbs::CLEAR_ESTOP));
        }
        let clearer = caller_device_key(caller)?;
        let parsed: ClearEstopArgs = if args.is_null() {
            ClearEstopArgs { reason: None }
        } else {
            serde_json::from_value(args.clone()).map_err(|err| {
                CerudError::Verb(
                    cerulion_msgio::text::VerbError::Usage(format!(
                        "invalid clear-estop args: {err}"
                    ))
                    .to_classed(),
                )
            })?
        };
        // Validate the trimmed reason against rcpd's Unicode character limit
        // BEFORE clearing either latch so remoted and rcpd never split state.
        let reason = parsed.reason.as_deref().map(str::trim).unwrap_or("");
        if reason.chars().count() > crate::rcp::ESTOP_REASON_MAX_CHARS {
            return Err(CerudError::Verb(
                cerulion_msgio::text::VerbError::Usage(format!(
                    "invalid clear-estop args: reason exceeds {} characters",
                    crate::rcp::ESTOP_REASON_MAX_CHARS
                ))
                .to_classed(),
            ));
        }
        let map_clear_err = |err: RemotedError| match err {
            RemotedError::EstopClearOvertaken | RemotedError::EstopClearShuttingDown => {
                CerudError::Verb(
                    cerulion_msgio::text::VerbError::Unavailable(err.to_string()).to_classed(),
                )
            }
            _ => CerudError::Verb(
                cerulion_msgio::text::VerbError::Internal(err.to_string()).to_classed(),
            ),
        };
        let (outcome, rcpd_status) = if self.shutdown.is_none() {
            // No shutdown flag wired: preserve the original clear-estop path
            // with no `.clearing` staging across downstream syncs.
            let outcome = self.lease.clear().map_err(map_clear_err)?;
            if let Some(notifier) = &self.estop_notifier {
                notifier.sync();
            }
            let rcpd_status = self
                .rcpd
                .as_ref()
                .map(|rcpd| rcpd.clear_sync(&clearer, reason, outcome.seen_seq, &self.lease));
            (outcome, rcpd_status)
        } else if self.estop_notifier.is_none() && self.rcpd.is_none() {
            // Shutdown flag wired, no downstream syncs: single commit point
            // under latch_io + lease.
            let outcome = self
                .lease
                .clear_with_shutdown(self.shutdown.as_deref())
                .map_err(map_clear_err)?;
            (outcome, None)
        } else {
            // Stage `estop.latch` -> `estop.latch.clearing` (fail-closed on
            // startup) while downstream syncs run, then unlink at one commit
            // point under `latch_io` or restore the exact original latch bytes.
            let staged = self
                .lease
                .begin_staged_clear(self.shutdown.as_deref())
                .map_err(map_clear_err)?;
            #[cfg(test)]
            if let Some(hook) = &self.on_before_sync {
                hook();
            }
            if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
                return Err(self.abort_staged_clear(&staged));
            }
            if let Some(notifier) = &self.estop_notifier {
                notifier.sync();
                if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
                    return Err(self.abort_staged_clear(&staged));
                }
            }
            let rcpd_status = if let Some(rcpd) = &self.rcpd {
                if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
                    return Err(self.abort_staged_clear(&staged));
                }
                let status =
                    rcpd.clear_sync(&clearer, reason, staged.outcome.seen_seq, &self.lease);
                if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
                    return Err(self.abort_staged_clear(&staged));
                }
                Some(status)
            } else {
                None
            };
            let commit_res = {
                #[cfg(test)]
                {
                    if let Some(hook) = &self.on_commit_dir_sync {
                        self.lease.commit_staged_clear_with_sync_dir(
                            &staged,
                            self.shutdown.as_deref(),
                            |dir| hook(dir),
                        )
                    } else {
                        self.lease
                            .commit_staged_clear(&staged, self.shutdown.as_deref())
                    }
                }
                #[cfg(not(test))]
                {
                    self.lease
                        .commit_staged_clear(&staged, self.shutdown.as_deref())
                }
            };
            match commit_res {
                Ok(()) => {}
                Err(RemotedError::EstopClearShuttingDown) => {
                    return Err(self.abort_staged_clear(&staged));
                }
                Err(err @ RemotedError::EstopLatchIo(_)) => {
                    // Disk latch was restored inside commit_staged_clear;
                    // re-engage memory and downstream targets so memory and
                    // disk stay consistent.
                    let _ = self.reengage_memory_and_downstream(&staged);
                    return Err(map_clear_err(err));
                }
                Err(
                    err @ (RemotedError::EstopClearOvertaken | RemotedError::EstopLatchPoisoned),
                ) => {
                    // Clean up a stale `.clearing` marker only if `estop.latch`
                    // already exists, and re-sync the embedded hook if the
                    // latch holds so downstream never stays cleared.
                    self.lease.cleanup_stale_clearing_marker_if_latched();
                    if self.lease.holds() {
                        if let Some(notifier) = &self.estop_notifier {
                            notifier.sync();
                        }
                    }
                    return Err(map_clear_err(err));
                }
                Err(err) => return Err(map_clear_err(err)),
            }
            (staged.outcome, rcpd_status)
        };
        tracing::warn!(
            by = %caller.id,
            was_engaged = outcome.was_engaged,
            previous_by = ?outcome.previous_by,
            "cerulion_remoted: e-stop CLEARED"
        );
        let mut reply = serde_json::json!({
            "cleared": true,
            "was_engaged": outcome.was_engaged,
            "by": caller.id,
        });
        if let Some(status) = rcpd_status {
            reply["rcpd_cleared"] = serde_json::Value::Bool(status.cleared);
            if let Some(err) = status.error {
                reply["rcpd_error"] = serde_json::Value::String(err);
            }
        }
        Ok(reply)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerud::lease::ControlLease;

    #[test]
    fn caller_device_key_requires_auth_and_a_32_byte_hex_id() {
        let key = [7u8; 32];
        assert_eq!(
            caller_device_key(&CallerIdentity::verified(hex::encode(key))).unwrap(),
            key
        );
        // Unauthenticated → loud refusal even with a valid-looking id.
        assert!(caller_device_key(&CallerIdentity {
            id: hex::encode(key),
            authenticated: false,
        })
        .is_err());
        // Authenticated but not a 32-byte key → refusal.
        assert!(caller_device_key(&CallerIdentity::verified("local-dev")).is_err());
        assert!(caller_device_key(&CallerIdentity::verified(hex::encode([1u8; 33]))).is_err());
    }

    #[test]
    fn principal_kind_field_parses_or_defaults_to_human() {
        assert_eq!(
            principal_kind_field(&serde_json::json!({})).unwrap(),
            PrincipalKind::Human
        );
        assert_eq!(
            principal_kind_field(&serde_json::json!({ "principal_kind": "human" })).unwrap(),
            PrincipalKind::Human
        );
        assert_eq!(
            principal_kind_field(&serde_json::json!({ "principal_kind": "machine" })).unwrap(),
            PrincipalKind::Machine
        );
        assert!(principal_kind_field(&serde_json::json!({ "principal_kind": "robot" })).is_err());
    }

    #[test]
    fn from_postcard_hex_rejects_bad_hex_and_non_postcard_bytes_loudly() {
        // Bad hex → a loud, fail-closed verb error (never fail-open).
        let bad_hex = PresentationWire::from_postcard_hex("zz!!not-hex").unwrap_err();
        assert!(bad_hex.to_string().contains("not valid hex"), "{bad_hex}");
        // Valid hex, but not a postcard-encoded presentation → decode error.
        let not_postcard =
            PresentationWire::from_postcard_hex(&hex::encode([0xffu8; 8])).unwrap_err();
        assert!(
            not_postcard.to_string().contains("did not decode"),
            "{not_postcard}"
        );
    }

    #[test]
    fn code_pair_start_without_an_armed_code_is_a_loud_verb_error() {
        // Never fail-open: a code-pair-start with no armed guest code refuses.
        let sessions = SharedCodePairSessions::new();
        let err = sessions
            .start([1u8; 32], PublicKey([2u8; 32]), b"msg1", 0)
            .unwrap_err();
        assert!(
            err.to_string().contains("no code pairing is armed"),
            "{err}"
        );
    }

    #[test]
    fn requires_caller_is_a_loud_fail_closed_error_for_each_bootstrap_verb() {
        // The caller-less `execute` of a bootstrap verb is a loud, fail-closed trap
        // (production always dispatches via `execute_with_caller`). Test it on the
        // e-stop verb (it needs only a lease, no trust store).
        let lease = Arc::new(Mutex::new(ControlLease::with_default_window()));
        let v = EngageEstopVerb::new(EstopLease::new(lease));
        let err = v.execute(&serde_json::json!({})).unwrap_err();
        let msg = err.to_string();
        assert!(msg.contains("caller-bound bootstrap verb"), "{msg}");
        assert!(msg.contains("execute_with_caller"), "{msg}");
    }

    #[test]
    fn clear_estop_rolls_back_latch_and_notifier_if_shutdown_arrives_before_sync() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        let caller = CallerIdentity::verified(hex::encode([0x33u8; 32]));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());

        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        // Baseline: clear completes fully before shutdown and returns Ok.
        lease.engage_with_reason(&caller.id, "pre-shutdown test");
        notifier.sync();
        let verb_ok = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag());
        let ok = verb_ok
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap();
        assert_eq!(ok["cleared"], true);
        assert_eq!(ok["was_engaged"], true);
        assert!(!lease.holds());
        assert!(!latch_path.exists());
        assert_eq!(*observed.lock().unwrap(), vec![true, false]);

        // Re-engage, then trigger shutdown in the window after staging and
        // before notifier sync: latch must roll back in memory and on disk with
        // the exact original latch bytes preserved, and the notifier must stay
        // engaged (true).
        observed.lock().unwrap().clear();
        lease.engage_with_reason(&caller.id, "pre-sync shutdown test");
        let original_bytes = std::fs::read(&latch_path).unwrap();
        notifier.sync();
        assert!(lease.holds());
        assert!(latch_path.exists());

        let gate_for_hook = gate.clone();
        let verb_race = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag())
            .with_on_before_sync_for_test(move || {
                gate_for_hook.request();
            });
        let err = verb_race
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap_err();
        assert!(
            err.to_string()
                .contains("the host is shutting down; refusing clear-estop"),
            "unexpected error: {err}"
        );
        assert!(
            lease.holds(),
            "in-memory e-stop must be restored when shutdown aborts clear before sync"
        );
        assert_eq!(
            std::fs::read(&latch_path).unwrap(),
            original_bytes,
            "estop.latch must preserve exact original bytes (actor, reason, timestamp) on rollback"
        );
        assert_eq!(
            *observed.lock().unwrap(),
            vec![true, true],
            "estop hook must never observe false when clear rolls back on shutdown"
        );
    }

    #[test]
    fn clear_estop_rolls_back_when_shutdown_arrives_during_notifier_sync() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        let caller = CallerIdentity::verified(hex::encode([0x34u8; 32]));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());

        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let gate_for_hook = gate.clone();
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| {
                seen.lock().unwrap().push(engaged);
                // Simulate shutdown arriving while notifier.sync() is executing
                // the false transition.
                if !engaged {
                    gate_for_hook.request();
                }
            }),
        ));

        lease.engage_with_reason(&caller.id, "notifier sync window test");
        notifier.sync();
        assert!(lease.holds());
        assert!(latch_path.exists());

        let verb = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag());
        let err = verb
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap_err();
        assert!(
            err.to_string()
                .contains("the host is shutting down; refusing clear-estop"),
            "unexpected error: {err}"
        );
        assert!(lease.holds(), "in-memory e-stop must be rolled back");
        assert!(latch_path.exists(), "estop.latch must be restored on disk");
        let transitions = observed.lock().unwrap().clone();
        assert_eq!(
            transitions,
            vec![true, false, true],
            "hook must end in engaged (true) state after shutdown rollback"
        );
    }

    #[cfg(unix)]
    #[test]
    fn clear_estop_rollback_surfaces_persist_failure_while_notifying_hook() {
        use std::os::unix::fs::PermissionsExt;

        let dir = tempfile::tempdir().unwrap();
        let latch_dir = dir.path().join("latch_state");
        std::fs::create_dir(&latch_dir).unwrap();
        let latch_path = latch_dir.join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        let caller = CallerIdentity::verified(hex::encode([0x35u8; 32]));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());

        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        lease.engage_with_reason(&caller.id, "rollback persist failure test");
        notifier.sync();
        observed.lock().unwrap().clear();

        let gate_for_hook = gate.clone();
        let latch_dir_for_hook = latch_dir.clone();
        let verb = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag())
            .with_on_before_sync_for_test(move || {
                std::fs::set_permissions(
                    &latch_dir_for_hook,
                    std::fs::Permissions::from_mode(0o500),
                )
                .unwrap();
                gate_for_hook.request();
            });
        let err = verb
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap_err();
        std::fs::set_permissions(&latch_dir, std::fs::Permissions::from_mode(0o700)).unwrap();

        let msg = err.to_string();
        assert!(
            msg.contains("internal:") && msg.contains("failed to persist restored e-stop latch"),
            "persist failure during rollback must surface loudly: {msg}"
        );
        assert!(lease.holds(), "in-memory latch must remain engaged");
        assert_eq!(
            *observed.lock().unwrap(),
            vec![true],
            "embedded hook must still receive restored stop even when disk persist fails"
        );
    }

    #[test]
    fn clear_estop_rolls_back_when_shutdown_arrives_during_commit_dir_sync() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        let caller = CallerIdentity::verified(hex::encode([0x36u8; 32]));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());

        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        lease.engage_with_reason(&caller.id, "commit dir sync shutdown test");
        let original_bytes = std::fs::read(&latch_path).unwrap();
        notifier.sync();
        assert!(lease.holds());
        assert!(latch_path.exists());

        let gate_for_sync = gate.clone();
        let verb = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag())
            .with_on_commit_dir_sync_for_test(move |parent| {
                // Shutdown arrives after `.clearing` was unlinked, during parent-dir sync.
                gate_for_sync.request();
                crate::private_file::sync_parent_dir(parent)
            });
        let err = verb
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap_err();
        assert!(
            err.to_string()
                .contains("the host is shutting down; refusing clear-estop"),
            "unexpected error: {err}"
        );
        assert!(
            lease.holds(),
            "in-memory latch must be restored when shutdown arrives during commit dir sync"
        );
        assert_eq!(
            std::fs::read(&latch_path).unwrap(),
            original_bytes,
            "estop.latch must be restored with exact original bytes"
        );
        assert_eq!(
            *observed.lock().unwrap(),
            vec![true, false, true],
            "embedded hook must end in engaged (true) state"
        );
    }

    #[test]
    fn clear_estop_reengages_memory_and_hook_when_commit_dir_sync_fails() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        let caller = CallerIdentity::verified(hex::encode([0x37u8; 32]));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());

        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        lease.engage_with_reason(&caller.id, "commit dir sync io failure test");
        let original_bytes = std::fs::read(&latch_path).unwrap();
        notifier.sync();

        let verb = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag())
            .with_on_commit_dir_sync_for_test(|_| {
                Err(std::io::Error::other("simulated commit fsync error"))
            });
        let err = verb
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap_err();
        assert!(
            err.to_string().contains("simulated commit fsync error"),
            "unexpected error: {err}"
        );
        assert!(
            lease.holds(),
            "in-memory latch must be re-engaged when commit dir sync fails"
        );
        assert_eq!(
            std::fs::read(&latch_path).unwrap(),
            original_bytes,
            "estop.latch must be restored with exact original bytes on dir sync failure"
        );
        assert_eq!(
            *observed.lock().unwrap(),
            vec![true, false, true],
            "embedded hook must end in engaged (true) state after dir sync failure"
        );
    }

    #[test]
    fn clear_estop_without_shutdown_flag_uses_original_path_and_leaves_no_marker() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let clearing_path = dir.path().join("estop.latch.clearing");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        let caller = CallerIdentity::verified(hex::encode([0x38u8; 32]));
        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let clearing_seen_during_hook = Arc::new(AtomicBool::new(false));
        let clearing_seen_flag = Arc::clone(&clearing_seen_during_hook);
        let clearing_path_for_hook = clearing_path.clone();
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| {
                if !engaged && clearing_path_for_hook.exists() {
                    clearing_seen_flag.store(true, std::sync::atomic::Ordering::Release);
                }
                seen.lock().unwrap().push(engaged);
            }),
        ));

        lease.engage_with_reason(&caller.id, "no shutdown flag test");
        notifier.sync();
        assert!(lease.holds());
        assert!(latch_path.exists());

        // No shutdown flag wired -> original clear path (no `.clearing` staging).
        let verb = ClearEstopVerb::new(lease.clone()).with_estop_notifier(Arc::clone(&notifier));
        let ok = verb
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap();
        assert_eq!(ok["cleared"], true);
        assert_eq!(ok["was_engaged"], true);
        assert!(!lease.holds());
        assert!(!latch_path.exists());
        assert!(!clearing_path.exists());
        assert!(
            !clearing_seen_during_hook.load(std::sync::atomic::Ordering::Acquire),
            "no-shutdown clear must not leave .clearing marker staged during notifier sync"
        );
        assert_eq!(*observed.lock().unwrap(), vec![true, false]);
    }

    #[test]
    fn concurrent_staged_clears_serialize_cleanly_with_consistent_disk_and_memory() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let clearing_path = dir.path().join("estop.latch.clearing");
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        let caller = CallerIdentity::verified(hex::encode([0x39u8; 32]));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());
        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        lease.engage_with_reason(&caller.id, "concurrent staged clear test");
        let original_bytes = std::fs::read(&latch_path).unwrap();
        notifier.sync();

        let (staged_tx, staged_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel();
        let release_rx = Arc::new(Mutex::new(Some(release_rx)));
        let gate_for_t1 = gate.clone();
        let verb1 = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag())
            .with_on_before_sync_for_test(move || {
                let _ = staged_tx.send(());
                if let Some(rx) = release_rx.lock().unwrap().take() {
                    let _ = rx.recv_timeout(std::time::Duration::from_secs(5));
                }
                // Abort thread 1 for shutdown while thread 2 is serialized on clear_tx.
                gate_for_t1.request();
            });
        let verb2 = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag());

        let caller1 = caller.clone();
        let t1 =
            std::thread::spawn(move || verb1.execute_with_caller(&caller1, &serde_json::json!({})));

        // Wait until thread 1 holds `StagedClear` (and `.clearing` is on disk).
        staged_rx
            .recv_timeout(std::time::Duration::from_secs(5))
            .unwrap();
        assert!(clearing_path.exists());

        // Start thread 2 while thread 1 is staged; thread 2 passes its entry
        // check (shutdown still false) and blocks on `clear_tx`.
        let (t2_started_tx, t2_started_rx) = std::sync::mpsc::channel();
        let caller2 = caller.clone();
        let t2 = std::thread::spawn(move || {
            let _ = t2_started_tx.send(());
            verb2.execute_with_caller(&caller2, &serde_json::json!({}))
        });
        t2_started_rx
            .recv_timeout(std::time::Duration::from_secs(5))
            .unwrap();

        // Release thread 1: it aborts for shutdown, restores `estop.latch`, and
        // releases `clear_tx`, then thread 2 wakes and refuses for shutdown.
        let _ = release_tx.send(());

        let err1 = t1.join().unwrap().unwrap_err();
        let err2 = t2.join().unwrap().unwrap_err();
        assert!(
            err1.to_string()
                .contains("the host is shutting down; refusing clear-estop"),
            "t1 unexpected error: {err1}"
        );
        assert!(
            err2.to_string()
                .contains("the host is shutting down; refusing clear-estop"),
            "t2 unexpected error: {err2}"
        );
        assert!(lease.holds(), "in-memory latch must remain engaged");
        assert_eq!(
            std::fs::read(&latch_path).unwrap(),
            original_bytes,
            "estop.latch must keep original bytes"
        );
        assert!(
            !clearing_path.exists(),
            "no stale .clearing marker may remain"
        );
    }

    #[test]
    fn abort_staged_clear_restores_orphan_clearing_marker_even_when_memory_was_clear() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let clearing_path = dir.path().join("estop.latch.clearing");
        // Start with clear memory (no latch files at open).
        let lease = EstopLease::open(
            Arc::new(Mutex::new(ControlLease::with_default_window())),
            latch_path.clone(),
            RemotedClock::fixed(1_000_000_000),
        );
        assert!(!lease.holds());

        // Plant an orphan `.clearing` marker on disk while memory is clear.
        let marker_bytes =
            br#"{"schema_version":1,"engaged_at_unix_ms":1000,"reason":"orphan","actor":"op-a"}"#
                .to_vec();
        std::fs::write(&clearing_path, &marker_bytes).unwrap();

        let caller = CallerIdentity::verified(hex::encode([0x3au8; 32]));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());
        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(crate::host::EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        let gate_for_hook = gate.clone();
        let verb = ClearEstopVerb::new(lease.clone())
            .with_estop_notifier(Arc::clone(&notifier))
            .with_shutdown_flag(gate.flag())
            .with_on_before_sync_for_test(move || {
                gate_for_hook.request();
            });
        let err = verb
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap_err();
        assert!(
            err.to_string()
                .contains("the host is shutting down; refusing clear-estop"),
            "unexpected error: {err}"
        );
        assert!(
            lease.holds(),
            "in-memory latch must be engaged to match restored marker"
        );
        assert_eq!(
            std::fs::read(&latch_path).unwrap(),
            marker_bytes,
            "orphan .clearing marker must be restored to estop.latch"
        );
        assert!(
            !clearing_path.exists(),
            ".clearing marker must not be left behind"
        );
        assert_eq!(
            *observed.lock().unwrap(),
            vec![true],
            "embedded hook must be synced to engaged"
        );
    }
}
