// SPDX-License-Identifier: AGPL-3.0-only
//! The pure [`PairingAuthorizer`] — the deny-by-default accept gate.
//!
//! It implements `cerud::authz::Authorizer`, so cerud's ops server re-checks
//! every verb through it. On each decision it:
//!
//! 1. requires the caller be **transport-authenticated** with a parseable
//!    32-byte device key (the iroh transport yields `verified(remote_id_hex)`);
//! 2. maps that device key to an account via the [`DeviceAccountIndex`] side-map
//!    (established pairings never re-run the full chain per connect; the
//!    access row is truth, [`TrustStore::is_allowed`]);
//! 3. applies the per-verb policy below.
//!
//! ## The verb → capability table (the sacred security surface)
//!
//! | Verb(s) | Class | Requirement |
//! |---|---|---|
//! | `claim` / `pair` / `present-grant` / `code-pair` | **Bootstrap** | Exempt from the access list — self-gates in the handler (chassis secret / a valid cert chain / an owner-signed grant / a `CpaceConfirmed`). Admissible for any authed key; on an UNCLAIMED robot only `claim` is admissible. |
//! | `engage-estop` | **E-stop floor** | Any PAIRED account, regardless of scope (`cerud::lease` — any paired session, always wins). |
//! | `inventory` / `log-tail` | Normal | `CAP_OBSERVE` (role ≥ `VIEWER`) — read-only observation. |
//! | `restart` / `deploy` | Normal | Role ≥ `OPERATOR` (a lifecycle mutation; no fine-grained cap models it, so the role IS the gate). |
//! | `teleop` | Normal | `CAP_TELEOP` AND role ≥ `OPERATOR` — actuation. |
//! | `cloud-access` | Normal | Role `OWNER`; the handler also requires a non-cloud owner row. |
//! | `shell` / `exec` / `remote-shell-policy` | Normal | Owner tier. Sessions additionally require the effective shell policy. |
//! | `clear-estop` | **NonCloud** | Role `OPERATOR` or higher, and never a row whose principal is cloud, whatever the allow-from-cloud switch says. |
//! | `estop-status` | Normal | `CAP_OBSERVE` and role `VIEWER` or higher: read the e-stop latch. |
//! | `topic-publish` / `service-call` | Normal | `CAP_TELEOP` AND role ≥ `OPERATOR`: act on the robot's shared memory (`act_verbs`). |
//! | `topic-snapshot` / `topic-echo-once` | Normal | `CAP_OBSERVE` (role ≥ `VIEWER`): read one frame. |
//! | `acquire-lease` / `renew-lease` / `release-lease` | Normal | `CAP_TELEOP` AND role ≥ `OPERATOR`: control lease lifecycle (preemption in `acquire-lease` additionally requires `OWNER`). |
//! | `lease-status` | Normal | `CAP_OBSERVE` (role ≥ `VIEWER`): read the current control lease state. |
//! | *any other* | — | **DENY** (deny-by-default; an unclassified verb is refused, never fail-open — a new mutating verb must be classified here). |
//!
//! Before the class is consulted, a key whose access is
//! [`KeyAccess::CloudRefused`] (a cloud row while the allow-from-cloud switch
//! is OFF) is denied for every verb, bootstrap and e-stop included.
//!
//! A **NonCloud** verb is decided as a Normal one, with one more deny: an
//! allowed row whose principal is [`PrincipalKind::Cloud`] is refused before
//! its role and capabilities are read. The row comes from the same locked
//! read as the access state ([`SharedTrust::snapshot_row_for_key`]). With the
//! switch OFF a cloud row is already [`KeyAccess::CloudRefused`], so the
//! refusal names the switch; with it ON the refusal names the principal.
//!
//! "Role ≥ X" means numerically ≤ X's value — a lower `Role` value is higher
//! privilege (`OWNER=1 < OPERATOR=2 < VIEWER=3`).
//!
//! ## Accept-time plane routing
//!
//! [`PairingAuthorizer::classify_accept`] is the accept gate for the three ALPNs:
//! the ops plane admits a paired key to the full surface and an unpaired /
//! unclaimed key to the bootstrap surface only; the wire plane refuses an
//! unpaired peer outright (catalog/demand require a paired `CAP_OBSERVE` account
//! — the `cerulion_q` marker).
//! The rcp plane admits only a paired key on the access list, and
//! [`crate::rcp`] checks each MCP message it carries.

use cerud::authz::{Authorizer, AuthzDecision};
use cerud::transport::CallerIdentity;
use cerulion_core::transport::demand_authorizer::{
    DemandAuthorizer, DemandDecision, DemandSubject,
};
use cerulion_pairing::format::{PrincipalKind, Role, Scope};
use cerulion_pairing::verify::TrustStore;

use std::sync::Arc;

use crate::device_index::DeviceAccountIndex;
use crate::shell_policy::ShellPolicy;
use crate::trust::{KeyAccess, SharedTrust};
use crate::verbs;

/// The security classification of an ops verb (the sacred table above).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum VerbClass {
    /// Bootstrap verbs: exempt from the access-list check (self-gate in the
    /// handler). On an unclaimed robot only `claim` is admissible.
    Bootstrap,
    /// The e-stop permission floor: any paired account, regardless of scope.
    EstopFloor,
    /// A normal verb, gated on the access list AND this requirement.
    Normal(AccessRequirement),
    /// A normal verb that is also refused to an allowed row whose principal
    /// is [`PrincipalKind::Cloud`], whether the allow-from-cloud switch is ON
    /// or OFF.
    NonCloud(AccessRequirement),
}

/// The access requirement for a normal verb: ALL `required_caps` bits must be
/// present in the account's scope AND its role must be at least as privileged as
/// `max_role` (numerically ≤ — lower [`Role`] value = higher privilege).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct AccessRequirement {
    required_caps: u64,
    max_role: Role,
}

/// Classify a verb. `None` = unclassified → deny-by-default: a new verb
/// (especially a mutating one) is refused until it is classified here, never
/// fail-open.
fn classify_verb(verb: &str) -> Option<VerbClass> {
    Some(match verb {
        verbs::CLAIM
        | verbs::PAIR
        | verbs::PRESENT_GRANT
        | verbs::CODE_PAIR_START
        | verbs::CODE_PAIR_FINISH => VerbClass::Bootstrap,
        verbs::ENGAGE_ESTOP => VerbClass::EstopFloor,
        verbs::CLEAR_ESTOP => VerbClass::NonCloud(AccessRequirement {
            required_caps: 0,
            max_role: Role::OPERATOR,
        }),
        verbs::ESTOP_STATUS => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_OBSERVE,
            max_role: Role::VIEWER,
        }),
        verbs::INVENTORY | verbs::LOG_TAIL => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_OBSERVE,
            max_role: Role::VIEWER,
        }),
        verbs::RESTART | verbs::DEPLOY => VerbClass::Normal(AccessRequirement {
            required_caps: 0,
            max_role: Role::OPERATOR,
        }),
        verbs::SHELL | verbs::EXEC | verbs::REMOTE_SHELL_POLICY => {
            VerbClass::Normal(AccessRequirement {
                required_caps: 0,
                max_role: Role::OWNER,
            })
        }
        verbs::TELEOP => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_TELEOP,
            max_role: Role::OPERATOR,
        }),
        // Owner-only robot setting; the handler also requires the caller's
        // account to be the claimed owner through a non-cloud row.
        verbs::CLOUD_ACCESS => VerbClass::Normal(AccessRequirement {
            required_caps: 0,
            max_role: Role::OWNER,
        }),
        crate::act_verbs::TOPIC_PUBLISH => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_TELEOP,
            max_role: Role::OPERATOR,
        }),
        crate::act_verbs::SERVICE_CALL => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_TELEOP,
            max_role: Role::OPERATOR,
        }),
        crate::act_verbs::TOPIC_SNAPSHOT => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_OBSERVE,
            max_role: Role::VIEWER,
        }),
        crate::act_verbs::TOPIC_ECHO_ONCE => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_OBSERVE,
            max_role: Role::VIEWER,
        }),
        verbs::ACQUIRE_LEASE | verbs::RENEW_LEASE | verbs::RELEASE_LEASE => {
            VerbClass::Normal(AccessRequirement {
                required_caps: Scope::CAP_TELEOP,
                max_role: Role::OPERATOR,
            })
        }
        verbs::LEASE_STATUS => VerbClass::Normal(AccessRequirement {
            required_caps: Scope::CAP_OBSERVE,
            max_role: Role::VIEWER,
        }),
        _ => return None,
    })
}

/// The accept-time routing decision for one incoming connection (per ALPN).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(tag = "decision", rename_all = "snake_case")]
pub enum AcceptDecision {
    /// Ops plane, full surface (a paired, allowed key). Per-verb authz still runs
    /// downstream in the ops server.
    OpsAdmit,
    /// Ops plane, bootstrap surface only (an unpaired key or an unclaimed robot).
    /// The ops server admits only the self-gating bootstrap verbs.
    OpsBootstrapOnly,
    /// Wire plane admitted (a paired `CAP_OBSERVE` account).
    WireAdmit,
    /// Rcp plane admitted (a paired key whose account is on the access list).
    /// Every message is still checked per MCP method in [`crate::rcp`].
    RcpAdmit,
    /// Refused outright (wire plane, unpaired/unclaimed) — close, serve nothing.
    Refuse {
        /// The diagnosable reason.
        reason: String,
    },
    /// An ALPN the daemon does not serve — close.
    UnknownAlpn {
        /// The negotiated ALPN bytes.
        alpn: Vec<u8>,
    },
}

/// The deny-by-default accept gate over the LIVE trust store + the side-map.
///
/// The reads here never mutate; they observe the SAME [`SharedTrust`] the pairing
/// bootstrap verbs mutate, so a `claim` / `pair` / `code-pair` takes
/// effect at the very next accept WITHOUT a daemon restart (the always-on
/// contract). Every decision reads the claimed flag + the key's access state under
/// ONE lock ([`SharedTrust::snapshot_for_key`], or
/// [`SharedTrust::snapshot_row_for_key`] for a NonCloud verb) so it never observes
/// a torn view.
#[cfg(any(test, feature = "test-seam"))]
pub(crate) type EngageAuthzHoldForTest = Arc<
    std::sync::Mutex<
        Option<(
            tokio::sync::oneshot::Sender<()>,
            std::sync::mpsc::Receiver<()>,
        )>,
    >,
>;

#[derive(Debug)]
pub struct PairingAuthorizer {
    shared: SharedTrust,
    shell_policy: Option<Arc<ShellPolicy>>,
    #[cfg(any(test, feature = "test-seam"))]
    hold_engage_authz_for_test: Option<EngageAuthzHoldForTest>,
}

impl PairingAuthorizer {
    /// Build the authorizer over an owned trust store + device→account side-map,
    /// wrapping them in a fresh read-only [`SharedTrust`] (empty MAC key — the
    /// pure-authz shape that never persists). Preserved for the decision-matrix
    /// tests; the daemon uses [`PairingAuthorizer::from_shared`] so the authorizer
    /// and the pairing verbs share ONE live handle.
    pub fn new(store: TrustStore, index: DeviceAccountIndex) -> Self {
        PairingAuthorizer::from_shared(SharedTrust::new(store, index, Vec::new()))
    }

    /// Build the authorizer over an existing LIVE [`SharedTrust`] handle — the
    /// daemon path, so the accept gate reads the state the pairing verbs write.
    pub fn from_shared(shared: SharedTrust) -> Self {
        PairingAuthorizer {
            shared,
            shell_policy: None,
            #[cfg(any(test, feature = "test-seam"))]
            hold_engage_authz_for_test: None,
        }
    }

    /// Test seam: hold the next `engage-estop` authorization before verb entry.
    #[cfg(any(test, feature = "test-seam"))]
    pub(crate) fn with_hold_engage_authz_for_test(
        mut self,
        hold: Option<EngageAuthzHoldForTest>,
    ) -> Self {
        self.hold_engage_authz_for_test = hold;
        self
    }

    /// Attach the same durable policy handle used by the owner setting verb.
    pub fn with_shell_policy(mut self, policy: Arc<ShellPolicy>) -> Self {
        self.shell_policy = Some(policy);
        self
    }

    /// Authorize one `(caller, verb)` against identity, scope and live policy.
    pub fn authorize_verb(&self, caller: &CallerIdentity, verb: &str) -> AuthzDecision {
        #[cfg(any(test, feature = "test-seam"))]
        if verb == verbs::ENGAGE_ESTOP {
            if let Some(hold) = &self.hold_engage_authz_for_test {
                let pair = hold
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .take();
                if let Some((entered, release)) = pair {
                    let _ = entered.send(());
                    let _ = release.recv();
                }
            }
        }
        let decision = self.authorize_identity_scope(caller, verb);
        if matches!(decision, AuthzDecision::Allow)
            && matches!(verb, verbs::SHELL | verbs::EXEC)
            && !self
                .shell_policy
                .as_ref()
                .is_some_and(|policy| policy.allowed())
        {
            return AuthzDecision::deny("remote shell is disabled by the robot policy".to_string());
        }
        decision
    }

    fn authorize_identity_scope(&self, caller: &CallerIdentity, verb: &str) -> AuthzDecision {
        // 1. Classify the verb. Unclassified → deny-by-default.
        let class = match classify_verb(verb) {
            Some(c) => c,
            None => {
                return AuthzDecision::deny(format!(
                    "verb '{verb}' is not classified by the PairingAuthorizer; \
                     deny-by-default (add it to the verb → capability table)"
                ))
            }
        };

        // 2. Require a transport-authenticated, parseable 32-byte device key.
        let device_key = match authed_device_key(caller) {
            Some(k) => k,
            None => {
                return AuthzDecision::deny(format!(
                    "caller '{}' is not transport-authenticated (or its id is not a \
                     32-byte device key); the remote plane admits only TLS-authed \
                     iroh peers",
                    caller.id
                ))
            }
        };

        // 3. One torn-free read of (claimed, access) for this key. A NonCloud
        // verb also takes the allowing row's principal from the same read.
        let (claimed, access, principal) = match class {
            VerbClass::NonCloud(_) => {
                let (claimed, access, row) = self.shared.snapshot_row_for_key(&device_key);
                (claimed, access, row.map(|row| row.principal_kind))
            }
            _ => {
                let (claimed, access) = self.shared.snapshot_for_key(&device_key);
                (claimed, access, None)
            }
        };

        // 3a. A cloud row on a robot whose allow-from-cloud switch is OFF is
        // refused for EVERY verb class, the bootstrap and e-stop verbs included.
        if let Some(reason) = cloud_refusal(access) {
            return AuthzDecision::deny(format!("verb '{verb}' refused: {reason}"));
        }

        // 4. UNCLAIMED robot: ONLY `claim` is admissible.
        if !claimed {
            return if matches!(class, VerbClass::Bootstrap) && verb == verbs::CLAIM {
                AuthzDecision::Allow
            } else {
                AuthzDecision::deny(format!(
                    "robot is UNCLAIMED: only the `claim` bootstrap verb is admissible \
                     (verb '{verb}' refused)"
                ))
            };
        }

        // 5. Claimed robot.
        match class {
            // Bootstrap verbs self-gate in the handler; exempt from the access
            // list. (`claim` on a claimed robot is allowed here but rejected by
            // its handler — already claimed.)
            VerbClass::Bootstrap => AuthzDecision::Allow,

            // E-stop floor: any PAIRED account, regardless of scope.
            VerbClass::EstopFloor => match access {
                KeyAccess::Allowed(_) => AuthzDecision::Allow,
                KeyAccess::NotAllowed => AuthzDecision::deny(
                    "e-stop floor: the device key's account is not on the access list \
                     (revoked, removed, or its owner-signed grant expired)"
                        .to_string(),
                ),
                // This specific DEVICE key was revoked (the account's
                // other devices may still be allowed) — denied even at the e-stop floor.
                KeyAccess::DeviceRevoked => AuthzDecision::deny(
                    "e-stop floor: this device key is revoked by the current access-list \
                     epoch — its account's other devices may still be \
                     allowed, but this desk was cut"
                        .to_string(),
                ),
                KeyAccess::CloudRefused => AuthzDecision::deny(
                    "e-stop floor: cloud access is off on this robot".to_string(),
                ),
                KeyAccess::Unpaired => AuthzDecision::deny(
                    "e-stop floor requires a PAIRED account; this device key is unpaired \
                     (only bootstrap verbs are admissible)"
                        .to_string(),
                ),
            },

            // NonCloud verb: an allowed cloud row is refused whatever its
            // scope. `principal` is `Some` only for an allowed row.
            VerbClass::NonCloud(_) if principal == Some(PrincipalKind::Cloud) => {
                AuthzDecision::deny(format!(
                    "verb '{verb}' refused: the e-stop is cleared only from a device that \
                     is not a cloud principal"
                ))
            }

            // Normal or NonCloud verb: paired AND meets the capability + role
            // requirement.
            VerbClass::Normal(req) | VerbClass::NonCloud(req) => match access {
                KeyAccess::CloudRefused => AuthzDecision::deny(format!(
                    "verb '{verb}' refused: cloud access is off on this robot"
                )),
                KeyAccess::Unpaired => AuthzDecision::deny(format!(
                    "device key is unpaired: verb '{verb}' requires a paired account \
                     (only bootstrap verbs are admissible)"
                )),
                KeyAccess::NotAllowed => AuthzDecision::deny(format!(
                    "the account for verb '{verb}' is not on the access list \
                     (revoked, removed, or its owner-signed grant expired)"
                )),
                // The DEVICE key is epoch-revoked, independent of its
                // account row.
                KeyAccess::DeviceRevoked => AuthzDecision::deny(format!(
                    "the device key for verb '{verb}' is revoked by the current \
                     access-list epoch — this desk was cut"
                )),
                KeyAccess::Allowed(scope) => {
                    let caps_ok = (scope.caps & req.required_caps) == req.required_caps;
                    let role_ok = scope.role.0 <= req.max_role.0;
                    if caps_ok && role_ok {
                        AuthzDecision::Allow
                    } else {
                        AuthzDecision::deny(format!(
                            "scope (role {}, caps {:#06x}) lacks the requirement for \
                             verb '{verb}' (needs caps {:#06x} and role value <= {})",
                            scope.role.0, scope.caps, req.required_caps, req.max_role.0
                        ))
                    }
                }
            },
        }
    }

    /// The accept-time plane-routing decision for an incoming connection.
    pub fn classify_accept(&self, alpn: &[u8], remote_id: &[u8; 32]) -> AcceptDecision {
        self.classify_accept_with_enrollment_hint(alpn, remote_id).0
    }

    /// The enrollment hint and refusal must describe the same trust snapshot.
    pub(crate) fn classify_accept_with_enrollment_hint(
        &self,
        alpn: &[u8],
        remote_id: &[u8; 32],
    ) -> (AcceptDecision, bool) {
        let (claimed, access) = self.shared.snapshot_for_key(remote_id);
        // Every ALPN, served or not, refuses a cloud row while the switch is OFF.
        if let Some(reason) = cloud_refusal(access) {
            return (
                AcceptDecision::Refuse {
                    reason: reason.to_string(),
                },
                false,
            );
        }
        let unpaired =
            alpn == cerulion_link::alpn::WIRE && claimed && matches!(access, KeyAccess::Unpaired);
        let decision = if alpn == cerulion_link::alpn::OPS {
            // Ops plane: per-verb authz runs downstream in the ops server. At
            // accept we route by reachability — a paired+allowed key gets the
            // full surface; anyone else reaches only the bootstrap surface.
            if paired_and_allowed(claimed, access) {
                AcceptDecision::OpsAdmit
            } else {
                AcceptDecision::OpsBootstrapOnly
            }
        } else if alpn == cerulion_link::alpn::WIRE {
            // Wire plane: catalog/demand REQUIRE a paired CAP_OBSERVE account
            // (the cerulion_q marker). Unpaired → refuse outright.
            match wire_admittable(claimed, access) {
                Ok(()) => AcceptDecision::WireAdmit,
                Err(reason) => AcceptDecision::Refuse { reason },
            }
        } else if alpn == cerulion_link::alpn::RCP {
            // Rcp plane: the rcp entry point's accept gate (a paired, allowed
            // key); the per-message class check runs in the proxy.
            match crate::rcp::authorize_key(&self.shared, remote_id, None) {
                Ok(()) => AcceptDecision::RcpAdmit,
                Err(reason) => AcceptDecision::Refuse { reason },
            }
        } else {
            AcceptDecision::UnknownAlpn {
                alpn: alpn.to_vec(),
            }
        };
        (decision, unpaired)
    }

    /// The live shared-trust handle backing this authorizer, so the daemon can
    /// hand the SAME handle to the pairing bootstrap verbs (they mutate what the
    /// accept gate reads).
    pub fn shared(&self) -> &SharedTrust {
        &self.shared
    }

    /// [`paired_and_allowed`] for `device_key`'s current trust snapshot.
    pub(crate) fn is_paired_and_allowed(&self, device_key: &[u8; 32]) -> bool {
        let (claimed, access) = self.shared.snapshot_for_key(device_key);
        paired_and_allowed(claimed, access)
    }
}

/// Whether a key gets past the bootstrap-only ops surface: the robot is claimed
/// and the snapshot reads the key `Allowed` (its account on the access list, the
/// device not revoked, cloud access on for a cloud row). Each verb is still
/// authorized on its own. The ops accept gate and the pre-TLS paired relay
/// reserve in the daemon both read this one predicate.
pub(crate) fn paired_and_allowed(claimed: bool, access: KeyAccess) -> bool {
    claimed && matches!(access, KeyAccess::Allowed(_))
}

/// The refusal for a cloud row on a robot whose allow-from-cloud switch is OFF
/// ([`KeyAccess::CloudRefused`], produced by `TrustStore::cloud_allowed` in
/// [`SharedTrust::snapshot_for_key`]); `None` for every other access state.
/// Accept, every verb, and the wire plane's demand and sweep checks call it.
pub fn cloud_refusal(access: KeyAccess) -> Option<&'static str> {
    matches!(access, KeyAccess::CloudRefused).then_some(
        "this robot does not allow access from the cloud (its allow-from-cloud switch is off)",
    )
}

/// Whether a key may be admitted to the wire plane (paired + `CAP_OBSERVE`) given
/// a torn-free `(claimed, access)` read.
fn wire_admittable(claimed: bool, access: KeyAccess) -> Result<(), String> {
    if let Some(reason) = cloud_refusal(access) {
        return Err(format!("wire plane refused: {reason}"));
    }
    if !claimed {
        return Err(
            "wire plane refused: robot is UNCLAIMED (catalog/demand require a \
             paired CAP_OBSERVE account)"
                .to_string(),
        );
    }
    match access {
        KeyAccess::Unpaired => Err(
            "wire plane refused: unpaired device key (catalog/demand require a paired \
             CAP_OBSERVE account)"
                .to_string(),
        ),
        KeyAccess::NotAllowed => Err(
            "wire plane refused: the account is not on the access list (revoked, \
             removed, or its owner-signed grant expired)"
                .to_string(),
        ),
        // This DEVICE key is epoch-revoked (its account's other devices
        // may still be admitted, but this desk was cut). The sweep re-checks
        // this predicate, so an established stream is EVICTED when a synced epoch
        // flips it.
        KeyAccess::DeviceRevoked => Err(
            "wire plane refused: this device key is revoked by the current access-list \
             epoch — this desk was cut"
                .to_string(),
        ),
        KeyAccess::CloudRefused => Err("wire plane refused: cloud access is off".to_string()),
        KeyAccess::Allowed(scope) => {
            if (scope.caps & Scope::CAP_OBSERVE) == 0 {
                Err(
                    "wire plane refused: the account lacks CAP_OBSERVE (catalog/demand \
                     require it)"
                        .to_string(),
                )
            } else {
                Ok(())
            }
        }
    }
}

impl Authorizer for PairingAuthorizer {
    fn authorize(
        &self,
        caller: &CallerIdentity,
        verb: &str,
        _args: &serde_json::Value,
    ) -> AuthzDecision {
        self.authorize_verb(caller, verb)
    }
}

/// An `is_allowed`-backed implementation of the
/// [`DemandAuthorizer`] seam — the LIVE per-demand enforcement predicate, INSTALLED on
/// the robot's serving demand plane.
///
/// ## Two composed enforcement points
///
/// 1. The connection-**ACCEPT** gate ([`PairingAuthorizer::classify_accept`] → the
///    private `wire_admittable` → the [`SharedTrust::snapshot_for_key`] /
///    [`cerulion_pairing::verify::TrustStore::is_allowed`] read) refuses an unpaired /
///    revoked / EXPIRED-owner-grant peer at CONNECT (whole-plane admission).
/// 2. **Demand plane:** this `DemandAuthorizer` impl is installed on the robot's serving
///    demand plane (`cerulion_remoted::wire::serve_wire_connection`), adding **per-topic
///    granularity** at each `Demand` AND **mid-session eviction** — a periodic sweep
///    re-checks every established tap against the LIVE trust state, so an owner-revoke /
///    grant-expiry that lands AFTER accept drops the already-streaming topic. Both read
///    the SAME live [`SharedTrust`], so a `present-grant` / pairing / revoke is honored
///    with no re-plumbing.
///
/// ## Why it is NOT installed at netd's desk-side WAN demand site
///
/// netd is the DESK: its WAN demand call (`cerulion_netd::iroh_plane`'s
/// `DemandSubject::Wan`) is a client-side pre-flight, not the robot's authoritative
/// gate. Its subject carries netd's OWN desk key (the demander), but netd holds no
/// robot access list — the ROBOT enforces. So netd's `build_demand_authorizer()` stays
/// the deny-nothing [`cerulion_core::transport::demand_authorizer::AllowAllAuthorizer`];
/// this `is_allowed` predicate runs on the ROBOT plane, keyed by the connection's
/// authenticated remote peer key (never the dial target).
///
/// - **WAN** (`iroh-wan`): admit iff the subject's demander key maps to an account on
///   the access list with `CAP_OBSERVE` (the wire-plane requirement — a demand streams a
///   topic, which is observation) — the SAME gate `classify_accept` applies at the wire
///   ALPN.
/// - **LAN** (`zenoh-lan`): the zenoh LAN demand plane carries NO authenticated identity
///   today (`DemandSubject::Lan { locator: None }`), so there is no account to check
///   `is_allowed` against; the LAN arm stays permissive. A paired LAN identity
///   is not carried here yet.
impl DemandAuthorizer for PairingAuthorizer {
    fn authorize_demand(&self, subject: &DemandSubject, topic: &str) -> DemandDecision {
        match subject {
            DemandSubject::Wan { demander_key } => {
                // This impl is INSTALLED on the ROBOT serving demand plane
                // (`cerulion_remoted::wire::serve_wire_connection`), keyed by the
                // connection's authenticated remote peer key — the demanding desk. That
                // plane owns the robot-side `TrustStore` (the SAME live `SharedTrust`
                // this authorizer reads), gates each `Demand` per topic, and re-checks
                // on a periodic sweep so a mid-session owner-revoke DROPS the already-
                // established stream. It is deliberately NOT installed at netd's
                // desk-side WAN pre-flight (`iroh_plane::ensure_async`), which threads
                // netd's own desk key but stays deny-nothing — the robot is the
                // authoritative enforcement point.
                let (claimed, access) = self.shared.snapshot_for_key(demander_key);
                match wire_admittable(claimed, access) {
                    Ok(()) => DemandDecision::Allow,
                    // hot-path-alloc-ok: a denied DEMAND is a control-plane refusal
                    // (never the per-frame publish/receive path); the loud reason names
                    // the plane + topic for the refusal breadcrumb.
                    Err(reason) => DemandDecision::deny(format!(
                        "iroh-wan demand for topic '{topic}' refused: {reason}"
                    )),
                }
            }
            // No LAN identity to resolve yet — permissive (see the type doc).
            DemandSubject::Lan { .. } => DemandDecision::Allow,
            // `DemandSubject` is `#[non_exhaustive]`: a future plane variant this
            // predicate has not classified is fail-CLOSED (deny), never fail-open — a
            // new demand plane must be explicitly gated here before it can serve.
            // hot-path-alloc-ok: control-plane refusal, never the per-frame path.
            other => DemandDecision::deny(format!(
                "{} demand for topic '{topic}' refused: unclassified demand plane \
                 (add it to the DemandAuthorizer) — fail-closed",
                other.plane_label()
            )),
        }
    }
}

/// Extract the transport-authenticated 32-byte device key from a caller, or
/// `None` if the caller is not authenticated OR its id is not a 32-byte hex key.
fn authed_device_key(caller: &CallerIdentity) -> Option<[u8; 32]> {
    if !caller.authenticated {
        return None;
    }
    let bytes = hex::decode(&caller.id).ok()?;
    bytes.try_into().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_claimed_robot_and_an_allowed_key_reach_the_paired_surface() {
        let allowed = KeyAccess::Allowed(cerulion_pairing::format::Scope::OWNER_FULL);
        for (claimed, access, expected) in [
            (true, allowed, true),
            (false, allowed, false),
            (true, KeyAccess::Unpaired, false),
            (true, KeyAccess::NotAllowed, false),
            (true, KeyAccess::DeviceRevoked, false),
            (true, KeyAccess::CloudRefused, false),
            (false, KeyAccess::Unpaired, false),
        ] {
            assert_eq!(
                paired_and_allowed(claimed, access),
                expected,
                "claimed {claimed}, {access:?}"
            );
        }
    }

    #[test]
    fn classify_verb_covers_the_sacred_table_and_denies_the_rest() {
        // Bootstrap.
        assert!(matches!(
            classify_verb(verbs::CLAIM),
            Some(VerbClass::Bootstrap)
        ));
        assert!(matches!(
            classify_verb(verbs::PAIR),
            Some(VerbClass::Bootstrap)
        ));
        assert!(matches!(
            classify_verb(verbs::PRESENT_GRANT),
            Some(VerbClass::Bootstrap)
        ));
        assert!(matches!(
            classify_verb(verbs::CODE_PAIR_START),
            Some(VerbClass::Bootstrap)
        ));
        assert!(matches!(
            classify_verb(verbs::CODE_PAIR_FINISH),
            Some(VerbClass::Bootstrap)
        ));
        // E-stop floor.
        assert!(matches!(
            classify_verb(verbs::ENGAGE_ESTOP),
            Some(VerbClass::EstopFloor)
        ));
        // The e-stop clear: the operator role, never a cloud principal.
        assert_eq!(
            classify_verb(verbs::CLEAR_ESTOP),
            Some(VerbClass::NonCloud(AccessRequirement {
                required_caps: 0,
                max_role: Role::OPERATOR,
            }))
        );
        // The e-stop read: observe-class.
        assert_eq!(
            classify_verb(verbs::ESTOP_STATUS),
            Some(VerbClass::Normal(AccessRequirement {
                required_caps: Scope::CAP_OBSERVE,
                max_role: Role::VIEWER,
            }))
        );
        // Observe-class.
        for v in [verbs::INVENTORY, verbs::LOG_TAIL] {
            assert_eq!(
                classify_verb(v),
                Some(VerbClass::Normal(AccessRequirement {
                    required_caps: Scope::CAP_OBSERVE,
                    max_role: Role::VIEWER,
                })),
                "{v} should be observe-class"
            );
        }
        // Operator-role class.
        for v in [verbs::RESTART, verbs::DEPLOY] {
            assert_eq!(
                classify_verb(v),
                Some(VerbClass::Normal(AccessRequirement {
                    required_caps: 0,
                    max_role: Role::OPERATOR,
                })),
                "{v} should be operator-role class"
            );
        }
        // Teleop class.
        assert_eq!(
            classify_verb(verbs::TELEOP),
            Some(VerbClass::Normal(AccessRequirement {
                required_caps: Scope::CAP_TELEOP,
                max_role: Role::OPERATOR,
            }))
        );
        // Control lease verbs.
        for v in [
            verbs::ACQUIRE_LEASE,
            verbs::RENEW_LEASE,
            verbs::RELEASE_LEASE,
        ] {
            assert_eq!(
                classify_verb(v),
                Some(VerbClass::Normal(AccessRequirement {
                    required_caps: Scope::CAP_TELEOP,
                    max_role: Role::OPERATOR,
                })),
                "{v} should be teleop-class"
            );
        }
        assert_eq!(
            classify_verb(verbs::LEASE_STATUS),
            Some(VerbClass::Normal(AccessRequirement {
                required_caps: Scope::CAP_OBSERVE,
                max_role: Role::VIEWER,
            }))
        );
        // Deny-by-default for anything else.
        assert_eq!(classify_verb("frobnicate"), None);
        assert_eq!(classify_verb(""), None);
        assert_eq!(classify_verb("restart-now"), None);
    }

    #[test]
    fn authed_device_key_requires_authentication_and_a_32_byte_hex_id() {
        let key = [7u8; 32];
        let hexed = hex::encode(key);
        assert_eq!(
            authed_device_key(&CallerIdentity::verified(&hexed)),
            Some(key)
        );
        // Unauthenticated (dev UDS) → None even with a valid-looking id.
        assert_eq!(
            authed_device_key(&CallerIdentity {
                id: hexed.clone(),
                authenticated: false,
            }),
            None
        );
        // Authenticated but not a 32-byte key → None.
        assert_eq!(
            authed_device_key(&CallerIdentity::verified("local-dev")),
            None
        );
        assert_eq!(authed_device_key(&CallerIdentity::verified("dead")), None); // 2 bytes
        assert_eq!(
            authed_device_key(&CallerIdentity::verified(hex::encode([1u8; 33]))),
            None // 33 bytes
        );
    }
}
