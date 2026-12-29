// SPDX-License-Identifier: MIT OR Apache-2.0
//! Access-list rows and ownership state — the durable, robot-local source of
//! truth for who may access the robot. Established pairings live here; a row
//! lapses offline only at the finite expiry it carries (see
//! [`AccessRow::expires_at_ns`]), and certs otherwise gate *new* pairings.

use serde::{Deserialize, Serialize};

use crate::format::{AccountId, PrincipalKind, PublicKey, Scope};

/// How an access-list row was established.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub enum PairingSource {
    /// Established by verifying the offline certificate chain (strong path).
    StrongChain,
    /// Established by the CPace fallback ceremony (code pairing).
    CodePaired,
    /// The owner row, written by the first **physical-possession** claim (the
    /// chassis-secret [`crate::verify::TrustStore::claim`]). Since the owner grant landed this
    /// is the factory-reset / recovery path — the primary owner claim is
    /// [`PairingSource::OwnerGrant`].
    Claim,
    /// The owner row, written by a **login-gated owner grant**. The
    /// installer logs in at install, the account service issues an `OWNER_FULL`
    /// grant for the installer's account, and
    /// [`crate::verify::TrustStore::claim_by_owner_grant`] verifies that grant's
    /// offline chain and records the owner. Distinct from [`PairingSource::Claim`]
    /// (physical possession) so the owner row's provenance stays accurate.
    OwnerGrant,
    /// A guest row established from a **desk-carried, owner-signed access grant**.
    /// The robot's owner signs a [`crate::format::SignedAccessGrant`]
    /// for a subject account; the desk carries it and presents it at dial time, and
    /// [`crate::verify::TrustStore::establish_by_owner_grant`] verifies its offline
    /// chain against the robot's OWN owner and writes this row — no cloud contact.
    /// Distinct from [`PairingSource::OwnerGrant`] (the login-gated OWNER claim) so
    /// the provenance of a guest admitted by the owner stays accurate and revocable.
    OwnerSignedGrant,
    /// A device row for the OWNER account, written when one of the owner's
    /// devices presents its roots-verified device certificate chain
    /// ([`crate::verify::TrustStore::verify_owner_certificate`]). No code and no
    /// user step: the certificate is the proof. The row carries the
    /// certificate's principal, [`PrincipalKind::Cloud`] included.
    CertificatePresentation,
}

/// One durable access-list entry.
#[derive(Clone, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub struct AccessRow {
    /// The account this row grants access to.
    pub account: AccountId,
    /// The device this row belongs to. Rows are keyed by `(account, device)`:
    /// a new device of an account adds its own row and never rewrites another
    /// device's row. `None` is an account-wide row: the owner row written by a
    /// claim, and every row of a store migrated from format v3 (which keyed rows
    /// by account only). A device with no row of its own falls back to its
    /// account's account-wide row ([`crate::verify::TrustStore::is_allowed`]).
    pub device: Option<PublicKey>,
    /// The scope granted.
    pub scope: Scope,
    /// Human vs. machine.
    pub principal_kind: PrincipalKind,
    /// How the row was established.
    pub source: PairingSource,
    /// A human-visible name (code-paired rows are visible/named/revocable).
    pub name: Option<String>,
    /// When the row was added (Unix ns).
    pub added_at_ns: u64,
    /// The row's finite access expiry (Unix ns), if any; `None` does not lapse.
    /// [`crate::verify::TrustStore::is_allowed`] denies the row once
    /// `now_ns >= expires_at_ns`, offline, without an explicit revoke. An
    /// owner-signed-grant row ([`PairingSource::OwnerSignedGrant`]) and a non-owner
    /// [`PairingSource::StrongChain`] row carry the grant's finite `not_after_ns`;
    /// a [`PairingSource::CertificatePresentation`] row carries the owner row's
    /// expiry; `Claim`, `OwnerGrant`, owner `StrongChain`, and `CodePaired` rows
    /// carry `None`. A [`PrincipalKind::Cloud`] row written from a certificate
    /// (`StrongChain`, `OwnerSignedGrant` or `CertificatePresentation`) carries
    /// instead the earlier of that value and the certificate's `not_after`, and a
    /// later accepted presentation from that device rewrites it. A `not_after` of
    /// `u64::MAX` (unbounded) adds no expiry.
    pub expires_at_ns: Option<u64>,
    /// Whether the owner revoked the row's account ([`crate::verify::TrustStore::owner_revoke`]);
    /// only [`crate::verify::TrustStore::owner_readmit`] clears it. Epoch revocation
    /// is held in the store's revocation sets, not here.
    pub revoked: bool,
    /// Issuance timestamp (Unix ns) of the grant that established this row, if any.
    /// Checked against the account-revocation prune watermark on epoch apply.
    pub grant_issued_at_ns: Option<u64>,
    /// Issuance timestamp (Unix ns) of the device certificate that established this
    /// row, if any. Checked against the device-revocation prune watermark on epoch apply.
    pub device_cert_issued_at_ns: Option<u64>,
}

/// Ownership: robots ship unclaimed; the first physical-possession pairing writes
/// the owner account.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub enum OwnershipState {
    /// No owner yet — an empty owner slot at ship time / after factory reset.
    Unclaimed,
    /// Owned by the given account.
    Claimed(AccountId),
}

impl OwnershipState {
    /// The owner account, if claimed.
    pub fn owner(&self) -> Option<AccountId> {
        match self {
            OwnershipState::Unclaimed => None,
            OwnershipState::Claimed(a) => Some(*a),
        }
    }
}

/// The result of applying a pushed revocation epoch.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EpochOutcome {
    /// The epoch was newer and was applied.
    Applied {
        /// How many previously-active rows this epoch newly revoked.
        newly_revoked: usize,
    },
    /// The epoch was not newer than the current one; nothing changed.
    NotNewer {
        /// The current (retained) epoch number.
        current: u64,
    },
}
