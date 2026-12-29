// SPDX-License-Identifier: AGPL-3.0-only
//! The A0 headline cross-check: the account service is the ISSUER end of the
//! SHIPPED `cerulion_pairing` cert chain, so an artifact it issues must be
//! byte-identical to a hand-built one AND must be accepted by the real verifier.
//!
//! Two independent proofs, never a self-compare:
//! 1. **Byte parity** — build a `DeviceCert` BY HAND from known keys, sign it, and
//!    byte-compare (canonical signing payload + full postcard container) against
//!    the issuer's output for the same inputs. Catches any field-mapping bug in
//!    the issuer (swapped account/issuer, wrong validity, wrong issuer key).
//! 2. **Verifier acceptance** — feed the issued device cert + intermediate +
//!    grant, anchored on the CA's root set, through the shipped
//!    `TrustStore::verify_new_pairing` and assert the resolved account/scope.

use ed25519_dalek::SigningKey;

use cerulion_accountd::{Ca, CaConfig};
use cerulion_pairing::format::{
    AccountId, DeviceCert, IntermediateCert, PrincipalKind, PublicKey, RobotId, RootSet, Scope,
    SignedPayload, Validity, FORMAT_VERSION,
};
use cerulion_pairing::verify::{PairingPresentation, TrustStore};

const SEC_NS: u64 = 1_000_000_000;
// A realistic fixed "now" (~2024) so the validity windows are meaningful.
const NOW: u64 = 1_700_000_000 * SEC_NS;

fn sk(seed: u8) -> SigningKey {
    SigningKey::from_bytes(&[seed; 32])
}

fn pk(k: &SigningKey) -> PublicKey {
    PublicKey(k.verifying_key().to_bytes())
}

/// Build a CA from KNOWN keys (via `from_parts`) so the byte-parity cross-check
/// can hand-sign with the same intermediate key. Returns `(ca, intermediate_key)`.
fn known_ca(
    config: &CaConfig,
) -> (
    Ca,
    SigningKey,
    cerulion_pairing::format::SignedIntermediateCert,
    RootSet,
) {
    let roots = [sk(1), sk(2), sk(3)];
    let root_set = RootSet::new(roots.iter().map(pk).collect(), 2).unwrap();
    let inter_key = sk(10);
    let cert = IntermediateCert {
        version: FORMAT_VERSION,
        intermediate_key: pk(&inter_key),
        validity: Validity {
            not_before_ns: NOW,
            not_after_ns: NOW + config.intermediate_ttl_ns,
        },
        issued_at_ns: NOW,
        max_scope: Scope::OWNER_FULL,
    };
    let root_refs: Vec<&SigningKey> = roots.iter().collect();
    let signed_inter = cert.sign_by_roots(&root_refs);
    let ca = Ca::from_parts(
        root_set.clone(),
        signed_inter.clone(),
        inter_key.clone(),
        AccountId([9u8; 32]),
        config.clone(),
    )
    .expect("matching key pair");
    (ca, inter_key, signed_inter, root_set)
}

#[test]
fn issued_device_cert_is_byte_identical_to_a_hand_built_one() {
    let config = CaConfig::default();
    let (ca, inter_key, _signed_inter, _root_set) = known_ca(&config);

    let device_key = pk(&sk(20));
    let subject = AccountId([42u8; 32]);

    let issued = ca.issue_device_cert(
        device_key,
        subject,
        PrincipalKind::Human,
        Scope::OWNER_FULL,
        NOW,
    );

    // The independent oracle: hand-build the SAME cert body and sign it with the
    // SAME intermediate key. Equality proves the issuer mapped every field
    // correctly (nothing swapped, right validity/issuer key).
    let hand = DeviceCert {
        version: FORMAT_VERSION,
        device_key,
        account: subject,
        principal_kind: PrincipalKind::Human,
        scope: Scope::OWNER_FULL,
        validity: Validity {
            not_before_ns: NOW,
            not_after_ns: NOW + config.device_cert_ttl_ns,
        },
        issued_at_ns: NOW,
        issuer_key: pk(&inter_key),
    }
    .sign(&inter_key);

    // (a) Canonical signing-byte parity — the deepest layout cross-check.
    assert_eq!(
        issued.cert.signing_payload(),
        hand.cert.signing_payload(),
        "issuer canonical signing bytes must equal the hand-built cert's"
    );
    // (b) ed25519 is deterministic → identical signature over identical bytes.
    assert_eq!(
        issued.signature, hand.signature,
        "signatures must be identical"
    );
    // (c) Full postcard container parity — the exact bytes that cross the wire.
    assert_eq!(
        postcard::to_stdvec(&issued).unwrap(),
        postcard::to_stdvec(&hand).unwrap(),
        "issuer wire bytes must equal the hand-built cert's"
    );
}

#[test]
fn from_parts_rejects_a_mismatched_intermediate_key_pair() {
    let config = CaConfig::default();
    let roots = [sk(1), sk(2), sk(3)];
    let root_set = RootSet::new(roots.iter().map(pk).collect(), 2).unwrap();
    // The cert embeds inter_key_a's PUBLIC key ...
    let inter_key_a = sk(10);
    let cert = IntermediateCert {
        version: FORMAT_VERSION,
        intermediate_key: pk(&inter_key_a),
        validity: Validity {
            not_before_ns: NOW,
            not_after_ns: NOW + config.intermediate_ttl_ns,
        },
        issued_at_ns: NOW,
        max_scope: Scope::OWNER_FULL,
    };
    let root_refs: Vec<&SigningKey> = roots.iter().collect();
    let signed_inter = cert.sign_by_roots(&root_refs);
    // ... but a DIFFERENT private key is loaded alongside it → mismatch → loud Err.
    let mismatched_private = sk(11);
    let err = Ca::from_parts(
        root_set,
        signed_inter,
        mismatched_private,
        AccountId([9u8; 32]),
        config,
    )
    .expect_err("a mismatched intermediate key pair must be rejected");
    assert!(
        matches!(err, cerulion_accountd::AccountdError::Internal(_)),
        "got {err:?}"
    );
}

#[test]
fn issued_chain_is_accepted_by_the_shipped_verifier() {
    let config = CaConfig::default();
    let (ca, _inter_key, signed_inter, root_set) = known_ca(&config);

    let device_key = pk(&sk(20));
    let subject = AccountId([42u8; 32]);
    let robot = RobotId([77u8; 32]);

    let device_cert = ca.issue_device_cert(
        device_key,
        subject,
        PrincipalKind::Human,
        Scope::OWNER_FULL,
        NOW,
    );
    let grant = ca.issue_grant(subject, robot, Scope::OWNER_FULL, PrincipalKind::Human, NOW);

    // A real robot-side trust store, anchored on the CA's root set, claimed by an
    // owner (a new pairing requires a claimed robot).
    let chassis = b"unit-test-chassis-secret";
    let mut store = TrustStore::provision(robot, pk(&sk(30)), root_set, chassis, NOW).unwrap();
    store
        .claim(AccountId([1u8; 32]), chassis, PrincipalKind::Human, NOW)
        .unwrap();

    let pres = PairingPresentation {
        intermediate: signed_inter,
        device_cert,
        grant,
        delegation: None,
    };
    let verified = store
        .verify_new_pairing(&pres, &device_key, NOW)
        .expect("the shipped verifier must accept the issuer's chain");
    assert_eq!(verified.account(), subject);
    assert_eq!(verified.scope(), Scope::OWNER_FULL);
    assert_eq!(verified.device_key(), device_key);
}

#[test]
fn dev_provisioned_ca_chain_also_verifies() {
    // The dev-provisioning path (random roots + intermediate) produces a working
    // chain end to end — the shape the running service uses.
    let ca = Ca::dev_provision(CaConfig::default(), NOW).unwrap();

    let device_key = pk(&sk(21));
    let subject = AccountId([43u8; 32]);
    let robot = RobotId([78u8; 32]);

    let device_cert = ca.issue_device_cert(
        device_key,
        subject,
        PrincipalKind::Human,
        Scope::OWNER_FULL,
        NOW,
    );
    let grant = ca.issue_grant(subject, robot, Scope::OWNER_FULL, PrincipalKind::Human, NOW);

    let chassis = b"chassis";
    let mut store =
        TrustStore::provision(robot, pk(&sk(31)), ca.root_set().clone(), chassis, NOW).unwrap();
    store
        .claim(AccountId([2u8; 32]), chassis, PrincipalKind::Human, NOW)
        .unwrap();

    let pres = PairingPresentation {
        intermediate: ca.intermediate().clone(),
        device_cert,
        grant,
        delegation: None,
    };
    let verified = store.verify_new_pairing(&pres, &device_key, NOW).unwrap();
    assert_eq!(verified.account(), subject);
}

#[test]
fn verifier_rejects_a_cert_whose_key_is_not_the_authenticated_peer() {
    // The device-key ↔ authenticated-peer binding is real, not vacuous: a cert for
    // key K presented by a DIFFERENT authenticated peer is rejected.
    let ca = Ca::dev_provision(CaConfig::default(), NOW).unwrap();
    let device_key = pk(&sk(22));
    let wrong_peer = pk(&sk(99));
    let subject = AccountId([44u8; 32]);
    let robot = RobotId([79u8; 32]);

    let device_cert = ca.issue_device_cert(
        device_key,
        subject,
        PrincipalKind::Human,
        Scope::OWNER_FULL,
        NOW,
    );
    let grant = ca.issue_grant(subject, robot, Scope::OWNER_FULL, PrincipalKind::Human, NOW);

    let chassis = b"chassis";
    let mut store =
        TrustStore::provision(robot, pk(&sk(32)), ca.root_set().clone(), chassis, NOW).unwrap();
    store
        .claim(AccountId([3u8; 32]), chassis, PrincipalKind::Human, NOW)
        .unwrap();

    let pres = PairingPresentation {
        intermediate: ca.intermediate().clone(),
        device_cert,
        grant,
        delegation: None,
    };
    // Present the cert against the WRONG peer key → PeerKeyMismatch.
    let err = store
        .verify_new_pairing(&pres, &wrong_peer, NOW)
        .expect_err("a cert must not verify against a non-matching peer key");
    assert!(
        matches!(err, cerulion_pairing::PairingError::PeerKeyMismatch),
        "expected PeerKeyMismatch, got {err:?}"
    );
}

#[test]
fn revoking_200_accounts_across_24h_prunes_epoch_below_2_kib_and_enforces_watermark() {
    use cerulion_accountd::{
        Db, RevocationTarget, DEFAULT_ACCOUNT_PRUNE_WINDOW_NS, DEFAULT_DEVICE_PRUNE_WINDOW_NS,
    };
    use cerulion_pairing::format::{Role, DEFAULT_SHARE_GRANT_TTL_NS, EPOCH_FORMAT_VERSION_V3};
    use cerulion_pairing::{CertKind, PairingError};

    const HOUR_NS: u64 = 3600 * 1_000_000_000;
    const MIN_NS: u64 = 60 * 1_000_000_000;

    let db = Db::open_in_memory().unwrap();
    let ca = Ca::dev_provision(CaConfig::default(), NOW).unwrap();
    let robot_bytes = [0x5Au8; 32];
    let robot = RobotId(robot_bytes);
    let owner = AccountId([0x01u8; 32]);
    let chassis = b"prune-acceptance-chassis";

    let mut store =
        TrustStore::provision(robot, pk(&sk(33)), ca.root_set().clone(), chassis, NOW).unwrap();
    store
        .claim(owner, chassis, PrincipalKind::Human, NOW)
        .unwrap();

    // Establish an active non-owner 24h share grant at NOW; verify it expires offline after 24h.
    let offline_guest = AccountId([0xFEu8; 32]);
    let offline_guest_key = pk(&sk(40));
    let offline_cert = ca.issue_device_cert(
        offline_guest_key,
        offline_guest,
        PrincipalKind::Human,
        Scope {
            role: Role::OPERATOR,
            caps: Scope::CAP_OBSERVE,
        },
        NOW,
    );
    let offline_grant = ca.issue_grant(
        offline_guest,
        robot,
        Scope {
            role: Role::OPERATOR,
            caps: Scope::CAP_OBSERVE,
        },
        PrincipalKind::Human,
        NOW,
    );
    assert_eq!(
        offline_grant.grant.validity.not_after_ns,
        NOW + DEFAULT_SHARE_GRANT_TTL_NS
    );
    let offline_pres = PairingPresentation {
        intermediate: ca.intermediate().clone(),
        device_cert: offline_cert,
        grant: offline_grant,
        delegation: None,
    };
    store
        .verify_and_establish(&offline_pres, &offline_guest_key, NOW, None)
        .unwrap();
    assert!(store
        .is_allowed(
            &offline_guest,
            &offline_guest_key,
            NOW + DEFAULT_SHARE_GRANT_TTL_NS - 1
        )
        .is_some());
    assert!(store
        .is_allowed(
            &offline_guest,
            &offline_guest_key,
            NOW + DEFAULT_SHARE_GRANT_TTL_NS
        )
        .is_none());

    // Mint a credential at NOW for account 0x0001 (which will be revoked and later pruned).
    let mut old_acct_bytes = [0u8; 32];
    old_acct_bytes[0] = 0xAA;
    old_acct_bytes[1] = 1;
    let old_acct = AccountId(old_acct_bytes);
    let old_dev_key = pk(&sk(41));
    let old_pres_before_prune = PairingPresentation {
        intermediate: ca.intermediate().clone(),
        device_cert: ca.issue_device_cert(
            old_dev_key,
            old_acct,
            PrincipalKind::Human,
            Scope {
                role: Role::OPERATOR,
                caps: Scope::CAP_OBSERVE,
            },
            NOW,
        ),
        grant: ca.issue_grant(
            old_acct,
            robot,
            Scope {
                role: Role::OPERATOR,
                caps: Scope::CAP_OBSERVE,
            },
            PrincipalKind::Human,
            NOW,
        ),
        delegation: None,
    };

    // Also revoke a device key early: it must survive 24h pruning and only prune after 7d + 5m.
    let revoked_dev_bytes = pk(&sk(42)).0;
    db.add_revocation(
        &robot_bytes,
        RevocationTarget::Device(revoked_dev_bytes),
        NOW,
    )
    .unwrap();

    // Revoke 200 distinct accounts across >24h of virtual clock progression:
    // 190 accounts on day 0 (1 minute apart), then advance past 24h + 5m and
    // revoke 10 more accounts so the first 190 prune out and only the 10 active
    // revocations remain in the signed epoch.
    let mut last_time = NOW;
    let mut active_revoked_acct = AccountId([0u8; 32]);
    for i in 1u16..=200 {
        let mut acct_bytes = [0u8; 32];
        acct_bytes[0] = 0xAA;
        acct_bytes[1] = (i & 0xFF) as u8;
        acct_bytes[2] = (i >> 8) as u8;
        let t = if i <= 190 {
            NOW + (i as u64) * MIN_NS
        } else {
            NOW + 28 * HOUR_NS + ((i - 190) as u64) * MIN_NS
        };
        last_time = t;
        db.add_revocation(&robot_bytes, RevocationTarget::Account(acct_bytes), t)
            .unwrap();
        if i == 200 {
            active_revoked_acct = AccountId(acct_bytes);
        }
    }

    // Inspect the latest epoch after pruning the 190 expired account revocations.
    let row = db.latest_epoch(&robot_bytes).unwrap().unwrap();
    assert!(
        row.min_robot_epoch >= 1,
        "pruning must increment min_robot_epoch"
    );
    assert!(
        row.pruned_before_ns >= NOW + 190 * MIN_NS,
        "pruned_before_ns must advance past pruned revocations"
    );
    assert_eq!(
        row.revoked_accounts.len(),
        10,
        "only the 10 active account revocations should remain after pruning"
    );
    assert!(
        row.revoked_accounts.contains(&active_revoked_acct.0),
        "recently revoked account must remain active in the epoch"
    );
    assert!(
        !row.revoked_accounts.contains(&old_acct.0),
        "account revoked >24h+5m earlier must be pruned from the active set"
    );
    assert!(
        row.revoked_devices.contains(&revoked_dev_bytes),
        "revoked device must remain retained until 7d + 5m"
    );

    // Unpruned epoch (all prune floor fields 0) stays on access-epoch:v2 for
    // backward compatibility with robots that have not upgraded yet.
    let unpruned_v2 = ca.issue_epoch(robot, 1, 0, 0, 0, vec![old_acct], vec![], NOW);
    assert_eq!(
        unpruned_v2.epoch_data.version,
        cerulion_pairing::format::EPOCH_FORMAT_VERSION_V2
    );

    let signed_epoch = ca.issue_epoch(
        robot,
        row.epoch,
        row.min_robot_epoch,
        row.pruned_before_ns,
        row.device_pruned_before_ns,
        row.revoked_accounts
            .iter()
            .copied()
            .map(AccountId)
            .collect(),
        row.revoked_devices.iter().copied().map(PublicKey).collect(),
        row.issued_at_ns,
    );
    assert_eq!(signed_epoch.epoch_data.version, EPOCH_FORMAT_VERSION_V3);
    assert_eq!(
        row.device_pruned_before_ns, 0,
        "account-only pruning must not advance device_pruned_before_ns"
    );

    // Both canonical signing payload and postcard wire payload stay well below 2 KiB
    // (well under the AWS KMS Ed25519 4096-byte raw-message ceiling).
    let wire_bytes = signed_epoch.to_postcard().unwrap();
    assert!(
        wire_bytes.len() < 2048,
        "signed access-epoch:v3 postcard payload ({} bytes) must stay below 2 KiB",
        wire_bytes.len()
    );
    let canonical_bytes = signed_epoch.epoch_data.signing_payload();
    assert!(
        canonical_bytes.len() < 2048,
        "signed access-epoch:v3 canonical payload ({} bytes) must stay below 2 KiB",
        canonical_bytes.len()
    );

    // Apply the pruned v3 epoch on the robot trust store.
    store
        .apply_epoch(&signed_epoch, ca.intermediate(), last_time)
        .unwrap();
    assert_eq!(store.min_robot_epoch(), row.min_robot_epoch);
    assert_eq!(store.pruned_before_ns(), row.pruned_before_ns);

    // 1. Active (unpruned) revoked account is blocked with RevokedByEpoch.
    let active_dev_key = pk(&sk(43));
    let active_pres = PairingPresentation {
        intermediate: ca.intermediate().clone(),
        device_cert: ca.issue_device_cert(
            active_dev_key,
            active_revoked_acct,
            PrincipalKind::Human,
            Scope {
                role: Role::OPERATOR,
                caps: Scope::CAP_OBSERVE,
            },
            last_time,
        ),
        grant: ca.issue_grant(
            active_revoked_acct,
            robot,
            Scope {
                role: Role::OPERATOR,
                caps: Scope::CAP_OBSERVE,
            },
            PrincipalKind::Human,
            last_time,
        ),
        delegation: None,
    };
    assert!(matches!(
        store.verify_new_pairing(&active_pres, &active_dev_key, last_time),
        Err(PairingError::RevokedByEpoch { .. })
    ));

    // 2. Expired pre-prune grant (issued_at_ns <= pruned_before_ns) fails offline with PrePruneCredential.
    // Re-issue a fresh device cert so the grant's own pre-prune check is exercised directly.
    let pre_prune_grant_pres = PairingPresentation {
        intermediate: ca.intermediate().clone(),
        device_cert: ca.issue_device_cert(
            old_dev_key,
            old_acct,
            PrincipalKind::Human,
            Scope {
                role: Role::OPERATOR,
                caps: Scope::CAP_OBSERVE,
            },
            last_time,
        ),
        grant: old_pres_before_prune.grant,
        delegation: None,
    };
    assert!(matches!(
        store.verify_new_pairing(&pre_prune_grant_pres, &old_dev_key, last_time),
        Err(PairingError::PrePruneCredential {
            kind: CertKind::Grant,
            issued_at_ns: NOW,
            ..
        })
    ));

    // 3. Explicit prune after 24h+5m clears remaining accounts, and after 7d+5m clears the device.
    let after_all_accounts = last_time + DEFAULT_ACCOUNT_PRUNE_WINDOW_NS + 1;
    let pruned_accounts = db
        .prune_epoch(&robot_bytes, after_all_accounts)
        .unwrap()
        .expect("remaining accounts must prune after 24h + 5m");
    assert!(pruned_accounts.revoked_accounts.is_empty());
    assert_eq!(pruned_accounts.revoked_devices, vec![revoked_dev_bytes]);
    assert_eq!(pruned_accounts.min_robot_epoch, row.min_robot_epoch + 1);

    let after_device = NOW + DEFAULT_DEVICE_PRUNE_WINDOW_NS + HOUR_NS;
    let pruned_device = db
        .prune_epoch(&robot_bytes, after_device)
        .unwrap()
        .expect("revoked device must prune after 7d + 5m");
    assert!(pruned_device.revoked_devices.is_empty());
    assert_eq!(
        pruned_device.min_robot_epoch,
        pruned_accounts.min_robot_epoch + 1
    );
    assert_eq!(
        pruned_device.pruned_before_ns, pruned_accounts.pruned_before_ns,
        "device-only pruning must not alter pruned_before_ns"
    );
    assert_eq!(
        pruned_device.device_pruned_before_ns, NOW,
        "device pruning must advance device_pruned_before_ns to the pruned device's revoked_at_ns"
    );
}
