// SPDX-License-Identifier: AGPL-3.0-only
//! Token hashing. We persist only the SHA-256 hash of every opaque token
//! (session / refresh / device / magic-link), never the plaintext — a database
//! read never yields a usable credential. A rotated pair is also derived under a
//! key held only in memory ([`crate::session::derive_rotated_pair`]), so the
//! per-rotation salt stored beside the hashes does not change that.

use sha2::{Digest, Sha256};

/// Lowercase-hex SHA-256 of an opaque token string. Deterministic, so a presented
/// token is looked up by hashing it and matching the stored hash.
pub fn hash_token(token: &str) -> String {
    let digest = hash_token_bytes(token);
    let mut s = String::with_capacity(64);
    for b in digest {
        s.push_str(&format!("{b:02x}"));
    }
    s
}

/// Raw 32-byte SHA-256 digest of an opaque token string. Used for BLOB token-hash
/// columns such as `service_accounts.token_hash`.
pub fn hash_token_bytes(token: &str) -> [u8; 32] {
    Sha256::digest(token.as_bytes()).into()
}
