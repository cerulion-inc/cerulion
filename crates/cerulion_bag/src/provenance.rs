// SPDX-License-Identifier: AGPL-3.0-only
//! Structured provenance metadata written into the `cerulion.provenance` MCAP
//! Metadata record.
//!
//! Standard MCAP tools (such as Foxglove and `mcap info`) read top-level
//! Metadata records directly. Stamping build, host, and binary identity into
//! `cerulion.provenance` complements `__cerulion/recorder.json` (which stays
//! the replay-contract carrier for `trace_format`, `coordination`, and
//! driver stamps).

use std::collections::BTreeMap;
use std::fs::File;
use std::io::Read;
use std::path::Path;
use std::sync::OnceLock;

use sha2::{Digest, Sha256};

/// Standard MCAP Metadata record name for Cerulion recording provenance.
pub const PROVENANCE_METADATA_NAME: &str = "cerulion.provenance";

/// Sentinel value used when a provenance field cannot be determined.
pub const PROVENANCE_UNKNOWN: &str = "unknown";

/// Key for the git commit SHA of the recording build.
pub const KEY_GIT_COMMIT: &str = "git_commit";
/// Key for whether the recording build had tracked local modifications.
pub const KEY_GIT_DIRTY: &str = "git_dirty";
/// Key for the recording host's CPU architecture (`std::env::consts::ARCH`).
pub const KEY_TARGET_ARCH: &str = "target_arch";
/// Key for the recording host's operating system (`std::env::consts::OS`).
pub const KEY_TARGET_OS: &str = "target_os";
/// Key for the lowercase hex SHA-256 digest of the recording binary.
pub const KEY_BINARY_SHA256: &str = "binary_sha256";
/// Key for the Cerulion package version (`CARGO_PKG_VERSION`).
pub const KEY_CERULION_VERSION: &str = "cerulion_version";

/// The ordered canonical keys of `cerulion.provenance`, used for stable
/// human-readable display.
pub const PROVENANCE_STANDARD_KEYS: &[&str] = &[
    KEY_CERULION_VERSION,
    KEY_GIT_COMMIT,
    KEY_GIT_DIRTY,
    KEY_TARGET_ARCH,
    KEY_TARGET_OS,
    KEY_BINARY_SHA256,
];

/// Recording-time build and host provenance stored in a bag's
/// `cerulion.provenance` MCAP Metadata record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BagProvenance {
    /// Git commit SHA at build time, or `"unknown"` when built outside git.
    pub git_commit: String,
    /// `"true"`, `"false"`, or `"unknown"` indicating tracked-tree dirtiness.
    pub git_dirty: String,
    /// CPU architecture of the recording host (`std::env::consts::ARCH`).
    pub target_arch: String,
    /// Operating system of the recording host (`std::env::consts::OS`).
    pub target_os: String,
    /// Lowercase hex SHA-256 of the recording binary, or `"unknown"` if unreadable.
    pub binary_sha256: String,
    /// Cerulion package version (`CARGO_PKG_VERSION`).
    pub cerulion_version: String,
    /// Any additional forward-compatible keys present in the metadata map.
    pub extra: BTreeMap<String, String>,
}

impl BagProvenance {
    /// Capture provenance for the currently running binary.
    ///
    /// The SHA-256 digest of `std::env::current_exe()` is computed once per
    /// process and cached in a `OnceLock` so repeated bag creations or
    /// Flashback captures do not re-hash the executable.
    pub fn current() -> Self {
        Self {
            git_commit: option_env!("CERULION_GIT_COMMIT")
                .filter(|s| !s.is_empty())
                .unwrap_or(PROVENANCE_UNKNOWN)
                .to_string(),
            git_dirty: option_env!("CERULION_GIT_DIRTY")
                .filter(|s| !s.is_empty())
                .unwrap_or(PROVENANCE_UNKNOWN)
                .to_string(),
            target_arch: std::env::consts::ARCH.to_string(),
            target_os: std::env::consts::OS.to_string(),
            binary_sha256: current_binary_sha256().to_string(),
            cerulion_version: env!("CARGO_PKG_VERSION").to_string(),
            extra: BTreeMap::new(),
        }
    }

    /// Convert into the deterministic `BTreeMap<String, String>` payload for
    /// [`crate::BagWriter::write_metadata`].
    pub fn to_metadata(&self) -> BTreeMap<String, String> {
        let mut out = self.extra.clone();
        out.insert(KEY_GIT_COMMIT.to_string(), self.git_commit.clone());
        out.insert(KEY_GIT_DIRTY.to_string(), self.git_dirty.clone());
        out.insert(KEY_TARGET_ARCH.to_string(), self.target_arch.clone());
        out.insert(KEY_TARGET_OS.to_string(), self.target_os.clone());
        out.insert(KEY_BINARY_SHA256.to_string(), self.binary_sha256.clone());
        out.insert(
            KEY_CERULION_VERSION.to_string(),
            self.cerulion_version.clone(),
        );
        out
    }

    /// Parse a `cerulion.provenance` metadata map into [`BagProvenance`].
    ///
    /// Missing standard keys default to `"unknown"`. Any non-standard keys are
    /// preserved in [`Self::extra`] so newer fields survive round-trips.
    pub fn from_metadata(entries: &BTreeMap<String, String>) -> Self {
        let get = |key: &str| {
            entries
                .get(key)
                .map(|s| s.as_str())
                .filter(|s| !s.is_empty())
                .unwrap_or(PROVENANCE_UNKNOWN)
                .to_string()
        };
        let mut extra = BTreeMap::new();
        for (k, v) in entries {
            if !PROVENANCE_STANDARD_KEYS.contains(&k.as_str()) {
                extra.insert(k.clone(), v.clone());
            }
        }
        Self {
            git_commit: get(KEY_GIT_COMMIT),
            git_dirty: get(KEY_GIT_DIRTY),
            target_arch: get(KEY_TARGET_ARCH),
            target_os: get(KEY_TARGET_OS),
            binary_sha256: get(KEY_BINARY_SHA256),
            cerulion_version: get(KEY_CERULION_VERSION),
            extra,
        }
    }

    /// Return `target_arch` when present and known (neither empty nor `"unknown"`).
    pub fn known_target_arch(&self) -> Option<&str> {
        known_value(&self.target_arch)
    }

    /// Return `target_os` when present and known (neither empty nor `"unknown"`).
    pub fn known_target_os(&self) -> Option<&str> {
        known_value(&self.target_os)
    }

    /// Return `cerulion_version` when present and known (neither empty nor `"unknown"`).
    pub fn known_cerulion_version(&self) -> Option<&str> {
        known_value(&self.cerulion_version)
    }

    /// Stream-hash a file on disk into a 64-character lowercase hex SHA-256
    /// digest. Returns `None` if the file cannot be opened or read.
    pub fn hash_file_sha256(path: &Path) -> Option<String> {
        let mut file = File::open(path).ok()?;
        let mut hasher = Sha256::new();
        let mut buf = [0u8; 64 * 1024];
        loop {
            let n = file.read(&mut buf).ok()?;
            if n == 0 {
                break;
            }
            hasher.update(&buf[..n]);
        }
        let digest = hasher.finalize();
        Some(encode_lower_hex(&digest))
    }
}

fn known_value(value: &str) -> Option<&str> {
    let trimmed = value.trim();
    if trimmed.is_empty() || trimmed == PROVENANCE_UNKNOWN {
        None
    } else {
        Some(trimmed)
    }
}

fn current_binary_sha256() -> &'static str {
    static CACHE: OnceLock<String> = OnceLock::new();
    CACHE.get_or_init(|| {
        std::env::current_exe()
            .ok()
            .and_then(|exe| BagProvenance::hash_file_sha256(&exe))
            .unwrap_or_else(|| PROVENANCE_UNKNOWN.to_string())
    })
}

fn encode_lower_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_standard_and_extra_keys_deterministically() {
        let mut extra = BTreeMap::new();
        extra.insert("custom_key".to_string(), "custom_val".to_string());
        let prov = BagProvenance {
            git_commit: "0123456789abcdef".to_string(),
            git_dirty: "false".to_string(),
            target_arch: "aarch64".to_string(),
            target_os: "linux".to_string(),
            binary_sha256: "deadbeef".to_string(),
            cerulion_version: "2.1.0".to_string(),
            extra,
        };
        let map = prov.to_metadata();
        assert_eq!(
            map.get(KEY_GIT_COMMIT).map(String::as_str),
            Some("0123456789abcdef")
        );
        assert_eq!(map.get(KEY_GIT_DIRTY).map(String::as_str), Some("false"));
        assert_eq!(
            map.get(KEY_TARGET_ARCH).map(String::as_str),
            Some("aarch64")
        );
        assert_eq!(map.get(KEY_TARGET_OS).map(String::as_str), Some("linux"));
        assert_eq!(
            map.get(KEY_BINARY_SHA256).map(String::as_str),
            Some("deadbeef")
        );
        assert_eq!(
            map.get(KEY_CERULION_VERSION).map(String::as_str),
            Some("2.1.0")
        );
        assert_eq!(
            map.get("custom_key").map(String::as_str),
            Some("custom_val")
        );

        let parsed = BagProvenance::from_metadata(&map);
        assert_eq!(parsed, prov);
        assert_eq!(parsed.known_target_arch(), Some("aarch64"));
        assert_eq!(parsed.known_target_os(), Some("linux"));
        assert_eq!(parsed.known_cerulion_version(), Some("2.1.0"));
    }

    #[test]
    fn missing_keys_default_to_unknown_and_known_helpers_return_none() {
        let map = BTreeMap::new();
        let parsed = BagProvenance::from_metadata(&map);
        assert_eq!(parsed.git_commit, PROVENANCE_UNKNOWN);
        assert_eq!(parsed.git_dirty, PROVENANCE_UNKNOWN);
        assert_eq!(parsed.target_arch, PROVENANCE_UNKNOWN);
        assert_eq!(parsed.target_os, PROVENANCE_UNKNOWN);
        assert_eq!(parsed.binary_sha256, PROVENANCE_UNKNOWN);
        assert_eq!(parsed.cerulion_version, PROVENANCE_UNKNOWN);
        assert_eq!(parsed.known_target_arch(), None);
        assert_eq!(parsed.known_target_os(), None);
        assert_eq!(parsed.known_cerulion_version(), None);
    }

    #[test]
    fn hash_file_sha256_matches_nist_abc_vector() {
        let path = std::env::temp_dir().join(format!(
            "cerulion_bag_sha256_vec_{}.bin",
            std::process::id()
        ));
        std::fs::write(&path, b"abc").expect("write test vector");
        let digest = BagProvenance::hash_file_sha256(&path).expect("hash vector");
        std::fs::remove_file(&path).ok();
        // FIPS 180-4 SHA-256("abc")
        assert_eq!(
            digest,
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn current_provenance_populates_host_and_hex_sha256() {
        let cur = BagProvenance::current();
        assert_eq!(cur.target_arch, std::env::consts::ARCH);
        assert_eq!(cur.target_os, std::env::consts::OS);
        assert_eq!(cur.cerulion_version, env!("CARGO_PKG_VERSION"));
        assert_eq!(
            cur.binary_sha256.len(),
            64,
            "current_exe sha256 should be 64 hex chars, got: {}",
            cur.binary_sha256
        );
        assert!(cur.binary_sha256.chars().all(|c| c.is_ascii_hexdigit()));
        assert!(!cur.git_commit.is_empty());
        assert!(
            matches!(cur.git_dirty.as_str(), "true" | "false" | "unknown"),
            "unexpected git_dirty: {}",
            cur.git_dirty
        );
    }
}
