// SPDX-License-Identifier: AGPL-3.0-only
//! Startup check for `ROS_DISABLE_LOANED_MESSAGES=0` against the installed
//! `rclcpp` package manifest (`share/rclcpp/package.xml`).
//!
//! Releases of `rclcpp` before the loan-return fix (Jazzy < 28.1.23, Kilted <
//! 29.5.12, Lyrical < 32.0.4, Rolling < 33.2.0, and every Foxy, Galactic,
//! Humble and Iron release) return subscription loans right after the callback
//! rather than when the node drops its last `shared_ptr`. A node that keeps a
//! received message past its callback therefore reads reused or overwritten
//! memory. When `cerulion ros2` launches a child with
//! `ROS_DISABLE_LOANED_MESSAGES=0` on such an `rclcpp`, this module detects
//! the mismatch and emits one clear startup warning.

use std::ffi::OsStr;
use std::fmt;
use std::path::{Path, PathBuf};

/// The ROS 2 environment variable that opts a process into subscription loans.
pub const ROS_DISABLE_LOANED_MESSAGES_ENV: &str = "ROS_DISABLE_LOANED_MESSAGES";

/// Parsed `major.minor.patch` version from `rclcpp`'s `package.xml`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct RclcppVersion {
    pub major: u64,
    pub minor: u64,
    pub patch: u64,
}

impl RclcppVersion {
    pub const fn new(major: u64, minor: u64, patch: u64) -> Self {
        Self {
            major,
            minor,
            patch,
        }
    }
}

impl fmt::Display for RclcppVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}.{}.{}", self.major, self.minor, self.patch)
    }
}

/// Minimum `rclcpp` version that carries the loan-return fix for a ROS 2 distro.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoanReturnFixStatus {
    /// Fixed starting at this `rclcpp` version (inclusive).
    FixedAt(RclcppVersion),
    /// No release of this distro carries the loan-return fix.
    NeverFixed,
    /// Unrecognized distro name; do not guess.
    UnknownDistro,
}

/// Structured result when a startup warning should be emitted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoanSafetyWarning {
    pub distro: String,
    pub installed: RclcppVersion,
    /// `Some(ver)` when a newer release of this distro carries the fix; `None`
    /// when no release of this distro carries the fix.
    pub fixed_version: Option<RclcppVersion>,
}

/// True iff `ROS_DISABLE_LOANED_MESSAGES` is explicitly `"0"`.
pub fn loaned_messages_enabled(env_value: Option<&OsStr>) -> bool {
    matches!(env_value.and_then(|v| v.to_str()), Some("0"))
}

/// Return the loan-return fix status for a ROS 2 distro name.
pub fn distro_loan_return_fix(distro: &str) -> LoanReturnFixStatus {
    match distro.trim().to_ascii_lowercase().as_str() {
        "jazzy" => LoanReturnFixStatus::FixedAt(RclcppVersion::new(28, 1, 23)),
        "kilted" => LoanReturnFixStatus::FixedAt(RclcppVersion::new(29, 5, 12)),
        "lyrical" => LoanReturnFixStatus::FixedAt(RclcppVersion::new(32, 0, 4)),
        "rolling" => LoanReturnFixStatus::FixedAt(RclcppVersion::new(33, 2, 0)),
        "foxy" | "galactic" | "humble" | "iron" => LoanReturnFixStatus::NeverFixed,
        _ => LoanReturnFixStatus::UnknownDistro,
    }
}

/// Parse a `major.minor.patch` version string (ignoring surrounding whitespace
/// and any optional `-prerelease` / `+build` suffix on the patch segment).
pub fn parse_version(raw: &str) -> Option<RclcppVersion> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    let mut parts = trimmed.split('.');
    let major = parts.next()?.parse::<u64>().ok()?;
    let minor = parts.next()?.parse::<u64>().ok()?;
    let patch_raw = parts.next()?;
    if parts.next().is_some() {
        return None;
    }
    let patch_digits = patch_raw
        .split(['-', '+'])
        .next()
        .filter(|s| !s.is_empty())?;
    let patch = patch_digits.parse::<u64>().ok()?;
    Some(RclcppVersion::new(major, minor, patch))
}

/// Extract the `<version>...</version>` element from a ROS `package.xml`,
/// skipping XML comments (`<!-- ... -->`).
pub fn parse_package_xml_version(xml: &str) -> Option<RclcppVersion> {
    let stripped = strip_xml_comments(xml);
    let mut rest = stripped.as_str();
    while let Some(open_idx) = rest.find("<version") {
        let after_tag = &rest[open_idx + "<version".len()..];
        let first = after_tag.as_bytes().first().copied()?;
        if first != b'>' && !first.is_ascii_whitespace() {
            rest = after_tag;
            continue;
        }
        let close_open = after_tag.find('>')?;
        let content_start = &after_tag[close_open + 1..];
        let end_idx = content_start.find("</version>")?;
        return parse_version(&content_start[..end_idx]);
    }
    None
}

fn strip_xml_comments(xml: &str) -> String {
    let mut out = String::with_capacity(xml.len());
    let mut rest = xml;
    while let Some(start) = rest.find("<!--") {
        out.push_str(&rest[..start]);
        let after = &rest[start + 4..];
        match after.find("-->") {
            Some(end) => rest = &after[end + 3..],
            None => return out,
        }
    }
    out.push_str(rest);
    out
}

/// Locate `share/rclcpp/package.xml` across `AMENT_PREFIX_PATH` entries first,
/// falling back to `/opt/ros/<ROS_DISTRO>/share/rclcpp/package.xml`.
pub fn find_rclcpp_package_xml(
    ament_prefix_path: Option<&OsStr>,
    ros_distro: Option<&str>,
) -> Option<PathBuf> {
    if let Some(paths) = ament_prefix_path {
        for prefix in std::env::split_paths(paths) {
            if prefix.as_os_str().is_empty() {
                continue;
            }
            let candidate = prefix.join("share/rclcpp/package.xml");
            if candidate.is_file() {
                return Some(candidate);
            }
        }
    }
    if let Some(distro) = ros_distro.map(str::trim).filter(|d| !d.is_empty()) {
        if !distro.contains('/') && !distro.contains('\\') && !distro.contains("..") {
            let fallback = Path::new("/opt/ros")
                .join(distro)
                .join("share/rclcpp/package.xml");
            if fallback.is_file() {
                return Some(fallback);
            }
        }
    }
    None
}

/// Pure decision: given the child's `ROS_DISABLE_LOANED_MESSAGES` value,
/// `ROS_DISTRO`, and the parsed `rclcpp` version, return `Some(warning)` iff
/// subscription loans are enabled on an `rclcpp` that lacks the loan-return
/// fix for its distro.
pub fn evaluate_loan_safety(
    ros_disable_loaned: Option<&OsStr>,
    ros_distro: Option<&str>,
    installed_version: Option<RclcppVersion>,
) -> Option<LoanSafetyWarning> {
    if !loaned_messages_enabled(ros_disable_loaned) {
        return None;
    }
    let distro = ros_distro?.trim();
    if distro.is_empty() {
        return None;
    }
    let installed = installed_version?;
    match distro_loan_return_fix(distro) {
        LoanReturnFixStatus::FixedAt(min_fixed) if installed < min_fixed => {
            Some(LoanSafetyWarning {
                distro: distro.to_ascii_lowercase(),
                installed,
                fixed_version: Some(min_fixed),
            })
        }
        LoanReturnFixStatus::NeverFixed => Some(LoanSafetyWarning {
            distro: distro.to_ascii_lowercase(),
            installed,
            fixed_version: None,
        }),
        LoanReturnFixStatus::FixedAt(_) | LoanReturnFixStatus::UnknownDistro => None,
    }
}

/// Check the staged child environment (falling back to the current process
/// environment for inherited variables) and emit ONE `tracing::warn!` if
/// `ROS_DISABLE_LOANED_MESSAGES=0` is set against an `rclcpp` release that
/// lacks the loan-return fix.
pub fn warn_if_loaned_messages_unsafe(staged_env: &[(String, String)]) {
    let lookup = |key: &str| -> Option<std::ffi::OsString> {
        staged_env
            .iter()
            .rev()
            .find(|(k, _)| k == key)
            .map(|(_, v)| std::ffi::OsString::from(v))
            .or_else(|| std::env::var_os(key))
    };
    let ros_disable = lookup(ROS_DISABLE_LOANED_MESSAGES_ENV);
    if !loaned_messages_enabled(ros_disable.as_deref()) {
        return;
    }
    let ros_distro_os = lookup("ROS_DISTRO");
    let ros_distro = ros_distro_os.as_deref().and_then(OsStr::to_str);
    let ament_prefix = lookup("AMENT_PREFIX_PATH");
    let installed = find_rclcpp_package_xml(ament_prefix.as_deref(), ros_distro)
        .and_then(|path| std::fs::read_to_string(path).ok())
        .and_then(|xml| parse_package_xml_version(&xml));
    let Some(warning) = evaluate_loan_safety(ros_disable.as_deref(), ros_distro, installed) else {
        return;
    };
    if let Some(fixed) = warning.fixed_version {
        tracing::warn!(
            distro = %warning.distro,
            installed_version = %warning.installed,
            fixed_version = %fixed,
            "ROS_DISABLE_LOANED_MESSAGES=0 is set with an rclcpp release that returns \
             subscription loans right after the callback: any received message kept past \
             the callback will be reused and overwritten under the node. Keep only copies \
             of received messages, update ROS to the fixed rclcpp release, or unset \
             ROS_DISABLE_LOANED_MESSAGES"
        );
    } else {
        tracing::warn!(
            distro = %warning.distro,
            installed_version = %warning.installed,
            "ROS_DISABLE_LOANED_MESSAGES=0 is set on a ROS 2 distro where no rclcpp \
             release carries the loan-return fix: loans are returned right after the \
             callback, so any received message kept past the callback will be reused and \
             overwritten under the node. Keep only copies of received messages, upgrade \
             to a newer ROS 2 distro, or unset ROS_DISABLE_LOANED_MESSAGES"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_rclcpp_package_xml_version_and_skips_comments() {
        let xml = r#"<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>rclcpp</name>
  <!-- <version>99.99.99</version> -->
  <version> 28.1.22 </version>
  <description>The ROS client library in C++.</description>
</package>
"#;
        assert_eq!(
            parse_package_xml_version(xml),
            Some(RclcppVersion::new(28, 1, 22))
        );
    }

    #[test]
    fn parses_package_xml_with_version_attributes_and_skips_similar_tag_names() {
        let xml = r#"<package>
  <version_info>1.2.3</version_info>
  <version format="semver">32.0.4-rc1</version>
</package>"#;
        assert_eq!(
            parse_package_xml_version(xml),
            Some(RclcppVersion::new(32, 0, 4))
        );
    }

    #[test]
    fn rejects_malformed_or_missing_versions() {
        assert_eq!(parse_version(""), None);
        assert_eq!(parse_version("28.1"), None);
        assert_eq!(parse_version("28.1.23.4"), None);
        assert_eq!(parse_version("28.x.23"), None);
        assert_eq!(
            parse_package_xml_version("<package><name>rclcpp</name></package>"),
            None
        );
        assert_eq!(
            parse_package_xml_version("<package><version>bad</version></package>"),
            None
        );
    }

    #[test]
    fn distro_boundaries_match_the_exact_fixed_releases() {
        let enabled = Some(OsStr::new("0"));

        // Jazzy: fixed at 28.1.23
        let w = evaluate_loan_safety(enabled, Some("jazzy"), Some(RclcppVersion::new(28, 1, 22)))
            .expect("jazzy 28.1.22 must warn");
        assert_eq!(w.distro, "jazzy");
        assert_eq!(w.installed, RclcppVersion::new(28, 1, 22));
        assert_eq!(w.fixed_version, Some(RclcppVersion::new(28, 1, 23)));
        assert_eq!(
            evaluate_loan_safety(enabled, Some("jazzy"), Some(RclcppVersion::new(28, 1, 23))),
            None
        );
        assert_eq!(
            evaluate_loan_safety(enabled, Some("Jazzy"), Some(RclcppVersion::new(28, 2, 0))),
            None
        );

        // Kilted: fixed at 29.5.12
        let w = evaluate_loan_safety(enabled, Some("kilted"), Some(RclcppVersion::new(29, 5, 11)))
            .expect("kilted 29.5.11 must warn");
        assert_eq!(w.fixed_version, Some(RclcppVersion::new(29, 5, 12)));
        assert_eq!(
            evaluate_loan_safety(enabled, Some("kilted"), Some(RclcppVersion::new(29, 5, 12))),
            None
        );

        // Lyrical: fixed at 32.0.4
        let w = evaluate_loan_safety(enabled, Some("lyrical"), Some(RclcppVersion::new(32, 0, 3)))
            .expect("lyrical 32.0.3 must warn");
        assert_eq!(w.fixed_version, Some(RclcppVersion::new(32, 0, 4)));
        assert_eq!(
            evaluate_loan_safety(enabled, Some("lyrical"), Some(RclcppVersion::new(32, 0, 4))),
            None
        );

        // Rolling: fixed at 33.2.0
        let w = evaluate_loan_safety(enabled, Some("rolling"), Some(RclcppVersion::new(33, 1, 9)))
            .expect("rolling 33.1.9 must warn");
        assert_eq!(w.fixed_version, Some(RclcppVersion::new(33, 2, 0)));
        assert_eq!(
            evaluate_loan_safety(enabled, Some("rolling"), Some(RclcppVersion::new(33, 2, 0))),
            None
        );

        // Foxy, Galactic, Humble, Iron: no release carries the fix
        for (distro, ver) in [
            ("foxy", RclcppVersion::new(2, 4, 3)),
            ("galactic", RclcppVersion::new(9, 2, 1)),
            ("humble", RclcppVersion::new(16, 0, 12)),
            ("iron", RclcppVersion::new(21, 0, 8)),
        ] {
            let w = evaluate_loan_safety(enabled, Some(distro), Some(ver))
                .unwrap_or_else(|| panic!("{distro} {ver} must warn"));
            assert_eq!(w.distro, distro);
            assert_eq!(w.installed, ver);
            assert_eq!(w.fixed_version, None);
        }

        // Unknown distro or missing version: no false warning
        assert_eq!(
            evaluate_loan_safety(
                enabled,
                Some("future_distro"),
                Some(RclcppVersion::new(1, 0, 0))
            ),
            None
        );
        assert_eq!(evaluate_loan_safety(enabled, Some("jazzy"), None), None);
        assert_eq!(
            evaluate_loan_safety(enabled, None, Some(RclcppVersion::new(28, 1, 0))),
            None
        );
    }

    #[test]
    fn env_gating_warns_only_for_explicit_zero() {
        let old = Some(RclcppVersion::new(28, 1, 0));
        assert_eq!(evaluate_loan_safety(None, Some("jazzy"), old), None);
        assert_eq!(
            evaluate_loan_safety(Some(OsStr::new("1")), Some("jazzy"), old),
            None
        );
        assert_eq!(
            evaluate_loan_safety(Some(OsStr::new("")), Some("jazzy"), old),
            None
        );
        assert_eq!(
            evaluate_loan_safety(Some(OsStr::new("false")), Some("jazzy"), old),
            None
        );
        assert!(evaluate_loan_safety(Some(OsStr::new("0")), Some("jazzy"), old).is_some());
    }

    #[test]
    fn finds_rclcpp_package_xml_across_ament_prefix_path() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let empty_prefix = tmp.path().join("overlay");
        let ros_prefix = tmp.path().join("underlay");
        std::fs::create_dir_all(&empty_prefix).expect("create overlay");
        let pkg_dir = ros_prefix.join("share/rclcpp");
        std::fs::create_dir_all(&pkg_dir).expect("create pkg dir");
        let pkg_xml = pkg_dir.join("package.xml");
        std::fs::write(
            &pkg_xml,
            "<package><name>rclcpp</name><version>28.1.22</version></package>",
        )
        .expect("write package.xml");

        let joined = std::env::join_paths([&empty_prefix, &ros_prefix]).expect("join_paths");
        let found = find_rclcpp_package_xml(Some(joined.as_os_str()), Some("jazzy"))
            .expect("must find package.xml in underlay");
        assert_eq!(found, pkg_xml);
        let parsed = parse_package_xml_version(&std::fs::read_to_string(&found).expect("read xml"));
        assert_eq!(parsed, Some(RclcppVersion::new(28, 1, 22)));
    }
}
