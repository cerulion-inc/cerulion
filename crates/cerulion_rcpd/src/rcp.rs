// SPDX-License-Identifier: AGPL-3.0-only
//! The `CERULION_RCP` version switch, read once at launch and passed down.

use std::ffi::OsStr;
use std::fmt;

use crate::RcpdError;

/// The environment variable selecting which RCP behaviour `cerulion-rcpd`
/// serves (`1` or unset = RCP 1, `2` = RCP 2).
pub const RCP_ENV: &str = "CERULION_RCP";

/// The key under MCP `capabilities.experimental` carrying `{"number": 1 | 2}`.
pub const RCP_CAPABILITY_KEY: &str = "cerulion.rcp";

/// Which Robot Context Protocol behaviour `cerulion-rcpd` serves.
///
/// Read once in `main` from [`RCP_ENV`] via [`Rcp::from_env`] and passed down
/// explicitly.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Rcp {
    /// RCP 1: the default path.
    #[default]
    V1,
    /// RCP 2: experimental.
    V2,
}

impl Rcp {
    /// The resolved RCP number (`1` or `2`).
    pub const fn number(self) -> u8 {
        match self {
            Self::V1 => 1,
            Self::V2 => 2,
        }
    }

    /// Whether this value selects RCP 2.
    pub const fn is_v2(self) -> bool {
        matches!(self, Self::V2)
    }

    /// Parse an optional UTF-8 value of [`RCP_ENV`].
    ///
    /// Unset (`None`) and `"1"` select [`Rcp::V1`]; `"2"` selects [`Rcp::V2`].
    /// Any other value, including the empty string and values with surrounding
    /// whitespace, is refused.
    ///
    /// # Errors
    ///
    /// [`RcpdError::InvalidRcp`] when `value` is `Some` and neither `"1"` nor
    /// `"2"`.
    pub fn parse(value: Option<&str>) -> Result<Self, RcpdError> {
        match value {
            None | Some("1") => Ok(Self::V1),
            Some("2") => Ok(Self::V2),
            Some(other) => Err(RcpdError::InvalidRcp {
                value: other.to_owned(),
            }),
        }
    }

    /// Parse an optional OS string value of [`RCP_ENV`]. Non-UTF-8 values are
    /// refused rather than treated as unset.
    ///
    /// # Errors
    ///
    /// [`RcpdError::InvalidRcp`] when `value` is `Some` and neither `"1"` nor
    /// `"2"`.
    pub fn parse_os(value: Option<&OsStr>) -> Result<Self, RcpdError> {
        match value {
            None => Ok(Self::V1),
            Some(raw) => match raw.to_str() {
                Some(text) => Self::parse(Some(text)),
                None => Err(RcpdError::InvalidRcp {
                    value: raw.to_string_lossy().into_owned(),
                }),
            },
        }
    }

    /// Read [`RCP_ENV`] from the current process environment once.
    ///
    /// # Errors
    ///
    /// [`RcpdError::InvalidRcp`] when [`RCP_ENV`] is set to anything other
    /// than `"1"` or `"2"`.
    pub fn from_env() -> Result<Self, RcpdError> {
        Self::parse_os(std::env::var_os(RCP_ENV).as_deref())
    }
}

impl fmt::Display for Rcp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.number())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_accepts_unset_one_and_two() {
        assert_eq!(Rcp::parse(None).expect("unset"), Rcp::V1);
        assert_eq!(Rcp::parse(Some("1")).expect("1"), Rcp::V1);
        assert_eq!(Rcp::parse(Some("2")).expect("2"), Rcp::V2);
        assert_eq!(Rcp::V1.number(), 1);
        assert_eq!(Rcp::V2.number(), 2);
        assert!(!Rcp::V1.is_v2());
        assert!(Rcp::V2.is_v2());
        assert_eq!(Rcp::V1.to_string(), "1");
        assert_eq!(Rcp::V2.to_string(), "2");
        assert_eq!(Rcp::default(), Rcp::V1);
    }

    #[test]
    fn parse_refuses_empty_unknown_and_padded_values_in_one_line() {
        for bad in ["", "0", "3", "two", " 1", "2 ", "v2", "V2", "2\n3"] {
            let err = Rcp::parse(Some(bad)).expect_err(bad);
            let line = err.to_string();
            assert!(!line.contains('\n'), "must be one line: {line:?}");
            assert!(line.contains(RCP_ENV), "{line}");
            assert!(line.contains("1, 2"), "{line}");
            assert!(line.contains(&format!("{bad:?}")), "{line}");
        }
    }

    #[test]
    fn parse_is_deterministic_across_repeated_calls() {
        for input in [None, Some("1"), Some("2"), Some(""), Some("3"), Some("two")] {
            let first = Rcp::parse(input).map_err(|e| e.to_string());
            let second = Rcp::parse(input).map_err(|e| e.to_string());
            assert_eq!(first, second);
        }
    }

    #[cfg(unix)]
    #[test]
    fn parse_os_refuses_non_utf8_bytes() {
        use std::os::unix::ffi::OsStrExt;
        let raw = OsStr::from_bytes(b"\xff");
        let err = Rcp::parse_os(Some(raw)).expect_err("non-utf8 must refuse");
        let line = err.to_string();
        assert!(!line.contains('\n'), "{line:?}");
        assert!(line.contains(RCP_ENV), "{line}");
        assert!(line.contains("1, 2"), "{line}");
    }
}
