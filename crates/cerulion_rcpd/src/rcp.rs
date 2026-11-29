// SPDX-License-Identifier: AGPL-3.0-only
//! The `CERULION_RCP` version switch, read once at launch and passed down.

use std::ffi::OsStr;

use crate::RcpdError;

/// Environment variable selecting RCP 1 (unset or `"1"`) or RCP 2 (`"2"`).
pub const RCP_ENV: &str = "CERULION_RCP";

/// MCP `capabilities.experimental` key carrying `{"number": 1 | 2}`.
pub const RCP_CAPABILITY_KEY: &str = "cerulion.rcp";

/// Which Robot Context Protocol behaviour `cerulion-rcpd` serves.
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

    /// Parse an optional value of [`RCP_ENV`] (unset/`"1"` = V1, `"2"` = V2;
    /// anything else, empty or non-UTF-8 included, is refused).
    ///
    /// # Errors
    ///
    /// [`RcpdError::InvalidRcp`] when `value` is `Some` and neither `"1"` nor `"2"`.
    pub fn parse(value: Option<&OsStr>) -> Result<Self, RcpdError> {
        let Some(raw) = value else {
            return Ok(Self::V1);
        };
        match raw.to_str() {
            Some("1") => Ok(Self::V1),
            Some("2") => Ok(Self::V2),
            _ => Err(RcpdError::InvalidRcp {
                value: raw.to_string_lossy().into_owned(),
            }),
        }
    }

    /// Read [`RCP_ENV`] from the process environment once.
    ///
    /// # Errors
    ///
    /// [`RcpdError::InvalidRcp`] when [`RCP_ENV`] is set to anything other than `"1"` or `"2"`.
    pub fn from_env() -> Result<Self, RcpdError> {
        Self::parse(std::env::var_os(RCP_ENV).as_deref())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_accepts_unset_one_and_two() {
        assert_eq!(Rcp::parse(None).unwrap(), Rcp::V1);
        assert_eq!(Rcp::parse(Some(OsStr::new("1"))).unwrap(), Rcp::V1);
        assert_eq!(Rcp::parse(Some(OsStr::new("2"))).unwrap(), Rcp::V2);
        assert_eq!((Rcp::V1.number(), Rcp::V2.number()), (1, 2));
        assert_eq!((Rcp::V1.is_v2(), Rcp::V2.is_v2()), (false, true));
        assert_eq!(Rcp::default(), Rcp::V1);
    }

    #[test]
    fn parse_refuses_bad_values_in_one_line_and_is_deterministic() {
        for bad in ["", "0", "3", "two", " 1", "2 ", "v2", "V2", "2\n3"] {
            let input = Some(OsStr::new(bad));
            let line = Rcp::parse(input).unwrap_err().to_string();
            assert_eq!(line, Rcp::parse(input).unwrap_err().to_string());
            let ok = !line.contains('\n') && line.contains(RCP_ENV) && line.contains("1, 2");
            assert!(ok && line.contains(&format!("{bad:?}")), "{line}");
        }
        #[cfg(unix)]
        {
            use std::os::unix::ffi::OsStrExt;
            let line = Rcp::parse(Some(OsStr::from_bytes(b"\xff")))
                .unwrap_err()
                .to_string();
            assert!(!line.contains('\n') && line.contains(RCP_ENV) && line.contains("1, 2"));
        }
    }
}
