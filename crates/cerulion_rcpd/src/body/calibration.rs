// SPDX-License-Identifier: AGPL-3.0-only
//! Pinhole intrinsics and the optical frame relative to its URDF link.

use super::Sensor;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Intrinsics {
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) fx: f64,
    pub(crate) fy: f64,
    pub(crate) cx: f64,
    pub(crate) cy: f64,
}

#[derive(Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Mount {
    pub(crate) link: String,
    pub(crate) position: [f64; 3],
    pub(crate) orientation: [f64; 4],
}

impl Sensor {
    pub(super) fn validate(&self) -> Result<(), &'static str> {
        if self.kind != "camera" && (self.intrinsics.is_some() || self.mount.is_some()) {
            return Err("only a camera can declare intrinsics or mount");
        }
        if let Some(i) = self.intrinsics {
            if i.width == 0
                || i.height == 0
                || i.fx <= 0.
                || i.fy <= 0.
                || ![i.fx, i.fy, i.cx, i.cy].into_iter().all(f64::is_finite)
            {
                return Err("invalid intrinsics: use positive dimensions and focal lengths and finite pixel coordinates");
            }
        }
        if let Some(m) = &self.mount {
            if !m.position.into_iter().all(f64::is_finite) {
                return Err("mount.position must be finite");
            }
            let norm = m.orientation.into_iter().fold(0_f64, f64::hypot);
            if !norm.is_finite() || (norm - 1.).abs() > 1e-6 {
                return Err("mount.orientation must be a unit quaternion [w,x,y,z]");
            }
        }
        Ok(())
    }
}

impl Intrinsics {
    pub(crate) fn deproject(self, x: u32, y: u32, depth: f64) -> [f64; 3] {
        [
            (f64::from(x) - self.cx) / self.fx * depth,
            (f64::from(y) - self.cy) / self.fy * depth,
            depth,
        ]
    }
}
