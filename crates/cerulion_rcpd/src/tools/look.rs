// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use crate::camera::{frame_to_mcp_content, Band, CameraLookupError, CapturedFrame};

pub(crate) const LOOK: &str = "look";

pub(super) struct CameraRead {
    pub(super) capture: CapturedFrame,
    _scope: Option<cerulion_core::transport::egress_scope::RemoteTopicLease>,
}

pub(super) enum ReadError {
    Private,
    Lookup(CameraLookupError),
}

pub(super) fn tool() -> Tool {
    let schema = json!({"type":"object","additionalProperties":false,"required":["camera"],
        "properties":{"camera":{"type":"string"}}});
    Tool::new(
        LOOK,
        "Read the newest image from a named camera. If its metadata says depth: true, call locate with a pixel in this image to measure a point in the Body frame.",
        Arc::new(schema.as_object().unwrap().clone()),
    )
    .annotate(safety_annotations(SafetyClass::Read))
}

impl ToolHost {
    pub(super) fn look(&self, args: JsonObject) -> CallToolResult {
        let digest = args_digest(&Value::Object(args.clone()));
        let deny = |code, reason| {
            let receipt = self.record(LOOK, &digest, ReceiptOutcome::Denied);
            refusal(code, reason, receipt.as_ref(), Value::Null)
        };
        let Some(camera) = args
            .get("camera")
            .and_then(Value::as_str)
            .filter(|_| args.len() == 1)
        else {
            return deny("invalid_args", "look requires exactly one camera name");
        };
        match self.camera_frame(camera, Band::Colour) {
            Ok(read) => {
                let receipt = self.record(LOOK, &digest, ReceiptOutcome::Ok);
                with_receipt(
                    CallToolResult::success(frame_to_mcp_content(&read.capture.frame)),
                    receipt.as_ref(),
                )
            }
            Err(ReadError::Private) => deny(
                "local_only",
                "the camera frame belongs to an excluded or unavailable producer",
            ),
            Err(ReadError::Lookup(CameraLookupError::UnknownCamera)) => {
                deny("invalid_args", "unknown camera")
            }
            Err(ReadError::Lookup(CameraLookupError::NoFrameYet)) => {
                deny("source_stale", "the camera has no frame yet")
            }
        }
    }

    pub(super) fn camera_frame(&self, camera: &str, band: Band) -> Result<CameraRead, ReadError> {
        let remote = crate::caller::remote().is_some();
        let scope = if remote {
            self.camera_feed
                .topic(camera, band)
                .map(|topic| self.journal.remote_lease(&topic))
                .transpose()
                .map_err(|_| ReadError::Private)?
        } else {
            None
        };
        let capture = self
            .camera_feed
            .capture(camera, band)
            .map_err(ReadError::Lookup)?;
        if remote && !capture.remotely_visible {
            return Err(ReadError::Private);
        }
        Ok(CameraRead {
            capture,
            _scope: scope,
        })
    }
}
