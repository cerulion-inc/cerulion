// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use crate::camera::{frame_to_mcp_content, Band, CameraLookupError};

pub(crate) const LOOK: &str = "look";

pub(super) fn tool() -> Tool {
    let schema = json!({"type":"object","additionalProperties":false,"required":["camera"],
        "properties":{"camera":{"type":"string"}}});
    Tool::new(
        LOOK,
        "Read the newest image from a named camera.",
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
        let excluded = "the camera frame belongs to an excluded or unavailable producer";
        // A remote read needs both rules: the frame's producer was admitted
        // when it was captured, and the topic admits remote access now.
        let _lease = match self.camera_feed.topic(camera, Band::Colour) {
            Some(topic) if crate::caller::remote().is_some() => {
                match self.journal.remote_lease(&topic) {
                    Ok(lease) => Some(lease),
                    Err(_) => return deny("local_only", excluded),
                }
            }
            _ => None,
        };
        match self
            .camera_feed
            .lookup_with_visibility(camera, Band::Colour)
        {
            Ok((_, false)) if crate::caller::remote().is_some() => deny("local_only", excluded),
            Ok((frame, _)) => {
                let receipt = self.record(LOOK, &digest, ReceiptOutcome::Ok);
                with_receipt(
                    CallToolResult::success(frame_to_mcp_content(&frame)),
                    receipt.as_ref(),
                )
            }
            Err(CameraLookupError::UnknownCamera) => deny("invalid_args", "unknown camera"),
            Err(CameraLookupError::NoFrameYet) => {
                deny("source_stale", "the camera has no frame yet")
            }
        }
    }
}
