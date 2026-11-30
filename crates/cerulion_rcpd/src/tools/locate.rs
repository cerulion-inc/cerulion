// SPDX-License-Identifier: AGPL-3.0-only
//! Locate a measured depth pixel in the Body frame.

use super::*;
use crate::camera::Band;
use crate::journal::DRIVER_FRESHNESS;
use serde::Deserialize;
use std::io::Cursor;

pub(crate) const LOCATE: &str = "locate";
const MAX_DECODED: usize = 16 * 1024 * 1024;
// Image decoding runs off the MCP executor. A cancelled call keeps its permit
// until the blocking task exits, so concurrent reads cannot exhaust memory.
static DECODERS: tokio::sync::Semaphore = tokio::sync::Semaphore::const_new(2);
type Failure = (&'static str, &'static str);

pub(super) fn tool() -> Tool {
    let schema = json!({"type":"object","additionalProperties":false,"required":["camera","x","y"],
        "properties":{"camera":{"type":"string"},"x":{"type":"integer","minimum":0},"y":{"type":"integer","minimum":0}}});
    Tool::new(LOCATE, "Call look on a camera with depth, choose the pixel at the centre of the object, then call locate with its camera name and integer x (right), y (down). (0,0) is the top-left pixel centre. Use point {x,y,z} in metres in the named Body frame with move_tip; it is the visible surface, so choose a clear approach waypoint. camera and pixel identify the sample, depth_m is the median optical-axis distance in metres from valid neighbours in a 5 by 5 window, observed_at_ns and seq are the depth frame's capture timestamp in nanoseconds and sequence. After moving the camera, let it settle and look again.",
        Arc::new(schema.as_object().unwrap().clone())).annotate(safety_annotations(SafetyClass::Read))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Pixel {
    camera: String,
    x: u32,
    y: u32,
}

fn median(bytes: &[u8], size: [u32; 2], x: u32, y: u32) -> Result<f64, Failure> {
    let invalid = (
        "source_stale",
        "Wait for a valid calibrated 16-bit depth PNG, then look and locate again.",
    );
    let mut decoder =
        png::Decoder::new_with_limits(Cursor::new(bytes), png::Limits { bytes: MAX_DECODED });
    decoder.ignore_checksums(false);
    decoder.set_ignore_text_chunk(true);
    decoder.set_ignore_iccp_chunk(true);
    let mut reader = decoder.read_info().map_err(|_| invalid)?;
    let i = reader.info();
    if [i.width, i.height] != size
        || x >= i.width
        || y >= i.height
        || i.animation_control.is_some()
        || i.color_type != png::ColorType::Grayscale
        || i.bit_depth != png::BitDepth::Sixteen
    {
        return Err(invalid);
    }
    let len = reader
        .output_buffer_size()
        .filter(|n| *n <= MAX_DECODED)
        .ok_or(invalid)?;
    let mut pixels = vec![0; len];
    reader.next_frame(&mut pixels).map_err(|_| invalid)?;
    reader.finish().map_err(|_| invalid)?;
    let mut samples = [0_u16; 25];
    let mut n = 0;
    for row in y.saturating_sub(2)..=y.saturating_add(2).min(size[1] - 1) {
        for col in x.saturating_sub(2)..=x.saturating_add(2).min(size[0] - 1) {
            let k = 2 * (row as usize * size[0] as usize + col as usize);
            let mm = u16::from_be_bytes([pixels[k], pixels[k + 1]]);
            if mm != 0 {
                samples[n] = mm;
                n += 1;
            }
        }
    }
    if n == 0 {
        return Err(("no_depth", "No valid depth near this pixel. Choose another pixel on the object or look from another camera."));
    }
    samples[..n].sort_unstable();
    Ok((f64::from(samples[(n - 1) / 2]) + f64::from(samples[n / 2])) / 2000.)
}

impl ToolHost {
    pub(super) async fn locate(&self, body: &BodyView, args: JsonObject) -> CallToolResult {
        let args = Value::Object(args);
        let digest = args_digest(&args);
        match self.locate_pixel(body, args).await {
            Ok(value) => receipted_read(
                value,
                self.record(LOCATE, &digest, ReceiptOutcome::Ok).as_ref(),
            ),
            Err((code, message)) => refusal(
                code,
                message,
                self.record(LOCATE, &digest, ReceiptOutcome::Denied)
                    .as_ref(),
                Value::Null,
            ),
        }
    }

    async fn locate_pixel(&self, body: &BodyView, args: Value) -> Result<Value, Failure> {
        let Pixel {camera, x, y} = serde_json::from_value(args).map_err(|_| ("invalid_args", "Pass exactly camera, x and y; use nonnegative integer pixel coordinates from look."))?;
        let (i, mount) = body.camera_calibration(&camera).ok_or((
            "invalid_args",
            "Choose a camera with depth: true in describe_robot or look.",
        ))?;
        if x >= i.width || y >= i.height {
            return Err(("invalid_args", "Choose a pixel inside the width and height reported by look; indexing starts at zero."));
        }
        let permit = DECODERS
            .acquire()
            .await
            .expect("decoder semaphore remains open");
        let read = self.camera_frame(&camera, Band::Depth).map_err(|error| match error {
                look::ReadError::Private => ("local_only", "Read depth locally or ask the operator to share the depth topic."),
                look::ReadError::Lookup(_) => ("source_stale", "Wait for the camera's first calibrated depth frame, then look and locate again."),
            })?;
        let capture = read.capture;
        let frame = capture.frame;
        let data = frame.bytes;
        let depth = tokio::task::spawn_blocking(move || {
            let _permit = permit;
            median(&data, [i.width, i.height], x, y)
        })
        .await
        .map_err(|_| {
            (
                "source_stale",
                "Depth decoding stopped. Get a fresh frame and retry.",
            )
        })??;
        let obs = if body.mount_moves(mount) {
            let stale = (
                "source_stale",
                "Wait for a fresh joint observation with the depth capture's source timestamp, then look and locate again.",
            );
            let stamp_ns = capture
                .source_stamp_ns
                .filter(|_| capture.arrived.elapsed() < DRIVER_FRESHNESS)
                .ok_or(stale)?;
            Some(
                self.journal
                    .driver_sample_at(stamp_ns, capture.arrived, crate::caller::remote().is_some())
                    .map_err(|_| {
                        (
                            "local_only",
                            "Read locally or ask the operator to share the driver observation.",
                        )
                    })?
                    .filter(|(_, receipt)| receipt.elapsed() < DRIVER_FRESHNESS)
                    .and_then(|(text, _)| cerulion_rcp::Observation::parse(&text).ok())
                    .ok_or(stale)?,
            )
        } else {
            None
        };
        let optical = i.deproject(x, y, depth);
        let (root, [px, py, pz]) = body.camera_point(mount, optical, obs.as_ref())?;
        Ok(
            json!({"camera":camera,"pixel":{"x":x,"y":y},"depth_m":depth,"point":{"x":px,"y":py,"z":pz},
                "frame":root,"observed_at_ns":frame.observed_at_ns,"seq":frame.seq}),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn median_uses_only_valid_neighbours_and_refuses_an_unreadable_frame() {
        // docs/rcp.md, Locating a point: optical millimetres, zeros, a 5 by 5
        // window, and a single bounded 16-bit greyscale frame.
        let mut values = [0u16; 49];
        for (i, v) in [
            (0, 65000),
            (8, 400),
            (12, 500),
            (24, 9000),
            (40, 300),
            (48, 65535),
        ] {
            values[i] = v;
        }
        let mut encoded = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut encoded, 7, 7);
            enc.set_color(png::ColorType::Grayscale);
            enc.set_depth(png::BitDepth::Sixteen);
            enc.write_header()
                .unwrap()
                .write_image_data(
                    &values
                        .into_iter()
                        .flat_map(u16::to_be_bytes)
                        .collect::<Vec<_>>(),
                )
                .unwrap();
        }
        for _ in 0..2 {
            // At (3,3) the four included samples sort to 300,400,500,9000.
            assert_eq!(median(&encoded, [7, 7], 3, 3), Ok(0.45));
            assert_eq!(median(&encoded, [7, 7], 0, 6).unwrap_err().0, "no_depth");
        }
        for (bytes, size) in [
            (&encoded[..18], [7, 7]),
            (&encoded[..encoded.len() / 2], [7, 7]),
            (&encoded[..], [1, 49]),
        ] {
            assert_eq!(median(bytes, size, 0, 0).unwrap_err().0, "source_stale");
        }
    }
}
