// SPDX-License-Identifier: AGPL-3.0-only
//! RCP 2 `look` vectors: real camera frames as MCP images, the Body's camera
//! rows, argument checks and producer scope, over MCP against a stand-in
//! driver and camera. Each test cites the `docs/rcp.md` section it pins.

use std::sync::atomic::Ordering;
use std::time::Duration;

use base64::Engine as _;
use cerulion_core::CerulionPublisher;
use native_ros2_messages::sensor_msgs::CompressedImage;
use rmcp::model::{CallToolRequestParams, CallToolResult, ReadResourceRequestParams};
use serde_json::{json, Value};

use super::arm_vectors::{call, Rig, CARD, URDF, WAIT};

/// A 2x1 RGB PNG and the SHA-256 of its bytes.
const PNG: &str = "iVBORw0KGgoAAAANSUhEUgAAAAIAAAABCAIAAAB7QOjdAAAAD0lEQVR4nGP4EyBnFPAHAAopAum7t5LIAAAAAElFTkSuQmCC";
const PNG_SHA256: &str = "5134db1bc51068b10e9adbb72fb51ccd1493c440d32a19c9c4ba48f4d6248567";

fn png() -> Vec<u8> {
    base64::engine::general_purpose::STANDARD
        .decode(PNG)
        .unwrap()
}

/// Publish the PNG on `camera` stamped 2.000000010 s; returns its sequence.
fn publish_png(camera: &mut CerulionPublisher) -> u64 {
    let seq = u64::from(camera.sequence());
    let mut frame = camera.loan_proxy::<CompressedImage>().unwrap();
    frame
        .with_header(|header| {
            header.set_frame_id("")?;
            header.stamp.sec = 2;
            header.stamp.nanosec = 10;
            Ok(())
        })
        .unwrap();
    frame.set_format("png").unwrap();
    frame.set_data(&png()).unwrap();
    seq
}

/// Wait until the daemon's camera store holds frame `seq` of `front`.
async fn captured(rig: &Rig, seq: u64) {
    tokio::time::timeout(WAIT, async {
        while rig.cameras.feed().lookup("front").map(|frame| frame.seq) != Ok(seq) {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
}

fn metadata(seq: u64) -> Value {
    json!({"camera":"front","seq":seq,"observed_at_ns":2_000_000_010u64,
        "mime_type":"image/png","width":2,"height":1,"sha256":PNG_SHA256})
}

/// Assert that `result` is the two `look` blocks for frame `seq`.
fn assert_frame(result: &CallToolResult, seq: u64) {
    assert_ne!(result.is_error, Some(true));
    assert_eq!(result.content.len(), 2);
    let text: Value = serde_json::from_str(&result.content[0].as_text().unwrap().text).unwrap();
    assert_eq!(text, metadata(seq));
    let image = result.content[1].as_image().unwrap();
    assert_eq!(image.mime_type, "image/png");
    assert_eq!(image.data, PNG);
}

async fn look(rig: &Rig) -> CallToolResult {
    rig.client
        .call_tool(
            CallToolRequestParams::new("look")
                .with_arguments(json!({"camera":"front"}).as_object().unwrap().clone()),
        )
        .await
        .unwrap()
}

async fn remote_look(rig: &Rig) -> CallToolResult {
    cerulion_rcpd::caller::scope(
        "iroh:camera-oracle".into(),
        rig.host.call(
            "look",
            Some(json!({"camera":"front"}).as_object().unwrap().clone()),
        ),
    )
    .await
}

#[tokio::test]
async fn the_body_marks_mapped_cameras_and_an_unmapped_one_does_not_block_motion() {
    // docs/rcp.md, The Body (`sensors[]`, `differences[]`) and Camera images:
    // a `driver.cameras` entry the card does not name is listed and does
    // not block motion.
    let mut rig = Rig::start_with_cameras(CARD, URDF, true, false, true).await;
    let body = rig
        .client
        .read_resource(ReadResourceRequestParams::new("robot://body"))
        .await
        .unwrap();
    let body = serde_json::to_value(body).unwrap();
    let body: Value = serde_json::from_str(body["contents"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(
        body["sensors"],
        json!([
            {"name":"front","kind":"camera","available":true,"depth":false,"intrinsics":null,"mount":null},
            {"name":"wrist","kind":"camera","available":false,"depth":false,"intrinsics":null,"mount":null},
        ])
    );
    assert_eq!(
        body["differences"],
        json!([{"kind":"camera_not_in_card","camera":"spare"}])
    );
    assert_eq!(body["confirmation"]["status"], "confirmed_by_release");
    rig.observe(0, false).await;
    let args = json!({"targets":{"shoulder":{"position":1.0,"speed":0.5}}});
    let (moved, ()) = tokio::join!(call(&rig.client, "move_joints", args), async {
        let command = rig.driver.next().await;
        assert_eq!(command["tool"], "move_joints");
        rig.driver.outcome(&command, "completed", None, false, 0);
    });
    assert_eq!(moved.1["outcome"], "completed");
}

#[tokio::test]
async fn look_refuses_bad_arguments_and_unknown_or_silent_cameras() {
    // docs/rcp.md, Camera images: "An unknown camera or bad arguments
    // returns `invalid_args`. A configured camera that has sent no valid
    // frame returns `source_stale`."
    let mut rig = Rig::start_with_cameras(CARD, URDF, false, true, true).await;
    let shape = "look requires exactly one camera name";
    let rows = [
        (json!({}), "invalid_args", shape),
        (json!({"camera":5}), "invalid_args", shape),
        (json!({"camera":null}), "invalid_args", shape),
        (json!({"camera":"front","extra":1}), "invalid_args", shape),
        // An array is not a camera name.
        (json!({"camera":["front"]}), "invalid_args", shape),
        (json!({"camera":""}), "invalid_args", "unknown camera"),
        (json!({"camera":"FRONT"}), "invalid_args", "unknown camera"),
        // In the card, but no driver topic serves it.
        (json!({"camera":"wrist"}), "invalid_args", "unknown camera"),
        (
            json!({"camera":"front"}),
            "source_stale",
            "the camera has no frame yet",
        ),
        (
            json!({"camera":"spare"}),
            "source_stale",
            "the camera has no frame yet",
        ),
    ];
    for (args, code, message) in &rows {
        let (error, reply) = call(&rig.client, "look", args.clone()).await;
        assert!(error, "{args}");
        assert_eq!(
            reply["error"],
            json!({"code":code,"message":message}),
            "{args}"
        );
    }
    let bare = rig.host.call("look", None).await;
    let bare: Value = serde_json::from_str(&bare.content[0].as_text().unwrap().text).unwrap();
    assert_eq!(
        bare["error"],
        json!({"code":"invalid_args","message":shape})
    );
    for (camera, code) in [("front", "source_stale"), ("wrist", "invalid_args")] {
        assert_eq!(rig.remote("look", json!({"camera":camera})).await, code);
    }
    assert_eq!(rig.stages("look"), vec!["denied"; rows.len() + 3]);
    assert!(rig.driver.quiet_for(Duration::from_millis(50)).await);
}

#[tokio::test]
async fn look_returns_the_exact_frame_bytes_while_latched_without_a_command() {
    // docs/rcp.md, Camera images: the newest frame, even while e-stopped,
    // with a read receipt and no command; the image carries the unchanged
    // encoded bytes.
    let mut rig = Rig::start_with_cameras(CARD, URDF, false, true, true).await;
    let seq = publish_png(rig.front.as_mut().unwrap());
    captured(&rig, seq).await;
    for _ in 0..2 {
        let result = look(&rig).await;
        assert_frame(&result, seq);
        let image = result.content[1].as_image().unwrap();
        assert_eq!(
            base64::engine::general_purpose::STANDARD
                .decode(&image.data)
                .unwrap(),
            png()
        );
    }
    assert_eq!(rig.stages("look"), ["ok", "ok"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(50)).await);
    assert!(rig.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn a_remote_caller_sees_only_frames_captured_in_scope() {
    // docs/rcp.md, Camera images: a remote caller gets `local_only` for a
    // frame captured from an excluded producer; scope is fixed at capture.
    // "A remote caller also needs the camera's topic to admit remote access
    // now".
    let mut rig = Rig::start_with_cameras(CARD, URDF, false, false, true).await;
    let topic = rig.front.as_ref().unwrap().topic().to_owned();
    let private = rig.manager.exclude_remote_topic(&topic).unwrap();
    let first = publish_png(rig.front.as_mut().unwrap());
    captured(&rig, first).await;
    assert_frame(&look(&rig).await, first);
    let denied = remote_look(&rig).await;
    assert_eq!(denied.is_error, Some(true));
    assert_eq!(denied.content.len(), 1);
    let refusal: Value = serde_json::from_str(&denied.content[0].as_text().unwrap().text).unwrap();
    assert_eq!(
        refusal["error"],
        json!({"code":"local_only",
            "message":"the camera frame belongs to an excluded or unavailable producer"})
    );
    drop(private);
    assert_eq!(
        rig.remote("look", json!({"camera":"front"})).await,
        "local_only"
    );
    let second = publish_png(rig.front.as_mut().unwrap());
    captured(&rig, second).await;
    assert_frame(&remote_look(&rig).await, second);
    // Captured in scope, then the topic turns local only: refused until it
    // admits remote access again.
    let private_again = rig.manager.exclude_remote_topic(&topic).unwrap();
    for _ in 0..2 {
        let refused = remote_look(&rig).await;
        assert_eq!(refused.is_error, Some(true));
        let refusal: Value =
            serde_json::from_str(&refused.content[0].as_text().unwrap().text).unwrap();
        assert_eq!(refusal["error"]["code"], "local_only");
    }
    assert_frame(&look(&rig).await, second);
    drop(private_again);
    assert_frame(&remote_look(&rig).await, second);
    assert_eq!(
        rig.stages("look"),
        ["ok", "denied", "denied", "ok", "denied", "denied", "ok", "ok"]
    );
}

#[tokio::test]
async fn a_camera_topic_with_no_free_slot_never_stops_the_daemon() {
    // docs/rcp.md, Camera images: "A camera never stops the daemon from
    // starting"; the full camera "returns `source_stale`" while the daemon
    // serves everything else.
    let mut rig = Rig::start_with_full_spare(CARD, URDF).await;
    let seq = publish_png(rig.front.as_mut().unwrap());
    captured(&rig, seq).await;
    assert_frame(&look(&rig).await, seq);
    let (error, reply) = call(&rig.client, "look", json!({"camera":"spare"})).await;
    assert!(error);
    assert_eq!(reply["error"]["code"], "source_stale");
    let (stopped, ()) = tokio::join!(call(&rig.client, "estop", json!({})), async {
        let stop = rig.driver.next().await;
        assert_eq!(stop["tool"], "estop");
        rig.driver.outcome(&stop, "completed", None, true, 1);
    });
    assert_eq!(stopped.1["estopped"], true);
    assert_eq!(stopped.1["outcome"], "completed");
    assert!(rig.latch.load(Ordering::SeqCst));
}
