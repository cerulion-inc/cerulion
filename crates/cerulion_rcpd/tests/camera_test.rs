// SPDX-License-Identifier: AGPL-3.0-only
//! Integration tests for [`cerulion_rcpd::camera`] over isolated in-process
//! shared-memory transport.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerulion_core::clock::VirtualClock;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{CerulionPublisher, Clock as _, TransportConfig, TransportManager};
use cerulion_rcpd::camera::{
    frame_to_mcp_content, CameraFeed, CameraHost, CameraLookupError, Frame, MAX_FRAME_BYTES,
};
use native_ros2_messages::{sensor_msgs::CompressedImage, std_msgs::String as RosString};

const PNG_3X2: &[u8] = &[
    0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
    0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x08, 0x00, 0x00, 0x00, 0x00, 0xB8, 0x1F, 0x39,
    0xC6, 0x00, 0x00, 0x00, 0x0B, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0x60, 0x80, 0x00, 0x00,
    0x00, 0x08, 0x00, 0x01, 0xB7, 0x58, 0x73, 0x95, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4E, 0x44,
    0xAE, 0x42, 0x60, 0x82,
];
const PNG_3X2_SHA256: &str = "604391a2e3edd5d180c8f81a2c00e4b9759f076c32eab444bace5ac4ab8b3446";
const PNG_3X2_BASE64: &str =
    "iVBORw0KGgoAAAANSUhEUgAAAAMAAAACCAAAAAC4HznGAAAAC0lEQVR4nGNggAAAAAgAAbdYc5UAAAAASUVORK5CYII=";
const PNG_4X3: &[u8] = &[
    0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
    0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x03, 0x08, 0x00, 0x00, 0x00, 0x00, 0x91, 0x9F, 0xF1,
    0x1A, 0x00, 0x00, 0x00, 0x0B, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0x60, 0x40, 0x01, 0x00,
    0x00, 0x0F, 0x00, 0x01, 0xB5, 0x56, 0x29, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4E, 0x44,
    0xAE, 0x42, 0x60, 0x82,
];
const PNG_4X3_SHA256: &str = "9864fe5ac8f86a93618a6b510a20ada4b7ee7cf143b6fd89e6e0800bf69e890d";
const JPEG_16X9: &[u8] = b"\xff\xd8\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0\xff\xd9";
const JPEG_16X9_SHA256: &str = "822beaa316446c84e2eab8b7eeffe58440f2b2a5ba5e10553d504c7fe77a9caa";
const JPEG_16X9_BASE64: &str = "/9j/wAALCAAJABABAREA/9k=";

fn isolated_manager(tag: &str, clock: Option<Arc<VirtualClock>>) -> Arc<TransportManager> {
    let mut cfg = TransportConfig {
        node_name: format!("rcpd_camera_{tag}_{}", std::process::id()),
        ..Default::default()
    };
    if let Some(c) = clock {
        cfg.clock = c;
    }
    TransportManager::init_for_test(cfg, cerulion_core::testing::iceoryx_test_config())
        .expect("init isolated test transport")
}

fn pub_on(mgr: &TransportManager, topic: &str, cap: u32) -> CerulionPublisher {
    mgr.create_publisher_simple(topic, MaxSliceLen::const_new(cap))
        .expect("publisher")
}

fn wait_until(label: &str, mut cond: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(10);
    while !cond() {
        assert!(Instant::now() < deadline, "timed out waiting for {label}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn wait_seq(feed: &CameraFeed, cam: &str, seq: u64) -> Frame {
    wait_until(cam, || feed.lookup(cam).is_ok_and(|f| f.seq == seq));
    feed.lookup(cam).expect("frame present")
}

fn publish_image(pub_: &mut CerulionPublisher, stamp: (i32, u32), fmt: &str, data: &[u8]) -> u64 {
    let seq = u64::from(pub_.sequence());
    let mut proxy = pub_.loan_proxy::<CompressedImage>().expect("loan image");
    proxy
        .with_header(|h| {
            h.set_frame_id("")?;
            (h.stamp.sec, h.stamp.nanosec) = stamp;
            Ok(())
        })
        .expect("header");
    proxy.set_format(fmt).expect("format");
    proxy.set_data(data).expect("data");
    seq
}

fn assert_mcp(frame: &Frame, expected_json: &str, mime: &str, b64: &str) {
    let blocks = frame_to_mcp_content(frame);
    assert_eq!(blocks.len(), 2);
    assert_eq!(blocks[0].as_text().expect("text").text, expected_json);
    let img = blocks[1].as_image().expect("image");
    assert_eq!((img.mime_type.as_str(), img.data.as_str()), (mime, b64));
    assert_eq!(
        serde_json::to_vec(&blocks).expect("first"),
        serde_json::to_vec(&frame_to_mcp_content(frame)).expect("second")
    );
}

#[test]
fn transport_keeps_newest_frame_builds_exact_mcp_content_and_is_deterministic() {
    let clock = Arc::new(VirtualClock::new());
    clock.advance(50_000_000);
    let mgr = isolated_manager("newest", Some(Arc::clone(&clock)));

    let empty = CameraHost::spawn(Arc::clone(&mgr), BTreeMap::new()).expect("empty host");
    assert_eq!(
        empty.feed().lookup("front"),
        Err(CameraLookupError::UnknownCamera)
    );
    let overlong = format!("/{}", "a".repeat(260));
    for (name, topic) in [
        ("", "/cam/front"),
        ("front", "cam/front"),
        ("front", &overlong),
    ] {
        let map = BTreeMap::from([(name.to_owned(), topic.to_owned())]);
        assert!(CameraHost::spawn(Arc::clone(&mgr), map).is_err());
    }

    let topic = format!("/cam_test_{}/front", std::process::id());
    let mut pub_front = pub_on(&mgr, &topic, 64 * 1024);
    let host = CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([(String::from("front"), topic)]),
    )
    .expect("spawn camera host");
    let feed = host.feed();
    assert_eq!(feed.lookup("front"), Err(CameraLookupError::NoFrameYet));
    assert_eq!(feed.lookup("wrist"), Err(CameraLookupError::UnknownCamera));

    let seq1 = publish_image(&mut pub_front, (10, 250_000_000), "png", PNG_3X2);
    let f1 = wait_seq(&feed, "front", seq1);
    assert_mcp(
        &f1,
        &format!(
            r#"{{"camera":"front","seq":{seq1},"observed_at_ns":10250000000,"mime_type":"image/png","width":3,"height":2,"sha256":"{PNG_3X2_SHA256}"}}"#
        ),
        "image/png",
        PNG_3X2_BASE64,
    );

    let seq2 = publish_image(&mut pub_front, (11, 500_000_000), "png", PNG_4X3);
    let f2 = wait_seq(&feed, "front", seq2);
    assert_eq!(
        (f2.width, f2.height, f2.observed_at_ns),
        (4, 3, 11_500_000_000)
    );
    assert_eq!((f2.sha256.as_str(), &*f2.bytes), (PNG_4X3_SHA256, PNG_4X3));

    clock.advance(123_456_789);
    let wire_ns = clock.now_ns();
    let seq3 = publish_image(&mut pub_front, (0, 0), "jpeg", JPEG_16X9);
    let f3 = wait_seq(&feed, "front", seq3);
    assert_mcp(
        &f3,
        &format!(
            r#"{{"camera":"front","seq":{seq3},"observed_at_ns":{wire_ns},"mime_type":"image/jpeg","width":16,"height":9,"sha256":"{JPEG_16X9_SHA256}"}}"#
        ),
        "image/jpeg",
        JPEG_16X9_BASE64,
    );
}

#[test]
fn transport_refuses_oversize_wrong_format_and_wrong_schema_without_losing_good_frame() {
    let mgr = isolated_manager("rejections", None);
    let pid = std::process::id();
    let (bad_t, front_t, sent_t) = (
        format!("/cam_rej_{pid}/bad_schema"),
        format!("/cam_rej_{pid}/front"),
        format!("/cam_rej_{pid}/sentinel"),
    );
    let mut bad_pub = pub_on(&mgr, &bad_t, 4096);
    let mut front_pub = pub_on(&mgr, &front_t, 5 * 1024 * 1024);
    let mut sent_pub = pub_on(&mgr, &sent_t, 4096);

    let host = CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([
            (String::from("bad_schema"), bad_t),
            (String::from("front"), front_t),
            (String::from("sentinel"), sent_t),
        ]),
    )
    .expect("spawn camera host");
    let feed = host.feed();

    let good_seq = publish_image(&mut front_pub, (3, 0), "png", PNG_3X2);
    let _ = wait_seq(&feed, "front", good_seq);

    let mut oversize = PNG_3X2.to_vec();
    oversize.resize(MAX_FRAME_BYTES + 1, 0);
    for (fmt, bytes) in [
        ("jpeg", PNG_3X2),
        ("png", JPEG_16X9),
        ("webp", PNG_3X2),
        ("png", &b"not an image"[..]),
        ("png", &oversize[..]),
    ] {
        publish_image(&mut front_pub, (4, 0), fmt, bytes);
    }
    bad_pub
        .loan_proxy::<RosString>()
        .expect("loan string")
        .set_data("not a CompressedImage")
        .expect("set string");

    // Two sentinel frames guarantee a full poll pass over every earlier topic.
    for step in 0..2 {
        let s = publish_image(&mut sent_pub, (5, step), "png", PNG_3X2);
        let _ = wait_seq(&feed, "sentinel", s);
    }

    assert_eq!(
        feed.lookup("bad_schema"),
        Err(CameraLookupError::NoFrameYet)
    );
    let kept = feed.lookup("front").expect("good frame preserved");
    assert_eq!(
        (kept.seq, kept.sha256.as_str(), &*kept.bytes),
        (good_seq, PNG_3X2_SHA256, PNG_3X2)
    );

    let next_seq = publish_image(&mut front_pub, (6, 0), "png", PNG_4X3);
    assert_eq!(wait_seq(&feed, "front", next_seq).sha256, PNG_4X3_SHA256);
}

#[test]
fn transport_opens_late_topic_created_after_host_starts() {
    let mgr = isolated_manager("late_open", None);
    let topic = format!("/cam_late_{}/wrist", std::process::id());
    let host = CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([(String::from("wrist"), topic.clone())]),
    )
    .expect("spawn before topic exists");
    let feed = host.feed();
    assert_eq!(feed.lookup("wrist"), Err(CameraLookupError::NoFrameYet));
    assert!(mgr.data_service_missing(&topic));

    let mut pub_wrist = pub_on(&mgr, &topic, 64 * 1024);
    wait_until("late subscribe", || mgr.topic_subscriber_count(&topic) >= 1);
    let seq = publish_image(&mut pub_wrist, (20, 100), "jpeg", JPEG_16X9);
    let frame = wait_seq(&feed, "wrist", seq);
    assert_eq!(
        (frame.width, frame.height, frame.observed_at_ns),
        (16, 9, 20_000_000_100)
    );
    drop(host);
}
