// SPDX-License-Identifier: AGPL-3.0-only
//! Pure oracle tests and in-process shared-memory transport tests for
//! [`cerulion_rcpd::camera`].
//!
//! Transport tests isolate shared memory per test with
//! [`TransportManager::init_for_test`] and unique topic names, so every test in
//! this file is parallel-safe.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerulion_core::clock::VirtualClock;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{Clock as _, TransportConfig, TransportManager};
use cerulion_rcpd::camera::{
    frame_to_mcp_content, parse_image_info, validate_frame, CameraFeed, CameraHost,
    CameraLookupError, CameraStats, Frame, FrameRejection, ImageFormat, ImageInfo, MAX_FRAME_BYTES,
};
use native_ros2_messages::sensor_msgs::CompressedImage;
use native_ros2_messages::std_msgs::String as RosString;
use rmcp::model::ContentBlock;

/// Minimal valid 3x2 8-bit grayscale PNG written byte by byte:
/// 8-byte signature, 13-byte IHDR (`width = 3`, `height = 2`, CRC `0xB81F39C6`),
/// valid zlib IDAT, and IEND (`0xAE426082`).
const PNG_3X2: &[u8] = &[
    // PNG signature
    0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A,
    // IHDR: length 13, type "IHDR", width 3, height 2, bit_depth 8, color_type 0,
    // compression 0, filter 0, interlace 0, CRC-32 0xB81F39C6
    0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02,
    0x08, 0x00, 0x00, 0x00, 0x00, 0xB8, 0x1F, 0x39, 0xC6,
    // IDAT: 11 bytes of zlib-compressed scanlines, CRC-32 0xB7587395
    0x00, 0x00, 0x00, 0x0B, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0x60, 0x80, 0x00, 0x00, 0x00,
    0x08, 0x00, 0x01, 0xB7, 0x58, 0x73, 0x95,
    // IEND: length 0, type "IEND", CRC-32 0xAE426082
    0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82,
];

const PNG_3X2_SHA256: &str = "604391a2e3edd5d180c8f81a2c00e4b9759f076c32eab444bace5ac4ab8b3446";
const PNG_3X2_BASE64: &str =
    "iVBORw0KGgoAAAANSUhEUgAAAAMAAAACCAAAAAC4HznGAAAAC0lEQVR4nGNggAAAAAgAAbdYc5UAAAAASUVORK5CYII=";

/// Minimal valid 4x3 8-bit grayscale PNG written byte by byte:
/// IHDR (`width = 4`, `height = 3`, CRC `0x919FF11A`), IDAT, and IEND.
const PNG_4X3: &[u8] = &[
    0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, // IHDR
    0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x03,
    0x08, 0x00, 0x00, 0x00, 0x00, 0x91, 0x9F, 0xF1, 0x1A, // IDAT
    0x00, 0x00, 0x00, 0x0B, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0x60, 0x40, 0x01, 0x00, 0x00,
    0x0F, 0x00, 0x01, 0xB5, 0x56, 0x29, 0x3E, // IEND
    0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82,
];

const PNG_4X3_SHA256: &str = "9864fe5ac8f86a93618a6b510a20ada4b7ee7cf143b6fd89e6e0800bf69e890d";

/// Minimal baseline JPEG SOF0 header written byte by byte:
/// SOI (`FF D8`), SOF0 (`FF C0`, length 11, precision 8, height 9, width 16,
/// 1 component), EOI (`FF D9`).
const JPEG_SOF0_16X9: &[u8] = &[
    0xFF, 0xD8, // SOI
    0xFF, 0xC0, 0x00, 0x0B, // SOF0, length 11
    0x08, // 8-bit precision
    0x00, 0x09, // height = 9
    0x00, 0x10, // width = 16
    0x01, // 1 component
    0x01, 0x11, 0x00, // component id 1, sampling 1x1, quant table 0
    0xFF, 0xD9, // EOI
];

const JPEG_SOF0_16X9_SHA256: &str =
    "822beaa316446c84e2eab8b7eeffe58440f2b2a5ba5e10553d504c7fe77a9caa";
const JPEG_SOF0_16X9_BASE64: &str = "/9j/wAALCAAJABABAREA/9k=";

/// Progressive JPEG SOF2 (`FF C2`) with leading APP0, DHT (`FF C4`), fill
/// bytes (`FF FF`), and 3 components (`width = 640`, `height = 480`).
const JPEG_SOF2_640X480: &[u8] = &[
    0xFF, 0xD8, // SOI
    0xFF, 0xE0, 0x00, 0x06, b'J', b'F', b'I', b'F', // APP0
    0xFF, 0xC4, 0x00, 0x04, 0x00, 0x00, // DHT before SOF2
    0xFF, 0xFF, 0x01, // fill byte + standalone TEM
    0xFF, 0xFF, 0xC2, 0x00, 0x11, // fill byte + SOF2, length 17
    0x08, // 8-bit precision
    0x01, 0xE0, // height = 480
    0x02, 0x80, // width = 640
    0x03, // 3 components
    0x01, 0x22, 0x00, 0x02, 0x11, 0x01, 0x03, 0x11, 0x01, // components
    0xFF, 0xD9, // EOI
];

/// Timeout for in-process SHM transport assertions.
const WAIT_BUDGET: Duration = Duration::from_secs(10);

fn isolated_manager(tag: &str, clock: Option<Arc<VirtualClock>>) -> Arc<TransportManager> {
    let mut cfg = TransportConfig {
        node_name: format!("rcpd_camera_{tag}_{}", std::process::id()),
        ..Default::default()
    };
    if let Some(clock) = clock {
        cfg.clock = clock;
    }
    TransportManager::init_for_test(cfg, cerulion_core::testing::iceoryx_test_config())
        .expect("init isolated test transport")
}

fn wait_until(label: &str, mut cond: impl FnMut() -> bool) {
    let deadline = Instant::now() + WAIT_BUDGET;
    loop {
        if cond() {
            return;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {label}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn publish_compressed_image(
    publisher: &mut cerulion_core::CerulionPublisher,
    frame_id: &str,
    stamp: (i32, u32),
    format: &str,
    data: &[u8],
) -> u32 {
    let seq = publisher.sequence();
    let mut proxy = publisher
        .loan_proxy::<CompressedImage>()
        .expect("loan CompressedImage");
    proxy
        .with_header(|h| {
            h.set_frame_id(frame_id)?;
            h.stamp.sec = stamp.0;
            h.stamp.nanosec = stamp.1;
            Ok(())
        })
        .expect("write header");
    proxy.set_format(format).expect("write format");
    proxy.set_data(data).expect("write data");
    drop(proxy);
    seq
}

#[test]
fn dimension_parser_and_content_builder_match_hand_written_png_and_jpeg_vectors() {
    // PNG IHDR (3x2)
    assert_eq!(
        parse_image_info(PNG_3X2),
        Ok(ImageInfo {
            format: ImageFormat::Png,
            width: 3,
            height: 2,
        })
    );
    let png_frame =
        Frame::from_encoded("front", 7, 1_234_567_890, "png", PNG_3X2).expect("valid PNG frame");
    assert_eq!(png_frame.camera(), "front");
    assert_eq!(png_frame.seq(), 7);
    assert_eq!(png_frame.observed_at_ns(), 1_234_567_890);
    assert_eq!(png_frame.header_stamp_ns(), Some(1_234_567_890));
    assert_eq!(png_frame.format(), "png");
    assert_eq!(png_frame.image_format(), ImageFormat::Png);
    assert_eq!(png_frame.mime_type(), "image/png");
    assert_eq!(png_frame.width(), 3);
    assert_eq!(png_frame.height(), 2);
    assert_eq!(png_frame.sha256(), PNG_3X2_SHA256);
    assert_eq!(png_frame.bytes(), PNG_3X2);

    let png_blocks = frame_to_mcp_content(&png_frame);
    assert_eq!(png_blocks.len(), 2);
    let expected_png_json = format!(
        r#"{{"camera":"front","seq":7,"observed_at_ns":1234567890,"mime_type":"image/png","width":3,"height":2,"sha256":"{PNG_3X2_SHA256}"}}"#
    );
    assert_eq!(
        png_blocks[0].as_text().expect("text block").text,
        expected_png_json
    );
    let png_img = png_blocks[1].as_image().expect("image block");
    assert_eq!(png_img.mime_type, "image/png");
    assert_eq!(png_img.data, PNG_3X2_BASE64);

    // JPEG SOF0 (16x9)
    assert_eq!(
        parse_image_info(JPEG_SOF0_16X9),
        Ok(ImageInfo {
            format: ImageFormat::Jpeg,
            width: 16,
            height: 9,
        })
    );
    let jpeg_frame = Frame::from_encoded("wrist", 42, 9_876_543_210, "jpeg", JPEG_SOF0_16X9)
        .expect("valid JPEG frame");
    let jpeg_blocks = frame_to_mcp_content(&jpeg_frame);
    assert_eq!(jpeg_blocks.len(), 2);
    let expected_jpeg_json = format!(
        r#"{{"camera":"wrist","seq":42,"observed_at_ns":9876543210,"mime_type":"image/jpeg","width":16,"height":9,"sha256":"{JPEG_SOF0_16X9_SHA256}"}}"#
    );
    assert_eq!(
        jpeg_blocks[0].as_text().expect("text block").text,
        expected_jpeg_json
    );
    let jpeg_img = jpeg_blocks[1].as_image().expect("image block");
    assert_eq!(jpeg_img.mime_type, "image/jpeg");
    assert_eq!(jpeg_img.data, JPEG_SOF0_16X9_BASE64);

    // Progressive JPEG SOF2 (640x480) after APP0, DHT, fill bytes, and TEM
    assert_eq!(
        parse_image_info(JPEG_SOF2_640X480),
        Ok(ImageInfo {
            format: ImageFormat::Jpeg,
            width: 640,
            height: 480,
        })
    );
    let prog = validate_frame("rgb8; jpeg compressed bgr8", JPEG_SOF2_640X480)
        .expect("progressive JPEG accepted");
    assert_eq!(prog.width, 640);
    assert_eq!(prog.height, 480);

    // Progressive JPEG SOF2 with 12-bit sample precision is valid per ITU-T T.81.
    let mut sof2_12bit = JPEG_SOF2_640X480.to_vec();
    let sof2_prec_idx = sof2_12bit
        .windows(2)
        .position(|w| w == [0xFF, 0xC2])
        .expect("SOF2 marker")
        + 4;
    sof2_12bit[sof2_prec_idx] = 12;
    assert_eq!(
        parse_image_info(&sof2_12bit),
        Ok(ImageInfo {
            format: ImageFormat::Jpeg,
            width: 640,
            height: 480,
        })
    );

    // JPEG with an EXIF APP1 segment containing a decoy 160x120 SOF0 thumbnail
    // must skip APP1 by its declared length and read the real 16x9 SOF0.
    let mut jpeg_with_exif_decoy = vec![0xFF, 0xD8];
    let decoy_payload: &[u8] = &[
        b'E', b'x', b'i', b'f', 0x00, 0x00, // EXIF prefix
        0xFF, 0xD8, 0xFF, 0xC0, 0x00, 0x0B, 0x08, 0x00, 0x78, 0x00, 0xA0, 0x01, 0x01, 0x11, 0x00,
        0xFF, 0xD9,
    ];
    let app1_len = u16::try_from(decoy_payload.len() + 2).expect("len fits u16");
    jpeg_with_exif_decoy.extend_from_slice(&[0xFF, 0xE1]);
    jpeg_with_exif_decoy.extend_from_slice(&app1_len.to_be_bytes());
    jpeg_with_exif_decoy.extend_from_slice(decoy_payload);
    jpeg_with_exif_decoy.extend_from_slice(&JPEG_SOF0_16X9[2..]);
    assert_eq!(
        parse_image_info(&jpeg_with_exif_decoy),
        Ok(ImageInfo {
            format: ImageFormat::Jpeg,
            width: 16,
            height: 9,
        })
    );
}

#[test]
fn two_builds_of_mcp_content_from_the_same_frame_are_byte_identical() {
    let frame = Frame::from_encoded("front", 11, 5_000_000_000, "png", PNG_3X2).expect("frame");
    let first = frame_to_mcp_content(&frame);
    let second = frame_to_mcp_content(&frame);
    assert_eq!(first, second);

    let first_wire = serde_json::to_vec(&first).expect("serialize first");
    let second_wire = serde_json::to_vec(&second).expect("serialize second");
    assert_eq!(first_wire, second_wire);

    // Same for JPEG.
    let jpeg =
        Frame::from_encoded("wrist", 12, 6_000_000_000, "jpeg", JPEG_SOF0_16X9).expect("jpeg");
    let a: Vec<ContentBlock> = frame_to_mcp_content(&jpeg);
    let b: Vec<ContentBlock> = frame_to_mcp_content(&jpeg);
    assert_eq!(
        serde_json::to_vec(&a).expect("serialize a"),
        serde_json::to_vec(&b).expect("serialize b")
    );
}

#[test]
fn parser_and_validator_refuse_oversize_wrong_format_and_corrupt_headers() {
    // Byte cap: exact cap passes, cap + 1 refuses without truncation.
    let mut exact = PNG_3X2.to_vec();
    exact.resize(MAX_FRAME_BYTES, 0);
    assert_eq!(
        validate_frame("png", &exact),
        Ok(ImageInfo {
            format: ImageFormat::Png,
            width: 3,
            height: 2,
        })
    );
    let mut over = exact;
    over.push(0);
    assert_eq!(
        validate_frame("png", &over),
        Err(FrameRejection::Oversize {
            bytes: MAX_FRAME_BYTES + 1,
            max_bytes: MAX_FRAME_BYTES,
        })
    );

    // Format mismatch: PNG declared as JPEG, JPEG declared as PNG.
    assert_eq!(
        validate_frame("jpeg", PNG_3X2),
        Err(FrameRejection::FormatMismatch {
            declared: String::from("jpeg"),
            declared_kind: ImageFormat::Jpeg,
            detected: ImageFormat::Png,
        })
    );
    assert_eq!(
        validate_frame("png", JPEG_SOF0_16X9),
        Err(FrameRejection::FormatMismatch {
            declared: String::from("png"),
            declared_kind: ImageFormat::Png,
            detected: ImageFormat::Jpeg,
        })
    );

    // Unsupported declared format.
    assert_eq!(
        validate_frame("webp", PNG_3X2),
        Err(FrameRejection::UnsupportedDeclaredFormat {
            declared: String::from("webp"),
        })
    );
    assert_eq!(
        validate_frame("", PNG_3X2),
        Err(FrameRejection::UnsupportedDeclaredFormat {
            declared: String::new(),
        })
    );

    // Corrupt PNG IHDR CRC.
    let mut bad_crc = PNG_3X2.to_vec();
    bad_crc[32] ^= 0x01;
    assert!(matches!(
        parse_image_info(&bad_crc),
        Err(FrameRejection::InvalidImage {
            reason: "PNG IHDR CRC mismatch"
        })
    ));

    // Truncated PNG.
    assert!(matches!(
        parse_image_info(&PNG_3X2[..32]),
        Err(FrameRejection::InvalidImage { .. })
    ));

    // PNG with non-IHDR first chunk.
    let mut non_ihdr = PNG_3X2.to_vec();
    non_ihdr[12..16].copy_from_slice(b"IDAT");
    assert!(matches!(
        parse_image_info(&non_ihdr),
        Err(FrameRejection::InvalidImage { .. })
    ));

    // PNG with zero width (even with a valid CRC over those bytes).
    let png_zero_w: &[u8] = &[
        0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44,
        0x52, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x08, 0x00, 0x00, 0x00, 0x00, 0x53,
        0x28, 0x82, 0xC5,
    ];
    assert!(matches!(
        parse_image_info(png_zero_w),
        Err(FrameRejection::InvalidImage {
            reason: "PNG IHDR dimensions out of range"
        })
    ));

    // PNG with wrong IHDR chunk length (12 instead of 13).
    let mut bad_ihdr_len = PNG_3X2.to_vec();
    bad_ihdr_len[11] = 12;
    assert!(matches!(
        parse_image_info(&bad_ihdr_len),
        Err(FrameRejection::InvalidImage {
            reason: "PNG IHDR chunk length is not 13"
        })
    ));

    // PNG with invalid compression method (1) and a matching IHDR CRC.
    // Built with width=3, height=2, depth=8, color=0, compression=1, filter=0, interlace=0.
    let png_bad_method: &[u8] = &[
        0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44,
        0x52, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x08, 0x00, 0x01, 0x00, 0x00, 0xB9,
        0xDD, 0x53, 0xF1,
    ];
    assert!(matches!(
        parse_image_info(png_bad_method),
        Err(FrameRejection::InvalidImage {
            reason: "invalid PNG IHDR method fields"
        })
    ));

    // PNG with invalid color type / bit depth pair (RGB truecolor color_type=2 with 4-bit depth)
    // and matching IHDR CRC.
    let png_bad_depth: &[u8] = &[
        0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44,
        0x52, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x04, 0x02, 0x00, 0x00, 0x00, 0xD7,
        0xE6, 0x1C, 0x4C,
    ];
    assert!(matches!(
        parse_image_info(png_bad_depth),
        Err(FrameRejection::InvalidImage {
            reason: "invalid PNG IHDR color type or bit depth"
        })
    ));

    // Unsupported JPEG SOF marker (SOF3 lossless 0xC3).
    let mut sof3 = JPEG_SOF0_16X9.to_vec();
    sof3[3] = 0xC3;
    assert!(matches!(
        parse_image_info(&sof3),
        Err(FrameRejection::InvalidImage {
            reason: "unsupported JPEG SOF marker"
        })
    ));

    // Baseline JPEG SOF0 rejects 12-bit precision (only 8-bit is baseline).
    let mut sof0_12bit = JPEG_SOF0_16X9.to_vec();
    sof0_12bit[6] = 12;
    assert!(matches!(
        parse_image_info(&sof0_12bit),
        Err(FrameRejection::InvalidImage {
            reason: "unsupported JPEG SOF sample precision"
        })
    ));

    // JPEG with zero height or zero width in SOF0.
    let mut zero_h = JPEG_SOF0_16X9.to_vec();
    zero_h[8] = 0x00;
    assert!(matches!(
        parse_image_info(&zero_h),
        Err(FrameRejection::InvalidImage {
            reason: "JPEG SOF dimensions are zero"
        })
    ));
    let mut zero_w = JPEG_SOF0_16X9.to_vec();
    zero_w[10] = 0x00;
    assert!(matches!(
        parse_image_info(&zero_w),
        Err(FrameRejection::InvalidImage {
            reason: "JPEG SOF dimensions are zero"
        })
    ));

    // JPEG with malformed SOF0 component table length (declares 2 components in 1-component len).
    let mut bad_comp = JPEG_SOF0_16X9.to_vec();
    bad_comp[11] = 2;
    assert!(matches!(
        parse_image_info(&bad_comp),
        Err(FrameRejection::InvalidImage {
            reason: "malformed JPEG SOF component table"
        })
    ));

    // JPEG SOI-only, trailing 0xFF fill, byte-stuffed 0x00, EOI before SOF, SOS before SOF,
    // segment length < 2, and APP0 running past buffer end.
    for (label, bad_jpeg) in [
        ("soi only", &[0xFF, 0xD8][..]),
        ("trailing 0xFF fill", &[0xFF, 0xD8, 0xFF, 0xFF][..]),
        ("stuffed zero before SOF", &[0xFF, 0xD8, 0xFF, 0x00][..]),
        ("nested SOI before SOF", &[0xFF, 0xD8, 0xFF, 0xD8][..]),
        ("EOI before SOF", &[0xFF, 0xD8, 0xFF, 0xD9][..]),
        ("SOS before SOF", &[0xFF, 0xD8, 0xFF, 0xDA, 0x00, 0x02][..]),
        ("segment len < 2", &[0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x01][..]),
        (
            "truncated APP0",
            &[0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x20, 0x00][..],
        ),
    ] {
        assert!(
            matches!(
                parse_image_info(bad_jpeg),
                Err(FrameRejection::InvalidImage { .. })
            ),
            "expected InvalidImage for {label}"
        );
    }

    // Arbitrary non-image bytes.
    assert!(matches!(
        parse_image_info(b"RIFF....WEBP"),
        Err(FrameRejection::InvalidImage { .. })
    ));
    assert!(matches!(
        parse_image_info(&[]),
        Err(FrameRejection::InvalidImage { .. })
    ));
}

#[test]
fn empty_feed_and_spawn_validation_distinguish_unknown_and_missing_frames() {
    let empty = CameraFeed::empty();
    assert!(empty.cameras().is_empty());
    assert_eq!(empty.lookup("front"), Err(CameraLookupError::UnknownCamera));
    assert_eq!(empty.look("front"), Err(CameraLookupError::UnknownCamera));
    assert_eq!(empty.latest("front"), None);
    assert_eq!(empty.stats("front"), None);

    let mgr = isolated_manager("validation", None);

    // Empty map spawns cleanly with no cameras.
    let host_empty = CameraHost::spawn(Arc::clone(&mgr), BTreeMap::new()).expect("empty host");
    assert_eq!(
        host_empty.feed().lookup("front"),
        Err(CameraLookupError::UnknownCamera)
    );

    // Empty camera name refused.
    assert!(CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([(String::new(), String::from("/cam/front"))])
    )
    .is_err());

    // Relative topic refused.
    assert!(CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([(String::from("front"), String::from("cam/front"))])
    )
    .is_err());

    // Overlong topic (> 249 chars) fails synchronously with a transport error.
    let overlong_topic = format!("/{}", "a".repeat(260));
    assert!(matches!(
        CameraHost::spawn(
            Arc::clone(&mgr),
            BTreeMap::from([(String::from("front"), overlong_topic)])
        ),
        Err(cerulion_rcpd::RcpdError::Transport(_))
    ));
}

#[test]
fn transport_keeps_newest_valid_frame_and_returns_exact_metadata() {
    let clock = Arc::new(VirtualClock::new());
    clock.advance(50_000_000);
    let mgr = isolated_manager("newest_two", Some(Arc::clone(&clock)));
    let topic = format!("/cam_test_{}/front", std::process::id());

    let mut publisher = mgr
        .create_publisher_simple(&topic, MaxSliceLen::const_new(64 * 1024))
        .expect("camera publisher");

    let host = CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([(String::from("front"), topic.clone())]),
    )
    .expect("spawn camera host");
    let feed = host.feed();
    let feed_clone = feed.clone();

    // Configured camera with no frame yet vs unknown camera.
    assert_eq!(feed.cameras(), vec![String::from("front")]);
    assert_eq!(feed.lookup("front"), Err(CameraLookupError::NoFrameYet));
    assert_eq!(feed.look("front"), Err(CameraLookupError::NoFrameYet));
    assert_eq!(feed.latest("front"), None);
    assert_eq!(feed.lookup("wrist"), Err(CameraLookupError::UnknownCamera));
    assert_eq!(feed.look("wrist"), Err(CameraLookupError::UnknownCamera));
    assert_eq!(feed.stats("wrist"), None);

    // Publish frame 1 (PNG 3x2) with an explicit ROS header stamp.
    let seq1 = publish_compressed_image(&mut publisher, "front", (10, 250_000_000), "png", PNG_3X2);
    wait_until("first frame", || {
        feed.latest("front")
            .is_some_and(|f| f.seq() == u64::from(seq1))
    });
    let first = feed.latest("front").expect("first frame");
    assert_eq!(first.width(), 3);
    assert_eq!(first.height(), 2);
    assert_eq!(first.observed_at_ns(), 10_250_000_000);
    assert_eq!(first.header_stamp_ns(), Some(10_250_000_000));
    assert_eq!(first.sha256(), PNG_3X2_SHA256);

    // Publish frame 2 (PNG 4x3) with a newer ROS header stamp.
    let seq2 = publish_compressed_image(&mut publisher, "front", (11, 500_000_000), "png", PNG_4X3);
    wait_until("second frame", || {
        feed_clone
            .latest("front")
            .is_some_and(|f| f.seq() == u64::from(seq2))
    });

    let latest = feed.latest("front").expect("second frame");
    assert_eq!(latest.camera(), "front");
    assert_eq!(latest.seq(), u64::from(seq2));
    assert_eq!(latest.observed_at_ns(), 11_500_000_000);
    assert_eq!(latest.header_stamp_ns(), Some(11_500_000_000));
    assert_eq!(latest.format(), "png");
    assert_eq!(latest.mime_type(), "image/png");
    assert_eq!(latest.width(), 4);
    assert_eq!(latest.height(), 3);
    assert_eq!(latest.sha256(), PNG_4X3_SHA256);
    assert_eq!(latest.bytes(), PNG_4X3);

    assert_eq!(
        feed.stats("front"),
        Some(CameraStats {
            accepted: 2,
            rejected_oversize: 0,
            rejected_format: 0,
            rejected_schema: 0,
            rejected_malformed: 0,
        })
    );

    // Unset header stamp (0, 0) falls back to the transport wire timestamp.
    clock.advance(123_456_789);
    let expected_wire_ns = clock.now_ns();
    let seq3 = publish_compressed_image(&mut publisher, "front", (0, 0), "jpeg", JPEG_SOF0_16X9);
    wait_until("third frame (wire timestamp fallback)", || {
        feed.latest("front")
            .is_some_and(|f| f.seq() == u64::from(seq3))
    });
    let third = feed.latest("front").expect("third frame");
    assert_eq!(third.header_stamp_ns(), None);
    assert_eq!(third.observed_at_ns(), expected_wire_ns);
    assert_eq!(third.mime_type(), "image/jpeg");
    assert_eq!(third.width(), 16);
    assert_eq!(third.height(), 9);
    assert_eq!(third.sha256(), JPEG_SOF0_16X9_SHA256);

    // MCP content produced through `CameraFeed::look` matches `frame_to_mcp_content`.
    assert_eq!(feed.look("front"), Ok(frame_to_mcp_content(&third)));
}

#[test]
fn transport_refuses_oversize_wrong_format_and_wrong_schema_without_clobbering_good_frame() {
    let mgr = isolated_manager("rejections", None);
    let topic = format!("/cam_reject_{}/front", std::process::id());
    let wrong_schema_topic = format!("/cam_reject_{}/wrong_schema", std::process::id());

    // Size the publisher for MAX_FRAME_BYTES + 1 plus wire header/fields.
    let mut publisher = mgr
        .create_publisher_simple(&topic, MaxSliceLen::const_new(5 * 1024 * 1024))
        .expect("oversize-capable camera publisher");
    let mut string_pub = mgr
        .create_publisher_simple(&wrong_schema_topic, MaxSliceLen::const_new(4096))
        .expect("wrong-schema publisher");

    let host = CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([
            (String::from("front"), topic.clone()),
            (String::from("bad_schema"), wrong_schema_topic.clone()),
        ]),
    )
    .expect("spawn camera host");
    let feed = host.feed();

    // 1. Wrong format before any valid frame: camera stays NoFrameYet and counts refusal.
    publish_compressed_image(&mut publisher, "front", (1, 0), "png", JPEG_SOF0_16X9);
    publish_compressed_image(&mut publisher, "front", (1, 1), "webp", PNG_3X2);
    publish_compressed_image(&mut publisher, "front", (1, 2), "png", b"not a png at all");
    wait_until("3 format rejections", || {
        feed.stats("front").is_some_and(|s| s.rejected_format >= 3)
    });
    assert_eq!(feed.lookup("front"), Err(CameraLookupError::NoFrameYet));
    assert_eq!(feed.latest("front"), None);

    // 2. Oversize frame (MAX_FRAME_BYTES + 1) before any valid frame: refused, never truncated.
    let mut oversize = PNG_3X2.to_vec();
    oversize.resize(MAX_FRAME_BYTES + 1, 0);
    publish_compressed_image(&mut publisher, "front", (2, 0), "png", &oversize);
    wait_until("oversize rejection", || {
        feed.stats("front")
            .is_some_and(|s| s.rejected_oversize >= 1)
    });
    assert_eq!(feed.lookup("front"), Err(CameraLookupError::NoFrameYet));

    // 3. Valid frame accepted.
    let good_seq = publish_compressed_image(&mut publisher, "front", (3, 0), "png", PNG_3X2);
    wait_until("good frame stored", || {
        feed.latest("front")
            .is_some_and(|f| f.seq() == u64::from(good_seq))
    });

    // 4. Subsequent burst of 12 invalid-format frames (crosses FailureRegimeLatch decade 10)
    // and 1 more oversize frame must be counted and must NOT overwrite the valid frame.
    for i in 0..12u32 {
        publish_compressed_image(&mut publisher, "front", (4, i), "jpeg", PNG_3X2);
    }
    publish_compressed_image(&mut publisher, "front", (5, 0), "png", &oversize);
    wait_until("post-good rejections", || {
        feed.stats("front")
            .is_some_and(|s| s.rejected_format >= 15 && s.rejected_oversize >= 2)
    });

    let still_good = feed.latest("front").expect("previous good frame intact");
    assert_eq!(still_good.seq(), u64::from(good_seq));
    assert_eq!(still_good.sha256(), PNG_3X2_SHA256);
    assert_eq!(still_good.bytes(), PNG_3X2);

    // 5. Wrong wire schema (std_msgs/String on a camera topic) is rejected and counted.
    {
        let mut proxy = string_pub.loan_proxy::<RosString>().expect("loan string");
        proxy.set_data("not a CompressedImage").expect("set string");
    }
    wait_until("schema mismatch rejection", || {
        feed.stats("bad_schema")
            .is_some_and(|s| s.rejected_schema >= 1)
    });
    assert_eq!(
        feed.lookup("bad_schema"),
        Err(CameraLookupError::NoFrameYet)
    );
}

#[test]
fn transport_opens_camera_topic_created_after_host_starts() {
    let mgr = isolated_manager("late_open", None);
    let topic = format!("/cam_late_{}/wrist", std::process::id());

    // Start host BEFORE any publisher creates the topic.
    let host = CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([(String::from("wrist"), topic.clone())]),
    )
    .expect("spawn before topic exists");
    let feed = host.feed();
    assert_eq!(feed.lookup("wrist"), Err(CameraLookupError::NoFrameYet));
    // Open-only contract: host must not have created the topic.
    assert!(mgr.data_service_missing(&topic));

    // Now the graph creates the topic.
    let mut publisher = mgr
        .create_publisher_simple(&topic, MaxSliceLen::const_new(64 * 1024))
        .expect("late camera publisher");
    wait_until("host subscribes to late topic", || {
        mgr.topic_subscriber_count(&topic) >= 1
    });

    let seq = publish_compressed_image(&mut publisher, "wrist", (20, 100), "jpeg", JPEG_SOF0_16X9);
    wait_until("late frame arrives", || {
        feed.latest("wrist")
            .is_some_and(|f| f.seq() == u64::from(seq))
    });
    let frame = feed.latest("wrist").expect("frame");
    assert_eq!(frame.camera(), "wrist");
    assert_eq!(frame.observed_at_ns(), 20_000_000_100);
    assert_eq!(frame.width(), 16);
    assert_eq!(frame.height(), 9);
    assert_eq!(frame.sha256(), JPEG_SOF0_16X9_SHA256);
}

#[test]
fn transport_isolates_multiple_cameras_and_falls_back_on_invalid_header_stamp() {
    let clock = Arc::new(VirtualClock::new());
    clock.advance(77_000_000);
    let mgr = isolated_manager("multi_cam", Some(Arc::clone(&clock)));
    let front_topic = format!("/cam_multi_{}/front", std::process::id());
    let wrist_topic = format!("/cam_multi_{}/wrist", std::process::id());

    let mut front_pub = mgr
        .create_publisher_simple(&front_topic, MaxSliceLen::const_new(64 * 1024))
        .expect("front publisher");
    let mut wrist_pub = mgr
        .create_publisher_simple(&wrist_topic, MaxSliceLen::const_new(64 * 1024))
        .expect("wrist publisher");

    let host = CameraHost::spawn(
        Arc::clone(&mgr),
        BTreeMap::from([
            (String::from("wrist"), wrist_topic),
            (String::from("front"), front_topic),
        ]),
    )
    .expect("spawn multi-camera host");
    let feed = host.feed();

    // Sorted deterministic camera list regardless of insertion order.
    assert_eq!(
        feed.cameras(),
        vec![String::from("front"), String::from("wrist")]
    );

    // Frame on front leaves wrist at NoFrameYet.
    let front_seq = publish_compressed_image(&mut front_pub, "front", (5, 0), "png", PNG_3X2);
    wait_until("front frame", || {
        feed.latest("front")
            .is_some_and(|f| f.seq() == u64::from(front_seq))
    });
    assert_eq!(feed.lookup("wrist"), Err(CameraLookupError::NoFrameYet));
    assert_eq!(feed.lookup("side"), Err(CameraLookupError::UnknownCamera));

    // Invalid negative ROS header.stamp on wrist falls back to deterministic wire timestamp.
    let expected_wire = clock.now_ns();
    let wrist_seq =
        publish_compressed_image(&mut wrist_pub, "wrist", (-1, 0), "jpeg", JPEG_SOF0_16X9);
    wait_until("wrist frame", || {
        feed.latest("wrist")
            .is_some_and(|f| f.seq() == u64::from(wrist_seq))
    });
    let wrist_frame = feed.latest("wrist").expect("wrist frame");
    assert_eq!(wrist_frame.camera(), "wrist");
    assert_eq!(wrist_frame.header_stamp_ns(), None);
    assert_eq!(wrist_frame.observed_at_ns(), expected_wire);
    assert_eq!(wrist_frame.sha256(), JPEG_SOF0_16X9_SHA256);

    // Front frame remains untouched.
    let front_frame = feed.latest("front").expect("front frame");
    assert_eq!(front_frame.camera(), "front");
    assert_eq!(front_frame.sha256(), PNG_3X2_SHA256);
}
