// SPDX-License-Identifier: AGPL-3.0-only
//! docs/rcp.md, Locating a point: sample at integer pixel centres and
//! transform only through observed joints on the camera's path.

use super::arm_vectors::{call, Rig, CARD, URDF, WAIT};
use super::oracle::publish_json;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::CerulionPublisher;
use native_ros2_messages::sensor_msgs::CompressedImage;
use serde_json::{json, Value};
use std::time::Duration;

const CAPTURE_NS: u64 = 2_000_000_007;

fn png(samples: &[u16]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut encoder = png::Encoder::new(&mut out, 7, 7);
    encoder.set_color(png::ColorType::Grayscale);
    encoder.set_depth(png::BitDepth::Sixteen);
    encoder
        .write_header()
        .unwrap()
        .write_image_data(
            &samples
                .iter()
                .flat_map(|v| v.to_be_bytes())
                .collect::<Vec<_>>(),
        )
        .unwrap();
    out
}

fn send(p: &mut CerulionPublisher, fmt: &str, data: &[u8]) -> u64 {
    send_at(p, fmt, data, CAPTURE_NS)
}

fn send_at(p: &mut CerulionPublisher, fmt: &str, data: &[u8], stamp_ns: u64) -> u64 {
    let seq = u64::from(p.sequence());
    let mut msg = p.loan_proxy::<CompressedImage>().unwrap();
    msg.with_header(|h| {
        h.stamp.sec = (stamp_ns / 1_000_000_000).try_into().unwrap();
        h.stamp.nanosec = (stamp_ns % 1_000_000_000).try_into().unwrap();
        h.set_frame_id("")
    })
    .unwrap();
    msg.set_format(fmt).unwrap();
    msg.set_data(data).unwrap();
    seq
}

async fn until(rig: &Rig, pixel: &Value, wanted: &str) -> Value {
    tokio::time::timeout(WAIT, async {
        loop {
            let (_, v) = call(&rig.client, "locate", pixel.clone()).await;
            if v["error"]["code"].as_str().unwrap_or("ok") == wanted {
                return v;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("expected depth or refusal")
}

async fn until_observed(rig: &Rig, seq: u64) {
    tokio::time::timeout(WAIT, async {
        while call(&rig.client, "state", json!({})).await.1["seq"] != seq {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn locate_reads_a_registered_pixel_even_while_stopped_without_publishing() {
    let fields = "intrinsics: {width: 7,height: 7,fx: 2,fy: 4,cx: 3,cy: 3}, mount: {link: LINK, position: [1,2,3], orientation: [1,0,0,0]}";
    let card = ["front", "wrist"]
        .into_iter()
        .zip(["base", "shoulder_link"])
        .fold(CARD.to_owned(), |card, (name, link)| {
            card.replace(
                &format!("{name}, kind: camera"),
                &format!("{name}, kind: camera, {}", fields.replace("LINK", link)),
            )
        });
    let mut rig = Rig::with_depth(&card, URDF).await;
    let prefix = rig
        .driver
        .observation_topic
        .trim_end_matches("/observations")
        .to_owned();
    let [mut front, mut wrist] = rig.depth.take().unwrap();
    let front_pixel = json!({"camera":"front","x":0,"y":0});
    let wrist_pixel = json!({"camera":"wrist","x":3,"y":3});
    for bad in [
        json!({"camera":"other","x":1,"y":2}),
        json!({"camera":"spare","x":1,"y":2}),
        json!({"camera":"front","x":7,"y":0}),
        json!({"camera":"front","x":0,"y":-1}),
        json!({"camera":"front","x":1.5,"y":0}),
        json!({"camera":"front","x":0,"y":0,"extra":0}),
    ] {
        assert_eq!(
            call(&rig.client, "locate", bad).await.1["error"]["code"],
            "invalid_args"
        );
    }
    assert_eq!(
        call(&rig.client, "locate", front_pixel.clone()).await.1["error"]["code"],
        "source_stale"
    );
    let mut samples = [0; 49];
    // Clipped top-left 3x3 contains 600 and 1400 mm; the value three columns
    // away is outside the window. Project the requested corner, not its neighbours.
    samples[1] = 600;
    samples[16] = 1400;
    samples[3] = 3000;
    let fmt = "16UC1; png compressed";
    let bytes = png(&samples);
    let colour_seq = send(rig.front.as_mut().unwrap(), "png", &bytes);
    let seq = send(&mut front, fmt, &bytes);
    let want = json!({"camera":"front","pixel":{"x":0,"y":0},"depth_m":1.0,"point":{"x":-0.5,"y":1.25,"z":4.0},"frame":"base","observed_at_ns":2_000_000_007u64,"seq":seq});
    for _ in 0..2 {
        assert_eq!(until(&rig, &front_pixel, "ok").await, want);
    }
    tokio::time::timeout(WAIT, async {
        while !rig
            .cameras
            .feed()
            .lookup("front")
            .is_ok_and(|f| f.seq == colour_seq)
        {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("colour capture");
    assert_eq!(
        call(&rig.client, "look", json!({"camera":"front"})).await.1["depth"],
        true
    );
    assert_eq!(
        call(&rig.client, "locate", json!({"camera":"front","x":6,"y":6}))
            .await
            .1["error"]["code"],
        "no_depth"
    );
    let private = rig
        .manager
        .exclude_remote_topic(&format!("{prefix}/front/d"))
        .unwrap();
    assert_eq!(
        rig.remote("locate", front_pixel.clone()).await,
        "local_only"
    );
    let private_seq = send(&mut front, fmt, &bytes);
    tokio::time::timeout(WAIT, async {
        while until(&rig, &front_pixel, "ok").await["seq"] != private_seq {
            tokio::time::sleep(Duration::from_millis(5)).await
        }
    })
    .await
    .unwrap();
    drop(private);
    assert_eq!(
        rig.remote("locate", front_pixel.clone()).await,
        "local_only"
    );

    let uniform = png(&[1000; 49]);
    send(&mut wrist, fmt, &uniform);
    assert_eq!(
        call(&rig.client, "locate", wrist_pixel.clone()).await.1["error"]["code"],
        "source_stale"
    );
    let observe = |p: &mut CerulionPublisher, seq, stamp, pos, vel, joints: bool| {
        let mut readings = json!({"gripper":{"position":0.01,"velocity":1.0,"effort":0}});
        if joints {
            readings["shoulder"] = json!({"position":pos,"velocity":vel,"effort":0});
        }
        publish_json(
            p,
            &json!({"joints":readings,"seq":seq,"observed_at_ns":stamp,"motion":"moving","operation":null,"stop":{"latched":true,"generation":0}}),
        );
    };
    observe(
        &mut rig.driver.observations,
        0,
        CAPTURE_NS - 1,
        0.0,
        0.0,
        true,
    );
    until_observed(&rig, 0).await;
    send(&mut wrist, fmt, &uniform);
    observe(&mut rig.driver.observations, 1, CAPTURE_NS, 0.0, 0.02, true);
    until(&rig, &wrist_pixel, "camera_moving").await;
    let right_angle = std::f64::consts::FRAC_PI_2;
    let fresh_ns = CAPTURE_NS + 200_000_000;
    observe(
        &mut rig.driver.observations,
        2,
        fresh_ns,
        right_angle,
        0.0,
        true,
    );
    until_observed(&rig, 2).await;
    // A newer settled wrist must not be used to project the old exposure.
    assert_eq!(
        call(&rig.client, "locate", wrist_pixel.clone()).await.1["error"]["code"],
        "camera_moving"
    );
    let seq = send_at(&mut wrist, fmt, &uniform, fresh_ns);
    let point = until(&rig, &wrist_pixel, "ok").await;
    assert_eq!(point["seq"], seq);
    for (k, n) in [("x", -2.0), ("y", 1.0), ("z", 4.0)] {
        assert!((point["point"][k].as_f64().unwrap() - n).abs() < 1e-12);
    }
    send_at(&mut wrist, fmt, &uniform, 0);
    until(&rig, &wrist_pixel, "source_stale").await;
    send_at(&mut wrist, fmt, &uniform, fresh_ns);
    until(&rig, &wrist_pixel, "ok").await;
    send_at(&mut wrist, fmt, &uniform, fresh_ns + 1);
    until(&rig, &wrist_pixel, "source_stale").await;
    // Refresh a same-clock frame for privacy and arrival-age checks.
    let last_ns = fresh_ns + 200_000_000;
    observe(
        &mut rig.driver.observations,
        3,
        last_ns,
        right_angle,
        -0.0199,
        false,
    );
    send_at(&mut wrist, fmt, &uniform, last_ns);
    until(&rig, &wrist_pixel, "source_stale").await;
    observe(
        &mut rig.driver.observations,
        4,
        last_ns,
        right_angle,
        -0.0199,
        true,
    );
    until(&rig, &wrist_pixel, "ok").await;
    let private = rig
        .manager
        .exclude_remote_topic(&rig.driver.observation_topic)
        .unwrap();
    assert_eq!(
        rig.remote("locate", wrist_pixel.clone()).await,
        "local_only"
    );
    drop(private);
    rig.host.journal().age_driver_observation_for_test();
    assert_eq!(
        call(&rig.client, "locate", wrist_pixel.clone()).await.1["error"]["code"],
        "source_stale"
    );
    let mut replacement = rig
        .manager
        .create_publisher_simple(&rig.driver.observation_topic, MaxSliceLen::const_new(4096))
        .unwrap();
    observe(&mut replacement, 5, last_ns, 0.0, 0.0, true);
    until_observed(&rig, 5).await;
    // Reusing a source stamp in a replacement driver cannot revive old images.
    assert_eq!(
        call(&rig.client, "locate", wrist_pixel.clone()).await.1["error"]["code"],
        "source_stale"
    );
    send_at(&mut wrist, fmt, &uniform, last_ns);
    let point = until(&rig, &wrist_pixel, "ok").await;
    assert_eq!(point["point"], json!({"x":1.0,"y":2.0,"z":4.0}));
    assert!(
        rig.stages("locate").contains(&"ok".into())
            && rig.stages("locate").contains(&"denied".into())
    );
    assert!(rig.driver.quiet_for(Duration::from_millis(30)).await);
}
