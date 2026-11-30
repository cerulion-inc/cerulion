// SPDX-License-Identifier: AGPL-3.0-only

use std::time::Duration;

use cerulion_rcp::{IndexMap, JointTarget, Observation};

use super::move_deadline;

fn targets(rows: &[(&str, f64, f64)]) -> IndexMap<String, JointTarget> {
    rows.iter()
        .map(|&(name, position, speed)| (name.to_owned(), JointTarget { position, speed }))
        .collect()
}

#[test]
fn a_move_deadline_is_the_slowest_joint_travel_plus_three_seconds() {
    // docs/rcp.md, Arm driver tools: "Its deadline is the greatest absolute
    // target distance divided by its requested speed, plus three seconds."
    let observation = Observation::parse(
        r#"{"seq":1,"observed_at_ns":0,"joints":{
            "shoulder":{"position":0.25,"velocity":0,"effort":0},
            "elbow":{"position":1.0,"velocity":0,"effort":0}},
            "stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
    )
    .unwrap();
    let stale = Err((
        "source_stale",
        "the driver has not observed a targeted joint",
    ));
    let unrepresentable = Err((
        "out_of_limits",
        "the requested travel time cannot be represented",
    ));
    for (rows, expected) in [
        // 1.0 rad at 0.5 rad/s is 2 s.
        (vec![("shoulder", 1.25, 0.5)], Ok(Duration::from_secs(5))),
        // 2 s and 3 s: the greatest, not the sum (8 s) or the least (5 s).
        (
            vec![("shoulder", 1.25, 0.5), ("elbow", 0.25, 0.25)],
            Ok(Duration::from_secs(6)),
        ),
        (vec![("shoulder", 0.25, 1.0)], Ok(Duration::from_secs(3))),
        // The distance is absolute.
        (vec![("shoulder", -0.75, 0.5)], Ok(Duration::from_secs(5))),
        (
            vec![("shoulder", 1.25, 2.0)],
            Ok(Duration::from_millis(3500)),
        ),
        (vec![("shoulder", 1.25, 0.5), ("gripper", 0.0, 1.0)], stale),
        (vec![("shoulder", 1.25, 1e-300)], unrepresentable),
    ] {
        for _ in 0..2 {
            assert_eq!(
                move_deadline(&targets(&rows), &observation),
                expected,
                "{rows:?}"
            );
        }
    }
}

#[test]
fn grasp_and_release_use_both_targets_in_card_order_and_share_the_lower_speed_limit() {
    use crate::body::tests::{load, panda, FINGERS};
    for mirrored in [false, true] {
        let (card, urdf) = panda(mirrored);
        let urdf = urdf.replacen("velocity='0.2'", "velocity='0.125'", 1);
        let mut body = load(&card, urdf.as_bytes()).unwrap();
        body.confirm_for_test();
        let make =
            |close, speed| super::plan::gripper_targets(&body, "gripper", close, speed).unwrap();
        let open = if mirrored { -0.04 } else { 0.04 };
        let expected = super::json!({"group":"gripper","joints":[
            {"joint":FINGERS[1],"open":open,"closed":0.0},{"joint":FINGERS[0],"open":0.04,"closed":0.0}
        ]});
        assert_eq!(body.body_json()["grippers"][0], expected);
        let grasp_schema = super::plan::catalog(&body)
            .into_iter()
            .find(|(name, ..)| *name == super::GRASP)
            .unwrap()
            .2;
        assert_eq!(grasp_schema["properties"]["speed"]["maximum"], 0.125);
        let release = targets(&[(FINGERS[1], open, 0.0125), (FINGERS[0], 0.04, 0.0125)]);
        let grasp = targets(&[(FINGERS[1], 0., 0.125), (FINGERS[0], 0., 0.125)]);
        assert!(make(false, None).into_iter().eq(release));
        assert!(make(true, Some(0.125)).into_iter().eq(grasp));
        assert!(body.judge(&make(false, None)).is_ok());
        let (_, message) = body.judge(&make(true, Some(0.126))).unwrap_err();
        assert!(message.contains("outside the URDF limits"));
        for joint in FINGERS {
            let one = targets(&[(joint, 0., 0.1)]);
            assert_eq!(super::grip::addressed_grippers(&body, &one), ["gripper"]);
        }
        for velocity in ["", "velocity='0'", "velocity='-1'"] {
            let xml = urdf.replace("velocity='0.2'", velocity);
            let incomplete = load(&card, xml.as_bytes()).unwrap();
            assert_eq!(incomplete.gripper("gripper").2, None);
            let incomplete_schema = super::plan::catalog(&incomplete)
                .into_iter()
                .find(|(name, ..)| *name == super::GRASP)
                .unwrap()
                .2;
            assert!(incomplete_schema["properties"]["speed"]
                .get("maximum")
                .is_none());
            let error = super::plan::gripper_targets(&incomplete, "gripper", true, None);
            assert_eq!(error.unwrap_err().0, "limits_missing");
        }
    }
}
