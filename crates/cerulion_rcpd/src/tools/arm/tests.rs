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
