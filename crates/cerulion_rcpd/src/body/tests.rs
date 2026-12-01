// SPDX-License-Identifier: AGPL-3.0-only

use super::*;

const CARD: &str = include_str!("../../tests/fixtures/body-arm-card.yaml");
const URDF: &str = include_str!("../../tests/fixtures/body-arm.urdf");

pub(crate) fn load(card: &str, urdf: &[u8]) -> Result<BodyView, RcpdError> {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("card.yaml"), card).unwrap();
    std::fs::write(dir.path().join("robot.urdf"), urdf).unwrap();
    BodyView::load(dir.path(), "card.yaml", "robot.urdf")
}

#[test]
fn registered_depth_needs_a_calibrated_camera_and_a_distinct_topic() {
    // docs/rcp.md, Robot card v1 and Arm driver tools.
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("rcp.yaml");
    let config = "body: {card: card.yaml, urdf: arm.urdf}\ndriver:\n  command_topic: /cmd\n  outcome_topic: /done\n  observation_topic: /obs\n  cameras: {front: /rgb}\n  depth: {front: /distance}\n";
    let fields = "intrinsics: {width: 4, height: 3, fx: 3, fy: 4, cx: 1.5, cy: 1}, mount: {link: base, position: [0, 0, 1], orientation: [1, 0, 0, 0]}";
    let card = CARD.replace(
        "front, kind: camera",
        &format!("front, kind: camera, {fields}"),
    );
    std::fs::write(dir.path().join("arm.urdf"), URDF).unwrap();
    let read = |yaml: &str, card: &str| {
        std::fs::write(&path, yaml).unwrap();
        std::fs::write(dir.path().join("card.yaml"), card).unwrap();
        crate::manifest::RcpManifest::load_full_for(&path, crate::Rcp::V2)
    };
    for _ in 0..2 {
        let doc = read(config, &card).unwrap().body.unwrap().body_json();
        assert_eq!(
            doc["sensors"][0],
            json!({"name":"front","kind":"camera","available":true,"depth":true,
            "intrinsics":{"width":4,"height":3,"fx":3.0,"fy":4.0,"cx":1.5,"cy":1.0},
            "mount":{"link":"base","position":[0.0,0.0,1.0],"orientation":[1.0,0.0,0.0,0.0]}})
        );
    }
    for (from, to, reason) in [
        ("width: 4", "width: 0", "intrinsics"),
        ("fx: 3", "fx: -1", "intrinsics"),
        ("cy: 1", "cy: .nan", "intrinsics"),
        ("link: base", "link: absent", "URDF"),
        ("[0, 0, 1]", "[0, .inf, 1]", "mount.position"),
        ("[1, 0, 0, 0]", "[0, 0, 0, 0]", "mount.orientation"),
        ("kind: camera", "kind: lidar", "only a camera"),
        ("name: wrist", "name: front", "one card camera"),
        ("fx: 3", "unknown: 3", "unknown field"),
        (fields, "intrinsics: [4,3,3,4,1.5,1]", "must be a map"),
        (
            fields,
            "mount: {link: base, position: [0,0,0], orientation: [1,0,0,0]}",
            "intrinsics and mount",
        ),
    ] {
        let err = read(config, &card.replace(from, to))
            .unwrap_err()
            .to_string();
        assert!(err.contains(reason) && err.lines().count() == 1, "{err}");
    }
    for (from, to, reason) in [
        ("/distance", "/obs", "used once"),
        ("/distance", "/rgb", "used once"),
        ("/distance", "relative", "absolute"),
        ("depth: {front:", "depth: {absent:", "driver.cameras"),
        ("/distance", &format!("/{}", "d".repeat(249)), "249"),
    ] {
        let err = read(&config.replace(from, to), &card)
            .unwrap_err()
            .to_string();
        assert!(err.contains(reason) && err.lines().count() == 1, "{err}");
    }
}

#[test]
fn card_maps_require_string_keys_before_typed_deserialization() {
    // docs/rcp.md, Robot card: numeric keys are refused rather than
    // shadowing a quoted string of the same name.
    for (key, entry) in [("groups", "[]"), ("tips", "{}"), ("grippers", "{}")] {
        let base = if key == "groups" {
            CARD.replace(
                "groups:\n  arm: [elbow, shoulder]\n  gripper: [gripper]\n",
                "",
            )
        } else {
            CARD.to_owned()
        };
        let card = format!("{base}\n{key}:\n  \"1\": {entry}\n  1: {entry}\n");
        let error = load(&card, URDF.as_bytes()).unwrap_err().to_string();
        assert!(
            error.contains(&format!("{key} keys must be strings")),
            "{error}"
        );
    }
}

#[test]
fn a_blank_identity_field_is_not_read_as_an_empty_string() {
    // docs/rcp.md, Robot card: an unknown revision is declared as the string
    // "unknown", not as a YAML null.
    let card = CARD.replace("  hardware_revision: unknown", "  hardware_revision:");
    let error = load(&card, URDF.as_bytes()).unwrap_err().to_string();
    assert!(error.contains("expected a string"), "{error}");
}

#[test]
fn missing_limits_and_unbounded_angle_are_reported_separately() {
    // docs/rcp.md:651-655, 672-673.
    let xml = URDF
        .replace("shoulder\" type=\"revolute", "shoulder\" type=\"continuous")
        .replace("lower=\"-1.25\"", "lower=\"2\"");
    let body = load(CARD, xml.as_bytes()).unwrap().body_json();
    assert_eq!(
        body["joints"][0]["position"],
        json!({"unbounded":true,"unit":"rad"})
    );
    assert_eq!(body["limits"]["complete"], true);
    #[rustfmt::skip]
    let cases = [
        (URDF, " lower=\"-1.25\"", "", &["lower"][..]),
        (URDF, " upper=\"1.5\"", "", &["upper"][..]),
        (URDF, " velocity=\"2\"", "", &["velocity"][..]),
        (URDF, " effort=\"3\"", "", &["effort"][..]),
        (URDF, "velocity=\"2\" effort=\"3\"", "velocity=\"0\" effort=\"-3\"", &["velocity", "effort"][..]),
        (URDF, "velocity=\"2\" effort=\"3\"", "velocity=\"-2\" effort=\"0\"", &["velocity", "effort"][..]),
        (&xml, "velocity=\"2\" effort=\"3\"", "velocity=\"0\" effort=\"-3\"", &["velocity", "effort"][..]),
        (URDF, "<limit lower=\"-1.25\" upper=\"1.5\" velocity=\"2\" effort=\"3\"/>", "", &["lower", "upper", "velocity", "effort"][..]),
    ];
    for (xml, from, to, fields) in cases {
        let body = load(CARD, xml.replace(from, to).as_bytes())
            .unwrap()
            .body_json();
        assert_eq!(
            body["limits"],
            json!({"complete":false,"missing":[{"joint":"shoulder","fields":fields}]})
        );
    }
}

#[test]
fn source_errors_name_the_file_and_reason() {
    // docs/rcp.md:635-649, 656-657.
    #[rustfmt::skip]
    let bad_cards = [
        ("embodiment: arm", "embodiment: arm\nmotion: {}", "unknown field"),
        ("model: Arm", "model: Arm\n  tag: x", "unknown field"),
        ("kind: camera", "kind: camera, path: here", "unknown field"),
        ("rcp.card/1", "rcp.card/2", "rcp.card/2"),
        ("arm: [elbow, shoulder]", "arm: [elbow]\n  arm: [shoulder]", "duplicate"),
        ("  firmware: unknown\n", "", "missing field"),
    ];
    #[rustfmt::skip]
    let bad_joints = [
        ("name=\"elbow\"", "name=\"shoulder\"", "duplicate name"),
        ("name=\"elbow\"", "name=\"\"", "joint has no name"),
        ("type=\"prismatic\"", "", "missing joint type"),
        ("type=\"prismatic\"", "type=\"planar\"", "unsupported joint type"),
        ("<limit lower=\"0\"", "<mimic joint=\"shoulder\"/><limit lower=\"0\"", "mimic joints"),
        ("<limit lower=\"0\"", "<limit/><limit lower=\"0\"", "more than one limit"),
        ("lower=\"0\"", "lower=\"3\"", "lower limit exceeds upper limit"),
        ("lower=\"0\"", "lower=\"fast\"", "limit lower is not a number"),
        ("lower=\"-1.25\"", "lower=\"NaN\"", "joint \"shoulder\" limit lower is not finite"),
        ("upper=\"1.5\"", "upper=\"1e400\"", "joint \"shoulder\" limit upper is not finite"),
        ("velocity=\"2\"", "velocity=\"inf\"", "joint \"shoulder\" limit velocity is not finite"),
        ("effort=\"3\"", "effort=\"-inf\"", "joint \"shoulder\" limit effort is not finite"),
    ];
    let check = |err: RcpdError, file: &str, reason: &str| {
        let text = err.to_string();
        assert!(text.contains(file) && text.contains(reason), "{text}");
    };
    for (from, to, reason) in bad_cards {
        let err = load(&CARD.replace(from, to), URDF.as_bytes()).unwrap_err();
        check(err, "card.yaml", reason);
    }
    for (from, to, reason) in bad_joints {
        let err = load(CARD, URDF.replace(from, to).as_bytes()).unwrap_err();
        check(err, "robot.urdf", reason);
    }
    let bad_xml: &[(&[u8], &str)] = &[
        (b"<robot>", "root node was opened but never closed"),
        (b"<model/>", "expected a robot root element"),
        (b"<!DOCTYPE robot><robot/>", "DTD"),
        (b"<robot>&custom;</robot>", "unknown entity"),
        (b"<robot>\xff</robot>", "utf-8"),
    ];
    for (xml, reason) in bad_xml {
        check(load(CARD, xml).unwrap_err(), "robot.urdf", reason);
    }
    let cap = MAX_SOURCE_BYTES as usize;
    let mut bytes = URDF.as_bytes().to_vec();
    bytes.resize(cap, b' ');
    load(CARD, &bytes).unwrap();
    bytes.push(b' ');
    check(load(CARD, &bytes).unwrap_err(), "robot.urdf", "1 MiB");
    let huge_card = " ".repeat(cap + 1);
    check(
        load(&huge_card, URDF.as_bytes()).unwrap_err(),
        "card.yaml",
        "1 MiB",
    );
}

#[test]
fn urdf_accepts_exactly_1024_xml_nodes() {
    // docs/rcp.md: URDF and limits. The document and robot roots use two nodes.
    let xml = |count| format!("<robot>{}</robot>", "<link/>".repeat(count));
    assert_eq!(
        load(CARD, xml(1022).as_bytes()).unwrap().body_json()["joints"],
        json!([])
    );
    let error = load(CARD, xml(1023).as_bytes()).unwrap_err().to_string();
    assert!(error.contains("nodes limit"), "{error}");
}

#[test]
fn urdf_bounds_nested_elements_before_the_tokenizer_recurses() {
    // docs/rcp.md: URDF and limits. Only elements count toward nesting.
    let xml = |count, inner: &str| {
        format!(
            "<?xml version='1.0'?><robot>{}{inner}{}</robot>",
            "<x marker='/>'>".repeat(count),
            "</x>".repeat(count)
        )
    };
    for (depth, inner) in [
        (127, ""),
        (126, "<link/>"),
        (127, "<?note test?><!-- <x> --><![CDATA[<x>]]>"),
    ] {
        load(CARD, xml(depth, inner).as_bytes()).unwrap();
    }
    for (depth, inner) in [(128, ""), (127, "<link/>")] {
        let error = load(CARD, xml(depth, inner).as_bytes())
            .unwrap_err()
            .to_string();
        assert!(
            error.contains("XML nesting exceeds 128 elements"),
            "{error}"
        );
    }
}

#[test]
fn escaped_joint_names_and_equal_bounds_are_preserved() {
    // docs/rcp.md: URDF and limits.
    let card = CARD.replace("elbow, shoulder", "'elbow&x', shoulder");
    let xml = URDF
        .replace("name=\"elbow\"", "name=\"elbow&amp;&#x78;\"")
        .replace("upper=\"2.5\"", "upper=\"0\"")
        .replace(" velocity=\"0.05\"", "");
    let body = load(&card, xml.as_bytes()).unwrap().body_json();
    assert_eq!(body["differences"], json!([]));
    assert_eq!(body["joints"][1]["name"], "elbow&x");
    assert_eq!(
        body["joints"][1]["position"],
        json!({"lower":0.0,"upper":0.0,"unit":"rad"})
    );
    assert_eq!(
        body["limits"],
        json!({"complete":false,"missing":[{"joint":"gripper","fields":["velocity"]}]})
    );
}

#[test]
fn repeated_body_loads_serve_identical_json_bytes() {
    // docs/rcp.md: Body JSON. Reordering YAML changes the byte hashes only.
    let json = |card: &str| load(card, URDF.as_bytes()).unwrap().body_json();
    assert_eq!(json(CARD).to_string(), json(CARD).to_string());
    let reordered = CARD.replace(
        "  arm: [elbow, shoulder]\n  gripper: [gripper]",
        "  gripper: [gripper]\n  arm: [elbow, shoulder]",
    );
    let mut original = json(CARD);
    let mut reordered = json(&reordered);
    assert_ne!(original["confirmation"], reordered["confirmation"]);
    assert_ne!(
        original["sources"][0]["sha256"],
        reordered["sources"][0]["sha256"]
    );
    for doc in [&mut original, &mut reordered] {
        doc["confirmation"] = Value::Null;
        doc["sources"][0]["sha256"] = Value::Null;
    }
    assert_eq!(original.to_string(), reordered.to_string());
}

#[test]
fn mismatches_keep_a_readable_body_and_name_each_difference() {
    // docs/rcp.md:659-662, 672, 676.
    let card = CARD.replace("elbow, shoulder", "extra, tip, elbow, elbow");
    let body = load(&card, URDF.as_bytes()).unwrap().body_json();
    assert_eq!(
        body["differences"],
        json!([
            {"kind":"card_joint_not_in_urdf","joint":"extra","group":"arm"},
            {"kind":"fixed_joint_in_card","joint":"tip","group":"arm"},
            {"kind":"urdf_joint_not_in_card","joint":"shoulder"},
            {"kind":"multiple_group_memberships","joint":"elbow","groups":["arm","arm"]}
        ])
    );
    assert_eq!(body["joints"][0]["group"], Value::Null);
    assert_eq!(body["joints"][1]["group"], Value::Null);
    assert_eq!(body["limits"]["complete"], true);
}

#[test]
fn source_byte_and_path_changes_change_the_fingerprint() {
    // docs/rcp.md:671.
    let base = fingerprint(&[
        ("robot_card", "card.yaml", b"a"),
        ("urdf", "robot.urdf", b"b"),
    ]);
    for (card, c, urdf, u) in [
        ("./card.yaml", b"a", "robot.urdf", b"b"),
        ("card.yaml", b"a", "./robot.urdf", b"b"),
        ("card.yaml", b"x", "robot.urdf", b"b"),
        ("card.yaml", b"a", "robot.urdf", b"x"),
    ] {
        assert_ne!(
            fingerprint(&[("robot_card", card, c), ("urdf", urdf, u)]),
            base
        );
    }
}

#[test]
fn fingerprint_pins_the_domain_record_order_and_field_boundaries() {
    // docs/rcp.md: Body JSON. SHA-256 independently evaluated over the domain,
    // version 00000001, count 00000002 and u64-length-prefixed fields
    // (robot_card, ab, c) followed by (urdf, d, e).
    let card = ("robot_card", "ab", b"c".as_slice());
    let urdf = ("urdf", "d", b"e".as_slice());
    let expected = "4772b3711cdc87345c8b81b198b2fa2a7cfd1ce1e1dea3b694f653892890c884";
    assert_eq!(fingerprint(&[card, urdf]), expected);
    assert_ne!(fingerprint(&[("robot_card", "a", b"bc"), urdf]), expected);
    assert_ne!(
        fingerprint(&[("urdf", "ab", b"c"), ("robot_card", "d", b"e")]),
        expected
    );
}

const HAND: &str = "tips:\n  arm: {link: tip_link, point: [1, 0, 0], approach: [0, 0, -2]}\ngrippers:\n  gripper: {joint: gripper, open: 0.04, closed: 0.001}\n";

#[test]
fn tool_declarations_require_a_chain_and_bounded_gripper_setpoints() {
    // docs/rcp.md:675-680, 713-714.
    let card = format!("{CARD}{HAND}");
    let body = load(&card, URDF.as_bytes()).unwrap().body_json();
    assert_eq!(body["frame"], "base");
    assert_eq!(
        body["tips"][0],
        json!({"group":"arm","link":"tip_link","point":[1.,0.,0.],"approach":[0.,0.,-2.]})
    );
    assert_eq!(
        body["grippers"][0],
        json!({"group":"gripper","joint":"gripper","open":0.04,"closed":0.001})
    );
    for (from, to, field) in [
        (
            "embodiment: arm",
            "embodiment: base",
            "tips requires an arm Body",
        ),
        ("link: tip_link", "link: nowhere", "tips.arm.link"),
        ("link: tip_link", "link: shoulder_link", "tips.arm.link"),
        ("arm: {link", "other: {link", "tips.other.group"),
        ("-2]", "0]", "tips.arm.approach"),
        ("-2]", ".inf]", "tips.arm.approach"),
        ("[1, 0, 0]", "[.nan, 0, 0]", "tips.arm.point"),
        ("[1, 0, 0]", "[1, 0]", "point"),
        (
            "{joint: gripper, open: 0.04, closed: 0.001}",
            "[gripper, 0.04, 0.001]",
            "grippers.gripper",
        ),
        (
            "{link: tip_link, point: [1, 0, 0], approach: [0, 0, -2]}",
            "[tip_link, [1,0,0], [0,0,-1]]",
            "tips.arm",
        ),
        ("link: tip_link", "link: tip_link, extra: true", "extra"),
        ("point: [1", "link: tip_link, point: [1", "link"),
        ("[gripper]", "[elbow, gripper]", "grippers.gripper.joint"),
        ("joint: gripper", "joint: elbow", "grippers.gripper.joint"),
        ("0.04", "0.041", "grippers.gripper.open"),
        ("0.001", ".nan", "grippers.gripper.closed"),
    ] {
        let err = load(&card.replace(from, to), URDF.as_bytes())
            .unwrap_err()
            .to_string();
        assert!(err.lines().count() == 1 && err.contains(field), "{err}");
    }
    for (from, to) in [
        ("parent link=\"base\"", "parent link=\"tip_link\""),
        ("<link name=\"jaw\"/>", "<link name=\"base\"/>"),
        ("0 0 1", "0 0 0"),
        ("0 0 1", "1 inf 2"),
        ("0 0 1", "1 0 0 0"),
        ("child link=\"jaw\"", "child link=\"tip_link\""),
    ] {
        assert!(load(&card, URDF.replace(from, to).as_bytes())
            .unwrap_err()
            .to_string()
            .contains("link"));
    }
}

fn obs(names: &[&str], q: &[f64]) -> cerulion_rcp::Observation {
    let joints: BTreeMap<_, _> = names
        .iter()
        .zip(q)
        .map(|(n, v)| (*n, json!({"position":v,"velocity":0.,"effort":0.})))
        .collect();
    serde_json::from_value(json!({"seq":1,"observed_at_ns":1,"joints":joints,"stop":{"generation":0,"latched":false},"motion":"idle","operation":null})).unwrap()
}

#[test]
fn a_cancelled_nearby_search_checks_no_further_waypoints() {
    let card = format!("{CARD}{HAND}").replace("tip_link", "jaw");
    let body = load(&card, URDF.as_bytes()).unwrap();
    let observed = obs(&["shoulder", "elbow", "gripper"], &[0.0, 0.0, 0.02]);
    let goal = serde_json::from_value(json!({
        "position":{"x":10,"y":0,"z":10}, "approach":{"x":0,"y":0,"z":-1}, "speed":0.05
    }))
    .unwrap();
    let checks = std::cell::Cell::new(0);
    let suggestion = body.nearest_reachable_position("arm", goal, &observed, || {
        checks.set(checks.get() + 1);
        checks.get() >= 2
    });
    assert!(suggestion.is_none());
    assert_eq!(checks.get(), 2);
}

#[test]
fn measured_tip_includes_fixed_links_and_joints_outside_its_group() {
    // docs/rcp.md, Robot card: the fixed joint's zero axis is unused.
    let card = format!("{CARD}{HAND}").replace("tip_link", "jaw");
    let urdf = URDF.replace(
        r#"<joint name="tip" type="fixed">"#,
        r#"<joint name="tip" type="fixed"><axis xyz="0 0 0"/>"#,
    );
    let body = load(&card, urdf.as_bytes()).unwrap();
    let half_pi = std::f64::consts::FRAC_PI_2;
    let pose = body
        .observed_tips(&obs(
            &["shoulder", "elbow", "gripper"],
            &[half_pi, half_pi, 0.04],
        ))
        .unwrap();
    for (field, want) in [("position", [0., 0., -1.04]), ("approach", [0., -1., 0.])] {
        for (axis, want) in ["x", "y", "z"].iter().zip(want) {
            assert!((pose["arm"][field][*axis].as_f64().unwrap() - want).abs() < 1e-12);
        }
    }
    assert!(body
        .observed_tips(&obs(&["shoulder", "elbow"], &[0., 0.]))
        .is_err());
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn so101_tip_matches_the_gripperframe_site() {
    // docs/rcp.md:772-775.
    // MuJoCo 4.0.1 mj_kinematics, kitchen.xml: gripperframe xpos and xmat column zero.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    assert!(
        body.is_release_simulation(),
        "{:?}",
        body.simulation_refusal()
    );
    let names = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ];
    for (q, p, a) in [
        (
            [0.; 5],
            [0.3913615, -0.000979465, 0.246345177],
            [1., 0., 0.],
        ),
        (
            [0.3, -0.4, 0.5, 0.6, -0.7],
            [0.298512467, -0.089230778, 0.126927475],
            [0.73068165, -0.226026321, -0.644217687],
        ),
        (
            [0.0652, -0.0596, 0.4099, 1.2205, 1.5844],
            [0.219994898, 0.000003943, 0.03000021],
            [-0.000003665, 0.000000239, -1.],
        ),
    ] {
        let pose = body.observed_tips(&obs(&names, &q)).unwrap();
        for (k, want) in [("position", p), ("approach", a)] {
            for (axis, v) in ["x", "y", "z"].iter().zip(want) {
                let got = pose["arm"][k][*axis].as_f64().unwrap();
                assert!((got - v).abs() < 1e-5, "{k}.{axis}: {got} vs {v}");
            }
        }
    }
}

#[test]
fn cancelling_straight_preflight_never_returns_a_partial_path() {
    let card = CARD.replace("[elbow, shoulder]", "[shoulder]\n  forearm: [elbow]")
        + "tips: {arm: {link: shoulder_link, point: [0.1, 0, 0], approach: [0, 0, 1]}}\n";
    let mut body = load(&card, URDF.as_bytes()).unwrap();
    body.confirm_for_test();
    let observed = obs(&["shoulder"], &[0.25]);
    // This 0.09 rad turn of a 0.1 m lever needs three steps at up to 4 mm each.
    let goal = serde_json::from_value(json!({
        "position":{"x":0.09427546655,"y":0.03334870921,"z":0.}, "speed":0.05
    }))
    .unwrap();
    let full_path = body.straight_tip("arm", &goal, &observed, || false);
    assert_eq!(full_path.ok().map(|(path, _)| path.len()), Some(3));

    let checks = std::cell::Cell::new(0);
    let result = body.straight_tip("arm", &goal, &observed, || {
        checks.set(checks.get() + 1);
        checks.get() >= 2
    });
    assert!(matches!(
        result,
        Err(kinematics::inverse::PlanError::Refuse("cancelled", _))
    ));
    assert_eq!(checks.get(), 2);
}

#[test]
fn a_step_across_the_roll_limit_can_fit_inside_both_tolerances() {
    let card = CARD.replace("[elbow, shoulder]", "[shoulder]\n  forearm: [elbow]")
        + "tips: {arm: {link: shoulder_link, point: [0.1, 0, 0], approach: [0, 0, 1]}}\n";
    let body = load(&card, URDF.as_bytes()).unwrap();
    let observed = obs(&["shoulder"], &[0.25]);
    // A 0.1 m lever at 0.42 rad is 4.00 mm from this point and changes roll
    // by 9.74 degrees. Both weighted attempts can step past this narrow band.
    let (x, y) = (0.08960525, 0.04439481);
    let goal = serde_json::from_value(json!({
        "position":{"x":x,"y":y,"z":0.0}, "approach":{"x":0,"y":0,"z":1}, "speed":0.05
    }))
    .unwrap();
    let (targets, report) = body
        .solve_tip("arm", &goal, &observed)
        .ok()
        .expect("a feasible joint target");
    assert_eq!(targets.len(), 1);
    let target = &targets["shoulder"];
    let angle = target.position;
    assert!((-1.25..=1.5).contains(&angle));
    assert!(target.speed > 0.0 && target.speed <= 2.0);
    assert!((0.1 * angle.cos() - x).hypot(0.1 * angle.sin() - y) <= 0.005);
    assert!((angle - 0.25).abs().to_degrees() <= 10.0);
    assert_eq!(report["approach_error_deg"].as_f64(), Some(0.0));
}

#[test]
fn inverse_solution_reaches_a_known_pose_with_synchronized_limited_joints() {
    // docs/rcp.md:878-891. A unit lever yawed by 0.5 and pitched by 0.4 rad.
    // A 5 mm position tolerance permits about 0.006 rad on either joint.
    use super::kinematics::inverse::TipGoal;
    let body = load(&format!("{CARD}{HAND}"), URDF.as_bytes()).unwrap();
    let observation = obs(&["shoulder", "elbow"], &[0.4, 0.]);
    let target = json!({"position":{"x":0.808307066774,"y":0.441580163137,"z":-0.389418342309},
        "approach":{"x":-0.341746746490,"y":-0.186697098504,"z":-0.921060994003},"speed":0.25});
    let goal: TipGoal = serde_json::from_value(target).unwrap();
    let solve = || body.solve_tip("arm", &goal, &observation).ok().unwrap();
    let (q, report) = solve();
    assert!((q["shoulder"].position - 0.5).abs() < 0.006, "{report}");
    assert!((q["elbow"].position - 0.4).abs() < 0.006, "{report}");
    let t = (q["shoulder"].position - 0.4) / q["shoulder"].speed;
    assert!((q["elbow"].position / q["elbow"].speed - t).abs() < 1e-12);
    assert!(q["elbow"].speed <= 1. && q["shoulder"].speed <= 2.);
    assert!(t >= 0.49 / 0.25);
    assert!(report["position_error_m"].as_f64().unwrap() <= 0.005);
    assert!(report["approach_error_deg"].as_f64().unwrap() < 0.35);
    assert!((report["approach_change_deg"].as_f64().unwrap() - 22.9183).abs() < 0.35);
    assert!((report["roll_change_deg"].as_f64().unwrap() - 5.7296).abs() < 0.35);
    assert_eq!((q, report), solve());
}

fn offset_roll_body(group: &str) -> BodyView {
    let urdf = br#"<robot name="arm">
        <link name="base"/><link name="rail"/><link name="swivel"/><link name="hand"/>
        <joint name="slide" type="prismatic">
            <parent link="base"/><child link="rail"/><axis xyz="1 0 0"/>
            <limit lower="-0.2" upper="0.2" velocity="1" effort="1"/>
        </joint>
        <joint name="turn" type="revolute">
            <parent link="rail"/><child link="swivel"/><axis xyz="0 0 1"/>
            <limit lower="-3" upper="3" velocity="1" effort="1"/>
        </joint>
        <joint name="roll" type="revolute">
            <parent link="swivel"/><child link="hand"/><axis xyz="1 0 0"/>
            <limit lower="-8" upper="8" velocity="1" effort="1"/>
        </joint>
    </robot>"#;
    let card = CARD.replace("arm: [elbow, shoulder]\n  gripper: [gripper]", group)
        + "tips: {arm: {link: hand, point: [0.12, 0, 0.02], approach: [1, 0, 0]}}\n";
    load(&card, urdf).unwrap()
}

#[test]
fn translating_along_the_roll_axis_leaves_roll_unchanged() {
    // docs/rcp.md:864-883. At 90 degrees roll the point is [0.14, -0.02, 0].
    // Sliding 5 cm along x reaches the target without rotating the hand.
    let body = offset_roll_body("arm: [slide, roll]\n  other: [turn]");
    let roll = std::f64::consts::FRAC_PI_2;
    let observation = obs(&["slide", "turn", "roll"], &[0.02, 0., roll]);
    let goal = serde_json::from_value(json!({"position":{"x":0.19,"y":-0.02,"z":0},"speed":0.05}))
        .unwrap();
    let (targets, report) = body.solve_tip("arm", &goal, &observation).ok().unwrap();
    assert!((targets["slide"].position - 0.07).abs() <= 0.005);
    assert_eq!(targets["roll"].position, roll);
    assert_eq!(report["roll_change_deg"].as_f64(), Some(0.));
}

#[test]
fn explicit_approach_turns_the_hand_without_twisting_its_roll() {
    // docs/rcp.md:864-883. Turning the rolled point [0.12, -0.02, 0] about
    // z by 90 degrees and translating 5 cm gives [0.07, 0.12, 0].
    let body = offset_roll_body("arm: [slide, turn, roll]");
    let roll = std::f64::consts::FRAC_PI_2;
    let observation = obs(&["slide", "turn", "roll"], &[0.02, 0., roll]);
    let goal = serde_json::from_value(json!({
        "position":{"x":0.07,"y":0.12,"z":0.},
        "approach":{"x":0,"y":1,"z":0},
        "speed":0.05,
    }))
    .unwrap();
    let (targets, report) = body.solve_tip("arm", &goal, &observation).ok().unwrap();
    assert_eq!(targets.len(), 3);
    assert!(report["position_error_m"].as_f64().unwrap() <= 0.005);
    assert!(report["approach_error_deg"].as_f64().unwrap() <= 5.);
    assert!((targets["roll"].position - roll).abs() < 0.005);
    assert!(report["roll_change_deg"].as_f64().unwrap() < 0.25);
}

#[test]
fn a_tip_offset_cannot_buy_reach_by_turning_the_hand() {
    // docs/rcp.md:878-893. A 2 cm offset rotated 90 degrees about x
    // ends at y=-0.02, z=0. At 10 degrees it travels less than 4 mm.
    let body = offset_roll_body("arm: [roll]\n  other: [slide, turn]");
    let observation = obs(&["slide", "turn", "roll"], &[0., 0., 0.]);
    for aim in [None, Some(json!({"x":1,"y":0,"z":0}))] {
        let mut args = json!({"position":{"x":0.12,"y":-0.02,"z":0.},"speed":0.05});
        if let Some(aim) = aim {
            args["approach"] = aim;
        }
        let goal = serde_json::from_value(args).unwrap();
        assert!(matches!(
            body.solve_tip("arm", &goal, &observation),
            Err(kinematics::inverse::PlanError::Unreachable(_))
        ));
    }
}

#[test]
fn tip_planning_refuses_missing_observations_limits_and_unrepresentable_distances() {
    // docs/rcp.md:804-812,909-910. A missing link observation or speed
    // cannot yield a joint plan. The diagonal of two maximum f64 coordinates
    // is longer than a representable distance even though each is finite.
    let card = format!("{CARD}{HAND}");
    let body = load(&card, URDF.as_bytes()).unwrap();
    let incomplete = load(
        &card,
        URDF.replace("velocity=\"2\"", "velocity=\"0\"").as_bytes(),
    )
    .unwrap();
    let full = obs(&["shoulder", "elbow"], &[0., 0.]);
    let partial = obs(&["elbow"], &[0.]);
    for (body, start, value, code) in [
        (&body, &partial, 0., "source_stale"),
        (&incomplete, &full, 0., "limits_missing"),
        (&body, &full, f64::MAX, "out_of_limits"),
    ] {
        let goal =
            serde_json::from_value(json!({"position":{"x":value,"y":value,"z":0.},"speed":0.05}))
                .unwrap();
        assert!(
            matches!(body.solve_tip("arm", &goal, start), Err(kinematics::inverse::PlanError::Refuse(c, _)) if c == code)
        );
    }
}

#[test]
fn observed_start_stays_on_its_joint_branch_when_another_branch_fits() {
    // docs/rcp.md:887-891. For two unit links, [0, 0.32] and [0.32, -0.32]
    // both reach [1 + cos(0.32), sin(0.32), 0]. From [-0.1, 0.25] both
    // fit the roll bound: 0.17 rad on the local branch and 0.15 on the other.
    let urdf = URDF
        .replace("0 1 0", "0 0 1")
        .replace("lower=\"0\" upper=\"2.5\"", "lower=\"-2.5\" upper=\"2.5\"")
        .replace(
            "<child link=\"elbow_link\"/>",
            "<child link=\"elbow_link\"/><origin xyz=\"1 0 0\"/>",
        );
    let card = format!("{CARD}{HAND}").replace("[0, 0, -2]", "[0, 0, 1]");
    let body = load(&card, urdf.as_bytes()).unwrap();
    let names = ["shoulder", "elbow"];
    let observation = obs(&names, &[-0.1, 0.25]);
    let [x, y, z] = [1.949235418082, 0.314566560616, 0.];
    let alternative = body.observed_tips(&obs(&names, &[0.32, -0.32])).unwrap();
    for (axis, want) in [("x", x), ("y", y), ("z", z)] {
        assert!((alternative["arm"]["position"][axis].as_f64().unwrap() - want).abs() < 1e-10);
    }
    let goal =
        serde_json::from_value(json!({"position":{"x":x,"y":y,"z":z},"speed":0.05})).unwrap();
    let solve = || body.solve_tip("arm", &goal, &observation).ok().unwrap();
    let (targets, report) = solve();
    assert!(report["position_error_m"].as_f64().unwrap() <= 0.005);
    assert!(targets["shoulder"].position.abs() < 0.04);
    assert!((targets["elbow"].position - 0.32).abs() < 0.07);
    assert!(report["roll_change_deg"].as_f64().unwrap() <= 10.);
    assert_eq!(
        serde_json::to_vec(&(targets, report)).unwrap(),
        serde_json::to_vec(&solve()).unwrap()
    );
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn so101_small_moves_keep_wrist_roll_close_to_the_observed_joint() {
    // docs/rcp.md:864-883. Start at the downward MuJoCo gripperframe pose
    // [0.219994898, 0.000003943, 0.03000021]. Allow 0.15 rad of joint travel
    // per step to compensate for pan, and at most 0.5 degree of hand roll.
    // The 40 mm move starts near the wrist flex limit with the tip tilted
    // 23 degrees from down, and allows 0.25 rad of wrist travel.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    let names = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ];
    for (mut joints, waypoints, wrist_limit) in [
        (
            [0.0652, -0.0596, 0.4099, 1.2205, 1.5844],
            &[
                [0.220, 0.000, 0.050],
                [0.225, -0.010, 0.050],
                [0.220, -0.020, 0.040],
                [0.208, -0.016, 0.045],
                [0.207, -0.003, 0.052],
                [0.220, 0.000, 0.048],
            ][..],
            0.15,
        ),
        (
            [-0.0007644, -0.6581227, 0.1739071, 1.6576504, 0.0819423],
            &[[0.212, 0.04, 0.148]][..],
            0.25,
        ),
    ] {
        for &[x, y, z] in waypoints {
            let goal =
                serde_json::from_value(json!({"position":{"x":x,"y":y,"z":z},"speed":0.065}))
                    .unwrap();
            let observation = obs(&names, &joints);
            let (targets, report) = body.solve_tip("arm", &goal, &observation).ok().unwrap();
            body.judge(&targets).unwrap();
            assert!(report["position_error_m"].as_f64().unwrap() <= 0.005);
            let next = names.map(|name| targets[name].position);
            let delta = (next[4] - joints[4]).abs();
            assert!(
                delta < wrist_limit,
                "wrist roll changed by {delta} rad at [{x}, {y}, {z}]"
            );
            assert!(
                report["roll_change_deg"].as_f64().unwrap() < 0.5,
                "{report}"
            );
            joints = next;
        }
    }
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn so101_lift_and_sideways_move_keep_the_observed_downward_approach() {
    // docs/rcp.md:864-883. The observed joints put the MuJoCo 4.0.1 gripperframe
    // site at [0.219994898, 0.000003943, 0.03000021] facing down.
    // For these three reachable waypoints, the direction should stay within 0.1 degree.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    let pick = obs(
        &[
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
        ],
        &[0.0652, -0.0596, 0.4099, 1.2205, 1.5844],
    );
    for ([x, y, z], already_within_tolerance) in [
        ([0.219994898, 0.000003943, 0.08000021], false), // Lift 50 mm.
        ([0.219994898, -0.049996057, 0.03000021], false), // Move 50 mm sideways.
        ([0.219994898, 0.000003943, 0.03200021], true),  // Already within 5 mm.
    ] {
        let goal = serde_json::from_value(json!({
            "position":{"x":x,"y":y,"z":z},"speed":0.065,
        }))
        .unwrap();
        let solve = || body.solve_tip("arm", &goal, &pick).ok().unwrap();
        let (targets, report) = solve();
        body.judge(&targets).unwrap();
        let error_squared: f64 = [("x", x), ("y", y), ("z", z)]
            .into_iter()
            .map(|(axis, want)| {
                (report["planned"]["position"][axis].as_f64().unwrap() - want).powi(2)
            })
            .sum();
        assert!(error_squared.sqrt() <= 0.005, "{report}");
        if already_within_tolerance {
            for (name, target) in &targets {
                assert_eq!(target.position, pick.joints[name].position);
            }
        }
        let approach = &report["planned"]["approach"];
        let [ax, ay, az] = ["x", "y", "z"].map(|axis| approach[axis].as_f64().unwrap());
        let from_down = ax.hypot(ay).atan2(-az).to_degrees();
        assert!(from_down < 0.1, "{report}");
        let turn = report["approach_change_deg"].as_f64().unwrap();
        assert!((turn - from_down).abs() < 0.001, "{report}");
        assert_eq!(
            serde_json::to_vec(&(targets, report)).unwrap(),
            serde_json::to_vec(&solve()).unwrap()
        );
    }
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn so101_can_plan_a_downward_place_from_an_observed_carry_pose() {
    // docs/rcp.md:887-891. The target is an independently measured MuJoCo site.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    let carry = obs(
        &[
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
        ],
        &[1.0602, 0.4615, -0.679, 1.65806, 1.5844],
    );
    let goal=serde_json::from_value(json!({"position":{"x":0.17,"y":-0.21,"z":0.045},"approach":{"x":0,"y":0,"z":-1},"speed":0.065})).unwrap();
    let (targets, report) = body.solve_tip("arm", &goal, &carry).ok().unwrap();
    body.judge(&targets).unwrap();
    assert!(report["position_error_m"].as_f64().unwrap() <= 0.005);
    assert!(report["approach_error_deg"].as_f64().unwrap() <= 5.);
    assert!(report["roll_change_deg"].as_f64().unwrap() <= 10.);
    assert_eq!(targets.len(), 5);
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn so101_suggests_a_reachable_plate_position_without_tilting_the_hand() {
    // docs/rcp.md:888-906. In the MuJoCo model the gripperframe
    // at [1.05985, 0.67066, -0.71995, 1.62009, 1.5844] is straight down at
    // [0.175012, -0.218765, 0.04]: a grid point 4 cm inward and 2 cm lower.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    let names = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ];
    let carry = obs(&names, &[1.0602, 0.4615, -0.679, 1.65806, 1.5844]);
    let at = |[x, y, z]: [f64; 3]| {
        serde_json::from_value(json!({
            "position":{"x":x,"y":y,"z":z},"approach":{"x":0,"y":0,"z":-3},"speed":0.065
        }))
        .unwrap()
    };
    let centre = [0.20, -0.25, 0.06];
    assert!(matches!(
        body.solve_tip("arm", &at(centre), &carry),
        Err(kinematics::inverse::PlanError::Unreachable(_))
    ));
    let suggestion = body
        .nearest_reachable_position("arm", at(centre), &carry, || false)
        .unwrap();
    let [x, y, z] = ["x", "y", "z"].map(|k| suggestion[k].as_f64().unwrap());
    assert!((x * centre[1] - y * centre[0]).abs() < 1e-12);
    assert!((0.0..=centre[0]).contains(&x));
    let offset = (x - centre[0]).hypot(y - centre[1]).hypot(z - centre[2]);
    assert!(
        offset > 0. && offset <= 0.04_f64.hypot(0.02) + 1e-12,
        "{suggestion}"
    );
    let (targets, plan) = body.solve_tip("arm", &at([x, y, z]), &carry).ok().unwrap();
    body.judge(&targets).unwrap();
    assert!(plan["position_error_m"].as_f64().unwrap() <= 0.005);
    assert!(plan["approach_error_deg"].as_f64().unwrap() <= 5.);
    assert!(plan["roll_change_deg"].as_f64().unwrap() <= 10.);
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn so101_high_plate_carry_refuses_and_suggests_a_steady_retry() {
    // docs/rcp.md:878-907. The MJCF gripperframe starts at [0.2200, 0.0,
    // 0.0300] facing down, or at [0.2002, -0.0018, 0.1496] facing
    // [0.4482, -0.0381, -0.8931]. A point 8 cm inward and 8 cm lower fits
    // at [1.05930, 0.41158, -0.52717, 1.65806, 2.57869] from the grasp,
    // or [1.05694, 0.41634, -0.53455, 1.65806, 2.63255] from the lift.
    // The two MJCF sites miss that grid point by 4.52 and 4.94 mm.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    let names = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ];
    for (joints, aim) in [
        ([0.0652, -0.0596, 0.4099, 1.2205, 1.5844], None),
        (
            [0.08479, -0.733, 0.20118, 1.63603, 1.66019],
            Some(json!({"x":0,"y":0,"z":-1})),
        ),
    ] {
        let start = obs(&names, &joints);
        let at = |position: Value| {
            let mut args = json!({"position":position,"speed":0.08});
            if let Some(a) = &aim {
                args["approach"] = a.clone();
            }
            serde_json::from_value(args).unwrap()
        };
        let target = json!({"x":0.205,"y":-0.255,"z":0.15});
        let Err(kinematics::inverse::PlanError::Unreachable(report)) =
            body.solve_tip("arm", &at(target.clone()), &start)
        else {
            panic!("high carry must be refused");
        };
        let retry = body
            .nearest_reachable_position("arm", at(target), &start, || false)
            .unwrap_or_else(|| panic!("no suggestion for {report}"));
        let [x, y, z] = ["x", "y", "z"].map(|k| retry[k].as_f64().unwrap());
        let distance = (x - 0.205).hypot(y + 0.255).hypot(z - 0.15);
        assert!(
            distance > 0. && distance <= 0.08_f64.hypot(0.08) + 1e-12,
            "{retry}"
        );
        let solve = || {
            body.solve_tip("arm", &at(retry.clone()), &start)
                .ok()
                .unwrap()
        };
        let (targets, pose) = solve();
        body.judge(&targets).unwrap();
        assert!(pose["position_error_m"].as_f64().unwrap() <= 0.005);
        assert!(pose["roll_change_deg"].as_f64().unwrap() <= 10.);
        if aim.is_some() {
            assert!(pose["approach_error_deg"].as_f64().unwrap() <= 5.);
        } else {
            assert!(pose["approach_error_deg"].is_null());
            assert!(pose["approach_change_deg"].as_f64().unwrap() <= 5.);
        }
        assert_eq!(
            serde_json::to_vec(&(targets, pose)).unwrap(),
            serde_json::to_vec(&solve()).unwrap()
        );
    }
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn registered_camera_points_match_mujoco_cap_rays() {
    // docs/rcp.md, Locating a point. MuJoCo 4.0.1 mj_ray against kitchen.xml:
    // both pixel-centre rays hit jar_cap at world z=0.082. The PNG rounds
    // the optical depth to mm. The wrist pose differs from home only in lift.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    let wrist = obs(
        &[
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
        ],
        &[0., -0.15, 0., 1.6, 1.5844],
    );
    for (name, x, y, depth, observation, world) in [
        (
            "front",
            393,
            232,
            0.950,
            None,
            [0.218850657, -0.001871991, 0.082124515],
        ),
        (
            "wrist",
            321,
            243,
            0.073,
            Some(&wrist),
            [0.219961574, -0.001969480, 0.082056484],
        ),
    ] {
        let (i, m) = body.camera_calibration(name).unwrap();
        let (root, measured) = body
            .camera_point(m, i.deproject(x, y, depth), observation)
            .unwrap();
        assert_eq!(root, "base_link");
        for (a, b) in measured.into_iter().zip(world) {
            assert!((a - b).abs() < 1e-5, "{name}: {measured:?} vs {world:?}");
        }
    }
}

#[test]
fn a_fixed_camera_chain_needs_no_observation_and_applies_both_rotations() {
    // docs/rcp.md, Locating a point. Optical +z is rotated to link +y and
    // then to root -x. A fixed URDF joint has no motion axis.
    let card = CARD.replace("front, kind: camera","front, kind: camera, mount: {link: bracket, position: [0,1,0], orientation: [0.7071067811865476,-0.7071067811865476,0,0]}");
    let xml = URDF.replace("</robot>",r#"<link name="bracket"/><joint name="mount" type="fixed"><parent link="base"/><child link="bracket"/><axis xyz="0 0 0"/><origin xyz="3 0 1" rpy="0 0 1.5707963267948966"/></joint></robot>"#);
    let body = load(&card, xml.as_bytes()).unwrap();
    let mount = body.card.sensors[0].mount.as_ref().unwrap();
    assert!(!body.mount_moves(mount));
    let (root, p) = body.camera_point(mount, [0., 0., 2.], None).unwrap();
    assert_eq!(root, "base");
    for (a, b) in p.into_iter().zip([0., 0., 1.]) {
        assert!((a - b).abs() < 1e-12);
    }
}

#[test]
#[ignore = "requires the pinned SO-101 files from tools/fetch_assets.py"]
fn so101_straight_lift_tracks_each_height_within_one_millimetre() {
    // docs/rcp.md:878-890,909-915. The MuJoCo gripperframe starts at
    // [0.219994898, 0.000003943, 0.03000021], directed down. A 39 mm lift
    // has ten equal 3.9 mm intervals and no transverse travel.
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let body = crate::manifest::RcpManifest::load_full_for(&path.join("rcp.yaml"), crate::Rcp::V2)
        .unwrap()
        .body
        .unwrap();
    let names = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ];
    let goal = serde_json::from_value(
        json!({"position":{"x":0.219994898,"y":0.000003943,"z":0.06900021},"speed":0.065}),
    )
    .unwrap();
    let run = || {
        let mut reading = obs(&names, &[0.0652, -0.0596, 0.4099, 1.2205, 1.5844]);
        let (path, report) = body
            .straight_tip("arm", &goal, &reading, || false)
            .ok()
            .unwrap();
        assert_eq!(path.len(), 10);
        let mut frames = Vec::new();
        for (i, step) in path.iter().enumerate() {
            let q = step.targets_from(&reading).ok().unwrap();
            body.judge(&q).unwrap();
            reading = obs(&names, &names.map(|n| q[n].position));
            let p = body.observed_tips(&reading).unwrap();
            let [x, y, z] = ["x", "y", "z"].map(|k| p["arm"]["position"][k].as_f64().unwrap());
            assert!(
                (x - 0.219994898)
                    .hypot(y - 0.000003943)
                    .hypot(z - 0.03000021 - 0.0039 * (i + 1) as f64)
                    < 0.001
            );
            assert!(p["arm"]["approach"]["z"].as_f64().unwrap() < -0.9999);
            frames.push(q);
        }
        serde_json::to_vec(&(frames, report)).unwrap()
    };
    assert_eq!(run(), run());
}

pub(crate) const FINGERS: [&str; 2] = ["panda_finger_joint1", "panda_finger_joint2"];

pub(crate) fn panda(mirrored: bool) -> (String, String) {
    let arm: Vec<_> = (1..=7).map(|i| format!("panda_joint{i}")).collect();
    let second_open = if mirrored { -0.04 } else { 0.04 };
    let card = CARD.replace("elbow, shoulder", &arm.join(", "))
        .replace("[gripper]", &format!("[{}, {}]", FINGERS[1], FINGERS[0]))
        + &format!("tips: {{arm: {{link: panda_hand, point: [0, 0, 0.0584], approach: [0, 0, 1]}}}}\n\
            grippers:\n  gripper:\n    joints:\n      - {{joint: {}, open: {second_open}, closed: 0.0}}\n      - {{joint: {}, open: 0.04, closed: 0.0}}\n", FINGERS[1], FINGERS[0]);
    // Joint origins, axes and hard limits from bullet3's franka_panda/panda.urdf.
    #[rustfmt::skip]
    let rows = [
        ("0 0 0.333", 0, ["-2.9671", "2.9671", "2.175", "87"]),
        ("0 0 0", -1, ["-1.8326", "1.8326", "2.175", "87"]),
        ("0 -0.316 0", 1, ["-2.9671", "2.9671", "2.175", "87"]),
        ("0.0825 0 0", 1, ["-3.1416", "0", "2.175", "87"]),
        ("-0.0825 0.384 0", -1, ["-2.9671", "2.9671", "2.61", "12"]),
        ("0 0 0", 1, ["-0.0873", "3.8223", "2.61", "12"]),
        ("0.088 0 0", 1, ["-2.9671", "2.9671", "2.61", "12"]),
    ];
    let mut urdf = String::from("<robot name='panda'><link name='panda_link0'/>");
    for (i, (xyz, quarter, [lo, hi, speed, effort])) in rows.into_iter().enumerate() {
        let next = i + 1;
        let r = f64::from(quarter) * std::f64::consts::FRAC_PI_2;
        urdf.push_str(&format!("<link name='panda_link{next}'/><joint name='panda_joint{next}' type='revolute'>\
            <parent link='panda_link{i}'/><child link='panda_link{next}'/><origin xyz='{xyz}' rpy='{r} 0 0'/>\
            <axis xyz='0 0 1'/><limit lower='{lo}' upper='{hi}' velocity='{speed}' effort='{effort}'/></joint>"));
    }
    urdf.push_str("<link name='panda_link8'/><joint name='panda_joint8' type='fixed'>\
        <parent link='panda_link7'/><child link='panda_link8'/><origin xyz='0 0 0.107'/></joint>\
        <link name='panda_hand'/><joint name='panda_hand_joint' type='fixed'>\
        <parent link='panda_link8'/><child link='panda_hand'/><origin rpy='0 0 -0.785398163397'/></joint>");
    for (i, name) in FINGERS.into_iter().enumerate() {
        #[rustfmt::skip]
        let (lo, hi, axis, mimic) = match (i, mirrored) {
            (0, _) => (0.0, 0.04, 1, ""),
            (_, false) => (0.0, 0.04, -1, "<mimic joint='panda_finger_joint1'/>"),
            (_, true) => (-0.04, 0.0, 1, "<mimic joint='panda_finger_joint1' multiplier='-1'/>"),
        };
        urdf.push_str(&format!("<link name='finger{i}'/><joint name='{name}' type='prismatic'>\
            <parent link='panda_hand'/><child link='finger{i}'/><origin xyz='0 0 0.0584'/><axis xyz='0 {axis} 0'/>\
            <limit lower='{lo}' upper='{hi}' velocity='0.2' effort='20'/>{mimic}</joint>"));
    }
    (card, urdf + "</robot>")
}

#[test]
fn coupled_gripper_refuses_invalid_membership_fields_setpoints_and_units() {
    let (card, urdf) = panda(false);
    let reject = |card: &str, urdf: &str, why: &str| {
        let err = load(card, urdf.as_bytes()).unwrap_err().to_string();
        assert!(err.contains(why), "{err}");
    };
    let empty = card.split_once("    joints:").unwrap().0.to_owned() + "    joints: []\n";
    reject(&empty, &urdf, "nonempty");
    #[rustfmt::skip]
    let cases = [
        ("    joints:", "    joint: panda_finger_joint1\n    joints:", "untagged enum Gripper"),
        ("    joints:", "    unexpected: true\n    joints:", "untagged enum Gripper"),
        ("open: 0.04, closed: 0.0", "open: 0.04, extra: 0, closed: 0.0", "untagged enum Gripper"),
        ("- {joint: panda_finger_joint2, open: 0.04, closed: 0.0}", "- [panda_finger_joint2, 0.04, 0.0]", "joints entries must be maps"),
        ("- {joint: panda_finger_joint2", "- {joint: panda_finger_joint1", "nonempty and unique"),
        ("[panda_finger_joint2, panda_finger_joint1]", "[panda_finger_joint1, panda_finger_joint2]", "match"),
        ("[panda_finger_joint2, panda_finger_joint1]", "[panda_finger_joint2]", "match"),
        ("open: 0.04", "open: .inf", "open"),
        ("closed: 0.0", "closed: -0.001", "closed"),
    ];
    for (from, to, why) in cases {
        reject(&card.replace(from, to), &urdf, why);
    }
    let leader = "name='panda_finger_joint1' type='prismatic'";
    for (kind, reason) in [("fixed", "actuated"), ("revolute", "speed unit")] {
        let xml = urdf
            .replace(leader, &format!("name='panda_finger_joint1' type='{kind}'"))
            .replace("<mimic joint='panda_finger_joint1'/>", "");
        reject(&card, &xml, reason);
    }
    // A one-element joints list serializes in the flat single-joint shape.
    let single_card = format!("{CARD}grippers:\n  gripper:\n    joints:\n      - {{joint: gripper, open: 0.04, closed: 0.001}}\n");
    let single_body = load(&single_card, URDF.as_bytes()).unwrap();
    assert_eq!(
        single_body.body_json()["grippers"],
        json!([{"group": "gripper", "joint": "gripper", "open": 0.04, "closed": 0.001}])
    );
}

#[test]
fn mimic_requires_a_direct_actuated_leader_and_matching_endpoints() {
    let (card, urdf) = panda(false);
    let valid = "<mimic joint='panda_finger_joint1'/>";
    #[rustfmt::skip]
    let cases = [
        "<mimic/>", "<mimic joint=' '/>", "<mimic joint='panda_finger_joint2'/>",
        "<mimic joint='missing'/>", "<mimic joint='panda_joint8'/>",
        "<mimic joint='panda_joint1'/>", "<mimic joint='panda_finger_joint1' multiplier='inf'/>",
        "<mimic joint='panda_finger_joint1' multiplier='0'/>",
        "<mimic joint='panda_finger_joint1' multiplier='abc'/>",
        "<mimic joint='panda_finger_joint1' offset='NaN'/>",
        "<mimic joint='panda_finger_joint1' offset=''/>",
        "<mimic joint='panda_finger_joint1' multiplier='0.5'/>",
        "<mimic joint='panda_finger_joint1' offset='0.001'/>",
    ];
    let leader = "<child link='finger0'/>";
    let chain = urdf.replace(leader, &format!("{leader}<mimic joint='panda_joint1'/>"));
    let cycle = urdf.replace(
        leader,
        &format!("{leader}<mimic joint='panda_finger_joint2'/>"),
    );
    let fixed_mimic = urdf.replace(
        "<child link='panda_link8'/>",
        "<child link='panda_link8'/><mimic joint='panda_joint7'/>",
    );
    let duplicate = urdf.replace(valid, &valid.repeat(2));
    let invalid = cases.into_iter().map(|tag| urdf.replace(valid, tag));
    for xml in invalid.chain([chain, cycle, fixed_mimic, duplicate]) {
        let err = load(&card, xml.as_bytes()).unwrap_err().to_string();
        assert!(err.contains("mimic joints"), "{err}");
    }
    let (card, urdf) = panda(true);
    let card = card
        .replace("open: -0.04", "open: -0.039")
        .replace("open: 0.04, closed: 0.0", "open: 0.04, closed: 0.001");
    let xml = urdf.replace("multiplier='-1'", "multiplier='-1' offset='0.001'");
    assert!(load(&card, xml.as_bytes()).is_ok());
}

#[test]
fn judge_enforces_mimic_coupling_on_individual_joint_targets() {
    let make =
        |rows: &[(&str, f64, f64)]| -> cerulion_rcp::IndexMap<String, cerulion_rcp::JointTarget> {
            rows.iter()
                .map(|&(name, position, speed)| {
                    (
                        name.to_owned(),
                        cerulion_rcp::JointTarget { position, speed },
                    )
                })
                .collect()
        };
    for mirrored in [false, true] {
        let (card, urdf) = panda(mirrored);
        let mut body = load(&card, urdf.as_bytes()).unwrap();
        body.confirm_for_test();
        let sign = if mirrored { -1.0 } else { 1.0 };
        // Arm-only moves do not mention either coupled joint.
        assert!(body.judge(&make(&[("panda_joint1", 0.1, 0.5)])).is_ok());
        // Consistent leader + follower targets pass.
        assert!(body
            .judge(&make(&[
                (FINGERS[0], 0.02, 0.1),
                (FINGERS[1], sign * 0.02, 0.1),
            ]))
            .is_ok());
        // Leader-only, follower-only, mismatched positions, and mismatched speeds are refused.
        for bad in [
            make(&[(FINGERS[0], 0.02, 0.1)]),
            make(&[(FINGERS[1], sign * 0.02, 0.1)]),
            make(&[(FINGERS[0], 0.02, 0.1), (FINGERS[1], sign * 0.01, 0.1)]),
            make(&[(FINGERS[0], 0.02, 0.1), (FINGERS[1], 0.0, 0.1)]),
            make(&[(FINGERS[0], 0.02, 0.01), (FINGERS[1], sign * 0.02, 0.02)]),
            make(&[(FINGERS[0], 0.02, 0.02), (FINGERS[1], sign * 0.02, 0.01)]),
        ] {
            assert_eq!(body.judge(&bad).unwrap_err().0, "invalid_args", "{bad:?}");
        }
        // Out-of-limits still takes priority over mimic coupling.
        assert_eq!(
            body.judge(&make(&[(FINGERS[0], 0.05, 0.1)])).unwrap_err().0,
            "out_of_limits"
        );
    }
    // Nonzero offset with negative multiplier: follower = -leader + 0.001.
    let (card, urdf) = panda(true);
    let card = card
        .replace("open: -0.04", "open: -0.039")
        .replace("open: 0.04, closed: 0.0", "open: 0.04, closed: 0.001");
    let xml = urdf.replace("multiplier='-1'", "multiplier='-1' offset='0.001'");
    let mut body = load(&card, xml.as_bytes()).unwrap();
    body.confirm_for_test();
    assert!(body
        .judge(&make(&[(FINGERS[0], 0.02, 0.1), (FINGERS[1], -0.019, 0.1)]))
        .is_ok());
    assert_eq!(
        body.judge(&make(&[(FINGERS[0], 0.02, 0.1), (FINGERS[1], -0.02, 0.1)]))
            .unwrap_err()
            .0,
        "invalid_args"
    );
}

#[test]
fn panda_fk_and_straight_tip_plan_match_a_quarter_turn_pose() {
    use std::f64::consts::FRAC_PI_2;
    let (card, urdf) = panda(false);
    let mut body = load(&card, urdf.as_bytes()).unwrap();
    body.confirm_for_test();
    let names: [String; 7] = std::array::from_fn(|i| format!("panda_joint{}", i + 1));
    let names = names.each_ref().map(String::as_str);
    let start = obs(&names, &[0., 0., 0., -FRAC_PI_2, 0., FRAC_PI_2, 0.]);
    let xyz =
        |pose: &Value, field| ["x", "y", "z"].map(|k| pose["arm"][field][k].as_f64().unwrap());
    let measured = body.observed_tips(&start).unwrap();
    // The quarter turns put joint 7 at [0.0825 + 0.384 + 0.088, 0,
    // 0.333 + 0.316 + 0.0825]; the flange and hand extend along -Z.
    let [x, y, z] = xyz(&measured, "position");
    assert!((x - 0.5545).hypot(y).hypot(z - 0.5661) < 1e-10);
    let [x, y, z] = xyz(&measured, "approach");
    assert!(x.hypot(y).hypot(z + 1.0) < 1e-10);
    let goal = |x| {
        serde_json::from_value(json!({"position":{"x":x,"y":0,"z":0.5941},"speed":0.05})).unwrap()
    };
    let target = goal(0.5545);
    let plan = || {
        body.straight_tip("arm", &target, &start, || false)
            .ok()
            .unwrap()
    };
    let (path, report) = plan();
    let (again, same_report) = plan();
    assert!(path.len() >= 7);
    assert_eq!(report, same_report);
    assert_eq!(path.len(), again.len());
    let mut reading = start.clone();
    for (i, (step, repeated)) in path.iter().zip(&again).enumerate() {
        let targets = step.targets_from(&reading).ok().unwrap();
        let other = repeated.targets_from(&reading).ok().unwrap();
        let bytes = |t| serde_json::to_vec(t).unwrap();
        assert_eq!(bytes(&targets), bytes(&other));
        reading = obs(&names, &names.map(|n| targets[n].position));
        let pose = body.observed_tips(&reading).unwrap();
        let [x, y, z] = xyz(&pose, "position");
        let goal_z = 0.5661 + 0.028 * (i + 1) as f64 / path.len() as f64;
        assert!((x - 0.5545).hypot(y).hypot(z - goal_z) < 0.005);
        assert!(xyz(&pose, "approach")[2] <= -5_f64.to_radians().cos());
    }
    let outside = body.straight_tip("arm", &goal(2.0), &start, || false);
    assert!(matches!(
        outside,
        Err(kinematics::inverse::PlanError::Unreachable(_))
    ));
}
