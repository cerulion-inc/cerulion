// SPDX-License-Identifier: AGPL-3.0-only

use super::*;

const CARD: &str = include_str!("../../tests/fixtures/body-arm-card.yaml");
const URDF: &str = include_str!("../../tests/fixtures/body-arm.urdf");

fn load(card: &str, urdf: &[u8]) -> Result<BodyView, RcpdError> {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("card.yaml"), card).unwrap();
    std::fs::write(dir.path().join("robot.urdf"), urdf).unwrap();
    BodyView::load(dir.path(), "card.yaml", "robot.urdf")
}

#[test]
fn missing_limits_and_unbounded_angle_are_reported_separately() {
    // docs/rcp.md:651-655, 672-673.
    let xml = URDF.replace("shoulder\" type=\"revolute", "shoulder\" type=\"continuous");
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
    let wide = format!("<robot>{}</robot>", "<link/>".repeat(1024));
    let deep = format!(
        "<robot>{}{}</robot>",
        "<x marker='/>'>".repeat(128),
        "</x>".repeat(128)
    );
    let bad_xml: &[(&[u8], &str)] = &[
        (b"<robot>", "root node was opened but never closed"),
        (b"<model/>", "expected a robot root element"),
        (b"<!DOCTYPE robot><robot/>", "DTD"),
        (b"<robot>&custom;</robot>", "unknown entity"),
        (b"<robot>\xff</robot>", "utf-8"),
        (wide.as_bytes(), "nodes limit"),
        (deep.as_bytes(), "XML nesting"),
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
