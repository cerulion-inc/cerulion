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
