// SPDX-License-Identifier: AGPL-3.0-only

use serde_json::json;

use super::*;

const CARD: &str = include_str!("../../tests/fixtures/body-arm-card.yaml");
const ARM: &str = include_str!("../../tests/fixtures/body-arm.urdf");
const CONTINUOUS: &str = include_str!("../../tests/fixtures/body-continuous.urdf");
const EXPECTED: &str = include_str!("../../tests/fixtures/body-arm-expected.json");
const CARD_PATH: &str = "body/robot-card.yaml";
const URDF_PATH: &str = "body/robot.urdf";

fn files(card: &str, xml: &str) -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("temporary directory");
    std::fs::create_dir(dir.path().join("body")).expect("body directory");
    std::fs::write(dir.path().join(CARD_PATH), card).expect("card");
    std::fs::write(dir.path().join(URDF_PATH), xml).expect("URDF");
    dir
}

fn load(card: &str, xml: &str) -> Result<BodyView, RcpdError> {
    let dir = files(card, xml);
    BodyView::load(dir.path(), CARD_PATH, URDF_PATH)
}

// docs/rcp.md:627-630, 649-658.
#[test]
fn the_body_json_uses_urdf_order_and_only_non_fixed_joints() {
    let body = load(CARD, ARM).expect("Body");
    assert_eq!(
        body.body_json(),
        serde_json::from_str::<Value>(EXPECTED).expect("oracle")
    );
    assert!(body
        .joints
        .iter()
        .all(|joint| { matches!(joint.declared.limits, urdf::Limits::Complete(_)) }));
}

// docs/rcp.md:632-636, 653-654.
#[test]
fn a_continuous_joint_has_unbounded_angle_and_still_needs_speed_and_effort() {
    let card = CARD.replace(
        "arm: [elbow, shoulder]\n  gripper: [gripper]",
        "arm: [spin]",
    );
    let body = load(&card, CONTINUOUS).expect("Body");
    assert_eq!(
        body.body_json()["joints"],
        json!([{
            "name": "spin", "group": "arm", "kind": "continuous",
            "position": {"unbounded": true, "unit": "rad"},
            "speed": {"max": 6.0, "unit": "rad/s"},
            "effort": {"max": 2.0, "unit": "N*m"}
        }])
    );
    assert_eq!(
        body.body_json()["limits"],
        json!({"complete": true, "missing": []})
    );
    let xml = CONTINUOUS.replace("<limit velocity=\"6\" effort=\"2\"/>", "");
    let body = load(&card, &xml).expect("Body with missing limits");
    assert_eq!(
        body.body_json()["limits"],
        json!({
            "complete": false, "missing": [{"joint": "spin", "fields": ["velocity", "effort"]}]
        })
    );
}

// docs/rcp.md:632-636, 653-654.
#[test]
fn each_missing_limit_field_is_distinct_from_a_complete_limit_set() {
    for (attribute, fragment, pointer) in [
        ("lower", " lower=\"-1.25\"", "/position/lower"),
        ("upper", " upper=\"1.5\"", "/position/upper"),
        ("velocity", " velocity=\"2\"", "/speed/max"),
        ("effort", " effort=\"3\"", "/effort/max"),
    ] {
        let body = load(CARD, &ARM.replace(fragment, "")).expect("Body");
        assert!(
            matches!(body.joints[0].declared.limits, urdf::Limits::Missing(_)),
            "{attribute}"
        );
        let document = body.body_json();
        assert_eq!(
            document["limits"],
            json!({
                "complete": false, "missing": [{"joint": "shoulder", "fields": [attribute]}]
            })
        );
        assert_eq!(document["joints"][0].pointer(pointer), Some(&Value::Null));
    }
    let xml = ARM.replace(
        "<limit lower=\"0.001\" upper=\"0.04\" velocity=\"0.05\" effort=\"8\"/>",
        "",
    );
    let body = load(CARD, &xml).expect("Body");
    assert_eq!(
        body.body_json()["limits"],
        json!({
            "complete": false,
            "missing": [{"joint": "gripper", "fields": ["lower", "upper", "velocity", "effort"]}]
        })
    );
}

// docs/rcp.md:634-636, 653-654.
#[test]
fn zero_velocity_and_negative_effort_are_missing_limits() {
    let xml = ARM.replace(
        "velocity=\"2\" effort=\"3\"",
        "velocity=\"0\" effort=\"-3\"",
    );
    let body = load(CARD, &xml).expect("Body");
    assert_eq!(
        body.body_json()["limits"],
        json!({
            "complete": false,
            "missing": [{"joint": "shoulder", "fields": ["velocity", "effort"]}]
        })
    );
}

// docs/rcp.md:637-638.
#[test]
fn non_finite_limit_errors_name_the_joint_and_attribute() {
    for (from, to, field) in [
        ("lower=\"-1.25\"", "lower=\"NaN\"", "lower"),
        ("upper=\"1.5\"", "upper=\"1e400\"", "upper"),
        ("velocity=\"2\"", "velocity=\"inf\"", "velocity"),
        ("effort=\"3\"", "effort=\"-inf\"", "effort"),
    ] {
        let err = load(CARD, &ARM.replace(from, to)).expect_err(to);
        let RcpdError::NonFiniteJointLimit {
            path,
            joint,
            attribute,
        } = err
        else {
            panic!("{err}");
        };
        assert!(path.ends_with(URDF_PATH));
        assert_eq!(joint, "shoulder");
        assert_eq!(attribute, field);
    }
}

// docs/rcp.md:625-638.
#[test]
fn malformed_urdf_and_ambiguous_joint_declarations_are_refused() {
    for (xml, message) in [
        (
            "<robot>".to_owned(),
            "root node was opened but never closed",
        ),
        ("<model/>".to_owned(), "expected a robot root element"),
        (
            ARM.replace("name=\"elbow\"", "name=\"shoulder\""),
            "duplicate name",
        ),
        (
            ARM.replace("name=\"elbow\"", "name=\"\""),
            "joint has no name",
        ),
        (ARM.replace("type=\"prismatic\"", ""), "missing joint type"),
        (
            ARM.replace("type=\"prismatic\"", "type=\"planar\""),
            "unsupported joint type",
        ),
        (
            ARM.replace(
                "<limit lower=\"0\"",
                "<mimic joint=\"shoulder\"/><limit lower=\"0\"",
            ),
            "mimic joints",
        ),
        (
            ARM.replace("<limit lower=\"0\"", "<limit/><limit lower=\"0\""),
            "more than one limit",
        ),
        (
            ARM.replace("lower=\"0\"", "lower=\"3\""),
            "lower limit exceeds upper limit",
        ),
        (
            ARM.replace("lower=\"0\"", "lower=\"fast\""),
            "limit lower is not a number",
        ),
        (
            format!(
                "<robot>{}{}</robot>",
                "<x marker='/>'>".repeat(128),
                "</x>".repeat(128)
            ),
            "XML nesting exceeds 128 elements",
        ),
        (
            format!("<robot>{}</robot>", "<link name='part'/>".repeat(1024)),
            "nodes limit",
        ),
    ] {
        let err = load(CARD, &xml).expect_err(message);
        assert!(
            matches!(&err, RcpdError::BodySourceInvalid { path, reason }
            if path.ends_with(URDF_PATH) && reason.contains(message)),
            "{err}"
        );
    }
    let err = urdf::parse(Path::new(URDF_PATH), b"<robot>\xff</robot>")
        .err()
        .expect("non UTF-8");
    assert!(err.to_string().contains("utf-8"), "{err}");
}

// docs/rcp.md:626.
#[test]
fn dtds_and_custom_entities_are_refused_but_xml_escapes_work() {
    for xml in [
        "<!DOCTYPE robot><robot/>",
        "<!DOCTYPE robot SYSTEM 'file:///unused'><robot/>",
        "<!DOCTYPE robot [<!ENTITY v '10'>]><robot>&v;</robot>",
        "<robot>&custom;</robot>",
    ] {
        let err = load(CARD, xml).expect_err(xml);
        assert!(
            matches!(&err, RcpdError::BodySourceInvalid { path, .. }
            if path.ends_with(URDF_PATH)),
            "{err}"
        );
    }
    let body = load(CARD, &ARM.replace("effort=\"3\"", "effort=\"&#51;\"")).expect("XML escape");
    assert_eq!(body.body_json()["joints"][0]["effort"]["max"], json!(3.0));
    let markup = "<x>".repeat(129);
    let xml = ARM.replace(
        "<robot name=\"arm\">",
        &format!("<robot name=\"arm\"><!--{markup}--><![CDATA[{markup}]]><?skip {markup}?>"),
    );
    load(CARD, &xml).expect("markup in comments, CDATA and processing instructions is not a tag");
}

// docs/rcp.md:624.
#[test]
fn the_size_cap_applies_to_either_source_and_the_boundary_is_inclusive() {
    const CAP: usize = 1024 * 1024;
    let exact = format!("{ARM}{}", " ".repeat(CAP - ARM.len()));
    load(CARD, &exact).expect("URDF at the cap");
    for (card, xml, expected_path) in [
        (CARD, format!("{exact} ").as_str(), URDF_PATH),
        (" ".repeat(CAP + 1).as_str(), ARM, CARD_PATH),
    ] {
        let err = load(card, xml).expect_err("one byte past the cap");
        assert!(
            matches!(&err, RcpdError::BodySourceInvalid { path, reason }
            if path.ends_with(expected_path) && reason.contains("1 MiB")),
            "{err}"
        );
    }
}

// docs/rcp.md:624.
#[test]
fn a_body_source_must_be_a_readable_regular_file() {
    let dir = files(CARD, ARM);
    let err = BodyView::load(dir.path(), CARD_PATH, "absent.urdf").expect_err("missing URDF");
    assert!(matches!(err, RcpdError::BodySourceRead { path, source }
        if path.ends_with("absent.urdf") && source.kind() == std::io::ErrorKind::NotFound));
    let err = BodyView::load(dir.path(), CARD_PATH, "body").expect_err("directory");
    assert!(matches!(err, RcpdError::BodySourceInvalid { path, reason }
        if path.ends_with("body") && reason.contains("regular file")));
}

// docs/rcp.md:603, 618-620.
#[test]
fn unknown_keys_duplicate_keys_and_wrong_card_schema_are_refused() {
    for (card, reason) in [
        (format!("{CARD}motion: {{}}\n"), "unknown field"),
        (
            CARD.replace("model: Arm", "model: Arm\n  tag: x"),
            "unknown field",
        ),
        (
            CARD.replace("kind: camera", "kind: camera, path: here"),
            "unknown field",
        ),
        (CARD.replace("rcp.card/1", "rcp.card/2"), "rcp.card/2"),
        (
            CARD.replace("arm: [elbow, shoulder]", "arm: [elbow]\n  arm: [shoulder]"),
            "duplicate",
        ),
        (CARD.replace("  firmware: unknown\n", ""), "missing field"),
    ] {
        let err = load(&card, ARM).expect_err(reason);
        assert!(
            matches!(&err, RcpdError::BodySourceInvalid { path, reason: seen }
            if path.ends_with(CARD_PATH) && seen.contains(reason)),
            "{err}"
        );
    }
}

// docs/rcp.md:640-643, 653, 657.
#[test]
fn differences_report_missing_renamed_fixed_and_multiply_grouped_joints() {
    for (card, differences) in [
        (
            CARD.replace("arm: [elbow, shoulder]", "arm: [elbow, shoulder, extra]"),
            json!([
                {"kind": "card_joint_not_in_urdf", "joint": "extra", "group": "arm"}
            ]),
        ),
        (
            CARD.replace("arm: [elbow, shoulder]", "arm: [elbow]"),
            json!([
                {"kind": "urdf_joint_not_in_card", "joint": "shoulder"}
            ]),
        ),
        (
            CARD.replace("gripper: [gripper]", "gripper: [gripper, shoulder]"),
            json!([
                {"kind": "multiple_group_memberships", "joint": "shoulder", "groups": ["arm", "gripper"]}
            ]),
        ),
        (
            CARD.replace("arm: [elbow, shoulder]", "arm: [elbow, shoulder, shoulder]"),
            json!([
                {"kind": "multiple_group_memberships", "joint": "shoulder", "groups": ["arm", "arm"]}
            ]),
        ),
        (
            CARD.replace("arm: [elbow, shoulder]", "arm: [elbow, shoulder, tip]"),
            json!([
                {"kind": "fixed_joint_in_card", "joint": "tip", "group": "arm"}
            ]),
        ),
        (
            CARD.replace("shoulder", "Shoulder"),
            json!([
                {"kind": "card_joint_not_in_urdf", "joint": "Shoulder", "group": "arm"},
                {"kind": "urdf_joint_not_in_card", "joint": "shoulder"}
            ]),
        ),
    ] {
        let document = load(&card, ARM)
            .expect("a mismatch stays readable")
            .body_json();
        assert_eq!(document["differences"], differences);
        assert_eq!(document["limits"]["complete"], true);
        let lost_group = differences
            .as_array()
            .expect("array")
            .iter()
            .any(|difference| {
                matches!(
                    difference["kind"].as_str(),
                    Some("urdf_joint_not_in_card" | "multiple_group_memberships")
                )
            });
        assert_eq!(
            document["joints"][0]["group"],
            if lost_group {
                Value::Null
            } else {
                json!("arm")
            }
        );
    }
}

// docs/rcp.md:652, 656.
#[test]
fn the_fingerprint_is_stable_and_covers_each_source_path_and_byte() {
    let first = load(CARD, ARM).expect("first Body");
    let second = load(CARD, ARM).expect("second Body");
    assert_eq!(
        first.body_json().to_string(),
        second.body_json().to_string()
    );
    let card_reformatted = format!("{} ", CARD.trim_end_matches('\n'));
    let urdf_reformatted = format!("{} ", ARM.trim_end_matches('\n'));
    assert_eq!(CARD.len(), card_reformatted.len());
    assert_eq!(ARM.len(), urdf_reformatted.len());
    for changed in [
        load(&card_reformatted, ARM).expect("card reformatted"),
        load(CARD, &urdf_reformatted).expect("URDF reformatted"),
    ] {
        assert_eq!(changed.card, first.card);
        assert_eq!(changed.joints, first.joints);
        assert_ne!(
            changed.confirmation.fingerprint,
            first.confirmation.fingerprint
        );
    }
    let dir = files(CARD, ARM);
    for (card, urdf) in [
        ("./body/robot-card.yaml", URDF_PATH),
        (CARD_PATH, "./body/robot.urdf"),
    ] {
        let renamed = BodyView::load(dir.path(), card, urdf).expect("new path");
        assert_ne!(
            renamed.confirmation.fingerprint,
            first.confirmation.fingerprint
        );
    }
}
