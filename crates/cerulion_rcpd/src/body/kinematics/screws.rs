// SPDX-License-Identifier: AGPL-3.0-only
//! Moving joint axes in the URDF root frame.

use super::{add, attr, chain_to_root, tag, unit, Node, V, X, Y, Z};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct DeclaredScrew {
    pub(crate) name: String,
    pub(crate) kind: &'static str,
    pub(crate) parent_joint: Option<String>,
    /// Unit joint axis in the URDF root frame at the evaluated configuration.
    pub(crate) axis_root: [f64; 3],
    /// Joint origin on the axis line in the URDF root frame.
    pub(crate) point_root: [f64; 3],
}

#[derive(Clone, Copy)]
struct Transform {
    axes: [V; 3],
    origin: V,
}

impl Transform {
    const IDENTITY: Self = Self {
        axes: [X, Y, Z],
        origin: [0.; 3],
    };

    fn vector(self, v: V) -> V {
        std::array::from_fn(|i| (0..3).map(|j| v[j] * self.axes[j][i]).sum())
    }

    fn point(self, p: V) -> V {
        add(self.origin, self.vector(p))
    }
}

/// Extract the screw of every moving joint at zero positions. Return an empty
/// map when the declarations cannot form one URDF tree.
pub(crate) fn extract_all_joint_screws(root: Node<'_, '_>) -> BTreeMap<String, DeclaredScrew> {
    extract_tree(root).unwrap_or_default()
}

fn extract_tree(root: Node<'_, '_>) -> Option<BTreeMap<String, DeclaredScrew>> {
    let mut links = BTreeSet::new();
    for link in root.children().filter(|&n| tag(n, "link")) {
        let name = link.attribute("name").filter(|n| !n.trim().is_empty())?;
        if !links.insert(name) {
            return None;
        }
    }
    let mut children = BTreeMap::<_, Vec<_>>::new();
    let mut parents = BTreeMap::new();
    let mut names = BTreeSet::new();
    for joint in root.children().filter(|&n| tag(n, "joint")) {
        let name = joint.attribute("name").filter(|n| !n.trim().is_empty())?;
        let parent = attr(joint, "parent", "link")?;
        let child = attr(joint, "child", "link")?;
        if !names.insert(name)
            || !links.contains(parent)
            || !links.contains(child)
            || parents.insert(child, joint).is_some()
        {
            return None;
        }
        children.entry(parent).or_default().push(child);
    }
    let mut roots = links
        .iter()
        .copied()
        .filter(|link| !parents.contains_key(link));
    let base = roots.next().filter(|_| roots.next().is_none())?;
    let mut stack = vec![(base, Transform::IDENTITY, None::<&str>)];
    let mut visited = 0;
    let mut screws = BTreeMap::new();
    while let Some((link, transform, ancestor)) = stack.pop() {
        visited += 1;
        for &child in children.get(link).into_iter().flatten() {
            let joint = parents.get(child)?;
            // Use the same segment parser as tip chains, stopping after this edge.
            let segment = chain_to_root(child, &str::to_owned, Some(link), &links, &parents)
                .ok()?
                .pop()?;
            let next = Transform {
                axes: segment.rotation.map(|v| transform.vector(v)),
                origin: transform.point(segment.origin),
            };
            if !next.origin.into_iter().all(f64::is_finite) {
                return None;
            }
            let kind = match joint.attribute("type")? {
                "fixed" => {
                    stack.push((child, next, ancestor));
                    continue;
                }
                "revolute" => "revolute",
                "continuous" => "continuous",
                "prismatic" => "prismatic",
                _ => return None,
            };
            let name = joint.attribute("name")?;
            screws.insert(
                name.to_owned(),
                DeclaredScrew {
                    name: name.to_owned(),
                    kind,
                    parent_joint: ancestor.map(str::to_owned),
                    axis_root: unit(next.vector(segment.axis))?,
                    point_root: next.origin,
                },
            );
            stack.push((child, next, Some(name)));
        }
    }
    (visited == links.len()).then_some(screws)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{kinematics::Geometry, RobotCard, Tip};
    use roxmltree::Document;

    const PAN_SLIDE: &str = r#"<robot name="pan_slide">
        <link name="base"/><link name="pan"/><link name="spacer"/><link name="slide"/>
        <joint name="slide" type="prismatic">
            <parent link="spacer"/><child link="slide"/><origin xyz="0 1 0"/>
        </joint>
        <joint name="pan" type="revolute">
            <parent link="base"/><child link="pan"/>
            <origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/><axis xyz="0 0 2"/>
        </joint>
        <joint name="spacer" type="fixed">
            <parent link="pan"/><child link="spacer"/>
            <origin xyz="2 0 0" rpy="1.5707963267948966 0 0"/><axis xyz="ignored"/>
        </joint>
    </robot>"#;

    const JAW_BELOW_TIP: &str = r#"<robot name="jaw_below_tip">
        <link name="base"/><link name="carriage"/><link name="palm"/>
        <link name="tip"/><link name="jaw_link"/>
        <joint name="slide" type="prismatic">
            <parent link="base"/><child link="carriage"/><origin xyz="-1 0 1"/>
        </joint>
        <joint name="wrist" type="continuous">
            <parent link="carriage"/><child link="palm"/>
            <origin xyz="0 1 0"/><axis xyz="0 0 1"/>
        </joint>
        <joint name="tip_mount" type="fixed">
            <parent link="palm"/><child link="tip"/><origin xyz="1 0 0"/>
        </joint>
        <joint name="jaw" type="revolute">
            <parent link="tip"/><child link="jaw_link"/>
            <origin xyz="0 1 0"/><axis xyz="0 1 0"/>
        </joint>
    </robot>"#;

    fn assert_screw(
        screw: &DeclaredScrew,
        name: &str,
        kind: &str,
        parent: Option<&str>,
        axis: V,
        point: V,
    ) {
        assert_eq!(screw.name, name);
        assert_eq!(screw.kind, kind);
        assert_eq!(screw.parent_joint.as_deref(), parent);
        for (got, want) in [(screw.axis_root, axis), (screw.point_root, point)] {
            for (got, want) in got.into_iter().zip(want) {
                assert!((got - want).abs() < 1e-12, "{name}: {got} != {want}");
            }
        }
    }

    fn extracted(xml: &str) -> BTreeMap<String, DeclaredScrew> {
        extract_all_joint_screws(Document::parse(xml).unwrap().root_element())
    }

    #[test]
    fn extracts_pan_and_slide_screws_through_a_fixed_spacer() {
        let zero = extracted(PAN_SLIDE);
        assert_eq!(
            zero.keys().map(String::as_str).collect::<Vec<_>>(),
            ["pan", "slide"]
        );
        assert_screw(&zero["pan"], "pan", "revolute", None, Z, [1., 2., 3.]);
        assert_screw(
            &zero["slide"],
            "slide",
            "prismatic",
            Some("pan"),
            Y,
            [1., 4., 4.],
        );
    }

    #[test]
    fn jaw_below_tip_uses_the_nearest_moving_parent() {
        let doc = Document::parse(JAW_BELOW_TIP).unwrap();
        let mut card: RobotCard =
            serde_yaml::from_str(include_str!("../../../tests/fixtures/body-arm-card.yaml"))
                .unwrap();
        let draft = Geometry::load(doc.root_element(), &card).unwrap();
        card.groups
            .insert("arm".into(), vec!["slide".into(), "wrist".into()]);
        card.tips.insert(
            "arm".into(),
            Tip {
                link: "tip".into(),
                point: [0.; 3],
                approach: X,
            },
        );
        let geometry = Geometry::load(doc.root_element(), &card).unwrap();
        let zero = geometry.joint_screws();
        assert_eq!(zero, draft.joint_screws());
        assert_eq!(
            zero.keys().map(String::as_str).collect::<Vec<_>>(),
            ["jaw", "slide", "wrist"]
        );
        assert_screw(&zero["slide"], "slide", "prismatic", None, X, [-1., 0., 1.]);
        assert_screw(
            &zero["wrist"],
            "wrist",
            "continuous",
            Some("slide"),
            Z,
            [-1., 1., 1.],
        );
        assert_screw(
            &zero["jaw"],
            "jaw",
            "revolute",
            Some("wrist"),
            Y,
            [0., 2., 1.],
        );
    }

    #[test]
    fn malformed_trees_fail_soft_without_rejecting_draft_geometry() {
        let card: RobotCard =
            serde_yaml::from_str(include_str!("../../../tests/fixtures/body-arm-card.yaml"))
                .unwrap();
        for xml in [
            PAN_SLIDE.replace(r#"<parent link="base"/>"#, r#"<parent link="missing"/>"#),
            PAN_SLIDE.replace(
                r#"<link name="base"/>"#,
                r#"<link name="base"/><link name="other"/>"#,
            ),
            PAN_SLIDE.replace(
                r#"<parent link="base"/><child link="pan"/>"#,
                r#"<parent link="slide"/><child link="pan"/>"#,
            ),
            PAN_SLIDE.replace(r#"axis xyz="0 0 2""#, r#"axis xyz="0 0 0""#),
        ] {
            let doc = Document::parse(&xml).unwrap();
            let geometry = Geometry::load(doc.root_element(), &card).unwrap();
            assert!(geometry.joint_screws().is_empty(), "{xml}");
        }
    }
}
