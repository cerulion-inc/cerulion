// SPDX-License-Identifier: AGPL-3.0-only
//! Replay-side normalization of volatile ROS 2 node names.
//!
//! `tf2_ros::TransformListener` (when constructed without an explicit node, as
//! Nav2's costmaps do) creates an internal `rclcpp::Node` named
//! `transform_listener_impl_<hex_ptr>` using `reinterpret_cast<size_t>(this)`.
//! The hex pointer changes across runs under ASLR / heap layout, which would
//! otherwise make replay refuse the process at `rmw_create_node` or fail to
//! bind the listener's subscriptions.
//!
//! Normalization maps each `transform_listener_impl_<hex>` leaf name (in any
//! namespace) to a deterministic per-namespace ordinal `transform_listener_impl.<n>`
//! (`.` is outside the ROS 2 node-name alphabet, so a canonical name never
//! collides with a user node). Running the same normalizer over both recorded
//! logs and live replay sessions makes existing recordings with raw hex names
//! replay cleanly without re-recording, while disambiguating multiple
//! `TransformListener` instances in the same process.

use std::collections::{BTreeMap, HashMap};

const TF2_LISTENER_PREFIX: &str = "transform_listener_impl_";
const TF2_LISTENER_CANONICAL_PREFIX: &str = "transform_listener_impl.";

/// Join a ROS 2 namespace and leaf node name into a fully qualified name.
pub(crate) fn join_node(namespace: &str, name: &str) -> String {
    if namespace.ends_with('/') {
        format!("{namespace}{name}")
    } else {
        format!("{namespace}/{name}")
    }
}

/// Canonical namespace key for per-namespace ordinal assignment (`""` and `"/"`
/// both map to `"/"`; trailing slashes on non-root namespaces are stripped).
pub(crate) fn canonical_namespace(namespace: &str) -> &str {
    let trimmed = namespace.trim_end_matches('/');
    if trimmed.is_empty() {
        "/"
    } else {
        trimmed
    }
}

/// Split a fully qualified node name into `(canonical_namespace, leaf)`.
pub(crate) fn split_fqn(fqn: &str) -> (&str, &str) {
    match fqn.rsplit_once('/') {
        Some((ns, leaf)) => (canonical_namespace(ns), leaf),
        None => ("/", fqn),
    }
}

/// Returns `true` when `name` is a `tf2_ros::TransformListener` internal leaf
/// node name (`transform_listener_impl_<hex>`, where `<hex>` is one or more
/// ASCII hexadecimal digits). Non-hex suffixes such as
/// `transform_listener_impl_custom` return `false`.
pub(crate) fn is_tf2_listener_leaf(name: &str) -> bool {
    name.strip_prefix(TF2_LISTENER_PREFIX)
        .is_some_and(|hex| !hex.is_empty() && hex.bytes().all(|b| b.is_ascii_hexdigit()))
}

/// Returns `true` when `name` is an already-normalized tf2 listener leaf name
/// (`transform_listener_impl.<digits>`).
pub(crate) fn is_normalized_tf2_listener_leaf(name: &str) -> bool {
    name.strip_prefix(TF2_LISTENER_CANONICAL_PREFIX)
        .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

/// Returns `true` when `fqn` has a tf2 listener leaf (either raw `<hex>` or
/// already normalized `.<n>`).
pub(crate) fn is_tf2_listener_fqn(fqn: &str) -> bool {
    let leaf = fqn.rsplit('/').next().unwrap_or(fqn);
    is_tf2_listener_leaf(leaf) || is_normalized_tf2_listener_leaf(leaf)
}

/// Parse the numeric ordinal `<n>` of a normalized tf2 listener FQN
/// (`.../transform_listener_impl.<n>`), returning `None` for any other name.
pub(crate) fn tf2_listener_ordinal(fqn: &str) -> Option<u32> {
    let (_, leaf) = split_fqn(fqn);
    leaf.strip_prefix(TF2_LISTENER_CANONICAL_PREFIX)?
        .parse()
        .ok()
}

/// Per-session mapper from raw ROS 2 node names to deterministic canonical
/// names.
///
/// Multiple `TransformListener` nodes in the same namespace receive distinct
/// sequential ordinals (`.0`, `.1`, ...). Listeners in different namespaces
/// preserve their namespace and are numbered independently per namespace.
#[derive(Default)]
pub(crate) struct NodeNormalizer {
    next_slot: HashMap<String, u32>,
    /// Raw FQN -> (canonical leaf, canonical FQN).
    by_fqn: HashMap<String, (String, String)>,
    /// Raw short leaf -> canonical (leaf, FQN) for format-1 logs whose
    /// `EntityRec.node` stores a short node name instead of an FQN.
    by_short: HashMap<String, (String, String)>,
}

impl NodeNormalizer {
    /// Register a newly declared node `(name, namespace)` and return its
    /// `(canonical_leaf, canonical_fqn)`.
    pub(crate) fn register_node(&mut self, name: &str, namespace: &str) -> (String, String) {
        if !is_tf2_listener_leaf(name) {
            return (name.to_string(), join_node(namespace, name));
        }
        let ns_key = canonical_namespace(namespace);
        let slot = self.next_slot.entry(ns_key.to_string()).or_insert(0);
        let canonical_leaf = format!("{TF2_LISTENER_CANONICAL_PREFIX}{}", *slot);
        *slot += 1;
        let raw_fqn = join_node(namespace, name);
        let canonical_fqn = join_node(namespace, &canonical_leaf);
        self.by_fqn
            .insert(raw_fqn, (canonical_leaf.clone(), canonical_fqn.clone()));
        self.by_short.insert(
            name.to_string(),
            (canonical_leaf.clone(), canonical_fqn.clone()),
        );
        (canonical_leaf, canonical_fqn)
    }

    /// Resolve a raw FQN to its canonical FQN, if it was registered as a
    /// normalized tf2 listener node; otherwise return `raw_fqn` unchanged.
    pub(crate) fn resolve_fqn(&self, raw_fqn: &str) -> String {
        self.by_fqn
            .get(raw_fqn)
            .map(|(_, fqn)| fqn.clone())
            .unwrap_or_else(|| raw_fqn.to_string())
    }

    /// Resolve a raw `EntityRec.node` owner string (which is an FQN starting
    /// with `/` in format-2 logs, or a short leaf name in format-1 logs).
    ///
    /// For format-1 logs, a raw tf2 listener short name resolves to its
    /// canonical FQN so listeners in different namespaces never collide on
    /// short leaf `.0`.
    pub(crate) fn resolve_recorded_owner(&self, raw_owner: &str) -> String {
        if raw_owner.starts_with('/') {
            self.resolve_fqn(raw_owner)
        } else if let Some((_, canonical_fqn)) = self.by_short.get(raw_owner) {
            canonical_fqn.clone()
        } else {
            raw_owner.to_string()
        }
    }

    /// Rewrite canonical FQN mappings according to `remaps` (`old_fqn -> new_fqn`)
    /// after edit-mode tf2 listener reconciliation so later endpoints or guards
    /// created by a reconciled node resolve to its reconciled canonical owner.
    pub(crate) fn remap_fqn(&mut self, remaps: &BTreeMap<String, String>) {
        if remaps.is_empty() {
            return;
        }
        for (canon_leaf, canon_fqn) in self.by_fqn.values_mut().chain(self.by_short.values_mut()) {
            if let Some(new_fqn) = remaps.get(canon_fqn.as_str()) {
                *canon_fqn = new_fqn.clone();
                *canon_leaf = split_fqn(new_fqn).1.to_string();
            }
        }
        for new_fqn in remaps.values() {
            if let Some(ord) = tf2_listener_ordinal(new_fqn) {
                let (ns, _) = split_fqn(new_fqn);
                let slot = self.next_slot.entry(ns.to_string()).or_insert(0);
                *slot = (*slot).max(ord.saturating_add(1));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_valid_hex_suffixes_are_classified_as_tf2_listeners() {
        for yes in [
            "transform_listener_impl_5555559e19e0",
            "transform_listener_impl_555556a4a180",
            "transform_listener_impl_DEADBEEF",
            "transform_listener_impl_0",
            "transform_listener_impl_a1b2c3d4",
        ] {
            assert!(is_tf2_listener_leaf(yes), "expected match for {yes}");
        }
        for no in [
            "transform_listener_impl_custom",
            "transform_listener_impl_",
            "transform_listener_impl",
            "transform_listener_impl_0x5555",
            "transform_listener_impl_1234_extra",
            "my_transform_listener_impl_5555",
            "transform_listener_impl.0",
            "planner_server",
        ] {
            assert!(!is_tf2_listener_leaf(no), "unexpected match for {no}");
        }
    }

    #[test]
    fn normalizer_disambiguates_multiple_listeners_and_preserves_namespaces() {
        let mut n = NodeNormalizer::default();
        assert_eq!(
            n.register_node("planner_server", "/"),
            ("planner_server".into(), "/planner_server".into())
        );
        assert_eq!(
            n.register_node("transform_listener_impl_5555559e19e0", "/"),
            (
                "transform_listener_impl.0".into(),
                "/transform_listener_impl.0".into()
            )
        );
        assert_eq!(
            n.register_node("transform_listener_impl_555556a4a180", "/"),
            (
                "transform_listener_impl.1".into(),
                "/transform_listener_impl.1".into()
            )
        );
        assert_eq!(
            n.register_node("transform_listener_impl_7f0011223344", "/global_costmap"),
            (
                "transform_listener_impl.0".into(),
                "/global_costmap/transform_listener_impl.0".into()
            )
        );
        assert_eq!(
            n.register_node("transform_listener_impl_7f0099887766", "/local_costmap"),
            (
                "transform_listener_impl.0".into(),
                "/local_costmap/transform_listener_impl.0".into()
            )
        );
        assert_eq!(
            n.register_node("transform_listener_impl_custom", "/"),
            (
                "transform_listener_impl_custom".into(),
                "/transform_listener_impl_custom".into()
            )
        );
        assert_eq!(
            n.resolve_fqn("/transform_listener_impl_5555559e19e0"),
            "/transform_listener_impl.0"
        );
        assert_eq!(
            n.resolve_fqn("/transform_listener_impl_555556a4a180"),
            "/transform_listener_impl.1"
        );
        assert_eq!(
            n.resolve_fqn("/global_costmap/transform_listener_impl_7f0011223344"),
            "/global_costmap/transform_listener_impl.0"
        );
        // Format-1 short names resolve to canonical FQNs so cross-namespace
        // listeners never collide.
        assert_eq!(
            n.resolve_recorded_owner("transform_listener_impl_7f0011223344"),
            "/global_costmap/transform_listener_impl.0"
        );
        assert_eq!(
            n.resolve_recorded_owner("transform_listener_impl_7f0099887766"),
            "/local_costmap/transform_listener_impl.0"
        );
        assert_eq!(
            n.resolve_recorded_owner("transform_listener_impl_custom"),
            "transform_listener_impl_custom"
        );
    }

    #[test]
    fn already_normalized_names_pass_through_unchanged() {
        let mut n = NodeNormalizer::default();
        assert_eq!(
            n.register_node("transform_listener_impl.0", "/"),
            (
                "transform_listener_impl.0".into(),
                "/transform_listener_impl.0".into()
            )
        );
        assert!(is_tf2_listener_fqn("/transform_listener_impl.0"));
        assert!(is_tf2_listener_fqn("/ns/transform_listener_impl.1"));
        assert!(!is_tf2_listener_fqn("/transform_listener_impl_custom"));
        assert_eq!(
            split_fqn("/transform_listener_impl.0"),
            ("/", "transform_listener_impl.0")
        );
        assert_eq!(
            split_fqn("/global_costmap/transform_listener_impl.0"),
            ("/global_costmap", "transform_listener_impl.0")
        );
    }
}
