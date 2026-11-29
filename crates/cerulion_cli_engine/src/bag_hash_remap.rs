// SPDX-License-Identifier: AGPL-3.0-only
//! The current schema hash of each type in a recording made with the earlier
//! hash recipe.
//!
//! A recording from before hash recipe 4 holds, for each channel, the hash the
//! earlier recipe computed over the type's definition. `bag play` and
//! `bag play --resim` must put the hash a build computes today into those
//! frames, or a node built with this release refuses every frame of a type
//! whose hash changed. The recording does not hold the current hash, so it is
//! found the one way that cannot guess: a definition whose earlier-recipe hash
//! IS the recorded hash is the definition the channel was recorded with, and
//! its current hash is the answer.
//!
//! Two sets of definitions are tried, in this order:
//!
//! 1. The built-in types plus the definitions the recording carries in its
//!    `__cerulion/schemas.json`. They describe the recorded bytes. When a type
//!    has changed since the recording, a subscriber built from the changed
//!    definition has another current hash and refuses the frames, which is
//!    the check working.
//! 2. This machine's workspace and message store, for a recording that
//!    carries no definition of a custom type.
//!
//! A recorded hash neither set reproduces is reported, never guessed. So is a
//! recorded hash that two definitions of one set reproduce with different
//! current hashes. The recording's own bytes are never changed: the table is
//! applied on read.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use cerulion_bag::{BagChannel, BagSchemaCatalog, HashRemap, RESERVED_PREFIX};
use cerulion_core::codegen::{resolve_fixed_nested, MessageSchema};
use cerulion_core::trace::bag::{HASH_RECIPE, PREVIOUS_HASH_RECIPE};

/// A recorded hash, mapped to the current hashes the definitions of one set
/// give it. One entry means the match is certain; more than one is a clash.
type Candidates = BTreeMap<u64, BTreeSet<u64>>;

/// A channel recorded with the earlier hash recipe whose hash no definition
/// reproduces.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnmatchedChannel {
    /// The channel's topic.
    pub topic: String,
    /// The hash the channel recorded.
    pub recorded_hash: u64,
}

/// What a recording made with the earlier hash recipe maps to today.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct EarlierHashes {
    remap: HashRemap,
    unmatched: Vec<UnmatchedChannel>,
}

impl EarlierHashes {
    /// A recording with no channel from the earlier recipe: nothing maps and
    /// every channel's recorded hash is its current one.
    pub fn none() -> Self {
        Self::default()
    }

    /// Resolve every user channel of `channels` that was recorded with the
    /// earlier hash recipe. `catalog` is the recording's own definitions and
    /// `schemas_dir` the workspace `schemas/` folder, if there is one. Reads
    /// no definition at all when no channel needs one.
    pub fn for_channels(
        channels: &[BagChannel],
        catalog: Option<&BagSchemaCatalog>,
        schemas_dir: Option<&Path>,
    ) -> Self {
        let earlier: Vec<(&str, u64)> = channels
            .iter()
            .filter(|c| !c.topic.starts_with(RESERVED_PREFIX))
            .filter_map(|c| {
                let d = c.descriptor.as_ref()?;
                // Hash 0 is the placeholder of a channel whose type the
                // recorder could not name: there is nothing to match.
                (d.hash_recipe == PREVIOUS_HASH_RECIPE && d.schema_hash != 0)
                    .then_some((c.topic.as_str(), d.schema_hash))
            })
            .collect();
        if earlier.is_empty() {
            return Self::none();
        }
        let from_the_bag = candidates(bag_set(catalog));
        let from_this_machine = candidates(crate::schema_cmd::resolution_schema_set(schemas_dir));
        let mut out = Self::none();
        for (topic, recorded) in earlier {
            match certain(&from_the_bag, recorded).or_else(|| match from_the_bag.get(&recorded) {
                // A clash in the recording's own set is not settled by the
                // machine's set.
                Some(_) => None,
                None => certain(&from_this_machine, recorded),
            }) {
                Some(current) => out.remap.insert(recorded, current),
                None => out.unmatched.push(UnmatchedChannel {
                    topic: topic.to_string(),
                    recorded_hash: recorded,
                }),
            }
        }
        out
    }

    /// The table for [`cerulion_bag::BagReader::install_hash_remap`].
    pub fn remap(&self) -> &HashRemap {
        &self.remap
    }

    /// The channels no definition reproduces, in channel order.
    pub fn unmatched(&self) -> &[UnmatchedChannel] {
        &self.unmatched
    }

    /// The hash a channel recorded with `recipe` and `recorded` has today:
    /// the recorded one for the current recipe, the mapped one for the earlier
    /// recipe, and `None` for a hash of the earlier recipe no definition
    /// reproduces or for any other recipe. The one answer the player, the
    /// replay's schema check and the `--record-out` bag share.
    pub fn effective_hash(&self, recipe: u32, recorded: u64) -> Option<u64> {
        match recipe {
            HASH_RECIPE => Some(recorded),
            PREVIOUS_HASH_RECIPE => self.remap.get(recorded),
            _ => None,
        }
    }

    /// `channel` as the frames the reader serves describe it: a channel
    /// recorded with the earlier recipe whose hash is mapped states the
    /// current recipe and the current hash. Every other channel is returned as
    /// it is.
    pub fn as_served(&self, mut channel: BagChannel) -> BagChannel {
        if let Some(d) = channel.descriptor.as_mut() {
            if d.hash_recipe == PREVIOUS_HASH_RECIPE {
                if let Some(current) = self.remap.get(d.schema_hash) {
                    d.schema_hash = current;
                    d.hash_recipe = HASH_RECIPE;
                }
            }
        }
        channel
    }
}

/// The built-in types plus the definitions a recording carries, the recording's
/// winning on a name both define.
fn bag_set(catalog: Option<&BagSchemaCatalog>) -> Vec<MessageSchema> {
    let mut set = crate::schema_cmd::parse_builtin_schemas();
    for doc in catalog.map(|c| c.docs.as_slice()).unwrap_or_default() {
        match crate::schema_cmd::parse_remote_doc(doc) {
            Some(schema) => set.push(schema),
            None => tracing::warn!(
                schema = %doc.qualified,
                "a definition in the recording could not be parsed, so a channel of that type \
                 cannot be matched against it"
            ),
        }
    }
    crate::schema_cmd::preflight_resolution_set(&mut set, "earlier schema hash lookup");
    set
}

/// For every schema of `set` (a later schema of one qualified name replacing
/// an earlier), the earlier-recipe hash mapped to the current hash. The set
/// may come from a recording and so be hostile: a schema whose layout cannot
/// be hashed is left out, never a panic.
fn candidates(set: Vec<MessageSchema>) -> Candidates {
    let mut winners: BTreeMap<String, MessageSchema> = BTreeMap::new();
    for schema in set {
        winners.insert(schema.qualified_name(), schema);
    }
    let mut resolved: Vec<MessageSchema> = winners.into_values().collect();
    let _ = resolve_fixed_nested(&mut resolved);
    let mut out = Candidates::new();
    for schema in &resolved {
        if let (Ok(earlier), Ok(current)) = (
            schema.checked_schema_hash_recipe3(),
            schema.checked_schema_hash(),
        ) {
            out.entry(earlier).or_default().insert(current);
        }
    }
    out
}

/// The current hash of `recorded` when the set gives exactly one.
fn certain(set: &Candidates, recorded: u64) -> Option<u64> {
    let mut found = set.get(&recorded)?.iter();
    match (found.next(), found.next()) {
        (Some(&only), None) => Some(only),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerulion_bag::legacy_fixture::restamp_bag_with_earlier_hash;
    use cerulion_bag::{BagReader, BagWriter, BagWriterConfig, TopicSchema};
    use cerulion_core::wire::fnv1a_hash;
    use cerulion_core::{SchemaDoc, SchemaEncoding};

    // Wire captures under the earlier recipe and the values a stock ROS 2
    // publisher puts on the wire now (see `native_ros2_messages`'s pins).
    const POSE_STAMPED_EARLIER: u64 = 0x7bae_8da2_598b_0993;
    const POSE_STAMPED_CURRENT: u64 = 0x3fc2_d60f_d831_0b34;
    const IMU_EARLIER: u64 = 0xa993_49e4_f040_ba93;
    const IMU_CURRENT: u64 = 0x9601_8018_53cd_9e4a;
    const POSE_BOTH: u64 = 0x8db0_61f3_f9ba_ff7d;

    /// A finalized bag with one channel per `(topic, recorded hash)`, each
    /// stamped as the earlier release wrote it, and `catalog` when given.
    fn bag(
        channels: &[(&str, u64)],
        catalog: Option<&BagSchemaCatalog>,
    ) -> (tempfile::TempDir, BagReader) {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("b.mcap");
        let schemas: Vec<TopicSchema> = channels
            .iter()
            .map(|(t, _)| TopicSchema {
                topic: (*t).to_string(),
                schema_name: "x/Y".to_string(),
                schema_hash: 1,
                wire_fixed_size: 0,
            })
            .collect();
        let mut w = BagWriter::create(&path, BagWriterConfig::default(), &schemas).unwrap();
        if let Some(c) = catalog {
            w.write_schema_catalog(c).unwrap();
        }
        w.finalize().unwrap();
        let hashes = channels
            .iter()
            .map(|(t, h)| ((*t).to_string(), *h))
            .collect();
        let out = dir.path().join("earlier.mcap");
        std::fs::write(
            &out,
            restamp_bag_with_earlier_hash(&std::fs::read(&path).unwrap(), &hashes),
        )
        .unwrap();
        let reader = BagReader::open(&out).unwrap();
        (dir, reader)
    }

    fn resolve(reader: &BagReader) -> EarlierHashes {
        EarlierHashes::for_channels(
            &reader.channels().unwrap(),
            reader.schema_catalog().as_ref(),
            None,
        )
    }

    #[test]
    fn built_in_types_map_to_the_hash_a_live_publisher_puts_on_the_wire() {
        let (_d, r) = bag(
            &[
                ("/pose", POSE_STAMPED_EARLIER),
                ("/imu", IMU_EARLIER),
                ("/kept", POSE_BOTH),
            ],
            None,
        );
        let e = resolve(&r);
        assert_eq!(
            e.remap().get(POSE_STAMPED_EARLIER),
            Some(POSE_STAMPED_CURRENT)
        );
        assert_eq!(e.remap().get(IMU_EARLIER), Some(IMU_CURRENT));
        assert_eq!(e.remap().get(POSE_BOTH), Some(POSE_BOTH));
        assert!(e.unmatched().is_empty());
    }

    #[test]
    fn a_hash_nothing_reproduces_is_reported_with_its_topic_and_never_mapped() {
        let (_d, r) = bag(
            &[
                ("/mystery", 0x0123_4567_89ab_cdef),
                ("/pose", POSE_STAMPED_EARLIER),
            ],
            None,
        );
        let e = resolve(&r);
        assert_eq!(
            e.unmatched(),
            [UnmatchedChannel {
                topic: "/mystery".to_string(),
                recorded_hash: 0x0123_4567_89ab_cdef
            }]
        );
        assert_eq!(e.remap().get(0x0123_4567_89ab_cdef), None);
        assert_eq!(
            e.effective_hash(PREVIOUS_HASH_RECIPE, 0x0123_4567_89ab_cdef),
            None
        );
    }

    #[test]
    fn the_unknown_hash_zero_is_neither_mapped_nor_reported() {
        let (_d, r) = bag(&[("/attach", 0)], None);
        let e = resolve(&r);
        assert!(e.remap().is_empty() && e.unmatched().is_empty());
    }

    #[test]
    fn effective_hash_follows_the_recipe() {
        let (_d, r) = bag(&[("/pose", POSE_STAMPED_EARLIER)], None);
        let e = resolve(&r);
        assert_eq!(e.effective_hash(HASH_RECIPE, 0xAA), Some(0xAA));
        assert_eq!(
            e.effective_hash(PREVIOUS_HASH_RECIPE, POSE_STAMPED_EARLIER),
            Some(POSE_STAMPED_CURRENT)
        );
        assert_eq!(
            e.effective_hash(PREVIOUS_HASH_RECIPE - 1, POSE_STAMPED_EARLIER),
            None
        );
        assert_eq!(
            e.effective_hash(HASH_RECIPE + 1, POSE_STAMPED_CURRENT),
            None
        );
    }

    #[test]
    fn a_channel_as_served_states_the_current_recipe_and_hash() {
        let (_d, r) = bag(&[("/pose", POSE_STAMPED_EARLIER), ("/mystery", 0x99)], None);
        let e = resolve(&r);
        let served: Vec<(u32, u64)> = r
            .channels()
            .unwrap()
            .into_iter()
            .map(|c| e.as_served(c))
            .filter_map(|c| c.descriptor.map(|d| (d.hash_recipe, d.schema_hash)))
            .collect();
        assert!(served.contains(&(HASH_RECIPE, POSE_STAMPED_CURRENT)));
        assert!(served.contains(&(PREVIOUS_HASH_RECIPE, 0x99)));
    }

    fn prefixed(bytes: &mut Vec<u8>, text: &str) {
        bytes.extend_from_slice(&(text.len() as u64).to_le_bytes());
        bytes.extend_from_slice(text.as_bytes());
    }

    /// `acme/Inner { string label }`: no reference, so one hash for both
    /// recipes. Assembled from literals: name, fixed size, field name, type.
    fn inner_hash() -> u64 {
        let mut b = Vec::new();
        prefixed(&mut b, "acme/Inner");
        b.extend_from_slice(&0u64.to_le_bytes());
        prefixed(&mut b, "label");
        prefixed(&mut b, "string");
        fnv1a_hash(&b)
    }

    /// `acme/Outer { acme/Inner inner }` (a variable reference): the earlier
    /// recipe names the target only, the current one folds its hash.
    fn outer_hash(current: bool) -> u64 {
        let mut b = Vec::new();
        prefixed(&mut b, "acme/Outer");
        b.extend_from_slice(&0u64.to_le_bytes());
        prefixed(&mut b, "inner");
        prefixed(&mut b, "acme/Inner");
        if current {
            b.extend_from_slice(&inner_hash().to_le_bytes());
        }
        fnv1a_hash(&b)
    }

    fn doc(qualified: &str, text: &str, deps: &[&str]) -> SchemaDoc {
        SchemaDoc {
            qualified: qualified.to_string(),
            encoding: SchemaEncoding::Msg,
            text: text.to_string(),
            deps: deps.iter().map(|d| (*d).to_string()).collect(),
        }
    }

    #[test]
    fn a_custom_type_the_recording_defines_maps_to_its_current_hash() {
        assert_ne!(outer_hash(false), outer_hash(true));
        let catalog = BagSchemaCatalog::new(
            vec![
                doc("acme/Inner", "string label\n", &[]),
                doc("acme/Outer", "acme/Inner inner\n", &["acme/Inner"]),
            ],
            vec![],
        );
        let (_d, r) = bag(&[("/outer", outer_hash(false))], Some(&catalog));
        let e = resolve(&r);
        assert_eq!(e.remap().get(outer_hash(false)), Some(outer_hash(true)));
        assert!(e.unmatched().is_empty());
    }

    #[test]
    fn the_same_custom_type_without_its_definition_is_unmatched() {
        let (_d, r) = bag(&[("/outer", outer_hash(false))], None);
        let e = resolve(&r);
        assert_eq!(e.unmatched().len(), 1);
        assert!(e.remap().is_empty());
    }

    #[test]
    fn a_definition_in_the_recording_replaces_a_built_in_of_the_same_name() {
        // The recording says `geometry_msgs/Pose` was `string note`: its
        // earlier hash, assembled from literals, maps to itself (no reference),
        // and the built-in Pose is not what the recording is matched against.
        let mut b = Vec::new();
        prefixed(&mut b, "geometry_msgs/Pose");
        b.extend_from_slice(&0u64.to_le_bytes());
        prefixed(&mut b, "note");
        prefixed(&mut b, "string");
        let redefined = fnv1a_hash(&b);
        let catalog = BagSchemaCatalog::new(
            vec![doc("geometry_msgs/Pose", "string note\n", &[])],
            vec![],
        );
        let (_d, r) = bag(&[("/pose", redefined)], Some(&catalog));
        let e = resolve(&r);
        assert_eq!(e.remap().get(redefined), Some(redefined));
        assert!(e.unmatched().is_empty());
    }

    #[test]
    fn two_resolutions_of_one_recording_are_equal() {
        let (_d, r) = bag(&[("/pose", POSE_STAMPED_EARLIER), ("/mystery", 0x77)], None);
        assert_eq!(resolve(&r), resolve(&r));
    }

    #[test]
    fn a_bag_with_no_earlier_channel_reads_no_definition() {
        assert_eq!(
            EarlierHashes::for_channels(&[], None, None),
            EarlierHashes::none()
        );
    }
}
