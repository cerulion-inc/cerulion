// SPDX-License-Identifier: AGPL-3.0-only
//! Reading a recording made with the earlier schema hash.
//!
//! A recording made before hash recipe 4 stamps every frame of a type with the
//! recipe 3 hash, and its schema descriptor says `hash_recipe` 3. A build that
//! publishes and replays with the current hash must put the current hash in
//! those frames. The hash is the first 8 bytes of the wire header and nothing
//! else in a frame holds it (a nested variable body is a headerless
//! sub-frame), so rewriting those 8 bytes is a complete remap.
//!
//! This module holds the two pieces that need no schema knowledge: the table
//! of recorded hash to current hash ([`HashRemap`]) and the byte rewrite of
//! one frame ([`remap_frame_schema_hash`]). Which hash maps to which is
//! decided by the caller, who holds the schema definitions; this crate does
//! not depend on them.

use std::collections::BTreeMap;

/// The recorded schema hash of a channel recorded with the earlier hash
/// recipe, mapped to the hash its type has now.
///
/// An entry applies to a channel only when its descriptor says
/// `hash_recipe` is [`cerulion_core::trace::bag::PREVIOUS_HASH_RECIPE`] and its
/// `schema_hash` is the key, so a channel recorded with the current recipe is
/// never rewritten, whatever the table holds. An entry that maps a hash to
/// itself is allowed and changes nothing: a type with no variable nested
/// field and no nested array has the same hash under both recipes.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HashRemap {
    to_current: BTreeMap<u64, u64>,
}

impl HashRemap {
    /// An empty table: no channel is rewritten.
    pub fn new() -> Self {
        Self::default()
    }

    /// Map `recorded` to `current`. A second entry for the same `recorded`
    /// replaces the first.
    pub fn insert(&mut self, recorded: u64, current: u64) {
        self.to_current.insert(recorded, current);
    }

    /// The current hash for a recorded one, if the table holds it.
    pub fn get(&self, recorded: u64) -> Option<u64> {
        self.to_current.get(&recorded).copied()
    }

    /// The current hash for `recorded`, only when it differs from it: the
    /// channels a reader must rewrite.
    pub(crate) fn changed(&self, recorded: u64) -> Option<u64> {
        self.get(recorded).filter(|&current| current != recorded)
    }

    /// True when the table holds no entry.
    pub fn is_empty(&self) -> bool {
        self.to_current.is_empty()
    }
}

/// Why [`remap_frame_schema_hash`] left a frame as it was.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum HashRemapMiss {
    /// The frame is shorter than the 8 bytes that hold the hash.
    #[error("the frame is {len} bytes, shorter than the 8-byte schema hash")]
    TooShort {
        /// The frame length.
        len: usize,
    },
    /// The frame carries another hash than the one its channel recorded.
    #[error("the frame carries schema hash 0x{found:016x}, not the recorded 0x{expected:016x}")]
    Different {
        /// The hash the channel's descriptor recorded.
        expected: u64,
        /// The hash the frame carries.
        found: u64,
    },
}

/// Rewrite the schema hash of one frame from `recorded` to `current`: bytes 0
/// to 8 of the wire header, little endian. A frame that does not carry
/// `recorded` is not changed and the miss says what it carries, so a caller
/// can count it and pass it on as recorded rather than guess.
pub fn remap_frame_schema_hash(
    frame: &mut [u8],
    recorded: u64,
    current: u64,
) -> Result<(), HashRemapMiss> {
    let Some(head) = frame.first_chunk_mut::<8>() else {
        return Err(HashRemapMiss::TooShort { len: frame.len() });
    };
    let found = u64::from_le_bytes(*head);
    if found != recorded {
        return Err(HashRemapMiss::Different {
            expected: recorded,
            found,
        });
    }
    *head = current.to_le_bytes();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rewrites_exactly_the_first_eight_bytes_little_endian() {
        let mut frame = vec![
            0x93, 0x09, 0x8b, 0x59, 0xa2, 0x8d, 0xae, 0x7b, // 0x7bae8da2598b0993
            0xAA, 0xBB, 0xCC,
        ];
        remap_frame_schema_hash(&mut frame, 0x7bae_8da2_598b_0993, 0x0102_0304_0506_0708).unwrap();
        assert_eq!(
            frame,
            vec![0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0xAA, 0xBB, 0xCC]
        );
    }

    #[test]
    fn a_frame_with_another_hash_is_left_as_it_was() {
        let mut frame = vec![1, 2, 3, 4, 5, 6, 7, 8, 9];
        let before = frame.clone();
        let miss = remap_frame_schema_hash(&mut frame, 0x10, 0x20).unwrap_err();
        assert_eq!(
            miss,
            HashRemapMiss::Different {
                expected: 0x10,
                found: 0x0807_0605_0403_0201,
            }
        );
        assert_eq!(frame, before);
    }

    #[test]
    fn a_frame_shorter_than_the_hash_is_left_as_it_was() {
        for len in 0..8 {
            let mut frame = vec![0u8; len];
            assert_eq!(
                remap_frame_schema_hash(&mut frame, 0, 1),
                Err(HashRemapMiss::TooShort { len })
            );
            assert_eq!(frame, vec![0u8; len]);
        }
    }

    #[test]
    fn a_frame_of_exactly_eight_bytes_is_remapped() {
        let mut frame = 5u64.to_le_bytes().to_vec();
        remap_frame_schema_hash(&mut frame, 5, 6).unwrap();
        assert_eq!(frame, 6u64.to_le_bytes().to_vec());
    }

    #[test]
    fn the_table_reports_only_a_hash_that_changes() {
        let mut t = HashRemap::new();
        assert!(t.is_empty());
        t.insert(1, 2);
        t.insert(3, 3);
        assert_eq!(t.get(1), Some(2));
        assert_eq!(t.changed(1), Some(2));
        assert_eq!(t.get(3), Some(3));
        assert_eq!(t.changed(3), None);
        assert_eq!(t.changed(9), None);
        t.insert(1, 7);
        assert_eq!(t.get(1), Some(7));
    }
}
