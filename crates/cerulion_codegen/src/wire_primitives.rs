// SPDX-License-Identifier: AGPL-3.0-only
//! Pure wire-format constants, frame-prefix arithmetic, and FNV-1a hashing
//! shared between schema codegen, layout resolution, and `cerulion_core::wire`.
//!
//! `cerulion_core::wire` re-exports these items and asserts at compile time
//! that [`WIRE_HEADER_SIZE`] matches `WireHeader::SIZE` and
//! [`OFFSET_ENTRY_SIZE`] matches `OffsetEntry::SIZE`.

/// Byte length of Cerulion's `WireHeader` (version 2).
pub const WIRE_HEADER_SIZE: usize = 40;

/// Byte length of one `OffsetEntry` in the variable-field offset table.
pub const OFFSET_ENTRY_SIZE: usize = 8;

/// Largest `N` for which `serde` implements `Serialize`/`Deserialize` on
/// `[T; N]` without a helper attribute (`serde` `array_impls! { 1..=32 }`).
pub const SERDE_ARRAY_IMPL_CEILING: usize = 32;

/// Minimum wire frame size for a schema whose fixed section is `fixed_size`
/// bytes and whose offset table has `offset_table_entries` entries:
/// `WIRE_HEADER_SIZE + fixed_size + offset_table_entries * OFFSET_ENTRY_SIZE`.
///
/// Returns `None` on `usize` overflow.
///
/// This is the ONE wire-representability rule every size fold consults
/// (the CLI engine's schema surfaces, the recorder's schema corpus): a
/// schema is representable iff even its EMPTY frame, this prefix and not a
/// single variable byte, fits the `u32` `total_size`.
pub const fn frame_prefix_size(fixed_size: usize, offset_table_entries: usize) -> Option<usize> {
    let Some(table) = offset_table_entries.checked_mul(OFFSET_ENTRY_SIZE) else {
        return None;
    };
    let Some(payload) = fixed_size.checked_add(table) else {
        return None;
    };
    payload.checked_add(WIRE_HEADER_SIZE)
}

/// True when NO frame of this shape can declare its `total_size`: the
/// prefix alone ([`frame_prefix_size`]) exceeds `u32::MAX`, or overflows
/// `usize` computing it.
pub const fn frame_prefix_exceeds_wire(fixed_size: usize, offset_table_entries: usize) -> bool {
    match frame_prefix_size(fixed_size, offset_table_entries) {
        Some(prefix) => prefix > u32::MAX as usize,
        None => true,
    }
}

/// The largest fixed section a frame carrying `offset_table_entries`
/// variable fields can declare: `u32::MAX - WIRE_HEADER_SIZE -
/// OFFSET_ENTRY_SIZE * entries`, saturating at 0. The boundary
/// [`frame_prefix_exceeds_wire`] accepts at and refuses one byte past.
pub const fn max_wire_fixed_size(offset_table_entries: usize) -> usize {
    let table = offset_table_entries.saturating_mul(OFFSET_ENTRY_SIZE);
    (u32::MAX as usize)
        .saturating_sub(WIRE_HEADER_SIZE)
        .saturating_sub(table)
}

/// FNV-1a 64-bit offset basis (initial hash state).
#[doc(hidden)]
pub const FNV_OFFSET: u64 = 0xcbf29ce484222325;

/// FNV-1a 64-bit prime multiplier.
#[doc(hidden)]
pub const FNV_PRIME: u64 = 0x100000001b3;

/// FNV-1a 64-bit hash primitive.
///
/// This provides a fast, deterministic hash. The schema hash in
/// `WireHeader.schema_hash` is NOT `fnv1a_hash(schema_name)`; it is the
/// layout-sensitive recipe implemented in
/// [`crate::MessageSchema::schema_hash`], which feeds a length-prefixed byte
/// stream (name + wire fixed size + per-field name/type strings) through this
/// primitive.
pub const fn fnv1a_hash(bytes: &[u8]) -> u64 {
    let mut hash = FNV_OFFSET;
    let mut i = 0;
    while i < bytes.len() {
        hash ^= bytes[i] as u64;
        hash = hash.wrapping_mul(FNV_PRIME);
        i += 1;
    }
    hash
}

/// Streaming FNV-1a 64-bit accumulator.
///
/// Feeds bytes incrementally so callers building a length-prefixed byte
/// stream (such as [`crate::MessageSchema::schema_hash`]) can hash without
/// first assembling the whole stream into a `Vec<u8>`. The result of feeding
/// chunks `c0, c1, ..., cn` then calling [`Self::finish`] is byte-for-byte
/// identical to `fnv1a_hash(&[c0, c1, ..., cn].concat())`.
pub struct Fnv1aHasher {
    hash: u64,
}

impl Fnv1aHasher {
    /// Create a hasher seeded with the FNV-1a offset basis.
    #[inline]
    pub fn new() -> Self {
        Self { hash: FNV_OFFSET }
    }

    /// Fold `bytes` into the running hash.
    #[inline]
    pub fn feed(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.hash ^= b as u64;
            self.hash = self.hash.wrapping_mul(FNV_PRIME);
        }
    }

    /// Consume the accumulated state and return the 64-bit hash.
    #[inline]
    pub fn finish(self) -> u64 {
        self.hash
    }
}

impl Default for Fnv1aHasher {
    fn default() -> Self {
        Self::new()
    }
}
