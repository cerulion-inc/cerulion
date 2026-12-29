// SPDX-License-Identifier: AGPL-3.0-only
//! Code generation for message schemas.
//!
//! This module parses ROS 2 `.msg` text (and `.srv` text, as a request
//! and a response message) into a [`MessageSchema`] and
//! generates Rust source from it. Per message it emits three items: a unit
//! marker `<Name>` that implements `ShmMessage` (the type a node writes on a
//! port field), the accessor `<Name>Shm` that reads and writes the message
//! where it lives in shared memory, and an owned `<Name>Snapshot`.
//!
//! The `native_ros2_messages` build script is its main caller. Node code does
//! not call it.

pub mod big_array;
pub mod cdr_codec;
pub mod element_codec;
pub mod frame_walker;
// Hidden: capture-time Sync matching has no user-facing opt-in yet.
#[doc(hidden)]
pub mod header_stamp;
pub use cerulion_codegen::layout;
#[cfg(test)]
mod nested_identity_tests;
pub(crate) use cerulion_codegen::nested_index;
pub mod route_budget;
pub mod slice_ceiling;
pub mod unknown_hash;

pub use cdr_codec::{
    resolve_nested_qname_ladder, split_encapsulation, CdrCodec, CdrCodecError, CdrEndianness,
    MAX_CDR_FRAME_BYTES, MAX_CDR_TRAILING_PAD,
};
pub use cerulion_codegen::{
    composed_overflow_indices, generate_schema, parse_rosmsg, parse_rossrv, resolve_fixed_nested,
    split_rossrv, srv_request_name, srv_response_name, variable_schema_max_slice_len, ConstantDef,
    DefaultLiteral, FieldBounds, FieldDef, FieldType, MessageSchema, NestedFixedInfo,
    ScalarLiteral, ServiceDefinition, SrvErrorKind, SrvParseError, SrvParts, IN_REPO_PACKAGES,
    SRV_SEPARATOR,
};
pub use element_codec::{
    variable_payload_align, CanonicalBodyBuilder, CanonicalBodyReader, ElementBodyError,
};
pub use frame_walker::{
    FrameValue, FrameValueKind, FrameWalker, NamedValue, PrimArray, PrimType, WalkError,
};
#[doc(hidden)]
pub use header_stamp::{header_stamp_location, HeaderStampSchemaError};
pub use route_budget::{route_slice_budget, route_slice_budget_capped};
pub use slice_ceiling::{
    resolve_rmw_slice_ceiling, slice_ceiling_for_type, SliceCeilingOverrides, RMW_SLICE_CEILING_ENV,
};
pub use unknown_hash::{
    diagnose_unknown_hash, diagnose_unknown_hash_with_walker, report_schema_hash_resolved,
    report_unknown_schema_hash, DiagnosisVantage, UnknownHashCandidate, UnknownHashDiagnosis,
};
