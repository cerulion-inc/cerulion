// SPDX-License-Identifier: AGPL-3.0-only
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]
//! Schema parsing, wire-layout resolution, and Rust message code generation
//! for Cerulion.
//!
//! Build scripts depend on this crate directly so they never compile
//! `cerulion_core` or any transport runtime on the build host. All items
//! exported here are also re-exported by `cerulion_core::codegen` and
//! `cerulion_core::dynamic`.

pub mod layout;
#[doc(hidden)]
pub mod nested_index;
pub mod schema_yaml;
pub mod wire_primitives;
pub mod workspace_schemas;

mod generator;
mod resolve;
mod rosmsg_parser;
mod rossrv_parser;
mod schema;

pub use generator::{generate_schema, variable_schema_max_slice_len, IN_REPO_PACKAGES};
#[doc(hidden)]
pub use generator::{in_repo_package, variable_schema_listed_tier, UNLISTED_SCHEMA_FALLBACK_BYTES};
pub use resolve::{composed_overflow_indices, resolve_fixed_nested};
pub use rosmsg_parser::{parse_rosmsg, ParseError};
pub use rossrv_parser::{
    parse_rossrv, split_rossrv, srv_request_name, srv_response_name, ServiceDefinition,
    SrvErrorKind, SrvParseError, SrvParts, SRV_SEPARATOR,
};
pub use schema::{
    ConstantDef, DefaultLiteral, FieldBounds, FieldDef, FieldType, MessageSchema, NestedFixedInfo,
    ScalarLiteral,
};
pub use schema_yaml::{
    parse_field_key, parse_yaml_schemas, validate_fixed_lengths, SchemaLoadError,
    MAX_FIXED_ARRAY_LEN,
};
pub use wire_primitives::{
    fnv1a_hash, frame_prefix_exceeds_wire, frame_prefix_size, max_wire_fixed_size, Fnv1aHasher,
    FNV_OFFSET, FNV_PRIME, OFFSET_ENTRY_SIZE, SERDE_ARRAY_IMPL_CEILING, WIRE_HEADER_SIZE,
};
pub use workspace_schemas::{
    load_workspace_dir, load_workspace_with_builtins, parse_rosmsg_checked, WorkspaceLoadOutput,
};
