// SPDX-License-Identifier: AGPL-3.0-only
//! Experimental driver-facing frame types for the Robot Context Protocol (RCP).
//!
//! This crate defines the JSON frames exchanged between an RCP endpoint and a
//! robot driver node over `std_msgs/String` topics:
//!
//! - **Command topic**: [`CommandFrame`] carrying a [`Command`] (such as
//!   [`Command::MoveJoints`] with [`JointTarget`] entries, [`Command::Hold`],
//!   [`Command::Estop`], or [`Command::EstopClear`]).
//! - **Outcome topic**: [`Outcome`] reporting terminal command results
//!   ([`OutcomeKind`], optional [`JointResult`] entries, and [`StopStatus`]
//!   with [`StopMotion`]).
//! - **Observation topic**: [`Observation`] reporting periodic measured joint
//!   state ([`JointSample`]), emergency-stop status ([`ObservedStop`]), and
//!   [`MotionState`].
//!
//! This crate is experimental and transport-free: it carries no MCP, daemon,
//! or shared-memory types. Parsing and serialization preserve joint key order
//! via [`IndexMap`] for deterministic wire output and refuse unknown fields,
//! duplicate keys, non-finite floating-point numbers, empty joint target maps,
//! and non-positive joint speeds with [`FrameError`].

#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]
#![deny(missing_docs)]

mod command;
mod error;
mod json;
mod observation;
mod outcome;

pub use command::{Command, CommandFrame, JointTarget};
pub use error::FrameError;
pub use indexmap::IndexMap;
pub use observation::{JointSample, MotionState, Observation, ObservedStop};
pub use outcome::{JointResult, Outcome, OutcomeKind, StopMotion, StopStatus};
