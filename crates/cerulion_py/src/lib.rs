// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion._native` - the PyO3 extension module behind the `cerulion`
//! Python facade.
//!
//! Raw zero-copy Cerulion client: publishers loan SHM slots and stamp
//! wire headers themselves; subscribers hand out owned frames whose
//! buffer-protocol views pin the SHM slot until released.

// `cerulion_bag` and the subscriber's `libc::poll` wait are Unix-only; fail
// the build with the reason rather than with their missing items.
#[cfg(not(unix))]
compile_error!("cerulion_py builds on Unix targets only (Linux and macOS)");

mod errors;

pub(crate) use errors::{
    BagError, BorrowLimitExceeded, CerulionError, DecodeError, EncodeError, ReleasedFrame,
    SchemaError, SchemaMismatch, TfMathError, TransportError as PyTransportError,
};

mod align;
mod bag;
mod frame;
mod publisher;
mod session;
mod subscriber;
mod tf;
mod typed;

use cerulion_core::WireHeader;
use pyo3::prelude::*;

/// Native module `cerulion._native`.
#[pymodule(name = "_native")]
fn native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("CerulionError", m.py().get_type::<CerulionError>())?;
    m.add("SchemaMismatch", m.py().get_type::<SchemaMismatch>())?;
    m.add(
        "BorrowLimitExceeded",
        m.py().get_type::<BorrowLimitExceeded>(),
    )?;
    m.add("ReleasedFrame", m.py().get_type::<ReleasedFrame>())?;
    m.add("TransportError", m.py().get_type::<PyTransportError>())?;
    m.add("EncodeError", m.py().get_type::<EncodeError>())?;
    m.add("DecodeError", m.py().get_type::<DecodeError>())?;
    m.add("SchemaError", m.py().get_type::<SchemaError>())?;
    m.add("BagError", m.py().get_type::<BagError>())?;
    m.add("TfMathError", m.py().get_type::<TfMathError>())?;
    m.add("WIRE_HEADER_SIZE", WireHeader::SIZE)?;
    m.add(
        "WIRE_HEADER_VERSION",
        cerulion_core::wire::WIRE_HEADER_VERSION,
    )?;
    m.add_function(wrap_pyfunction!(session::connect, m)?)?;
    m.add_function(wrap_pyfunction!(session::real_ns, m)?)?;
    m.add_class::<publisher::Publisher>()?;
    m.add_class::<publisher::Loan>()?;
    m.add_class::<subscriber::Subscriber>()?;
    m.add_class::<frame::Frame>()?;
    m.add_class::<typed::PySchemaSet>()?;
    m.add_class::<bag::PyBag>()?;
    m.add_class::<bag::BagRecordIter>()?;
    m.add_class::<bag::PyBagWriter>()?;
    m.add_class::<tf::PyUnitQuaternion>()?;
    m.add_class::<tf::PyTransform>()?;
    m.add_function(wrap_pyfunction!(bag::open_bag, m)?)?;
    m.add_function(wrap_pyfunction!(bag::create_bag, m)?)?;
    m.add_function(wrap_pyfunction!(subscriber::wait_any, m)?)?;
    Ok(())
}
