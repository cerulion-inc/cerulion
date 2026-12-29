// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion.tf` - deterministic SE(3) math over `cerulion_tf`.
//!
//! Both classes are immutable values: every method delegates to the Rust
//! crate, so a result is bit-identical to the Rust one for the same inputs,
//! and a refused input raises `TfMathError` with the Rust variant in `.kind`.

use crate::errors::map_tf_err;
use cerulion_tf::{Transform, UnitQuaternion};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyFloat;

fn numbers<const N: usize>(values: &Bound<'_, PyAny>, what: &str) -> PyResult<[f64; N]> {
    let mut out = [0.0; N];
    let mut count = 0usize;
    for item in values.try_iter()? {
        let item = item?;
        if count < N {
            out[count] = item.extract()?;
        }
        count += 1;
    }
    if count != N {
        return Err(PyValueError::new_err(format!(
            "{what} takes exactly {N} numbers, got {count}"
        )));
    }
    Ok(out)
}

// Python's float repr, for display: the constructors normalize, so a repr is
// not guaranteed to rebuild the same bits.
fn float_repr(py: Python<'_>, value: f64) -> PyResult<String> {
    Ok(PyFloat::new(py, value).repr()?.to_string())
}

fn triple_repr(py: Python<'_>, v: [f64; 3]) -> PyResult<String> {
    Ok(format!(
        "({}, {}, {})",
        float_repr(py, v[0])?,
        float_repr(py, v[1])?,
        float_repr(py, v[2])?
    ))
}

/// A unit-length rotation as `(x, y, z, w)`, `w` the scalar part.
#[pyclass(frozen, eq, name = "UnitQuaternion", module = "cerulion.tf")]
#[derive(PartialEq)]
pub struct PyUnitQuaternion {
    inner: UnitQuaternion,
}

impl PyUnitQuaternion {
    fn wrap(inner: UnitQuaternion) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyUnitQuaternion {
    /// `UnitQuaternion(x, y, z, w)`: normalizes the input; a non-finite
    /// component or a norm below 1e-12 raises `TfMathError`.
    #[new]
    fn new(py: Python<'_>, x: f64, y: f64, z: f64, w: f64) -> PyResult<Self> {
        UnitQuaternion::new(x, y, z, w)
            .map(Self::wrap)
            .map_err(|e| map_tf_err(py, e))
    }

    /// The rotation that turns nothing.
    #[staticmethod]
    fn identity() -> Self {
        Self::wrap(UnitQuaternion::IDENTITY)
    }

    /// `UnitQuaternion.from_array([x, y, z, w])`.
    #[staticmethod]
    fn from_array(py: Python<'_>, values: &Bound<'_, PyAny>) -> PyResult<Self> {
        let c = numbers::<4>(values, "a quaternion")?;
        UnitQuaternion::from_array(c)
            .map(Self::wrap)
            .map_err(|e| map_tf_err(py, e))
    }

    #[getter]
    fn x(&self) -> f64 {
        self.inner.x()
    }

    #[getter]
    fn y(&self) -> f64 {
        self.inner.y()
    }

    #[getter]
    fn z(&self) -> f64 {
        self.inner.z()
    }

    #[getter]
    fn w(&self) -> f64 {
        self.inner.w()
    }

    fn to_array(&self) -> (f64, f64, f64, f64) {
        let [x, y, z, w] = self.inner.to_array();
        (x, y, z, w)
    }

    /// The conjugate: the rotation that undoes this one.
    fn inverse(&self) -> Self {
        Self::wrap(self.inner.inverse())
    }

    /// Hamilton product `self * rhs` (apply `rhs` first, then `self`).
    fn compose(&self, rhs: &Self) -> Self {
        Self::wrap(self.inner.compose(&rhs.inner))
    }

    fn __matmul__(&self, rhs: &Self) -> Self {
        self.compose(rhs)
    }

    /// Rotate a 3-vector: `q v q*`.
    fn rotate(&self, v: &Bound<'_, PyAny>) -> PyResult<(f64, f64, f64)> {
        let [x, y, z] = self.inner.rotate(numbers::<3>(v, "a vector")?);
        Ok((x, y, z))
    }

    /// Shortest-arc interpolation from `self` (t = 0) to `other` (t = 1);
    /// `t` outside `[0, 1]` raises `TfMathError`.
    fn slerp(&self, py: Python<'_>, other: &Self, t: f64) -> PyResult<Self> {
        self.inner
            .slerp(&other.inner, t)
            .map(Self::wrap)
            .map_err(|e| map_tf_err(py, e))
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        let [x, y, z, w] = self.inner.to_array();
        Ok(format!(
            "UnitQuaternion({}, {}, {}, {})",
            float_repr(py, x)?,
            float_repr(py, y)?,
            float_repr(py, z)?,
            float_repr(py, w)?
        ))
    }
}

/// A rigid transform `T_parent_child`: a child origin in parent coordinates
/// plus the child orientation.
#[pyclass(frozen, eq, name = "Transform", module = "cerulion.tf")]
#[derive(PartialEq)]
pub struct PyTransform {
    inner: Transform,
}

impl PyTransform {
    fn wrap(inner: Transform) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyTransform {
    /// `Transform(translation, rotation)`: `translation` is three numbers,
    /// `rotation` a `UnitQuaternion`; a non-finite translation raises
    /// `TfMathError`.
    #[new]
    fn new(
        py: Python<'_>,
        translation: &Bound<'_, PyAny>,
        rotation: &PyUnitQuaternion,
    ) -> PyResult<Self> {
        let translation = numbers::<3>(translation, "a translation")?;
        Transform::new(translation, rotation.inner)
            .map(Self::wrap)
            .map_err(|e| map_tf_err(py, e))
    }

    #[staticmethod]
    fn identity() -> Self {
        Self::wrap(Transform::IDENTITY)
    }

    #[getter]
    fn translation(&self) -> (f64, f64, f64) {
        let [x, y, z] = self.inner.translation();
        (x, y, z)
    }

    #[getter]
    fn rotation(&self) -> PyUnitQuaternion {
        PyUnitQuaternion::wrap(self.inner.rotation())
    }

    /// Child coordinates to parent coordinates: `R p + t`.
    fn apply_point(&self, p: &Bound<'_, PyAny>) -> PyResult<(f64, f64, f64)> {
        let [x, y, z] = self.inner.apply_point(numbers::<3>(p, "a point")?);
        Ok((x, y, z))
    }

    /// A direction from child to parent coordinates: `R v` (no translation).
    fn apply_vector(&self, v: &Bound<'_, PyAny>) -> PyResult<(f64, f64, f64)> {
        let [x, y, z] = self.inner.apply_vector(numbers::<3>(v, "a vector")?);
        Ok((x, y, z))
    }

    /// `T_a_b.compose(T_b_c)` is `T_a_c`.
    fn compose(&self, py: Python<'_>, rhs: &Self) -> PyResult<Self> {
        self.inner
            .compose(&rhs.inner)
            .map(Self::wrap)
            .map_err(|e| map_tf_err(py, e))
    }

    fn __matmul__(&self, py: Python<'_>, rhs: &Self) -> PyResult<Self> {
        self.compose(py, rhs)
    }

    /// `T_a_b.inverse()` is `T_b_a`.
    fn inverse(&self, py: Python<'_>) -> PyResult<Self> {
        self.inner
            .inverse()
            .map(Self::wrap)
            .map_err(|e| map_tf_err(py, e))
    }

    /// Linear in translation, SLERP in rotation, `t` in `[0, 1]`; `t == 0`
    /// returns `self` and `t == 1` returns `other` bit for bit.
    fn interpolate(&self, py: Python<'_>, other: &Self, t: f64) -> PyResult<Self> {
        self.inner
            .interpolate(&other.inner, t)
            .map(Self::wrap)
            .map_err(|e| map_tf_err(py, e))
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        Ok(format!(
            "Transform({}, {})",
            triple_repr(py, self.inner.translation())?,
            self.rotation().__repr__(py)?
        ))
    }
}
