"""Deterministic SE(3) math for Cerulion frames.

``UnitQuaternion`` and ``Transform`` are immutable values over the same Rust
crate the runtime's frame lookups use, so the same inputs give bit-identical
``float`` results on every machine. Conventions (REP-103): right-handed,
metres and radians; a quaternion is ``(x, y, z, w)`` with ``w`` the scalar
part, products are Hamilton products and a rotation acts as ``q v q*``. A
``Transform`` is ``T_parent_child``: ``apply_point`` maps child coordinates to
parent coordinates, ``a_b @ b_c`` is ``a_c``, and ``a_b.inverse()`` is ``b_a``.

Construction and the operations that can overflow or leave a domain raise
``TfMathError`` with the reason in ``.kind``, never a NaN result:
``UnitQuaternion(...)`` and ``UnitQuaternion.from_array`` refuse a NaN or
infinite component and a quaternion shorter than 1e-12, ``Transform(...)``
refuses a non-finite translation, ``Transform.compose`` and
``Transform.inverse`` refuse a result whose translation overflows, and
``UnitQuaternion.slerp`` and ``Transform.interpolate`` refuse a fraction that
is NaN or outside ``[0, 1]``.

``apply_point``, ``apply_vector`` and ``UnitQuaternion.rotate`` do not check
their input: they delegate to the Rust crate, so a NaN or infinite coordinate
gives a NaN or infinite result instead of an error.
"""

from cerulion._native import TfMathError, Transform, UnitQuaternion

__all__ = ["TfMathError", "Transform", "UnitQuaternion"]
