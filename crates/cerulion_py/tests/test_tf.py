import math
import struct

import numpy as np
import pytest

import cerulion
from cerulion import tf
from cerulion.tf import TfMathError, Transform, UnitQuaternion

HALF_SQRT = math.sqrt(0.5)
Z90 = UnitQuaternion(0.0, 0.0, HALF_SQRT, HALF_SQRT)
SIN_22_5 = 0.3826834323650898
COS_22_5 = 0.9238795325112867


def close(actual, expected, tol=1e-12):
    assert len(actual) == len(expected)
    for a, e in zip(actual, expected):
        assert a == pytest.approx(e, abs=tol), (actual, expected)


def bits(values):
    return struct.pack(f"<{len(values)}d", *values)


def test_the_module_exports_the_public_names():
    assert tf.UnitQuaternion is cerulion.tf.UnitQuaternion
    assert tf.Transform is cerulion.tf.Transform
    assert tf.TfMathError is cerulion.TfMathError
    assert issubclass(TfMathError, cerulion.CerulionError)
    assert "tf" in cerulion.__all__ and "TfMathError" in cerulion.__all__
    assert tf.__all__ == ["TfMathError", "Transform", "UnitQuaternion"]


def test_quaternion_construction_and_accessors():
    identity = UnitQuaternion.identity()
    assert identity.to_array() == (0.0, 0.0, 0.0, 1.0)
    assert (identity.x, identity.y, identity.z, identity.w) == (0.0, 0.0, 0.0, 1.0)
    assert UnitQuaternion(0, 0, 2, 0).to_array() == (0.0, 0.0, 1.0, 0.0)
    assert UnitQuaternion.from_array([0, 0, 2, 0]) == UnitQuaternion(0, 0, 1, 0)
    assert UnitQuaternion.from_array(np.array([0.0, 0.0, 0.0, 5.0])) == identity
    assert UnitQuaternion.from_array(iter((0, 0, 3, 0))).to_array() == (0.0, 0.0, 1.0, 0.0)
    q = UnitQuaternion(1, 2, 3, 4)
    assert math.sqrt(sum(c * c for c in q.to_array())) == pytest.approx(1.0, abs=1e-15)
    assert q.to_array() == (q.x, q.y, q.z, q.w)
    keywords = UnitQuaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    assert keywords == identity


def test_quaternion_rotates_a_vector_about_z():
    close(Z90.rotate((1.0, 0.0, 0.0)), (0.0, 1.0, 0.0))
    close(Z90.rotate([0.0, 1.0, 0.0]), (-1.0, 0.0, 0.0))
    close(Z90.rotate(np.array([0.0, 0.0, 5.0])), (0.0, 0.0, 5.0))
    assert UnitQuaternion(0, 0, 1, 0).rotate((1.0, 0.0, 0.0)) == (-1.0, 0.0, 0.0)
    assert UnitQuaternion.identity().rotate((1.5, -2.0, 4.0)) == (1.5, -2.0, 4.0)


def test_quaternion_compose_inverse_and_matmul():
    half_turn = Z90.compose(Z90)
    close(half_turn.to_array(), (0.0, 0.0, 1.0, 0.0))
    assert (Z90 @ Z90) == half_turn
    close((Z90 @ Z90.inverse()).to_array(), (0.0, 0.0, 0.0, 1.0))
    q = UnitQuaternion(1, 2, 3, 4)
    assert q.inverse().to_array() == (-q.x, -q.y, -q.z, q.w)
    assert q.inverse().inverse() == q
    x90 = UnitQuaternion(HALF_SQRT, 0.0, 0.0, HALF_SQRT)
    assert (Z90 @ x90) != (x90 @ Z90)
    close((Z90 @ x90).rotate((0.0, 0.0, 1.0)), Z90.rotate(x90.rotate((0.0, 0.0, 1.0))))


def test_quaternion_slerp_takes_the_shortest_arc():
    identity = UnitQuaternion.identity()
    close(identity.slerp(Z90, 0.5).to_array(), (0.0, 0.0, SIN_22_5, COS_22_5), tol=1e-15)
    assert identity.slerp(Z90, 0.0) == identity
    assert identity.slerp(Z90, 1.0) == Z90
    negated = UnitQuaternion(0.0, 0.0, -HALF_SQRT, -HALF_SQRT)
    close(Z90.slerp(negated, 0.5).rotate((1.0, 0.0, 0.0)), (0.0, 1.0, 0.0))


def test_quaternion_errors_carry_their_kind():
    for args, kind in [
        ((math.nan, 0, 0, 1), "NonFiniteQuaternion"),
        ((0, math.inf, 0, 1), "NonFiniteQuaternion"),
        ((0, 0, 0, 0), "DegenerateQuaternion"),
        ((0, 0, 0, 1e-13), "DegenerateQuaternion"),
    ]:
        with pytest.raises(TfMathError) as raised:
            UnitQuaternion(*args)
        assert raised.value.kind == kind
        assert isinstance(raised.value, cerulion.CerulionError)
    with pytest.raises(TfMathError) as raised:
        UnitQuaternion.from_array([0, 0, 0, 0])
    assert raised.value.kind == "DegenerateQuaternion"
    for t, kind in [
        (1.5, "FractionOutOfRange"),
        (-0.1, "FractionOutOfRange"),
        (math.nan, "FractionNotANumber"),
    ]:
        with pytest.raises(TfMathError) as raised:
            UnitQuaternion.identity().slerp(Z90, t)
        assert raised.value.kind == kind
    assert "1.5" in str(raised.value) or "NaN" in str(raised.value)


def test_quaternion_rejects_malformed_arguments():
    with pytest.raises(ValueError, match="exactly 4"):
        UnitQuaternion.from_array([0, 0, 1])
    with pytest.raises(ValueError, match="exactly 3"):
        Z90.rotate((1.0, 2.0))
    with pytest.raises(ValueError, match="exactly 3"):
        Z90.rotate((1.0, 2.0, 3.0, 4.0))
    with pytest.raises(TypeError):
        Z90.rotate("abc")
    with pytest.raises(TypeError):
        Z90.rotate((1.0, "a", 3.0))
    with pytest.raises(TypeError):
        Z90.rotate(5)
    with pytest.raises(TypeError):
        Z90.compose(3)
    with pytest.raises(TypeError):
        Z90 @ 3
    with pytest.raises(TypeError):
        Z90.slerp((0, 0, 0, 1), 0.5)
    with pytest.raises(AttributeError):
        Z90.x = 1.0


def test_quaternion_equality_and_repr():
    assert UnitQuaternion(0, 0, 0, 1) == UnitQuaternion.identity()
    assert UnitQuaternion(0, 0, 0, 1) != Z90
    assert UnitQuaternion.identity() != (0.0, 0.0, 0.0, 1.0)
    assert not UnitQuaternion.identity() == 1
    assert repr(UnitQuaternion.identity()) == "UnitQuaternion(0.0, 0.0, 0.0, 1.0)"
    assert repr(UnitQuaternion(0, 0, 2, 0)) == "UnitQuaternion(0.0, 0.0, 1.0, 0.0)"


def test_transform_construction_and_accessors():
    identity = Transform.identity()
    assert identity.translation == (0.0, 0.0, 0.0)
    assert identity.rotation == UnitQuaternion.identity()
    t = Transform((1, 2, 3), Z90)
    assert t.translation == (1.0, 2.0, 3.0)
    assert t.rotation == Z90
    assert isinstance(t.rotation, UnitQuaternion)
    assert Transform(np.array([1.0, 2.0, 3.0]), Z90) == t
    assert Transform(translation=[1, 2, 3], rotation=Z90) == t
    with pytest.raises(AttributeError):
        t.translation = (0, 0, 0)


def test_transform_applies_to_points_and_vectors():
    t = Transform((1.0, 2.0, 3.0), Z90)
    close(t.apply_point((1.0, 0.0, 0.0)), (1.0, 3.0, 3.0))
    close(t.apply_vector((1.0, 0.0, 0.0)), (0.0, 1.0, 0.0))
    assert Transform.identity().apply_point((4.0, 5.0, 6.0)) == (4.0, 5.0, 6.0)
    assert Transform(translation=(1, 0, 0), rotation=UnitQuaternion.identity()).apply_vector(
        (4.0, 5.0, 6.0)
    ) == (4.0, 5.0, 6.0)


def test_transform_compose_reads_along_the_frame_chain():
    a_b = Transform((1.0, 0.0, 0.0), Z90)
    b_c = Transform((1.0, 0.0, 0.0), UnitQuaternion.identity())
    a_c = a_b.compose(b_c)
    close(a_c.translation, (1.0, 1.0, 0.0))
    assert a_c.rotation == Z90.compose(UnitQuaternion.identity())
    assert (a_b @ b_c) == a_c
    for p in [(0.0, 0.0, 0.0), (1.0, -2.0, 3.0), (0.5, 0.25, -8.0)]:
        close(a_c.apply_point(p), a_b.apply_point(b_c.apply_point(p)))


def test_transform_inverse_undoes_the_transform():
    t = Transform((1.0, 2.0, 3.0), Z90)
    inverse = t.inverse()
    close(inverse.translation, (-2.0, 1.0, -3.0))
    close(inverse.rotation.to_array(), Z90.inverse().to_array())
    close((inverse @ t).translation, (0.0, 0.0, 0.0))
    close((t @ inverse).rotation.to_array(), (0.0, 0.0, 0.0, 1.0))
    p = (0.3, -4.5, 9.0)
    close(inverse.apply_point(t.apply_point(p)), p)


def test_transform_interpolates_linearly_and_by_slerp():
    start = Transform.identity()
    end = Transform((2.0, 4.0, 6.0), Z90)
    halfway = start.interpolate(end, 0.5)
    assert halfway.translation == (1.0, 2.0, 3.0)
    close(halfway.rotation.to_array(), (0.0, 0.0, SIN_22_5, COS_22_5), tol=1e-15)
    assert start.interpolate(end, 0.0) == start
    assert start.interpolate(end, 1.0) == end
    still = Transform((0.1, 0.2, 0.3), Z90)
    assert still.interpolate(still, 0.37).translation == (0.1, 0.2, 0.3)


def test_transform_errors_carry_their_kind():
    for translation in [(math.nan, 0, 0), (0, math.inf, 0), (0, 0, -math.inf)]:
        with pytest.raises(TfMathError) as raised:
            Transform(translation, Z90)
        assert raised.value.kind == "NonFiniteTranslation"
    huge = Transform((1e308, 0.0, 0.0), UnitQuaternion.identity())
    with pytest.raises(TfMathError) as raised:
        huge @ huge
    assert raised.value.kind == "NonFiniteTranslation"
    with pytest.raises(TfMathError) as raised:
        huge.compose(huge)
    assert raised.value.kind == "NonFiniteTranslation"
    # A turn of 45 degrees about z moves (1.7e308, 1.7e308) to a component of
    # 1.7e308 * sqrt(2), past the largest finite float.
    overflow = Transform((1.7e308, 1.7e308, 0.0), UnitQuaternion(0, 0, SIN_22_5, COS_22_5))
    with pytest.raises(TfMathError) as raised:
        overflow.inverse()
    assert raised.value.kind == "NonFiniteTranslation"
    for t, kind in [(2.0, "FractionOutOfRange"), (math.nan, "FractionNotANumber")]:
        with pytest.raises(TfMathError) as raised:
            Transform.identity().interpolate(Transform.identity(), t)
        assert raised.value.kind == kind


def test_transform_rejects_malformed_arguments():
    with pytest.raises(ValueError, match="exactly 3"):
        Transform((1.0, 2.0), Z90)
    with pytest.raises(TypeError):
        Transform((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0))
    with pytest.raises(TypeError):
        Transform.identity().compose(Z90)
    with pytest.raises(TypeError):
        Transform.identity() @ 3
    with pytest.raises(ValueError, match="exactly 3"):
        Transform.identity().apply_point((1.0, 2.0))
    with pytest.raises(TypeError):
        Transform.identity().interpolate(Z90, 0.5)


def test_apply_and_rotate_pass_non_finite_input_through_unchecked():
    transform = Transform((1.0, 2.0, 3.0), Z90)
    for operation in (transform.apply_point, transform.apply_vector, Z90.rotate):
        assert any(math.isnan(c) for c in operation((math.nan, 0.0, 0.0)))
        assert not all(math.isfinite(c) for c in operation((math.inf, 0.0, 0.0)))


def test_transform_equality_and_repr():
    assert Transform((1, 2, 3), Z90) == Transform((1, 2, 3), Z90)
    assert Transform((1, 2, 3), Z90) != Transform((1, 2, 4), Z90)
    assert Transform((1, 2, 3), Z90) != Transform((1, 2, 3), UnitQuaternion.identity())
    assert Transform.identity() != 0
    assert (
        repr(Transform.identity())
        == "Transform((0.0, 0.0, 0.0), UnitQuaternion(0.0, 0.0, 0.0, 1.0))"
    )
    assert repr(Transform((1.5, -2.25, 1e-7), UnitQuaternion.identity())) == (
        "Transform((1.5, -2.25, 1e-07), UnitQuaternion(0.0, 0.0, 0.0, 1.0))"
    )


def chain():
    a = Transform((0.1, -0.2, 0.3), UnitQuaternion(0.3, -0.5, 0.7, 0.2))
    b = Transform((1.7, 0.01, -9.5), UnitQuaternion(-0.4, 0.1, 0.9, 0.6))
    out = []
    for t in (0.0, 0.125, 0.5, 0.999, 1.0):
        mixed = a.interpolate(b, t)
        composed = mixed @ a.inverse() @ b
        out.extend(composed.translation)
        out.extend(composed.rotation.to_array())
        out.extend(composed.apply_point((0.1, 0.2, 0.3)))
        out.extend(composed.rotation.rotate((1.0, -1.0, 0.5)))
    return bits(out)


def test_results_are_bit_identical_across_runs():
    assert chain() == chain()
    assert chain() != bits([0.0] * (len(chain()) // 8))
