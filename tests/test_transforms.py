from __future__ import annotations

import numpy as np

from workcellfit.transform import (
    invert,
    rot_about_axis,
    rot_x,
    rot_y,
    rot_z,
    rotation_vector,
    rpy_to_matrix,
    skew,
    transform,
)


def test_rpy_is_roll_pitch_yaw_in_that_order():
    roll, pitch, yaw = 0.3, -0.7, 1.1
    expected = rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)
    np.testing.assert_allclose(rpy_to_matrix((roll, pitch, yaw)), expected, atol=1e-12)


def test_transform_places_translation_and_rotation():
    t = transform(xyz=(1.0, 2.0, 3.0), rpy=(0.1, 0.2, 0.3))
    np.testing.assert_allclose(t[:3, 3], [1.0, 2.0, 3.0])
    np.testing.assert_allclose(t[:3, :3], rpy_to_matrix((0.1, 0.2, 0.3)))
    np.testing.assert_allclose(t[3], [0.0, 0.0, 0.0, 1.0])


def test_invert_round_trips():
    t = transform(xyz=(0.4, -1.2, 2.5), rpy=(0.7, -0.2, 1.4))
    np.testing.assert_allclose(invert(t) @ t, np.eye(4), atol=1e-12)
    np.testing.assert_allclose(t @ invert(t), np.eye(4), atol=1e-12)


def test_rotations_are_orthonormal_with_unit_determinant():
    for angle in (-2.0, 0.0, 0.9):
        for rotation in (rot_x(angle), rot_y(angle), rot_z(angle)):
            np.testing.assert_allclose(rotation @ rotation.T, np.eye(3), atol=1e-12)
            assert np.isclose(np.linalg.det(rotation), 1.0)


def test_rot_about_axis_matches_coordinate_rotations():
    angle = 0.8
    np.testing.assert_allclose(rot_about_axis((1, 0, 0), angle), rot_x(angle))
    np.testing.assert_allclose(rot_about_axis((0, 1, 0), angle), rot_y(angle))
    np.testing.assert_allclose(rot_about_axis((0, 3, 0), angle), rot_y(angle))
    np.testing.assert_allclose(rot_about_axis((0, 0, -3), angle), rot_z(-angle))


def test_skew_implements_the_cross_product():
    a = np.array([0.3, -1.1, 2.4])
    b = np.array([1.0, 0.5, -0.7])
    np.testing.assert_allclose(skew(a) @ b, np.cross(a, b))


def test_rotation_vector_recovers_the_axis_angle():
    np.testing.assert_allclose(rotation_vector(rot_z(0.4)), [0.0, 0.0, 0.4], atol=1e-12)
    axis_angle = rotation_vector(rot_x(-1.3))
    np.testing.assert_allclose(axis_angle, [-1.3, 0.0, 0.0], atol=1e-12)
