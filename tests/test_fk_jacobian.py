from __future__ import annotations

import numpy as np
import pytest

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.jacobian import geometric_jacobian
from workcellfit.kinematics.manipulability import singularity_values, yoshikawa
from workcellfit.transform import rotation_vector, transform


def test_planar_forward_kinematics_matches_closed_form(planar2):
    q1, q2 = 0.4, -1.1
    state = forward_kinematics(planar2, [q1, q2])
    expected = [
        np.cos(q1) + np.cos(q1 + q2),
        np.sin(q1) + np.sin(q1 + q2),
        0.0,
    ]
    np.testing.assert_allclose(state.position, expected, atol=1e-12)


def test_planar_jacobian_matches_closed_form(planar2):
    q1, q2 = 0.4, -1.1
    jacobian = geometric_jacobian(planar2, [q1, q2])
    expected = np.zeros((6, 2))
    expected[0, 0] = -np.sin(q1) - np.sin(q1 + q2)
    expected[1, 0] = np.cos(q1) + np.cos(q1 + q2)
    expected[0, 1] = -np.sin(q1 + q2)
    expected[1, 1] = np.cos(q1 + q2)
    expected[5, :] = 1.0
    np.testing.assert_allclose(jacobian, expected, atol=1e-12)


def test_tool_offset_moves_the_tcp(planar2):
    offset = transform(xyz=(0.0, 0.0, 0.25))
    state = forward_kinematics(planar2, [0.0, 0.0], tcp_offset=offset)
    np.testing.assert_allclose(state.position, [1.0, 0.0, 0.25], atol=1e-12)


def test_planar_jacobian_follows_the_tcp_offset(planar2):
    # Joint 2 sits one metre out, and the offset adds half a metre past it.
    offset = transform(xyz=(0.5, 0.0, 0.0))
    jacobian = geometric_jacobian(planar2, [0.0, 0.0], tcp_offset=offset)
    np.testing.assert_allclose(jacobian[:3, 0], [0.0, 1.5, 0.0], atol=1e-12)
    np.testing.assert_allclose(jacobian[:3, 1], [0.0, 0.5, 0.0], atol=1e-12)


def test_jacobian_with_a_tcp_offset_matches_finite_differences(six_dof_arm):
    offset = transform(xyz=(0.05, -0.02, 0.12))
    q = np.array([0.3, -0.6, 0.9, 0.2, -0.7, 0.45])
    jacobian = geometric_jacobian(six_dof_arm, q, tcp_offset=offset)
    step = 1e-6
    for column in range(6):
        delta = np.zeros(6)
        delta[column] = step
        plus = forward_kinematics(six_dof_arm, q + delta, tcp_offset=offset)
        minus = forward_kinematics(six_dof_arm, q - delta, tcp_offset=offset)
        linear = (plus.position - minus.position) / (2 * step)
        angular = rotation_vector(plus.rotation @ minus.rotation.T) / (2 * step)
        np.testing.assert_allclose(jacobian[:3, column], linear, atol=1e-6)
        np.testing.assert_allclose(jacobian[3:, column], angular, atol=1e-6)
    # The offset must change the linear block, not only the reported position.
    assert not np.allclose(jacobian[:3], geometric_jacobian(six_dof_arm, q)[:3])


def test_kinematic_state_shape_and_frames(six_dof_arm):
    state = forward_kinematics(six_dof_arm, np.zeros(6))
    assert state.joint_origins.shape == (6, 3)
    assert state.joint_axes.shape == (6, 3)
    assert state.link_frames.shape == (7, 4, 4)
    for frame in state.link_frames:
        np.testing.assert_allclose(frame @ np.linalg.inv(frame), np.eye(4), atol=1e-12)
    np.testing.assert_allclose(state.joint_axes[0], [0.0, 0.0, 1.0])


def test_jacobian_matches_finite_differences(six_dof_arm):
    q = np.array([0.3, -0.6, 0.9, 0.2, -0.7, 0.45])
    jacobian = geometric_jacobian(six_dof_arm, q)
    step = 1e-6
    for column in range(6):
        delta = np.zeros(6)
        delta[column] = step
        plus = forward_kinematics(six_dof_arm, q + delta)
        minus = forward_kinematics(six_dof_arm, q - delta)
        linear = (plus.position - minus.position) / (2 * step)
        angular = rotation_vector(plus.rotation @ minus.rotation.T) / (2 * step)
        np.testing.assert_allclose(jacobian[:3, column], linear, atol=1e-6)
        np.testing.assert_allclose(jacobian[3:, column], angular, atol=1e-6)


def test_wrong_joint_count_is_rejected(six_dof_arm):
    with pytest.raises(ValueError, match="expected 6"):
        forward_kinematics(six_dof_arm, np.zeros(5))


def test_yoshikawa_equals_the_singular_value_product(six_dof_arm):
    q = np.array([0.3, -0.6, 0.9, 0.2, -0.7, 0.45])
    jacobian = geometric_jacobian(six_dof_arm, q)
    values = singularity_values(jacobian)
    assert np.isclose(yoshikawa(jacobian), float(np.prod(values)), rtol=1e-9)


def test_generic_configuration_of_the_test_arm_is_not_singular(six_dof_arm):
    q = np.array([0.3, -0.6, 0.9, 0.2, -0.7, 0.45])
    values = singularity_values(geometric_jacobian(six_dof_arm, q))
    assert values[-1] > 1e-2
