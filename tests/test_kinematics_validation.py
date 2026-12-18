"""Kinematics validation helpers that run without the optional oracle.

The external comparison with Robotics Toolbox lives in
``tests/test_kinematics_oracle.py`` and skips when the optional package is
missing. These tests lock the deterministic datasets, metric definitions,
frame conventions and TCP handling that the comparison relies on.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from workcellfit.kinematics.crosscheck import (
    build_fk_cases,
    classify_ik_outcome,
    pose_error,
    reach_upper_bound,
)
from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.jacobian import geometric_jacobian
from workcellfit.robots.catalog import load_robot
from workcellfit.transform import rot_x, rot_z, rotation_vector, transform

SEED = 20261218


@pytest.fixture(scope="module")
def ur10e():
    return load_robot("ur10e")


def test_pose_error_reports_metres_and_radians():
    identity = np.eye(4)
    moved = transform(xyz=(3.0, 4.0, 0.0))
    position, orientation = pose_error(identity, moved)
    assert position == pytest.approx(5.0)
    assert orientation == pytest.approx(0.0)
    rotation = rot_z(0.3) @ rot_x(-0.8)
    rotated = np.eye(4)
    rotated[:3, :3] = rotation
    _, angle = pose_error(identity, rotated)
    expected = math.acos((float(np.trace(rotation)) - 1.0) / 2.0)
    assert angle == pytest.approx(expected, abs=1e-12)
    # A single-axis rotation has an unambiguous angle.
    single = np.eye(4)
    single[:3, :3] = rot_z(0.3)
    assert pose_error(identity, single)[1] == pytest.approx(0.3, abs=1e-12)
    # The metric is symmetric in the two poses.
    assert pose_error(moved, moved)[0] == pytest.approx(0.0)


def test_reach_upper_bound_encloses_all_sampled_configurations(ur10e):
    expected = (
        0.1807
        + 0.6127
        + math.hypot(0.57155, 0.17415)
        + 0.11985
        + 0.11655
    )
    bound = reach_upper_bound(ur10e)
    assert bound == pytest.approx(expected, abs=1e-5)

    rng = np.random.default_rng(7)
    lower, upper = ur10e.q_bounds(0.0)
    sampled = []
    for _ in range(300):
        q = rng.uniform(lower, upper)
        sampled.append(float(np.linalg.norm(forward_kinematics(ur10e, q).position)))
    assert max(sampled) < bound

    offset = transform(xyz=(0.1, -0.05, 0.2))
    assert reach_upper_bound(ur10e, offset) == pytest.approx(
        bound + float(np.linalg.norm([0.1, -0.05, 0.2])), abs=1e-12
    )


def test_fk_dataset_is_deterministic_valid_and_covers_every_frame_case(ur10e):
    first = build_fk_cases(ur10e, SEED)
    second = build_fk_cases(ur10e, SEED)
    other = build_fk_cases(ur10e, SEED + 1)
    assert len(first) == len(second) == 746
    for left, right in zip(first, second):
        assert left.category == right.category
        np.testing.assert_array_equal(left.q, right.q)
        np.testing.assert_array_equal(left.tcp_offset, right.tcp_offset)
        np.testing.assert_array_equal(left.base, right.base)
    assert any(
        not np.array_equal(left.q, right.q) for left, right in zip(first, other)
    )

    counts = {}
    for case in first:
        counts[case.category] = counts.get(case.category, 0) + 1
        assert ur10e.within_limits(case.q)
    assert counts == {
        "home": 1,
        "reference": 1,
        "random": 400,
        "near_limits": 60,
        "joint_combinations": 84,
        "tcp_frames": 120,
        "base_frames": 80,
    }
    assert any(not np.array_equal(case.tcp_offset, np.eye(4)) for case in first)
    assert any(not np.array_equal(case.base, np.eye(4)) for case in first)


def test_tcp_offset_is_right_composed_and_pure_rotation_keeps_the_jacobian(ur10e):
    q = np.array([0.3, -1.2, 0.8, 0.5, 1.1, -0.4])
    identity_pose = forward_kinematics(ur10e, q).tcp
    offset = transform(xyz=(0.1, -0.05, 0.2), rpy=(0.4, -0.3, 0.8))
    state = forward_kinematics(ur10e, q, offset)
    np.testing.assert_allclose(state.tcp, identity_pose @ offset, atol=1e-12)
    assert not np.allclose(state.rotation, identity_pose[:3, :3])

    # Pure tool rotation moves the tool axes but not the TCP origin or Jacobian.
    rotation_only = transform(rpy=(0.2, -0.5, 0.7))
    rotated = forward_kinematics(ur10e, q, rotation_only)
    np.testing.assert_allclose(rotated.position, identity_pose[:3, 3], atol=1e-12)
    assert not np.allclose(rotated.rotation, identity_pose[:3, :3])
    np.testing.assert_allclose(
        geometric_jacobian(ur10e, q, rotation_only),
        geometric_jacobian(ur10e, q),
        atol=1e-12,
    )

    # A translated tool frame changes the linear columns and still matches
    # central differences of our own forward kinematics.
    translation_only = transform(xyz=(0.1, -0.05, 0.2))
    jacobian = geometric_jacobian(ur10e, q, translation_only)
    assert not np.allclose(
        jacobian[:3], geometric_jacobian(ur10e, q)[:3]
    )
    step = 1e-6
    for column in range(ur10e.dof):
        delta = np.zeros(ur10e.dof)
        delta[column] = step
        plus = forward_kinematics(ur10e, q + delta, translation_only)
        minus = forward_kinematics(ur10e, q - delta, translation_only)
        linear = (plus.position - minus.position) / (2.0 * step)
        angular = rotation_vector(plus.rotation @ minus.rotation.T) / (2.0 * step)
        np.testing.assert_allclose(jacobian[:3, column], linear, atol=1e-6)
        np.testing.assert_allclose(jacobian[3:, column], angular, atol=1e-6)


def test_failure_classification_keeps_search_failure_and_proof_apart():
    assert classify_ik_outcome(True, True) == "success"
    assert classify_ik_outcome(True, False) == "success_outside_bound"
    assert classify_ik_outcome(False, False) == "proven_unreachable"
    assert classify_ik_outcome(False, True) == "failed_search"
