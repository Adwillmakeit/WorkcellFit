from __future__ import annotations

import numpy as np
import pytest

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.ik import inverse_kinematics
from workcellfit.robots.model import Joint, RobotModel
from workcellfit.transform import transform


def _poses(model, rng, count):
    """Random poses reachable by construction, away from joint limits."""
    lower, upper = model.q_bounds(0.15)
    for _ in range(count):
        q = rng.uniform(lower, upper)
        yield q, forward_kinematics(model, q).tcp


def test_ik_round_trips_reachable_poses(six_dof_arm):
    rng = np.random.default_rng(7)
    for q_true, target in _poses(six_dof_arm, rng, 5):
        result = inverse_kinematics(six_dof_arm, target, rng=rng, restarts=6)
        assert result.success, f"failed from q={q_true}"
        reached = forward_kinematics(six_dof_arm, result.q).tcp
        np.testing.assert_allclose(reached[:3, 3], target[:3, 3], atol=1e-5)
        np.testing.assert_allclose(reached[:3, :3], target[:3, :3], atol=1e-5)


def test_ik_respects_the_limit_margin(six_dof_arm):
    rng = np.random.default_rng(11)
    _, target = next(_poses(six_dof_arm, rng, 1))
    result = inverse_kinematics(six_dof_arm, target, rng=rng, margin_fraction=0.05)
    assert result.success
    assert six_dof_arm.within_limits(result.q, margin_fraction=0.05)


def test_unreachable_target_reports_failure_not_an_exception(six_dof_arm):
    target = np.eye(4)
    target[:3, 3] = [10.0, 0.0, 0.0]
    result = inverse_kinematics(six_dof_arm, target, max_iterations=30, restarts=2)
    assert not result.success
    assert result.position_error > 5.0


def test_seed_outside_the_limits_is_clipped_not_rejected(six_dof_arm):
    target = forward_kinematics(six_dof_arm, np.zeros(6)).tcp
    seed = np.full(6, 50.0)
    result = inverse_kinematics(six_dof_arm, target, seed, restarts=1)
    lower, upper = six_dof_arm.q_bounds(0.05)
    assert np.all(result.q >= lower - 1e-12)
    assert np.all(result.q <= upper + 1e-12)


def test_single_joint_model_reaches_along_its_circle(planar2):
    target = forward_kinematics(planar2, [0.5, 0.0]).tcp
    result = inverse_kinematics(planar2, target, rng=np.random.default_rng(0))
    assert result.success
    np.testing.assert_allclose(
        forward_kinematics(planar2, result.q).position, target[:3, 3], atol=1e-6
    )


def test_continuous_joint_restarts_do_not_raise():
    spinner = RobotModel(
        name="spinner",
        joints=(Joint("j1", "continuous", transform(), (0.0, 0.0, 1.0)),),
        tcp=transform(xyz=(1.0, 0.0, 0.0)),
    )
    # An unreachable target runs every restart, including the random ones,
    # which used to sample an infinite interval and raise OverflowError.
    target = transform(xyz=(10.0, 0.0, 0.0))
    result = inverse_kinematics(
        spinner, target, rng=np.random.default_rng(0), restarts=3, max_iterations=20
    )
    assert not result.success
    assert np.all(np.isfinite(result.q))


def test_bad_target_shape_is_rejected(six_dof_arm):
    with pytest.raises(ValueError, match="4x4"):
        inverse_kinematics(six_dof_arm, np.zeros((3, 3)))
