from __future__ import annotations

import numpy as np
import pytest

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.placement import (
    BaseGrid,
    PlacementCriteria,
    evaluate_placement,
    search_placements,
)
from workcellfit.tasks import Seam

# A configuration safely inside the synthetic arm's limits.
Q_STAR = np.array([0.3, -1.0, 0.8, 0.4, 0.9, -0.5])


def _seam_at(model, q, offset=(0.0, 0.0, 0.0), spin_samples=8) -> Seam:
    state = forward_kinematics(model, q)
    return Seam(
        positions=np.array([state.position + np.asarray(offset, dtype=float)]),
        torch_axis=state.rotation[:, 2],
        spin_samples=spin_samples,
    )


def test_seam_frames_are_rigid_and_spin_about_the_torch_axis(six_dof_arm):
    seam = _seam_at(six_dof_arm, Q_STAR, spin_samples=6)
    part_pose = np.eye(4)
    part_pose[:3, 3] = [0.4, -0.2, 1.1]
    frames = seam.frames(part_pose)

    assert frames.shape == (1, 6, 4, 4)
    expected_position = part_pose[:3, :3] @ seam.positions[0] + part_pose[:3, 3]
    for frame in frames[0]:
        np.testing.assert_allclose(frame[3], [0.0, 0.0, 0.0, 1.0])
        np.testing.assert_allclose(frame[:3, 3], expected_position)
        np.testing.assert_allclose(frame[:3, :3].T @ frame[:3, :3], np.eye(3), atol=1e-12)
        np.testing.assert_allclose(
            frame[:3, 2], part_pose[:3, :3] @ seam.torch_axis[0], atol=1e-12
        )
    # The samples really do differ by spin about that axis.
    assert not np.allclose(frames[0, 0][:3, :3], frames[0, 1][:3, :3])


def test_bad_seam_geometry_is_rejected():
    with pytest.raises(ValueError, match="non-empty"):
        Seam(positions=np.zeros((0, 3)), torch_axis=(0, 0, 1))
    with pytest.raises(ValueError, match="non-zero"):
        Seam(positions=np.zeros((1, 3)), torch_axis=(0, 0, 0))
    with pytest.raises(ValueError, match="spin_samples"):
        Seam(positions=np.zeros((1, 3)), torch_axis=(0, 0, 1), spin_samples=0)


def test_placement_that_reaches_the_seam_reports_its_metrics(six_dof_arm):
    seam = _seam_at(six_dof_arm, Q_STAR)
    result = evaluate_placement(
        six_dof_arm, seam, np.eye(4), restarts=6, rng=np.random.default_rng(3)
    )

    assert result.feasible
    assert result.pass_rate == 1.0
    assert result.failures == ()
    assert result.reach_margin is not None and 0.0 < result.reach_margin <= 1.0
    assert result.joint_margin is not None and result.joint_margin > 0.0
    assert result.min_manipulability is not None and result.min_manipulability > 0.0
    q = result.solutions[0]
    assert six_dof_arm.within_limits(q, margin_fraction=0.05)
    np.testing.assert_allclose(
        forward_kinematics(six_dof_arm, q).position, seam.positions[0], atol=1e-5
    )


def test_unreachable_seam_fails_without_metrics(six_dof_arm):
    seam = Seam(positions=[[10.0, 0.0, 0.0]], torch_axis=(0, 0, 1), spin_samples=4)
    result = evaluate_placement(six_dof_arm, seam, np.eye(4), restarts=2)

    assert not result.feasible
    assert result.pass_rate == 0.0
    assert result.failures[0].index == 0
    assert result.failures[0].reason == "unreachable"
    assert result.reach_margin is None
    assert result.joint_margin is None
    assert result.min_manipulability is None


def test_one_failing_waypoint_fails_the_whole_placement(six_dof_arm):
    state = forward_kinematics(six_dof_arm, Q_STAR)
    seam = Seam(
        positions=[state.position, state.position + [10.0, 0.0, 0.0]],
        torch_axis=state.rotation[:, 2],
        spin_samples=4,
    )
    result = evaluate_placement(six_dof_arm, seam, np.eye(4), restarts=3)

    assert not result.feasible
    assert result.pass_rate == 0.5
    assert [failure.index for failure in result.failures] == [1]


def test_criteria_require_a_full_pass_by_default():
    criteria = PlacementCriteria()
    assert criteria.required_waypoint_pass_rate == 1.0
    assert criteria.joint_limit_margin == 0.05
    with pytest.raises(ValueError, match="pass_rate"):
        PlacementCriteria(required_waypoint_pass_rate=1.5)
    with pytest.raises(ValueError, match="margin"):
        PlacementCriteria(joint_limit_margin=0.6)


def test_grid_enumerates_inclusive_axes_and_applies_yaw():
    grid = BaseGrid(
        x_m=(0.0, 1.0),
        y_m=(0.0, 0.0),
        z_m=(0.0, 0.0),
        yaw_deg=(0.0, 90.0),
        step_m=0.5,
        step_yaw_deg=45.0,
    )
    assert grid.count == 3 * 1 * 1 * 3
    poses = list(grid.poses())
    assert len(poses) == grid.count
    xs = sorted({round(float(pose[0, 3]), 6) for pose in poses})
    assert xs == [0.0, 0.5, 1.0]
    yaws = sorted({round(float(np.arctan2(pose[1, 0], pose[0, 0])), 6) for pose in poses})
    assert yaws == [0.0, round(np.pi / 4, 6), round(np.pi / 2, 6)]


def test_grid_rejects_bad_steps_and_bounds():
    with pytest.raises(ValueError, match="positive"):
        BaseGrid(x_m=(0, 1), y_m=(0, 0), z_m=(0, 0), yaw_deg=(0, 0), step_m=0.0)
    with pytest.raises(ValueError, match="lower bound"):
        BaseGrid(x_m=(1, 0), y_m=(0, 0), z_m=(0, 0), yaw_deg=(0, 0))


def test_search_finds_a_base_that_reaches_the_seam(six_dof_arm):
    seam = _seam_at(six_dof_arm, Q_STAR, spin_samples=4)
    grid = BaseGrid(
        x_m=(-0.2, 0.2),
        y_m=(0.0, 0.0),
        z_m=(0.0, 0.0),
        yaw_deg=(0.0, 0.0),
        step_m=0.2,
    )
    results = search_placements(
        six_dof_arm, seam, grid, part_pose=np.eye(4), restarts=4, seed=1
    )

    assert len(results) == grid.count
    feasible = [result for result in results if result.feasible]
    assert feasible, "no grid candidate reached a seam built from a reachable pose"
    # The base that sits where the seam was built must be among them.
    assert any(np.allclose(result.base_pose, np.eye(4)) for result in feasible)


def test_search_away_from_the_part_finds_nothing(six_dof_arm):
    seam = _seam_at(six_dof_arm, Q_STAR, spin_samples=3)
    grid = BaseGrid(
        x_m=(1.0, 1.2),
        y_m=(0.0, 0.0),
        z_m=(0.0, 0.0),
        yaw_deg=(0.0, 0.0),
        step_m=0.1,
    )
    results = search_placements(
        six_dof_arm, seam, grid, part_pose=np.eye(4), restarts=1
    )
    assert all(not result.feasible for result in results)
