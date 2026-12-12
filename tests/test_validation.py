"""Dense continuity: finer waypoints, tool deviation, and the gate."""

import numpy as np
import pytest

from workcellfit.robots.catalog import load_robot
from workcellfit.tasks import Seam
from workcellfit.transform import transform
from workcellfit.validation import (
    DEFAULT_DENSE_FACTOR,
    DenseResult,
    ValidationSettings,
    check_dense,
    densify,
    run_dense_validation,
)


@pytest.fixture(scope="module")
def model():
    return load_robot()


def straight(count=3):
    xs = np.linspace(0.50, 0.50 + 0.10 * (count - 1), count)
    positions = np.column_stack((xs, np.zeros(count), np.full(count, 0.50)))
    return Seam(positions, np.array([0.0, 0.0, -1.0]), spin_samples=3)


@pytest.fixture(scope="module")
def dense(model):
    return check_dense(
        model, straight(), transform((0.0, 0.0, 0.0)), restarts=2, seed=0
    )


def test_densify_inserts_waypoints_and_keeps_the_ends():
    seam = straight(3)
    dense = densify(seam, 3)
    assert dense.n_waypoints == 1 + (seam.n_waypoints - 1) * 3
    assert np.allclose(dense.positions[0], seam.positions[0])
    assert np.allclose(dense.positions[-1], seam.positions[-1])
    segment = seam.positions[1] - seam.positions[0]
    assert np.allclose(dense.positions[1], seam.positions[0] + segment / 3.0)
    assert dense.spin_samples == seam.spin_samples
    norms = np.linalg.norm(dense.torch_axis, axis=1)
    assert np.allclose(norms, 1.0)


def test_densify_rejects_a_bad_factor():
    with pytest.raises(ValueError, match="factor"):
        densify(straight(), 1)
    with pytest.raises(ValueError, match="factor"):
        densify(straight(), 2.5)


def test_densify_handles_a_single_waypoint():
    seam = Seam(np.array([[0.5, 0.0, 0.5]]), np.array([0.0, 0.0, -1.0]), spin_samples=2)
    assert densify(seam, 4).n_waypoints == 1


def test_dense_check_confirms_a_feasible_path(dense):
    assert dense.feasible
    assert dense.rejected_by is None
    assert dense.sparse_waypoints == 3
    assert dense.dense_waypoints == 1 + 2 * DEFAULT_DENSE_FACTOR
    assert dense.pass_rate == 1.0
    assert dense.max_joint_step is not None
    assert dense.max_joint_step <= np.radians(40.0) + 1e-9
    assert dense.max_tool_deviation_m is not None
    assert 0.0 <= dense.max_tool_deviation_m < 1e-3
    assert 0.0 <= dense.max_tool_angle_deg < 1.0


def test_dense_check_reports_no_path_on_a_far_seam(model):
    seam = Seam(
        np.array([[0.50, 0.0, 0.50], [5.0, 0.0, 0.50]]),
        np.array([0.0, 0.0, -1.0]),
        spin_samples=2,
    )
    result = check_dense(model, seam, transform((0.0, 0.0, 0.0)), restarts=1)
    assert not result.feasible
    assert result.rejected_by == "path"
    assert result.rejection is not None
    assert result.rejection.reason in ("unreachable", "joint_limit")


def test_the_deviation_limit_can_reject_a_reachable_path(model):
    result = check_dense(
        model,
        straight(),
        transform((0.0, 0.0, 0.0)),
        restarts=2,
        max_tool_deviation_m=1e-12,
        seed=0,
    )
    assert result.rejected_by == "tool_deviation"
    assert not result.feasible
    assert result.verdict == "fail"
    assert result.max_tool_deviation_m is not None


def test_the_same_seed_gives_the_same_dense_result(dense, model):
    again = check_dense(
        model, straight(), transform((0.0, 0.0, 0.0)), restarts=2, seed=0
    )
    assert again.feasible == dense.feasible
    assert again.max_joint_step == dense.max_joint_step
    assert again.max_tool_deviation_m == dense.max_tool_deviation_m


def test_settings_are_validated():
    with pytest.raises(ValueError, match="dense_factor"):
        ValidationSettings(dense_factor=1)
    with pytest.raises(ValueError, match="max_placements"):
        ValidationSettings(max_placements=0)
    with pytest.raises(ValueError, match="max_tool_deviation_m"):
        ValidationSettings(max_tool_deviation_m=0.0)


def test_the_runner_caps_the_placements(model, dense):
    results = [
        DenseResult(
            base_pose=transform((x, 0.0, 0.0)),
            sparse_waypoints=3,
            dense_waypoints=5,
            dense_factor=2,
            feasible=True,
            pass_rate=1.0,
            rejection=None,
            rejected_by=None,
            max_joint_step=dense.max_joint_step,
            max_tool_deviation_m=dense.max_tool_deviation_m,
            max_tool_angle_deg=dense.max_tool_angle_deg,
            runtime_s=0.0,
        )
        for x in (0.0, 0.1)
    ]
    validation = run_dense_validation(
        model,
        straight(),
        results,
        settings=ValidationSettings(dense_factor=2, max_placements=1),
        restarts=1,
    )
    assert validation.feasible_placements == 2
    assert len(validation.reports) == 1
    assert validation.settings.dense_factor == 2
    assert validation.runtime_s >= 0.0
