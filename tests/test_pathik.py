"""Path-continuous check: a valid chain, the jump limit, and failure reasons."""

import numpy as np
import pytest

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.pathik import _advance, _continuous_mask, evaluate_path
from workcellfit.placement.feasibility import PlacementCriteria, max_reach
from workcellfit.robots.catalog import load_robot
from workcellfit.robots.model import Joint, RobotModel
from workcellfit.tasks import Seam
from workcellfit.transform import transform


@pytest.fixture(scope="module")
def model():
    return load_robot()


def straight(count=3):
    xs = np.linspace(0.50, 0.50 + 0.10 * (count - 1), count)
    positions = np.column_stack((xs, np.zeros(count), np.full(count, 0.50)))
    return Seam(positions, np.array([0.0, 0.0, -1.0]), spin_samples=3)


def test_path_is_continuous(model):
    result = evaluate_path(
        model,
        straight(3),
        transform((0.0, 0.0, 0.0)),
        restarts=2,
        rng=np.random.default_rng(0),
        max_joint_jump=np.radians(40.0),
    )
    assert result.continuous
    assert result.feasible
    assert result.q_path is not None and len(result.q_path) == 3
    assert result.max_joint_step <= np.radians(40.0) + 1e-9
    assert result.failures == ()
    assert 0.0 < result.reach_margin <= 1.0
    assert result.min_manipulability > 0.0


def test_small_jump_limit_reports_discontinuous(model):
    result = evaluate_path(
        model,
        straight(3),
        transform((0.0, 0.0, 0.0)),
        restarts=1,
        rng=np.random.default_rng(0),
        max_joint_jump=np.radians(0.01),
    )
    assert not result.feasible
    assert not result.continuous
    assert result.failures
    assert result.failures[0].reason == "discontinuous"


def test_far_seam_reports_a_per_point_reason(model):
    seam = Seam(
        np.array([[0.50, 0.0, 0.50], [5.0, 0.0, 0.50]]),
        np.array([0.0, 0.0, -1.0]),
        spin_samples=2,
    )
    result = evaluate_path(
        model,
        seam,
        transform((0.0, 0.0, 0.0)),
        restarts=1,
        rng=np.random.default_rng(0),
    )
    assert not result.feasible
    assert result.failures[0].index == 1
    assert result.failures[0].reason in ("unreachable", "joint_limit")


def test_same_seed_gives_the_same_path(model):
    kwargs = dict(restarts=1, max_joint_jump=np.radians(40.0))
    first = evaluate_path(model, straight(3), transform((0, 0, 0)), rng=np.random.default_rng(7), **kwargs)
    second = evaluate_path(model, straight(3), transform((0, 0, 0)), rng=np.random.default_rng(7), **kwargs)
    assert first.q_path is not None and second.q_path is not None
    for a, b in zip(first.q_path, second.q_path):
        assert np.allclose(a, b)


def test_two_runs_with_the_same_seed_agree_completely(model):
    kwargs = dict(restarts=2, max_joint_jump=np.radians(40.0))
    seam = straight(4)
    base = transform((0.10, -0.05, 0.0))
    first = evaluate_path(model, seam, base, rng=np.random.default_rng(11), **kwargs)
    second = evaluate_path(model, seam, base, rng=np.random.default_rng(11), **kwargs)
    assert first.continuous == second.continuous
    assert first.pass_rate == second.pass_rate
    assert first.max_joint_step == second.max_joint_step
    assert first.failures == second.failures
    assert first.q_path is not None and second.q_path is not None
    for a, b in zip(first.q_path, second.q_path):
        assert np.array_equal(a, b)


def test_the_default_rng_is_also_reproducible(model):
    kwargs = dict(restarts=1, max_joint_jump=np.radians(40.0))
    first = evaluate_path(model, straight(3), transform((0, 0, 0)), **kwargs)
    second = evaluate_path(model, straight(3), transform((0, 0, 0)), **kwargs)
    assert first.max_joint_step == second.max_joint_step
    assert first.pass_rate == second.pass_rate


def test_path_mode_rejects_a_partial_pass_rate(model):
    criteria = PlacementCriteria(required_waypoint_pass_rate=0.9)
    with pytest.raises(ValueError, match="required_waypoint_pass_rate"):
        evaluate_path(model, straight(3), transform((0, 0, 0)), criteria=criteria)


def test_only_continuous_joints_are_wrapped():
    endless = RobotModel(
        name="endless",
        joints=(Joint("j1", "revolute", transform(), (0, 0, 1), -np.inf, np.inf),),
    )
    continuous = RobotModel(
        name="continuous", joints=(Joint("j1", "continuous", transform(), (0, 0, 1)),)
    )
    sliding = RobotModel(
        name="sliding",
        joints=(Joint("j1", "prismatic", transform(), (1, 0, 0), -np.inf, np.inf),),
    )
    assert not _continuous_mask(endless).any()
    assert not _continuous_mask(sliding).any()
    assert _continuous_mask(continuous).all()


def test_advance_wraps_a_continuous_joint():
    step = _advance(
        np.array([[3.0]]), np.zeros(1), np.array([[-3.0]]), wrap=np.array([True]), max_joint_jump=0.5
    )
    assert step is not None
    costs, parents = step
    assert costs[0] == pytest.approx(2.0 * np.pi - 6.0)
    assert parents[0] == 0


def test_advance_does_not_wrap_a_limited_joint():
    step = _advance(
        np.array([[3.0]]), np.zeros(1), np.array([[-3.0]]), wrap=np.array([False]), max_joint_jump=0.5
    )
    assert step is None


def test_advance_refuses_a_node_that_only_a_dead_node_reaches():
    previous = np.array([[0.0], [10.0]])
    # Node 1 is unreachable, but it is the only one within the jump limit of
    # the new node. The old code reported this as a continuous path.
    step = _advance(
        previous,
        np.array([0.0, np.inf]),
        np.array([[10.2]]),
        wrap=np.array([False]),
        max_joint_jump=0.5,
    )
    assert step is None


def test_advance_leaves_a_dead_node_without_a_parent():
    previous = np.array([[0.0], [10.0]])
    current = np.array([[0.2], [10.1]])
    step = _advance(
        previous, np.array([0.0, np.inf]), current, wrap=np.array([False]), max_joint_jump=0.5
    )
    assert step is not None
    costs, parents = step
    assert parents[0] == 0 and np.isfinite(costs[0])
    assert parents[1] == -1 and not np.isfinite(costs[1])


def test_path_metrics_follow_the_tcp_offset(model):
    base = transform((0.0, 0.0, 0.0))
    offset = transform(xyz=(0.0, 0.0, 0.1))
    kwargs = dict(restarts=1, max_joint_jump=np.radians(40.0))
    plain = evaluate_path(model, straight(3), base, rng=np.random.default_rng(0), **kwargs)
    shifted = evaluate_path(
        model, straight(3), base, rng=np.random.default_rng(0), tcp_offset=offset, **kwargs
    )
    assert plain.q_path is not None and shifted.q_path is not None
    radii = [
        float(np.linalg.norm(forward_kinematics(model, q, offset).position))
        for q in shifted.q_path
    ]
    expected = min(radii) / max_reach(model)
    assert shifted.reach_margin == pytest.approx(expected)
    # The tool offset changes the arm pose, so the quality metrics must move.
    assert shifted.min_manipulability != pytest.approx(plain.min_manipulability)
    assert shifted.joint_margin != pytest.approx(plain.joint_margin)
