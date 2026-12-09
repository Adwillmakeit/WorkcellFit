"""Path-continuous check: a valid chain, the jump limit, and failure reasons."""

import numpy as np
import pytest

from workcellfit.pathik import evaluate_path
from workcellfit.robots.catalog import load_robot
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
