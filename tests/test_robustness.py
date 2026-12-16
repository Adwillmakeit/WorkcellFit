"""Preliminary robustness: seed, ranges, threshold, selection and reports."""

from types import SimpleNamespace

import numpy as np
import pytest

from workcellfit.collision.scene import PathCheckSettings
from workcellfit.pathik import evaluate_path
from workcellfit.robots.catalog import load_robot
from workcellfit.robustness import (
    COLLISION_FAILURE,
    EVALUATION_ERROR,
    FAILURE_CATEGORIES,
    PRELIMINARY_LABEL,
    PerturbationRanges,
    RobustnessReport,
    RobustnessSettings,
    classify_failure,
    run_robustness,
    run_robustness_ab_comparison,
    run_robustness_comparison,
    select_placements,
    wilson_interval,
)
from workcellfit.tasks import Seam
from workcellfit.transform import transform


@pytest.fixture(scope="module")
def model():
    return load_robot()


def straight():
    positions = np.array([[0.50, 0.0, 0.50], [0.60, 0.0, 0.50], [0.70, 0.0, 0.50]])
    return Seam(positions, np.array([0.0, 0.0, -1.0]), spin_samples=3)


def run(model, settings, **kwargs):
    return run_robustness(
        model,
        straight(),
        transform((0.0, 0.0, 0.0)),
        settings=settings,
        restarts=1,
        max_joint_jump=np.radians(40.0),
        **kwargs,
    )


def test_zero_ranges_leave_a_feasible_placement_feasible(model):
    report = run(model, RobustnessSettings(trials=2))
    assert report.successes == 2
    assert report.failures == 0
    assert report.failure_reasons == {}
    assert report.robust
    assert report.verdict == "pass"
    assert report.runtime_s >= 0.0


def test_a_far_part_offset_fails_every_trial(model):
    settings = RobustnessSettings(
        trials=2,
        part=PerturbationRanges(xyz_m=((4.0, 4.0), (0.0, 0.0), (0.0, 0.0))),
    )
    report = run(model, settings, part_pose=np.eye(4))
    assert report.successes == 0
    assert sum(report.failure_reasons.values()) == 2
    assert set(report.failure_reasons) <= {"unreachable", "joint_limit"}


def test_the_same_seed_gives_the_same_results(model):
    settings = RobustnessSettings(
        trials=3,
        seed=5,
        base=PerturbationRanges(xyz_m=((0.0, 0.03), (0.0, 0.03), (0.0, 0.0))),
    )
    first = run(model, settings)
    second = run(model, settings)
    assert first.successes == second.successes
    assert list(first.failure_reasons.items()) == list(second.failure_reasons.items())


class AlwaysPathCollision:
    """Clear at the waypoints, colliding between them on every path."""

    def check_q(self, q, tcp_offset=None):
        return []

    def check_path_report(self, states, **kwargs):
        return SimpleNamespace(
            labels=["column:upper_arm_link (between waypoints 1 and 2)"],
            collisions=("column:upper_arm_link",),
            samples_checked=4,
            refined_samples=1,
            min_clearance=0.0,
            closest_pair="column:upper_arm_link",
        )


def test_collision_enabled_trial_fails_on_path_collision(model):
    settings = RobustnessSettings(trials=2, collision=True)
    path_settings = PathCheckSettings(resolution=0.05, adaptive=True)
    report = run(
        model,
        settings,
        collision_checker=AlwaysPathCollision(),
        collision_settings=path_settings,
    )
    assert report.successes == 0
    assert report.failure_reasons == {"collision": 2}
    assert report.failure_categories[COLLISION_FAILURE] == 2
    assert sum(report.failure_categories.values()) == report.failures
    assert set(report.failure_categories) == set(FAILURE_CATEGORIES)
    assert report.category_percent(COLLISION_FAILURE) == pytest.approx(100.0)
    assert report.collision_enabled is True
    assert report.collision_settings == path_settings
    assert report.collision_samples == 8
    assert report.collision_refined_samples == 2


def test_collision_disabled_keeps_a_kinematic_only_trial(model):
    report = run(
        model,
        RobustnessSettings(trials=1, collision=False),
        collision_checker=AlwaysPathCollision(),
    )
    assert report.successes == 1
    assert report.collision_enabled is False
    assert report.collision_settings is None
    assert report.collision_samples == 0
    assert report.label == PRELIMINARY_LABEL


def test_collision_results_are_reproducible_with_the_same_seed(model):
    settings = RobustnessSettings(
        trials=2,
        seed=7,
        collision=True,
        base=PerturbationRanges(xyz_m=((0.0, 0.01), (0.0, 0.0), (0.0, 0.0))),
    )
    first = run(
        model, settings, collision_checker=AlwaysPathCollision()
    )
    second = run(
        model, settings, collision_checker=AlwaysPathCollision()
    )
    assert first.successes == second.successes
    assert first.failure_reasons == second.failure_reasons
    assert first.collision_samples == second.collision_samples


def test_an_exception_during_evaluation_is_an_evaluation_error(model, monkeypatch):
    def explode(*args, **kwargs):
        raise RuntimeError("boom")

    monkeypatch.setattr("workcellfit.robustness.evaluate_path", explode)
    report = run(model, RobustnessSettings(trials=2))
    assert report.successes == 0
    assert report.failure_reasons == {"evaluation_error": 2}
    assert report.failure_categories[EVALUATION_ERROR] == 2
    assert report.evaluation_errors == {"RuntimeError: boom": 2}


def test_classify_failure_maps_reasons_and_unknown_reasons():
    assert classify_failure("unreachable") == "kinematic_failure"
    assert classify_failure("joint_limit") == "joint_limit_failure"
    assert classify_failure("discontinuous") == "path_discontinuity"
    assert classify_failure("orientation") == "orientation_failure"
    assert classify_failure("collision") == "collision_failure"
    assert classify_failure("something else") == "evaluation_error"


def test_ab_comparison_adds_collision_failures_on_the_same_placements(model):
    seam = straight()
    results = [SimpleNamespace(base_pose=transform((0.0, 0.0, 0.0)), feasible=True)]
    settings = RobustnessSettings(trials=2, seed=3, max_placements=1)
    ab = run_robustness_ab_comparison(
        model,
        seam,
        results,
        settings=settings,
        collision_checker=AlwaysPathCollision(),
        restarts=1,
        max_joint_jump=np.radians(40.0),
        collision_settings=PathCheckSettings(resolution=0.05),
    )
    assert ab.kinematic.successes == 2
    assert ab.collision.successes == 0
    assert ab.additional_failures == 2
    assert ab.collision_failures == 2
    assert ab.kinematic.collision_enabled is False
    assert ab.collision.collision_enabled is True
    assert ab.collision.collision_samples == 8
    assert np.array_equal(
        ab.kinematic.reports[0].base_pose, ab.collision.reports[0].base_pose
    )


def test_ranges_and_settings_are_validated():
    with pytest.raises(ValueError, match="lower bound"):
        PerturbationRanges(xyz_m=((0.1, 0.0), (0.0, 0.0), (0.0, 0.0)))
    with pytest.raises(ValueError, match="per axis"):
        PerturbationRanges(xyz_m=((0.0, 0.0),))
    with pytest.raises(ValueError, match="trials"):
        RobustnessSettings(trials=0)
    with pytest.raises(ValueError, match="required_success_rate"):
        RobustnessSettings(required_success_rate=1.5)
    with pytest.raises(ValueError, match="required_success_rate"):
        RobustnessSettings(required_success_rate=0.0)
    with pytest.raises(ValueError, match="max_placements"):
        RobustnessSettings(max_placements=0)
    with pytest.raises(ValueError, match="collision"):
        RobustnessSettings(collision="yes")


def test_the_threshold_is_configurable_and_reported():
    strict = RobustnessReport(
        settings=RobustnessSettings(trials=10),
        base_pose=np.eye(4),
        successes=9,
        failure_reasons={"discontinuous": 1},
        runtime_s=0.0,
    )
    relaxed = RobustnessReport(
        settings=RobustnessSettings(trials=10, required_success_rate=0.9),
        base_pose=np.eye(4),
        successes=9,
        failure_reasons={"discontinuous": 1},
        runtime_s=0.0,
    )
    assert strict.success_fraction == pytest.approx(0.9)
    assert strict.required_success_rate == pytest.approx(0.95)
    assert not strict.robust and strict.verdict == "fail"
    assert relaxed.robust and relaxed.verdict == "pass"
    assert strict.label == PRELIMINARY_LABEL
    low, high = strict.success_rate_interval
    assert low < strict.success_fraction < high
    assert strict.confidence == pytest.approx(0.95)


def test_wilson_interval_is_bounded_and_sensible():
    assert wilson_interval(0, 10)[0] == pytest.approx(0.0)
    assert wilson_interval(0, 10)[1] == pytest.approx(0.2775, abs=1e-3)
    assert wilson_interval(10, 10)[1] == pytest.approx(1.0)
    assert wilson_interval(10, 10)[0] == pytest.approx(0.7225, abs=1e-3)
    low, high = wilson_interval(5, 10)
    assert low < 0.5 < high
    assert low == pytest.approx(1.0 - high)
    with pytest.raises(ValueError, match="trials"):
        wilson_interval(0, 0)
    with pytest.raises(ValueError, match="successes"):
        wilson_interval(11, 10)
    with pytest.raises(ValueError, match="confidence"):
        wilson_interval(1, 2, confidence=1.0)


def test_select_placements_is_bounded_and_reproducible():
    results = [
        SimpleNamespace(base_pose=transform((index * 0.1, 0.0, 0.0)), feasible=True)
        for index in range(9)
    ]
    chosen = select_placements(results, 3, seed=4)
    assert len(chosen) == 3
    assert len({tuple(pose[:3, 3]) for pose in chosen}) == 3
    repeated = select_placements(results, 3, seed=4)
    for first, second in zip(chosen, repeated):
        assert np.array_equal(first, second)


def test_select_placements_uses_all_when_under_the_maximum():
    results = [
        SimpleNamespace(base_pose=transform((index * 0.1, 0.0, 0.0)), feasible=index % 2 == 0)
        for index in range(6)
    ]
    chosen = select_placements(results, 5, seed=0)
    assert len(chosen) == 3
    assert select_placements([], 5, seed=0) == []


def test_the_comparison_tests_a_bounded_number_of_placements(model):
    seam = straight()
    results = [
        evaluate_path(
            model,
            seam,
            transform((x, 0.0, 0.0)),
            restarts=1,
            rng=np.random.default_rng(0),
            max_joint_jump=np.radians(40.0),
        )
        for x in (0.0, 0.10)
    ]
    assert all(result.feasible for result in results)

    comparison = run_robustness_comparison(
        model,
        seam,
        results,
        settings=RobustnessSettings(trials=1, max_placements=1),
        restarts=1,
        max_joint_jump=np.radians(40.0),
    )
    assert comparison.feasible_placements == 2
    assert len(comparison.reports) == 1
    assert comparison.reports[0].successes == 1
    assert comparison.reports[0].base_pose.shape == (4, 4)
    assert comparison.runtime_s == pytest.approx(comparison.reports[0].runtime_s)
    assert comparison.passed == 1
