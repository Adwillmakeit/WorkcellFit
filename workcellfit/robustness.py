"""Preliminary robustness: perturb the poses, re-check the path.

This module answers one question: if the base and the part are not where the
drawing says, does a continuous path still exist?

A trial can run kinematic checks only, or kinematic checks plus collision at
the scene's :class:`CollisionChecker`. With collision enabled, a trial passes
only when the path is continuous, the joints stay inside their limits, and
the sampled path collision check finds no collision. Collision is still
sampled, not continuous.

Each failed trial is put in one category by its first blocking reason:
``kinematic_failure`` (reach or IK), ``joint_limit_failure``,
``path_discontinuity``, ``collision_failure`` and ``evaluation_error`` (any
other failure, including an exception raised while evaluating a trial).

Assumptions, stated so the numbers are not over-read:

- Only the base pose and the part pose move. The robot, the tool and the seam
  are unchanged.
- Each axis moves independently, with a uniform distribution between its
  low and high value. A roll, pitch and yaw range is not the same as a
  three-dimensional angular tolerance: the corners of that box are never
  reached, and the axes are not coupled.
- Base offsets act in the base frame (``base_pose @ offset``); part offsets
  act in the part frame (``part_pose @ offset``).
- Every trial is one full path-continuous check with the same jump limit, the
  same seeds per layer and the same restarts. A trial succeeds only when the
  whole path is feasible and, when collision is enabled, no sampled state
  collides.
- Each tested placement gets the same offset sequence, so a comparison holds
  the error sample fixed and shows only the pose difference.
- The random stream comes from one seed, so the same settings give the same
  samples and the same results.
- No tolerance value comes from this project. The caller sets the ranges; a
  range of zero means no assumption at all.

The required success rate is an acceptance rule, not a statistical guarantee.
Five successful trials do not prove 95% reliability. The module therefore
reports a 95% Wilson interval around the observed rate. That interval treats
the trials as independent draws; the shared IK random stream and shared offset
sequence make this approximate, so the interval is a description of sampling
noise, not a guarantee about a real cell.

What the report is not: a manufacturing tolerance, a safety factor, or a
prediction of a real cell. It is a preliminary robustness estimate. When
collision is disabled, a "success" can pass through a fixture; when it is
enabled, a "success" means no collision was found at the sampled states, not
that the path is provably collision-free.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace

import numpy as np
from scipy.stats import norm

from workcellfit.collision.scene import PathCheckSettings
from workcellfit.pathik import DEFAULT_MAX_JOINT_JUMP, evaluate_path
from workcellfit.placement import PlacementCriteria
from workcellfit.placement.feasibility import (
    DISCONTINUOUS,
    JOINT_LIMIT,
    ORIENTATION,
    UNREACHABLE,
)
from workcellfit.robots.model import RobotModel
from workcellfit.tasks import Seam
from workcellfit.transform import transform

PRELIMINARY_LABEL = "preliminary kinematic robustness only"
COLLISION_LABEL = "preliminary robustness with sampled collision screening"
PROCESS_LABEL = "preliminary robustness with sampled process constraints"
PROCESS_COLLISION_LABEL = (
    "preliminary robustness with sampled process constraints and collision screening"
)

COLLISION_REASON = "collision"
KINEMATIC_FAILURE = "kinematic_failure"
JOINT_LIMIT_FAILURE = "joint_limit_failure"
PATH_DISCONTINUITY = "path_discontinuity"
ORIENTATION_FAILURE = "orientation_failure"
COLLISION_FAILURE = "collision_failure"
EVALUATION_ERROR = "evaluation_error"
FAILURE_CATEGORIES = (
    KINEMATIC_FAILURE,
    JOINT_LIMIT_FAILURE,
    PATH_DISCONTINUITY,
    ORIENTATION_FAILURE,
    COLLISION_FAILURE,
    EVALUATION_ERROR,
)
_REASON_TO_CATEGORY = {
    UNREACHABLE: KINEMATIC_FAILURE,
    JOINT_LIMIT: JOINT_LIMIT_FAILURE,
    DISCONTINUOUS: PATH_DISCONTINUITY,
    ORIENTATION: ORIENTATION_FAILURE,
    COLLISION_REASON: COLLISION_FAILURE,
}


def classify_failure(reason: str) -> str:
    """Map one first-blocking reason to a reported failure category."""
    return _REASON_TO_CATEGORY.get(reason, EVALUATION_ERROR)
STATISTICAL_NOTE = (
    "The success rate is observed. The 95% interval is a Wilson binomial "
    "interval and is approximate, because the trials share one random stream. "
    "The threshold is an acceptance rule, not a confidence level."
)
CONFIDENCE_LEVEL = 0.95


def wilson_interval(
    successes: int, trials: int, confidence: float = CONFIDENCE_LEVEL
) -> tuple[float, float]:
    """Wilson score interval for a binomial success rate.

    Better than the normal approximation when the count is small or the rate
    is near 0 or 1, which is the usual case here with a few dozen trials. The
    interval is clipped to [0, 1].
    """
    if not 0 < trials:
        raise ValueError("trials must be positive")
    if not 0 <= successes <= trials:
        raise ValueError("successes must be between 0 and trials")
    if not 0.0 < confidence < 1.0:
        raise ValueError("confidence must be in (0, 1)")
    z = float(norm.ppf(0.5 + confidence / 2.0))
    fraction = successes / trials
    denominator = 1.0 + z * z / trials
    centre = (fraction + z * z / (2.0 * trials)) / denominator
    half = (
        z
        * np.sqrt(fraction * (1.0 - fraction) / trials + z * z / (4.0 * trials * trials))
        / denominator
    )
    return max(0.0, centre - half), min(1.0, centre + half)


def _pairs(value) -> tuple[tuple[float, float], ...]:
    pairs = tuple((float(low), float(high)) for low, high in value)
    if len(pairs) != 3:
        raise ValueError("a perturbation needs one [low, high] pair per axis")
    for low, high in pairs:
        if not (np.isfinite(low) and np.isfinite(high)):
            raise ValueError("perturbation bounds must be finite")
        if low > high:
            raise ValueError("perturbation lower bound exceeds upper bound")
    return pairs


@dataclass(frozen=True)
class PerturbationRanges:
    """Uniform low and high values for the six pose coordinates."""

    xyz_m: tuple[tuple[float, float], ...] = ((0.0, 0.0),) * 3
    rpy_deg: tuple[tuple[float, float], ...] = ((0.0, 0.0),) * 3

    def __post_init__(self) -> None:
        object.__setattr__(self, "xyz_m", _pairs(self.xyz_m))
        object.__setattr__(self, "rpy_deg", _pairs(self.rpy_deg))

    @property
    def is_zero(self) -> bool:
        return all(low == 0.0 and high == 0.0 for low, high in self.xyz_m + self.rpy_deg)

    def describe(self) -> str:
        """Short text of the non-zero ranges, for the CLI."""
        parts = [
            f"{axis} {low:g}..{high:g} m"
            for axis, (low, high) in zip("xyz", self.xyz_m)
            if low or high
        ]
        parts += [
            f"{axis} {low:g}..{high:g} deg"
            for axis, (low, high) in zip(("roll", "pitch", "yaw"), self.rpy_deg)
            if low or high
        ]
        return ", ".join(parts) or "none"


@dataclass(frozen=True)
class RobustnessSettings:
    """Trials, seed, acceptance threshold, and how far the poses may move."""

    trials: int = 50
    seed: int = 0
    required_success_rate: float = 0.95
    max_placements: int = 1
    base: PerturbationRanges = PerturbationRanges()
    part: PerturbationRanges = PerturbationRanges()
    collision: bool = True

    def __post_init__(self) -> None:
        if not 1 <= self.trials <= 10000:
            raise ValueError("robustness.trials must be between 1 and 10000")
        if not isinstance(self.collision, bool):
            raise ValueError("robustness.collision must be true or false")
        if not 0 <= self.seed <= 2**32 - 1:
            raise ValueError("robustness.seed must be between 0 and 2^32-1")
        if not 0.0 < self.required_success_rate <= 1.0:
            raise ValueError("robustness.required_success_rate must be in (0, 1]")
        if not 1 <= self.max_placements <= 100:
            raise ValueError("robustness.max_placements must be between 1 and 100")


@dataclass(frozen=True, eq=False)
class RobustnessReport:
    """Outcome of the trials for one placement.

    ``failure_reasons`` counts the first reason of each failed trial, so its
    values add up to ``failures``. ``runtime_s`` is a measurement, so two runs
    with the same seed agree on the results but not on this value.
    """

    settings: RobustnessSettings
    base_pose: np.ndarray
    successes: int
    failure_reasons: dict[str, int]
    runtime_s: float
    collision_enabled: bool = False
    process_enabled: bool = False
    collision_settings: PathCheckSettings | None = None
    collision_samples: int = 0
    collision_refined_samples: int = 0
    evaluation_errors: dict[str, int] = field(default_factory=dict)

    @property
    def trials(self) -> int:
        return self.settings.trials

    @property
    def failure_categories(self) -> dict[str, int]:
        """Counts of failed trials by category; they add up to ``failures``."""
        counts = {category: 0 for category in FAILURE_CATEGORIES}
        for reason, count in self.failure_reasons.items():
            category = classify_failure(reason)
            counts[category] = counts.get(category, 0) + count
        return counts

    def category_percent(self, category: str) -> float:
        """Percentage of all trials that ended in ``category``."""
        counts = self.failure_categories
        return 100.0 * counts.get(category, 0) / self.trials if self.trials else 0.0

    @property
    def failures(self) -> int:
        return self.trials - self.successes

    @property
    def success_fraction(self) -> float:
        return self.successes / self.trials

    @property
    def required_success_rate(self) -> float:
        return self.settings.required_success_rate

    @property
    def confidence(self) -> float:
        return CONFIDENCE_LEVEL

    @property
    def success_rate_interval(self) -> tuple[float, float]:
        """Approximate 95% interval for the observed success rate."""
        return wilson_interval(self.successes, self.trials, self.confidence)

    @property
    def robust(self) -> bool:
        """True when the observed rate reaches the configured threshold."""
        return self.success_fraction >= self.required_success_rate

    @property
    def verdict(self) -> str:
        return "pass" if self.robust else "fail"

    @property
    def label(self) -> str:
        if self.process_enabled and self.collision_enabled:
            return PROCESS_COLLISION_LABEL
        if self.process_enabled:
            return PROCESS_LABEL
        return COLLISION_LABEL if self.collision_enabled else PRELIMINARY_LABEL


@dataclass(frozen=True, eq=False)
class PlacementComparison:
    """One robustness report per tested placement, in selection order."""

    reports: tuple[RobustnessReport, ...]
    settings: RobustnessSettings
    feasible_placements: int
    max_placements: int
    process_enabled: bool = False

    @property
    def runtime_s(self) -> float:
        return sum(report.runtime_s for report in self.reports)

    @property
    def passed(self) -> int:
        return sum(report.robust for report in self.reports)

    @property
    def trials(self) -> int:
        return sum(report.trials for report in self.reports)

    @property
    def successes(self) -> int:
        return sum(report.successes for report in self.reports)

    @property
    def collision_enabled(self) -> bool:
        return any(report.collision_enabled for report in self.reports)

    @property
    def label(self) -> str:
        if self.process_enabled and self.collision_enabled:
            return PROCESS_COLLISION_LABEL
        if self.process_enabled:
            return PROCESS_LABEL
        return COLLISION_LABEL if self.collision_enabled else PRELIMINARY_LABEL

    @property
    def collision_samples(self) -> int:
        return sum(report.collision_samples for report in self.reports)

    @property
    def collision_refined_samples(self) -> int:
        return sum(report.collision_refined_samples for report in self.reports)

    @property
    def failure_reasons(self) -> dict[str, int]:
        totals: dict[str, int] = {}
        for report in self.reports:
            for reason, count in report.failure_reasons.items():
                totals[reason] = totals.get(reason, 0) + count
        return totals

    @property
    def failure_categories(self) -> dict[str, int]:
        totals = {category: 0 for category in FAILURE_CATEGORIES}
        for report in self.reports:
            for category, count in report.failure_categories.items():
                totals[category] = totals.get(category, 0) + count
        return totals


@dataclass(frozen=True, eq=False)
class RobustnessABComparison:
    """The same placements, ranges and seed tested with and without collision."""

    kinematic: PlacementComparison
    collision: PlacementComparison
    collision_settings: PathCheckSettings | None = None

    @property
    def additional_failures(self) -> int:
        """Trials that passed kinematic-only and passed less with collision."""
        return self.kinematic.successes - self.collision.successes

    @property
    def collision_failures(self) -> int:
        return self.collision.failure_categories[COLLISION_FAILURE]


def select_placements(
    results, max_placements: int, seed: int
) -> list[np.ndarray]:
    """Up to ``max_placements`` feasible base poses, chosen with ``seed``.

    All feasible poses are used when there are no more than the maximum.
    Otherwise the choice is a seeded random sample, sorted back into grid
    order so the report is stable.
    """
    if not 1 <= max_placements <= 100:
        raise ValueError("max_placements must be between 1 and 100")
    feasible = [result.base_pose for result in results if result.feasible]
    if len(feasible) <= max_placements:
        return feasible
    rng = np.random.default_rng(np.random.SeedSequence([int(seed), 7]))
    picked = np.sort(rng.choice(len(feasible), size=max_placements, replace=False))
    return [feasible[int(index)] for index in picked]


def run_robustness(
    model: RobotModel,
    seam: Seam,
    base_pose: np.ndarray,
    *,
    settings: RobustnessSettings,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
    collision_checker=None,
    collision_settings=None,
) -> RobustnessReport:
    """Perturb the base and part poses, then run the path check each time."""
    base_pose = np.asarray(base_pose, dtype=float)
    if base_pose.shape != (4, 4):
        raise ValueError("base_pose must be a 4x4 transform")
    part_pose = np.eye(4) if part_pose is None else np.asarray(part_pose, dtype=float)
    if part_pose.shape != (4, 4):
        raise ValueError("part_pose must be a 4x4 transform")

    # Two independent streams: one moves the poses, one seeds the IK.
    offset_rng, ik_rng = (
        np.random.default_rng(child)
        for child in np.random.SeedSequence(settings.seed).spawn(2)
    )

    use_collision = bool(settings.collision) and collision_checker is not None
    effective_collision = None
    if use_collision:
        effective_collision = (
            PathCheckSettings() if collision_settings is None else collision_settings
        )

    start = time.perf_counter()
    successes = 0
    reasons: dict[str, int] = {}
    errors: dict[str, int] = {}
    collision_samples = 0
    collision_refined_samples = 0
    for _ in range(settings.trials):
        base_offset = _offset(offset_rng, settings.base)
        part_offset = _offset(offset_rng, settings.part)
        try:
            result = evaluate_path(
                model,
                seam,
                base_pose @ base_offset,
                part_pose=part_pose @ part_offset,
                criteria=criteria,
                tcp_offset=tcp_offset,
                restarts=restarts,
                rng=ik_rng,
                max_joint_jump=max_joint_jump,
                seeds_per_layer=seeds_per_layer,
                collision_checker=collision_checker if use_collision else None,
                collision_settings=effective_collision,
            )
        except Exception as exc:  # classify, do not hide: the report counts it
            reason = EVALUATION_ERROR
            reasons[reason] = reasons.get(reason, 0) + 1
            message = f"{type(exc).__name__}: {exc}"
            errors[message] = errors.get(message, 0) + 1
            continue
        if use_collision:
            collision_samples += int(getattr(result, "collision_samples", 0) or 0)
            collision_refined_samples += int(
                getattr(result, "collision_refined_samples", 0) or 0
            )
        if result.feasible:
            successes += 1
            continue
        if result.failures:
            reason = result.failures[0].reason
        elif getattr(result, "collisions", ()):
            # A path collision after all waypoints leaves failures empty.
            reason = COLLISION_REASON
        else:
            reason = EVALUATION_ERROR
        reasons[reason] = reasons.get(reason, 0) + 1

    return RobustnessReport(
        settings=settings,
        base_pose=base_pose,
        successes=successes,
        failure_reasons=reasons,
        runtime_s=time.perf_counter() - start,
        collision_enabled=use_collision,
        process_enabled=seam.process is not None,
        collision_settings=effective_collision,
        collision_samples=collision_samples,
        collision_refined_samples=collision_refined_samples,
        evaluation_errors=errors,
    )


def run_robustness_comparison(
    model: RobotModel,
    seam: Seam,
    results,
    *,
    settings: RobustnessSettings,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
    collision_checker=None,
    collision_settings=None,
) -> PlacementComparison:
    """Run the robustness test on up to ``settings.max_placements`` placements.

    ``results`` is the unfiltered grid output. Feasible poses are the pool;
    the pool is sampled with ``settings.seed`` and each tested pose reuses the
    same perturbation stream, so the rates differ by pose, not by sample.
    """
    feasible = sum(result.feasible for result in results)
    placements = select_placements(results, settings.max_placements, settings.seed)
    reports = tuple(
        run_robustness(
            model,
            seam,
            placement,
            settings=settings,
            part_pose=part_pose,
            criteria=criteria,
            tcp_offset=tcp_offset,
            restarts=restarts,
            max_joint_jump=max_joint_jump,
            seeds_per_layer=seeds_per_layer,
            collision_checker=collision_checker,
            collision_settings=collision_settings,
        )
        for placement in placements
    )
    return PlacementComparison(
        reports=reports,
        settings=settings,
        feasible_placements=feasible,
        max_placements=settings.max_placements,
        process_enabled=seam.process is not None,
    )


def run_robustness_ab_comparison(
    model: RobotModel,
    seam: Seam,
    results,
    *,
    settings: RobustnessSettings,
    collision_checker,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
    collision_settings: PathCheckSettings | None = None,
) -> RobustnessABComparison:
    """Run the same robustness test with collision off and collision on.

    The placements, perturbation ranges and seed are identical for both runs.
    The kinematic run ignores the collision checker, so a difference between
    the two reports comes from collision checks (or from a change in the IK
    random stream after an earlier collision failure).
    """
    if collision_checker is None:
        raise ValueError("collision_checker is required for the collision run")
    common = dict(
        part_pose=part_pose,
        criteria=criteria,
        tcp_offset=tcp_offset,
        restarts=restarts,
        max_joint_jump=max_joint_jump,
        seeds_per_layer=seeds_per_layer,
    )
    kinematic_settings = replace(settings, collision=False)
    kinematic = run_robustness_comparison(
        model,
        seam,
        results,
        settings=kinematic_settings,
        collision_checker=None,
        collision_settings=None,
        **common,
    )
    collision = run_robustness_comparison(
        model,
        seam,
        results,
        settings=replace(settings, collision=True),
        collision_checker=collision_checker,
        collision_settings=collision_settings,
        **common,
    )
    return RobustnessABComparison(
        kinematic=kinematic,
        collision=collision,
        collision_settings=(
            collision.reports[0].collision_settings
            if collision.reports
            else (PathCheckSettings() if collision_settings is None else collision_settings)
        ),
    )


def _offset(rng: np.random.Generator, ranges: PerturbationRanges) -> np.ndarray:
    xyz = rng.uniform(*zip(*ranges.xyz_m))
    rpy = np.radians(rng.uniform(*zip(*ranges.rpy_deg)))
    return transform(xyz, rpy)
