"""Preliminary kinematic robustness: perturb the poses, re-check the path.

This module answers one question: if the base and the part are not where the
drawing says, does a continuous path still exist? It is a kinematic test only.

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
  whole path is feasible.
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
prediction of a real cell. It is a preliminary kinematic robustness estimate.
Collision is still not checked (PROJECT.md 16.4), so a "success" can pass
through a fixture.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np
from scipy.stats import norm

from workcellfit.pathik import DEFAULT_MAX_JOINT_JUMP, evaluate_path
from workcellfit.placement import PlacementCriteria
from workcellfit.robots.model import RobotModel
from workcellfit.tasks import Seam
from workcellfit.transform import transform

PRELIMINARY_LABEL = "preliminary kinematic robustness only"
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

    def __post_init__(self) -> None:
        if not 1 <= self.trials <= 10000:
            raise ValueError("robustness.trials must be between 1 and 10000")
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

    @property
    def trials(self) -> int:
        return self.settings.trials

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
        return PRELIMINARY_LABEL


@dataclass(frozen=True, eq=False)
class PlacementComparison:
    """One robustness report per tested placement, in selection order."""

    reports: tuple[RobustnessReport, ...]
    settings: RobustnessSettings
    feasible_placements: int
    max_placements: int

    @property
    def runtime_s(self) -> float:
        return sum(report.runtime_s for report in self.reports)

    @property
    def passed(self) -> int:
        return sum(report.robust for report in self.reports)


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

    start = time.perf_counter()
    successes = 0
    reasons: dict[str, int] = {}
    for _ in range(settings.trials):
        base_offset = _offset(offset_rng, settings.base)
        part_offset = _offset(offset_rng, settings.part)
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
            collision_checker=collision_checker,
            collision_settings=collision_settings,
        )
        if result.feasible:
            successes += 1
            continue
        reason = result.failures[0].reason if result.failures else "unknown"
        reasons[reason] = reasons.get(reason, 0) + 1

    return RobustnessReport(
        settings=settings,
        base_pose=base_pose,
        successes=successes,
        failure_reasons=reasons,
        runtime_s=time.perf_counter() - start,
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
    )


def _offset(rng: np.random.Generator, ranges: PerturbationRanges) -> np.ndarray:
    xyz = rng.uniform(*zip(*ranges.xyz_m))
    rpy = np.radians(rng.uniform(*zip(*ranges.rpy_deg)))
    return transform(xyz, rpy)
