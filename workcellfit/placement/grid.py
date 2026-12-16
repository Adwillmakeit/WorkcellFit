"""Exhaustive base-pose grid, the search baseline of plan 6.4.

The grid spans x, y, z and yaw with a fixed step. It is deliberately the dumb
baseline: cheap, predictable, and the reference any later optimizer is measured
against. Every candidate is checked with :func:`evaluate_placement`, so a
candidate is only reported feasible if all of its waypoints pass.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterator

import numpy as np

from workcellfit.placement.feasibility import (
    PlacementCriteria,
    PlacementResult,
    evaluate_targets,
)

from workcellfit.robots.model import RobotModel
from workcellfit.tasks.seam import Seam
from workcellfit.transform import transform


def _axis_values(bounds, step: float, name: str) -> list[float]:
    low, high = (float(value) for value in bounds)
    if not np.isfinite(low) or not np.isfinite(high):
        raise ValueError(f"{name} bounds must be finite")
    if low > high:
        raise ValueError(f"{name} lower bound exceeds upper bound")
    count = int(np.floor((high - low) / step + 1e-9)) + 1
    return [low + index * step for index in range(count)]


@dataclass(frozen=True)
class BaseGrid:
    """Regular grid of base poses, in the units of the scenario file."""

    x_m: tuple[float, float]
    y_m: tuple[float, float]
    z_m: tuple[float, float]
    yaw_deg: tuple[float, float]
    step_m: float = 0.05
    step_yaw_deg: float = 15.0

    def __post_init__(self) -> None:
        if self.step_m <= 0.0 or self.step_yaw_deg <= 0.0:
            raise ValueError("grid steps must be positive")
        for name in ("x_m", "y_m", "z_m"):
            _axis_values(getattr(self, name), self.step_m, name)
        _axis_values(self.yaw_deg, self.step_yaw_deg, "yaw_deg")

    @property
    def count(self) -> int:
        return (
            len(_axis_values(self.x_m, self.step_m, "x_m"))
            * len(_axis_values(self.y_m, self.step_m, "y_m"))
            * len(_axis_values(self.z_m, self.step_m, "z_m"))
            * len(_axis_values(self.yaw_deg, self.step_yaw_deg, "yaw_deg"))
        )

    def poses(self) -> Iterator[np.ndarray]:
        """Yield base poses in grid order: x slowest, yaw fastest."""
        xs = _axis_values(self.x_m, self.step_m, "x_m")
        ys = _axis_values(self.y_m, self.step_m, "y_m")
        zs = _axis_values(self.z_m, self.step_m, "z_m")
        yaws = _axis_values(self.yaw_deg, self.step_yaw_deg, "yaw_deg")
        for x in xs:
            for y in ys:
                for z in zs:
                    for yaw in yaws:
                        yield transform((x, y, z), (0.0, 0.0, np.radians(yaw)))


def iter_placements(
    model: RobotModel,
    seam: Seam,
    grid: BaseGrid,
    *,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    seed: int = 0,
    stop_at_first_failure: bool = True,
    collision_checker=None,
    collision_settings=None,
) -> Iterator[PlacementResult]:
    """Yield one result per grid pose, in grid order, as each one finishes.

    The caller can show progress without waiting for the whole grid. ``seed``
    fixes the IK restart stream, so the same search is reproducible.
    """
    targets = seam.frames(part_pose)
    tool_validator = seam.tool_frame_validator(part_pose)
    rng = np.random.default_rng(seed)
    for base_pose in grid.poses():
        yield evaluate_targets(
            model,
            targets,
            base_pose,
            criteria=criteria,
            tcp_offset=tcp_offset,
            restarts=restarts,
            rng=rng,
            stop_at_first_failure=stop_at_first_failure,
            collision_checker=collision_checker,
            collision_settings=collision_settings,
            tool_validator=tool_validator,
        )


def search_placements(
    model: RobotModel,
    seam: Seam,
    grid: BaseGrid,
    *,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    seed: int = 0,
    stop_at_first_failure: bool = True,
    collision_checker=None,
    collision_settings=None,
) -> list[PlacementResult]:
    """Evaluate every grid pose and return one result per candidate.

    The returned list is in grid order and unfiltered; use
    ``[result for result in results if result.feasible]`` for the survivors.
    """
    return list(
        iter_placements(
            model,
            seam,
            grid,
            part_pose=part_pose,
            criteria=criteria,
            tcp_offset=tcp_offset,
            restarts=restarts,
            seed=seed,
            stop_at_first_failure=stop_at_first_failure,
            collision_checker=collision_checker,
            collision_settings=collision_settings,
        )
    )
