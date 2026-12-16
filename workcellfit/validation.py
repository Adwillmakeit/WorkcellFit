"""Dense path-continuity check: re-check a placement on a finer seam.

``pathik`` decides continuity at the waypoints it is given. Between two
waypoints the controller interpolates joint angles, so the tool can leave the
seam even when both waypoints are fine. A sparse seam can therefore pass a
placement that a real seam would reject.

This module makes the seam denser and runs the same path-continuous check
again:

1. :func:`densify` inserts ``dense_factor - 1`` intermediate waypoints on each
   segment. Positions are linear, the torch axis is interpolated and
   normalised.
2. The denser seam is checked with :func:`workcellfit.pathik.evaluate_path`,
   with its own IK random stream, so it is a second, independent run. Any
   process constraint on the seam is kept and re-sampled from the dense
   tangents and surface normals.
3. When the dense path exists, the module measures how far the tool strays
   from the straight chord between two dense waypoints while the joints move
   linearly. A large deviation is a warning that the waypoint spacing is too
   coarse for a process that must keep the tool on the seam.

A pass is evidence at a finer resolution, not a proof. The tool can still leave
the seam between the dense samples, the free spin is still sampled, and
collision is still not checked (PROJECT.md 16.4).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.pathik import (
    DEFAULT_MAX_JOINT_JUMP,
    continuous_mask,
    evaluate_path,
    joint_deltas,
)
from workcellfit.placement import PlacementCriteria, WaypointFailure
from workcellfit.robots.model import RobotModel
from workcellfit.robustness import select_placements
from workcellfit.tasks import Seam
from workcellfit.transform import invert

DENSE_LABEL = "dense path-continuity check (sampled, not a proof)"
DENSE_NOTE = (
    "A pass means a path exists at this waypoint spacing, not at every "
    "spacing. Collision is still not checked."
)
DEFAULT_DENSE_FACTOR = 2
_INTERIOR_FRACTIONS = (0.25, 0.5, 0.75)


@dataclass(frozen=True)
class ValidationSettings:
    """How finely to re-check a placement, and how many placements to test."""

    dense_factor: int = DEFAULT_DENSE_FACTOR
    max_placements: int = 3
    max_tool_deviation_m: float | None = None

    def __post_init__(self) -> None:
        if not 2 <= int(self.dense_factor) <= 20:
            raise ValueError("validation.dense_factor must be between 2 and 20")
        if not 1 <= int(self.max_placements) <= 100:
            raise ValueError("validation.max_placements must be between 1 and 100")
        if self.max_tool_deviation_m is not None:
            if not np.isfinite(self.max_tool_deviation_m) or not self.max_tool_deviation_m > 0.0:
                raise ValueError("validation.max_tool_deviation_m must be positive")
        object.__setattr__(self, "dense_factor", int(self.dense_factor))
        object.__setattr__(self, "max_placements", int(self.max_placements))


def densify(seam: Seam, factor: int = DEFAULT_DENSE_FACTOR) -> Seam:
    """The same seam with ``factor - 1`` extra waypoints on every segment.

    The ends are kept. The torch axis is interpolated linearly and normalised.
    If two axes are opposite, the linear blend passes through zero, so the
    start axis is repeated instead of dividing by zero.
    """
    if int(factor) != factor or factor < 2:
        raise ValueError("dense factor must be a whole number of at least 2")
    factor = int(factor)
    positions = np.asarray(seam.positions, dtype=float)
    axes = np.asarray(seam.torch_axis, dtype=float)
    if len(positions) < 2:
        return Seam(
            positions.copy(),
            axes.copy(),
            spin_samples=seam.spin_samples,
            surface_normal=None if seam.surface_normal is None else seam.surface_normal.copy(),
            process=seam.process,
        )

    normals = None if seam.surface_normal is None else np.asarray(seam.surface_normal, dtype=float)
    dense_positions = [positions[0]]
    dense_axes = [axes[0]]
    dense_normals = [] if normals is not None else None
    if dense_normals is not None:
        dense_normals.append(normals[0])
    for index in range(len(positions) - 1):
        start, end = positions[index], positions[index + 1]
        axis_start, axis_end = axes[index], axes[index + 1]
        normal_start = normal_end = None
        if normals is not None:
            normal_start, normal_end = normals[index], normals[index + 1]
        for step in range(1, factor + 1):
            fraction = step / factor
            dense_positions.append(start + fraction * (end - start))
            blend = axis_start + fraction * (axis_end - axis_start)
            norm = float(np.linalg.norm(blend))
            dense_axes.append(axis_start if norm < 1e-9 else blend / norm)
            if dense_normals is not None:
                normal_blend = normal_start + fraction * (normal_end - normal_start)
                normal_norm = float(np.linalg.norm(normal_blend))
                dense_normals.append(
                    normal_start if normal_norm < 1e-9 else normal_blend / normal_norm
                )
    # With a process and a derived nominal axis, regenerate the desired axes
    # from the denser tangent and normal. An explicit torch_axis is interpolated.
    dense_torch_axis = None if (
        seam.process is not None and not seam.desired_axis_explicit
    ) else np.array(dense_axes)
    return Seam(
        np.array(dense_positions),
        dense_torch_axis,
        spin_samples=seam.spin_samples,
        surface_normal=None if dense_normals is None else np.array(dense_normals),
        process=seam.process,
    )


@dataclass(frozen=True, eq=False)
class DenseResult:
    """Outcome of the dense check for one base pose.

    ``rejected_by`` is ``None`` on a pass, ``"path"`` when the denser seam has
    no continuous path, and ``"tool_deviation"`` when the path exists but the
    tool leaves the seam chord by more than the configured limit. The deviation
    is measured at the interior of each dense segment while the joints move
    linearly; it is a sampled value, not a worst case.
    """

    base_pose: np.ndarray
    sparse_waypoints: int
    dense_waypoints: int
    dense_factor: int
    feasible: bool
    pass_rate: float
    rejection: WaypointFailure | None
    rejected_by: str | None
    max_joint_step: float | None
    max_tool_deviation_m: float | None
    max_tool_angle_deg: float | None
    runtime_s: float
    required_pass_rate: float = 1.0

    @property
    def verdict(self) -> str:
        return "pass" if self.feasible else "fail"

    @property
    def label(self) -> str:
        return DENSE_LABEL


@dataclass(frozen=True, eq=False)
class DenseValidation:
    """One dense report per tested placement, in selection order."""

    reports: tuple[DenseResult, ...]
    settings: ValidationSettings
    feasible_placements: int

    @property
    def passed(self) -> int:
        return sum(report.feasible for report in self.reports)

    @property
    def runtime_s(self) -> float:
        return sum(report.runtime_s for report in self.reports)


def _tool_deviation(
    model: RobotModel,
    q_path: tuple[np.ndarray, ...],
    frames: np.ndarray,
    tcp_offset: np.ndarray | None,
) -> tuple[float, float]:
    """Largest tool departure from the seam chord between dense waypoints.

    ``frames`` holds the dense torch frames in the base frame. The joints are
    interpolated linearly from one waypoint configuration to the next, which is
    what a controller does between two points. The reference tool position is
    the straight chord between the two waypoints, and the reference axis is the
    interpolated torch axis: on a curved seam this is a local approximation.
    """
    wrap = continuous_mask(model)
    worst_position = 0.0
    worst_angle = 0.0
    for index in range(len(q_path) - 1):
        start = np.asarray(q_path[index], dtype=float)
        # The same wrapping rule as pathik uses for its joint steps.
        delta = joint_deltas(q_path[index + 1], start, wrap)
        start_position = frames[index][:3, 3]
        end_position = frames[index + 1][:3, 3]
        start_axis = frames[index][:3, 2]
        end_axis = frames[index + 1][:3, 2]
        for fraction in _INTERIOR_FRACTIONS:
            state = forward_kinematics(model, start + fraction * delta, tcp_offset)
            reference = start_position + fraction * (end_position - start_position)
            worst_position = max(
                worst_position, float(np.linalg.norm(state.position - reference))
            )
            blend = start_axis + fraction * (end_axis - start_axis)
            norm = float(np.linalg.norm(blend))
            if norm < 1e-9:
                continue
            cosine = float(np.clip(state.rotation[:, 2] @ (blend / norm), -1.0, 1.0))
            worst_angle = max(worst_angle, math.degrees(math.acos(cosine)))
    return worst_position, worst_angle


def check_dense(
    model: RobotModel,
    seam: Seam,
    base_pose: np.ndarray,
    *,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    dense_factor: int = DEFAULT_DENSE_FACTOR,
    max_tool_deviation_m: float | None = None,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
    seed: int = 0,
    collision_checker=None,
    collision_settings=None,
) -> DenseResult:
    """Re-check one base pose on a denser seam, then measure tool deviation."""
    if max_tool_deviation_m is not None and not max_tool_deviation_m > 0.0:
        raise ValueError("max_tool_deviation_m must be positive")
    base_pose = np.asarray(base_pose, dtype=float)
    if base_pose.shape != (4, 4):
        raise ValueError("base_pose must be a 4x4 transform")

    dense = densify(seam, dense_factor)
    start = time.perf_counter()
    path = evaluate_path(
        model,
        dense,
        base_pose,
        part_pose=part_pose,
        criteria=criteria,
        tcp_offset=tcp_offset,
        restarts=restarts,
        max_joint_jump=max_joint_jump,
        seeds_per_layer=seeds_per_layer,
        rng=np.random.default_rng(seed),
        collision_checker=collision_checker,
        collision_settings=collision_settings,
    )
    if not path.feasible or path.q_path is None:
        result = DenseResult(
            base_pose=base_pose,
            sparse_waypoints=seam.n_waypoints,
            dense_waypoints=dense.n_waypoints,
            dense_factor=int(dense_factor),
            feasible=False,
            pass_rate=path.pass_rate,
            rejection=path.failures[0] if path.failures else None,
            rejected_by="path",
            max_joint_step=path.max_joint_step,
            max_tool_deviation_m=None,
            max_tool_angle_deg=None,
            runtime_s=time.perf_counter() - start,
            required_pass_rate=criteria.required_waypoint_pass_rate,
        )
        return result

    # The spin samples differ only in the x/y axes of the torch frame, so the
    # first sample carries the position and the torch axis for the whole
    # waypoint.
    frames = (invert(base_pose) @ dense.frames(part_pose))[:, 0]
    deviation, angle = _tool_deviation(model, path.q_path, frames, tcp_offset)
    rejected = (
        max_tool_deviation_m is not None and deviation > max_tool_deviation_m
    )
    return DenseResult(
        base_pose=base_pose,
        sparse_waypoints=seam.n_waypoints,
        dense_waypoints=dense.n_waypoints,
        dense_factor=int(dense_factor),
        feasible=not rejected,
        pass_rate=1.0,
        rejection=None,
        rejected_by="tool_deviation" if rejected else None,
        max_joint_step=path.max_joint_step,
        max_tool_deviation_m=deviation,
        max_tool_angle_deg=angle,
        runtime_s=time.perf_counter() - start,
        required_pass_rate=criteria.required_waypoint_pass_rate,
    )


def run_dense_validation(
    model: RobotModel,
    seam: Seam,
    results,
    *,
    settings: ValidationSettings,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
    seed: int = 0,
    collision_checker=None,
    collision_settings=None,
) -> DenseValidation:
    """Dense-check up to ``settings.max_placements`` feasible placements.

    The pool is the feasible grid output; when it is larger than the cap, a
    seeded sample is used and kept in grid order, as in the robustness test.
    """
    placements = select_placements(results, settings.max_placements, seed)
    reports = tuple(
        check_dense(
            model,
            seam,
            placement,
            part_pose=part_pose,
            criteria=criteria,
            tcp_offset=tcp_offset,
            restarts=restarts,
            dense_factor=settings.dense_factor,
            max_tool_deviation_m=settings.max_tool_deviation_m,
            max_joint_jump=max_joint_jump,
            seeds_per_layer=seeds_per_layer,
            seed=seed,
            collision_checker=collision_checker,
            collision_settings=collision_settings,
        )
        for placement in placements
    )
    return DenseValidation(
        reports=reports,
        settings=settings,
        feasible_placements=sum(result.feasible for result in results),
    )
