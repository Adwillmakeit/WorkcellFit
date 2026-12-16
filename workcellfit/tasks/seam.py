"""Weld seam as an ordered set of tool target frames.

A welding torch is rotationally symmetric about its own axis, so the process
constrains position and tool direction but not spin about that direction. The
seam carries one target position and one desired tool +Z axis per waypoint,
and :meth:`Seam.frames` samples the free spin. That extra degree of freedom is
what turns six-joint reachability into a 5-DOF task (plan 6.2).

Without a process constraint, the desired axis is fixed and only free spin is
sampled. With a process constraint, the constraint supplies sampled acceptable
tool axes inside its angular tolerances, and free spin is sampled around each
of them. The seam itself does not know welding angles; it only calls the small
:class:`workcellfit.processes.base.ProcessConstraint` interface.

Frame conventions:

- Seam positions and axes are in the part frame.
- The tool frame is the robot TCP after ``tcp_offset``. Its local ``+Z`` axis
  is the tool pointing direction.
- ``surface_normal`` is the outward normal of the workpiece. It is normalised
  and projected perpendicular to the seam tangent.
- The seam tangent points in the order of the waypoints (the travel direction).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Callable

import numpy as np

from workcellfit.transform import invert, rot_about_axis

if TYPE_CHECKING:
    from workcellfit.processes.base import ProcessConstraint, ProcessViolation

_Z = np.array([0.0, 0.0, 1.0])


def _frame_from_axis(axis: np.ndarray) -> np.ndarray:
    """Rotation whose local z is ``axis`` and whose x/y are deterministic.

    The seam does not care which way the tool's x axis points, so any stable
    pair perpendicular to ``axis`` will do. Taking the cross product with the
    world axis least aligned with ``axis`` keeps the result well conditioned.
    """
    reference = np.eye(3)[int(np.argmin(np.abs(axis)))]
    x = np.cross(reference, axis)
    x /= np.linalg.norm(x)
    y = np.cross(axis, x)
    return np.column_stack((x, y, axis))


def _seam_tangents(positions: np.ndarray) -> np.ndarray:
    """Unit travel tangent at every waypoint, in waypoint order."""
    if len(positions) < 2:
        raise ValueError("a process constraint needs at least two seam waypoints")
    segments = np.diff(positions, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    if np.any(lengths < 1e-12):
        raise ValueError("seam waypoints must not repeat the same point")
    unit = segments / lengths[:, None]
    tangents = np.zeros_like(positions)
    tangents[0] = unit[0]
    tangents[-1] = unit[-1]
    for index in range(1, len(positions) - 1):
        blend = unit[index - 1] + unit[index]
        norm = float(np.linalg.norm(blend))
        if norm < 1e-9:
            raise ValueError(
                f"seam reverses direction by 180 degrees at waypoint {index}"
            )
        tangents[index] = blend / norm
    return tangents


def _project_normals(normals: np.ndarray, tangents: np.ndarray) -> np.ndarray:
    """Normalise surface normals and make them perpendicular to the tangent."""
    projected = normals - np.sum(normals * tangents, axis=1)[:, None] * tangents
    lengths = np.linalg.norm(projected, axis=1)
    if np.any(lengths < 1e-9):
        raise ValueError("surface_normal must not be parallel to the seam tangent")
    return projected / lengths[:, None]


@dataclass(frozen=True, eq=False)
class Seam:
    """Ordered tool targets in the part frame.

    ``positions`` is ``(N, 3)`` and ``torch_axis`` is either one direction
    shared by the whole seam or ``(N, 3)`` for a seam that turns. The tool
    frame's local z points along ``torch_axis``; ``spin_samples`` frames are
    spread evenly around it.

    When ``process`` is given, ``surface_normal`` is required and the process
    supplies the sampled acceptable tool axes. ``torch_axis`` may then be
    omitted, in which case the process derives the desired axes from the seam
    geometry. If ``torch_axis`` is given, it is the explicit desired axis.
    """

    positions: np.ndarray
    torch_axis: np.ndarray | None = None
    spin_samples: int = 12
    surface_normal: np.ndarray | None = None
    process: "ProcessConstraint | None" = None
    _tangents: np.ndarray = field(init=False, repr=False)
    _explicit_axis: bool = field(init=False, repr=False, default=False)

    def __post_init__(self) -> None:
        positions = np.asarray(self.positions, dtype=float)
        if positions.ndim != 2 or positions.shape[1] != 3 or positions.shape[0] == 0:
            raise ValueError("positions must be a non-empty (N, 3) array")
        if int(self.spin_samples) < 1:
            raise ValueError("spin_samples must be at least 1")
        object.__setattr__(self, "positions", positions)
        object.__setattr__(self, "spin_samples", int(self.spin_samples))

        if self.process is None:
            if self.torch_axis is None:
                raise ValueError("torch_axis is required when no process is set")
            axis = self._normalise_axis(self.torch_axis, positions.shape[0])
            object.__setattr__(self, "torch_axis", axis)
            object.__setattr__(self, "_explicit_axis", True)
            if self.surface_normal is not None:
                normal = self._normalise_axis(
                    self.surface_normal, positions.shape[0], "surface_normal"
                )
                object.__setattr__(self, "surface_normal", normal)
            return

        if self.surface_normal is None:
            raise ValueError("surface_normal is required when a process is set")
        tangents = _seam_tangents(positions)
        normals = self._normalise_axis(
            self.surface_normal, positions.shape[0], "surface_normal"
        )
        normals = _project_normals(normals, tangents)
        object.__setattr__(self, "_tangents", tangents)
        object.__setattr__(self, "surface_normal", normals)

        if self.torch_axis is None:
            axis = np.asarray(
                self.process.desired_axes(positions, tangents, normals), dtype=float
            )
            axis = self._normalise_axis(axis, positions.shape[0])
            explicit = False
        else:
            axis = self._normalise_axis(self.torch_axis, positions.shape[0])
            explicit = True
        object.__setattr__(self, "torch_axis", axis)
        object.__setattr__(self, "_explicit_axis", explicit)

    @staticmethod
    def _normalise_axis(value, count: int, name: str = "torch_axis") -> np.ndarray:
        axis = np.asarray(value, dtype=float)
        if axis.shape == (3,):
            axis = np.broadcast_to(axis, (count, 3)).copy()
        elif axis.shape != (count, 3):
            raise ValueError(f"{name} must be (3,) or (N, 3)")
        norms = np.linalg.norm(axis, axis=1)
        if np.any(norms == 0.0):
            raise ValueError(f"{name} must be non-zero")
        return axis / norms[:, None]

    @property
    def n_waypoints(self) -> int:
        return len(self.positions)

    @property
    def tangents(self) -> np.ndarray | None:
        """Unit travel tangents when a process constraint is active."""
        if self.process is None:
            return None
        return self._tangents.copy()

    @property
    def desired_axis_explicit(self) -> bool:
        """True when ``torch_axis`` was given instead of derived by a process."""
        return bool(self._explicit_axis)

    def frames(self, part_pose: np.ndarray | None = None) -> np.ndarray:
        """World-frame candidates, shaped ``(waypoints, samples, 4, 4)``.

        Without a process, ``samples`` is ``spin_samples``. With a process,
        ``samples`` is the number of sampled acceptable tool axes times
        ``spin_samples``. ``part_pose`` places the part in the world; the
        default is identity.
        """
        part_pose = np.eye(4) if part_pose is None else np.asarray(part_pose, dtype=float)
        if part_pose.shape != (4, 4):
            raise ValueError("part_pose must be a 4x4 transform")

        if self.process is None:
            axes = self.torch_axis[:, None, :]
        else:
            assert self.surface_normal is not None
            axes = np.asarray(
                self.process.candidate_axes(
                    self.positions,
                    self._tangents,
                    self.surface_normal,
                    self.torch_axis,
                ),
                dtype=float,
            )
            if axes.ndim != 3 or axes.shape[0] != self.n_waypoints or axes.shape[2] != 3:
                raise ValueError("process candidate_axes must return (N, M, 3)")
            if axes.shape[1] == 0:
                raise ValueError("process returned no candidate tool axes")
            norms = np.linalg.norm(axes, axis=2)
            if np.any(norms == 0.0):
                raise ValueError("process returned a zero tool axis")
            axes = axes / norms[:, :, None]

        spins = 2.0 * np.pi * np.arange(self.spin_samples) / self.spin_samples
        count = axes.shape[1] * self.spin_samples
        frames = np.zeros((self.n_waypoints, count, 4, 4))
        for index, (position, axis_set) in enumerate(zip(self.positions, axes)):
            column = 0
            for axis in axis_set:
                nominal = _frame_from_axis(axis)
                for spin in spins:
                    local = np.eye(4)
                    local[:3, :3] = nominal @ rot_about_axis(_Z, spin)
                    local[:3, 3] = position
                    frames[index, column] = part_pose @ local
                    column += 1
        return frames

    def check_tool_frames(
        self,
        tool_poses_world: np.ndarray,
        part_pose: np.ndarray | None = None,
        indices=None,
    ) -> tuple["ProcessViolation", ...]:
        """Check actual world TCP poses against the process.

        ``tool_poses_world`` is shaped ``(N, 4, 4)`` and is the TCP pose in the
        world frame (``base_pose @ forward_kinematics(...).tcp``). The tool's
        local +Z axis is compared with the process requirements in the part
        frame. ``indices`` selects a subset of seam waypoints for a partial
        grid check; the returned violations keep their seam waypoint indices.
        """
        if self.process is None:
            return ()
        from workcellfit.processes.base import ProcessViolation

        poses = np.asarray(tool_poses_world, dtype=float)
        if indices is None:
            selected = np.arange(self.n_waypoints)
            if poses.shape != (self.n_waypoints, 4, 4):
                raise ValueError("tool_poses_world must be (waypoints, 4, 4)")
        else:
            selected = np.asarray(indices, dtype=int).reshape(-1)
            if poses.shape != (len(selected), 4, 4):
                raise ValueError("tool_poses_world must match the selected waypoints")
        part_pose = np.eye(4) if part_pose is None else np.asarray(part_pose, dtype=float)
        if part_pose.shape != (4, 4):
            raise ValueError("part_pose must be a 4x4 transform")
        into_part = invert(part_pose)
        local = np.array([into_part @ pose for pose in poses])
        assert self.surface_normal is not None
        violations = self.process.check(
            local[:, :3, 3],
            self._tangents[selected],
            self.surface_normal[selected],
            local[:, :3, 2],
            self.torch_axis[selected],
        )
        return tuple(
            ProcessViolation(
                index=int(selected[violation.index]),
                reason=violation.reason,
                detail=violation.detail,
            )
            for violation in violations
        )

    def tool_frame_validator(
        self, part_pose: np.ndarray | None = None
    ) -> Callable[..., tuple["ProcessViolation", ...]] | None:
        """Callback for the solver, or ``None`` when no process is active."""
        if self.process is None:
            return None

        def validate(tool_poses_world: np.ndarray, indices=None):
            return self.check_tool_frames(tool_poses_world, part_pose, indices)

        return validate
