"""Weld seam as a ordered set of torch target frames.

A welding torch is rotationally symmetric about its own axis, so the process
constrains position and torch direction but not spin about that direction.
The seam therefore carries one target position and one nominal torch axis per
waypoint, and :meth:`Seam.frames` samples the free spin. That extra degree of
freedom is what turns six-joint reachability into a 5-DOF task (plan 6.2).

Only free spin is sampled here. The work-angle and travel-angle tolerance cone
is a later addition; until then a waypoint offers the nominal axis plus spin.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from workcellfit.transform import rot_about_axis

_Z = np.array([0.0, 0.0, 1.0])


def _frame_from_axis(axis: np.ndarray) -> np.ndarray:
    """Rotation whose local z is ``axis`` and whose x/y are deterministic.

    The seam does not care which way the torch's x axis points, so any stable
    pair perpendicular to ``axis`` will do. Taking the cross product with the
    world axis least aligned with ``axis`` keeps the result well conditioned.
    """
    reference = np.eye(3)[int(np.argmin(np.abs(axis)))]
    x = np.cross(reference, axis)
    x /= np.linalg.norm(x)
    y = np.cross(axis, x)
    return np.column_stack((x, y, axis))


@dataclass(frozen=True, eq=False)
class Seam:
    """Ordered torch targets in the part frame.

    ``positions`` is ``(N, 3)`` and ``torch_axis`` is either one direction
    shared by the whole seam or ``(N, 3)`` for a seam that turns. The torch
    frame's local z points along ``torch_axis``; ``spin_samples`` frames are
    spread evenly around it.
    """

    positions: np.ndarray
    torch_axis: np.ndarray
    spin_samples: int = 12

    def __post_init__(self) -> None:
        positions = np.asarray(self.positions, dtype=float)
        if positions.ndim != 2 or positions.shape[1] != 3 or positions.shape[0] == 0:
            raise ValueError("positions must be a non-empty (N, 3) array")
        axis = np.asarray(self.torch_axis, dtype=float)
        if axis.shape == (3,):
            axis = np.broadcast_to(axis, positions.shape).copy()
        elif axis.shape != positions.shape:
            raise ValueError("torch_axis must be (3,) or (N, 3)")
        norms = np.linalg.norm(axis, axis=1)
        if np.any(norms == 0.0):
            raise ValueError("torch_axis must be non-zero")
        if int(self.spin_samples) < 1:
            raise ValueError("spin_samples must be at least 1")
        object.__setattr__(self, "positions", positions)
        object.__setattr__(self, "torch_axis", axis / norms[:, None])
        object.__setattr__(self, "spin_samples", int(self.spin_samples))

    @property
    def n_waypoints(self) -> int:
        return len(self.positions)

    def frames(self, part_pose: np.ndarray | None = None) -> np.ndarray:
        """World-frame candidates, shaped ``(waypoints, spin_samples, 4, 4)``.

        ``part_pose`` places the part in the world; the default is identity.
        """
        part_pose = np.eye(4) if part_pose is None else np.asarray(part_pose, dtype=float)
        if part_pose.shape != (4, 4):
            raise ValueError("part_pose must be a 4x4 transform")

        spins = 2.0 * np.pi * np.arange(self.spin_samples) / self.spin_samples
        frames = np.zeros((self.n_waypoints, self.spin_samples, 4, 4))
        for index, (position, axis) in enumerate(zip(self.positions, self.torch_axis)):
            nominal = _frame_from_axis(axis)
            for sample, spin in enumerate(spins):
                local = np.eye(4)
                local[:3, :3] = nominal @ rot_about_axis(_Z, spin)
                local[:3, 3] = position
                frames[index, sample] = part_pose @ local
        return frames
