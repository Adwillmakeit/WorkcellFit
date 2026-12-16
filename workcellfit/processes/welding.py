"""Welding work-angle and travel-angle constraints.

Coordinate-frame conventions (all vectors are in the part frame unless noted):

- ``T`` is the unit seam tangent in the direction of travel. Reversing the
  order of the seam waypoints reverses ``T``.
- ``N`` is the outward surface normal. It is projected perpendicular to ``T``
  and normalised. It points from the material into the free space above the
  joint.
- ``L = N x T`` is the lateral axis. ``T``, ``L`` and ``N`` form a
  right-handed orthonormal frame.
- The tool frame is the robot's TCP frame after ``tcp_offset``. Its local
  ``+Z`` axis points from the torch body toward the workpiece. The torch is
  treated as rotationally symmetric about that axis, so free spin about ``+Z``
  is still sampled by :class:`workcellfit.tasks.seam.Seam`.
- The reference direction at zero work and travel angle is ``-N``, straight
  into the workpiece.
- Work angle: signed angle from ``-N`` toward ``+L`` in the plane perpendicular
  to ``T``. Positive work angle tilts the torch toward ``+L``.
- Travel angle: signed angle from ``-N`` toward ``+T`` in the plane
  perpendicular to ``L``. Positive travel angle tilts the torch toward the
  direction of travel.
- For angles ``a`` and ``b``, the tool axis is proportional to
  ``-N + tan(a) L + tan(b) T``. Both angles must stay inside (-90, 90) degrees.

These signs are conventions, not claims about a welding code or a real torch.
Change the sign of a nominal angle to tilt the other way. The straight-down
reference, surface normal and seam direction are explicit scenario inputs.

A tolerance is a symmetric half-width around the desired axis. The acceptable
axes are sampled on a finite angular grid. A pass means the sampled tool axes
meet the angle limits; it is not a continuous proof over every angle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from workcellfit.processes.base import ProcessViolation

ORIENTATION = "orientation"
# Numerical slack of 0.0001 degree. IK stops at a rotation residual of 1e-6 rad
# (about 0.00006 degree), so an exact tolerance boundary can land just outside
# a stricter check. This slack is far below any meaningful welding tolerance.
_EPS_DEG = 1e-4
_AXIS_EPS = 1e-9


def _unit_vectors(vectors, where: str) -> np.ndarray:
    array = np.asarray(vectors, dtype=float)
    if array.ndim == 1:
        array = array.reshape(1, 3)
    if array.ndim != 2 or array.shape[1] != 3:
        raise ValueError(f"{where} must be vectors of length 3")
    norms = np.linalg.norm(array, axis=1)
    if np.any(norms < _AXIS_EPS):
        raise ValueError(f"{where} must be non-zero")
    return array / norms[:, None]


def seam_basis(
    tangents: np.ndarray, normals: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Orthonormal travel ``T``, lateral ``L = N x T`` and outward normal ``N``.

    The input normal is projected perpendicular to the tangent. A normal
    parallel to the seam tangent has no defined seam frame and is rejected.
    """
    t = _unit_vectors(tangents, "tangent")
    n = _unit_vectors(normals, "surface normal")
    if t.shape != n.shape:
        raise ValueError("tangent and surface normal need the same waypoint count")
    projected = n - np.sum(n * t, axis=1)[:, None] * t
    lengths = np.linalg.norm(projected, axis=1)
    if np.any(lengths < _AXIS_EPS):
        raise ValueError("surface normal must not be parallel to the seam tangent")
    n = projected / lengths[:, None]
    lateral = np.cross(n, t)
    lengths = np.linalg.norm(lateral, axis=1)
    if np.any(lengths < _AXIS_EPS):
        raise ValueError("cannot build a lateral axis from tangent and surface normal")
    return t, lateral / lengths[:, None], n


def axes_from_angles(
    tangents: np.ndarray,
    normals: np.ndarray,
    work_angle_deg,
    travel_angle_deg,
) -> np.ndarray:
    """Tool +Z axes for work/travel angles, using the documented convention."""
    t, lateral, n = seam_basis(tangents, normals)
    work = np.radians(np.asarray(work_angle_deg, dtype=float))
    travel = np.radians(np.asarray(travel_angle_deg, dtype=float))
    work = np.broadcast_to(work, (len(t),))
    travel = np.broadcast_to(travel, (len(t),))
    limit = np.radians(90.0) - 1e-9
    if np.any(np.abs(work) >= limit) or np.any(np.abs(travel) >= limit):
        raise ValueError("work and travel angles must stay inside (-90, 90) degrees")
    axes = -n + np.tan(work)[:, None] * lateral + np.tan(travel)[:, None] * t
    lengths = np.linalg.norm(axes, axis=1)
    if np.any(lengths < _AXIS_EPS):
        raise ValueError("work and travel angles do not define a valid tool axis")
    return axes / lengths[:, None]


def angles_from_axes(
    tangents: np.ndarray,
    normals: np.ndarray,
    axes: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Work and travel angles in degrees for arbitrary tool +Z axes."""
    t, lateral, n = seam_basis(tangents, normals)
    a = _unit_vectors(axes, "tool axis")
    if t.shape != a.shape:
        raise ValueError("tangent and tool axis need the same waypoint count")
    inward = -np.sum(a * n, axis=1)
    work = np.degrees(np.arctan2(np.sum(a * lateral, axis=1), inward))
    travel = np.degrees(np.arctan2(np.sum(a * t, axis=1), inward))
    return work, travel


def _angle_values(nominal: float, tolerance: float, step: float | None) -> list[float]:
    """Nominal first, then the sampled tolerance levels in a stable order."""
    if tolerance <= 0.0:
        return [float(nominal)]
    low, high = nominal - tolerance, nominal + tolerance
    if step is None:
        return [float(nominal), float(low), float(high)]
    values = {round(float(nominal), 12), round(float(low), 12), round(float(high), 12)}
    count = int(math.ceil(tolerance / step - 1e-12))
    for index in range(1, count + 1):
        for value in (nominal - index * step, nominal + index * step):
            if low - 1e-9 <= value <= high + 1e-9:
                values.add(round(float(min(high, max(low, value))), 12))
    ordered = sorted(values, key=lambda value: (abs(value - nominal), value))
    return ordered


@dataclass(frozen=True)
class WeldingConstraint:
    """Configurable welding work-angle and travel-angle limits.

    ``work_angle_deg`` and ``travel_angle_deg`` are the nominal desired angles.
    They may be omitted only when the seam supplies explicit desired torch
    axes; in that case the desired axis sets the centre of each tolerance.
    A tolerance is a symmetric half-width around that centre.
    """

    work_angle_deg: float | None = None
    travel_angle_deg: float | None = None
    work_tolerance_deg: float = 0.0
    travel_tolerance_deg: float = 0.0
    angle_step_deg: float | None = None
    name: str = "welding"
    failure_reason: str = ORIENTATION

    def __post_init__(self) -> None:
        if self.name != "welding":
            raise ValueError("welding process name must be 'welding'")
        if (self.work_angle_deg is None) != (self.travel_angle_deg is None):
            raise ValueError(
                "work_angle_deg and travel_angle_deg must be given together"
            )
        for label, value in (
            ("work_angle_deg", self.work_angle_deg),
            ("travel_angle_deg", self.travel_angle_deg),
        ):
            if value is not None:
                if not math.isfinite(value):
                    raise ValueError(f"{label} must be finite")
                if abs(value) >= 90.0:
                    raise ValueError(f"{label} must be inside (-90, 90) degrees")
        for label, value in (
            ("work_tolerance_deg", self.work_tolerance_deg),
            ("travel_tolerance_deg", self.travel_tolerance_deg),
        ):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{label} must be finite and non-negative")
        if self.work_angle_deg is not None:
            for nominal, tolerance, label in (
                (self.work_angle_deg, self.work_tolerance_deg, "work"),
                (self.travel_angle_deg, self.travel_tolerance_deg, "travel"),
            ):
                if abs(nominal) + tolerance >= 90.0:
                    raise ValueError(
                        f"{label} angle range must stay inside (-90, 90) degrees"
                    )
        if self.angle_step_deg is not None:
            if not math.isfinite(self.angle_step_deg) or self.angle_step_deg <= 0.0:
                raise ValueError("angle_step_deg must be finite and positive")
            if self.angle_step_deg > 45.0:
                raise ValueError("angle_step_deg must be at most 45 degrees")
        object.__setattr__(self, "work_angle_deg", self.work_angle_deg)
        object.__setattr__(self, "travel_angle_deg", self.travel_angle_deg)
        object.__setattr__(self, "work_tolerance_deg", float(self.work_tolerance_deg))
        object.__setattr__(self, "travel_tolerance_deg", float(self.travel_tolerance_deg))
        if self.angle_step_deg is not None:
            object.__setattr__(self, "angle_step_deg", float(self.angle_step_deg))

    def desired_axes(
        self,
        positions: np.ndarray,
        tangents: np.ndarray,
        normals: np.ndarray,
    ) -> np.ndarray:
        if self.work_angle_deg is None or self.travel_angle_deg is None:
            raise ValueError(
                "welding needs nominal work_angle_deg and travel_angle_deg "
                "when seam.torch_axis is not set"
            )
        positions = np.asarray(positions, dtype=float)
        count = len(positions)
        return axes_from_angles(
            tangents,
            normals,
            np.full(count, self.work_angle_deg),
            np.full(count, self.travel_angle_deg),
        )

    def _centres(self, tangents, normals, desired_axes) -> tuple[np.ndarray, np.ndarray]:
        desired = _unit_vectors(desired_axes, "desired torch axis")
        if desired.shape[0] != len(_unit_vectors(tangents, "tangent")):
            raise ValueError("desired torch axes must match the waypoint count")
        t, lateral, n = seam_basis(tangents, normals)
        inward = -np.sum(desired * n, axis=1)
        if np.any(inward <= _AXIS_EPS):
            index = int(np.argmax(inward <= _AXIS_EPS))
            raise ValueError(
                f"desired torch axis at waypoint {index} points away from the "
                "workpiece; the torch +Z axis must point against surface_normal"
            )
        work, travel = angles_from_axes(t, normals, desired)
        if np.any(np.abs(work) >= 90.0 - _EPS_DEG) or np.any(
            np.abs(travel) >= 90.0 - _EPS_DEG
        ):
            raise ValueError("desired torch axis has an undefined work or travel angle")
        if np.any(np.abs(work) + self.work_tolerance_deg >= 90.0) or np.any(
            np.abs(travel) + self.travel_tolerance_deg >= 90.0
        ):
            raise ValueError(
                "desired torch axis tolerance range must stay inside (-90, 90) degrees"
            )
        return work, travel

    def candidate_axes(
        self,
        positions: np.ndarray,
        tangents: np.ndarray,
        normals: np.ndarray,
        desired_axes: np.ndarray,
    ) -> np.ndarray:
        positions = np.asarray(positions, dtype=float)
        count = len(positions)
        centre_work, centre_travel = self._centres(
            tangents, normals, desired_axes
        )
        work_sets = [
            _angle_values(float(centre_work[i]), self.work_tolerance_deg, self.angle_step_deg)
            for i in range(count)
        ]
        travel_sets = [
            _angle_values(
                float(centre_travel[i]), self.travel_tolerance_deg, self.angle_step_deg
            )
            for i in range(count)
        ]
        per_waypoint = len(work_sets[0]) * len(travel_sets[0])
        axes = np.zeros((count, per_waypoint, 3))
        for index in range(count):
            column = 0
            for work in work_sets[index]:
                for travel in travel_sets[index]:
                    axes[index, column] = axes_from_angles(
                        tangents[index : index + 1],
                        normals[index : index + 1],
                        work,
                        travel,
                    )[0]
                    column += 1
        return axes

    def check(
        self,
        positions: np.ndarray,
        tangents: np.ndarray,
        normals: np.ndarray,
        tool_axes: np.ndarray,
        desired_axes: np.ndarray,
    ) -> tuple[ProcessViolation, ...]:
        centre_work, centre_travel = self._centres(
            tangents, normals, desired_axes
        )
        tool = _unit_vectors(tool_axes, "tool axis")
        if len(tool) != len(centre_work):
            raise ValueError("tool axes must match the waypoint count")
        work, travel = angles_from_axes(tangents, normals, tool)
        t, lateral, n = seam_basis(tangents, normals)
        inward = -np.sum(tool * n, axis=1)
        violations: list[ProcessViolation] = []
        for index in range(len(tool)):
            work_error = abs(float(work[index] - centre_work[index]))
            travel_error = abs(float(travel[index] - centre_travel[index]))
            if inward[index] <= _AXIS_EPS:
                detail = (
                    f"waypoint {index}: torch axis points away from the workpiece "
                    f"(tool -N dot = {float(inward[index]):.6f})"
                )
            elif work_error > self.work_tolerance_deg + _EPS_DEG:
                detail = (
                    f"waypoint {index}: work angle {work[index]:.4f} deg is outside "
                    f"{centre_work[index]:.4f} +/- {self.work_tolerance_deg:.4f} deg"
                )
            elif travel_error > self.travel_tolerance_deg + _EPS_DEG:
                detail = (
                    f"waypoint {index}: travel angle {travel[index]:.4f} deg is "
                    f"outside {centre_travel[index]:.4f} +/- "
                    f"{self.travel_tolerance_deg:.4f} deg"
                )
            else:
                continue
            violations.append(
                ProcessViolation(index=index, reason=self.failure_reason, detail=detail)
            )
        return tuple(violations)

    def summary(self) -> str:
        if self.work_angle_deg is None:
            centre = "desired torch axis from seam"
        else:
            centre = (
                f"work angle {self.work_angle_deg:g} deg, "
                f"travel angle {self.travel_angle_deg:g} deg"
            )
        step = (
            "nominal and tolerance bounds"
            if self.angle_step_deg is None
            else f"step {self.angle_step_deg:g} deg"
        )
        return (
            f"{centre}; tolerances +/- {self.work_tolerance_deg:g} deg work, "
            f"+/- {self.travel_tolerance_deg:g} deg travel; sampled at {step}"
        )

    def describe(self) -> dict:
        return {
            "type": self.name,
            "work_angle_deg": self.work_angle_deg,
            "travel_angle_deg": self.travel_angle_deg,
            "work_tolerance_deg": self.work_tolerance_deg,
            "travel_tolerance_deg": self.travel_tolerance_deg,
            "angle_step_deg": self.angle_step_deg,
        }

    def conventions(self) -> dict:
        return {
            "part_frame": (
                "All axes below are in the part frame. Seam positions are "
                "transformed by part.pose."
            ),
            "seam_frame": (
                "T is the unit travel tangent; N is the outward surface normal "
                "projected perpendicular to T; L = N x T; (T, L, N) is right-handed."
            ),
            "tool_axis": (
                "The tool frame is the TCP after tcp_offset. Local +Z points from "
                "the torch body toward the workpiece."
            ),
            "reference_axis": "-N (straight into the workpiece).",
            "work_angle": (
                "Signed angle from -N toward +L in the plane perpendicular to T; "
                "positive tilts toward +L."
            ),
            "travel_angle": (
                "Signed angle from -N toward +T in the plane perpendicular to L; "
                "positive tilts toward the travel direction."
            ),
            "tolerance": (
                "Symmetric half-width around the desired axis; candidate axes are "
                "sampled on a finite angular grid, not continuously."
            ),
            "reversed_seam": (
                "Reversing waypoint order reverses T and L, so the same signed "
                "travel and work angles mirror the torch about N."
            ),
        }
