"""Small interface for process-specific tool and workpiece constraints.

The shared robotics engine owns kinematics, joint limits, path continuity,
collision, base placement and robustness. A process constraint adds one
question: does the tool pose satisfy this manufacturing process along the
workpiece?

A constraint works in a seam-local frame. It receives the seam positions,
unit travel tangents and outward surface normals in the part frame. It returns
candidate tool +Z axes (the torch or tool pointing direction), and it checks
actual tool +Z axes from forward kinematics against the same requirements.

Only the small set needed by welding is present today. Painting, drilling and
cutting can implement the same interface later without changing the solver.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

import numpy as np


@dataclass(frozen=True)
class ProcessViolation:
    """One waypoint where a process requirement is not met.

    ``reason`` is a short machine-readable code. ``detail`` is optional human
    text for direct callers and diagnostics.
    """

    index: int
    reason: str
    detail: str | None = None


@runtime_checkable
class ProcessConstraint(Protocol):
    """Requirements imposed on tool orientation relative to the workpiece."""

    name: str
    failure_reason: str

    def desired_axes(
        self,
        positions: np.ndarray,
        tangents: np.ndarray,
        normals: np.ndarray,
    ) -> np.ndarray:
        """Nominal tool +Z axes, shaped ``(N, 3)``, in the part frame."""

    def candidate_axes(
        self,
        positions: np.ndarray,
        tangents: np.ndarray,
        normals: np.ndarray,
        desired_axes: np.ndarray,
    ) -> np.ndarray:
        """Sampled acceptable tool +Z axes, shaped ``(N, M, 3)``."""

    def check(
        self,
        positions: np.ndarray,
        tangents: np.ndarray,
        normals: np.ndarray,
        tool_axes: np.ndarray,
        desired_axes: np.ndarray,
    ) -> tuple[ProcessViolation, ...]:
        """Check actual tool +Z axes, shaped ``(N, 3)``, at every waypoint."""

    def summary(self) -> str:
        """Short text for the command-line summary."""

    def describe(self) -> dict:
        """JSON-friendly settings record."""

    def conventions(self) -> dict:
        """JSON-friendly frame and angle convention record."""
