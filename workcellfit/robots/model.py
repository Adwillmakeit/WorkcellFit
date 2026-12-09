"""Robot description: a serial kinematic chain.

Only the kinematic data is modelled here. Meshes, visuals and collision
geometry are not loaded. Collision checking is not implemented yet; it will
read the URDF separately through PyBullet, which is an optional extra.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

MOVABLE_KINDS = ("revolute", "continuous", "prismatic")
JOINT_KINDS = MOVABLE_KINDS + ("fixed",)


@dataclass(frozen=True, eq=False)
class Joint:
    """One joint of a serial chain, with its nominal zero-pose transform.

    ``origin`` maps the parent link frame to this joint's frame at zero
    displacement. ``axis`` is the joint axis expressed in that same frame.
    For fixed joints the axis is unused and both limits are ``None``.
    """

    name: str
    kind: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float | None = None
    upper: float | None = None

    def __post_init__(self) -> None:
        if self.kind not in JOINT_KINDS:
            raise ValueError(f"joint {self.name!r}: unsupported kind {self.kind!r}")
        origin = np.asarray(self.origin, dtype=float)
        if origin.shape != (4, 4):
            raise ValueError(f"joint {self.name!r}: origin must be 4x4")
        object.__setattr__(self, "origin", origin)
        axis = np.asarray(self.axis, dtype=float).reshape(3)
        norm = np.linalg.norm(axis)
        if self.kind != "fixed":
            if norm == 0.0:
                raise ValueError(f"joint {self.name!r}: axis must be non-zero")
            axis = axis / norm
        object.__setattr__(self, "axis", axis)
        if self.kind in ("revolute", "prismatic"):
            if self.lower is None or self.upper is None:
                raise ValueError(f"joint {self.name!r}: {self.kind} joint needs a range")
            if self.lower > self.upper:
                raise ValueError(f"joint {self.name!r}: lower exceeds upper")

    @property
    def movable(self) -> bool:
        return self.kind in MOVABLE_KINDS

    @property
    def span(self) -> float:
        if self.lower is None or self.upper is None:
            return float("inf")
        return self.upper - self.lower


@dataclass(eq=False)
class RobotModel:
    """A serial chain from ``base_link`` to ``tip_link`` plus a tool offset."""

    name: str
    joints: tuple[Joint, ...]
    base_link: str = "base_link"
    tip_link: str = "tool0"
    tcp: np.ndarray = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        self.joints = tuple(self.joints)
        if self.tcp is None:
            self.tcp = np.eye(4)
        self.tcp = np.asarray(self.tcp, dtype=float)
        if self.tcp.shape != (4, 4):
            raise ValueError("tcp must be a 4x4 transform")

    @property
    def dof(self) -> int:
        return sum(1 for joint in self.joints if joint.movable)

    @property
    def movable_joints(self) -> tuple[Joint, ...]:
        return tuple(joint for joint in self.joints if joint.movable)

    def movable_mask(self) -> np.ndarray:
        return np.array([joint.movable for joint in self.joints], dtype=bool)

    def q_bounds(self, margin_fraction: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        """Joint limits shrunk inward by ``margin_fraction`` of each joint's range.

        Section 16.3 of the project plan sets the default margin at 5% of range.
        Continuous joints are unbounded and stay that way.
        """
        if not 0.0 <= margin_fraction < 0.5:
            raise ValueError("margin_fraction must be in [0, 0.5)")
        lower = np.zeros(self.dof)
        upper = np.zeros(self.dof)
        for index, joint in enumerate(self.movable_joints):
            if joint.lower is None or joint.upper is None:
                lower[index], upper[index] = -np.inf, np.inf
                continue
            inset = margin_fraction * (joint.upper - joint.lower)
            lower[index] = joint.lower + inset
            upper[index] = joint.upper - inset
        return lower, upper

    def clip(self, q: np.ndarray, margin_fraction: float = 0.0) -> np.ndarray:
        lower, upper = self.q_bounds(margin_fraction)
        return np.clip(np.asarray(q, dtype=float), lower, upper)

    def within_limits(self, q: np.ndarray, margin_fraction: float = 0.0) -> bool:
        lower, upper = self.q_bounds(margin_fraction)
        q = np.asarray(q, dtype=float).reshape(-1)
        return bool(np.all(q >= lower - 1e-12) and np.all(q <= upper + 1e-12))
