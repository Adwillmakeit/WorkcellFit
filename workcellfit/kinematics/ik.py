"""Inverse kinematics by damped least squares with restarts.

Analytic solutions for arms with a spherical wrist come later; the numeric
solver here is the general fallback and the reference the analytic branch will
be checked against. Restarts matter: a single seed routinely stalls in a local
minimum or against a joint limit, and silently returning that would make every
later feasibility verdict wrong in the optimistic direction.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.jacobian import jacobian_from_state
from workcellfit.robots.model import RobotModel
from workcellfit.transform import rotation_vector


@dataclass(frozen=True, eq=False)
class IKResult:
    """Outcome of one inverse kinematics query.

    ``success`` means both tolerances were met. ``pose_error`` is the combined
    residual (metres plus radians) of the best attempt, so a failed solve still
    reports how close it came.
    """

    success: bool
    q: np.ndarray
    position_error: float
    rotation_error: float
    iterations: int
    restarts: int

    @property
    def pose_error(self) -> float:
        return self.position_error + self.rotation_error


def _error(target: np.ndarray, state) -> tuple[np.ndarray, np.ndarray]:
    position_error = target[:3, 3] - state.position
    rotation_error = rotation_vector(target[:3, :3] @ state.rotation.T)
    return position_error, rotation_error


def inverse_kinematics(
    model: RobotModel,
    target: np.ndarray,
    seed: np.ndarray | None = None,
    *,
    tcp_offset: np.ndarray | None = None,
    margin_fraction: float = 0.05,
    max_iterations: int = 200,
    position_tolerance: float = 1e-6,
    rotation_tolerance: float = 1e-6,
    damping: float = 1e-3,
    max_step: float = 0.35,
    restarts: int = 10,
    rng: np.random.Generator | None = None,
) -> IKResult:
    """Solve for a configuration reaching ``target`` (a 4x4 pose in the base frame).

    ``margin_fraction`` keeps the answer inside the joint limits by that
    fraction of each joint's range, matching the plan's 5% default. Seeds that
    are themselves outside the margin are clipped.
    """
    target = np.asarray(target, dtype=float)
    if target.shape != (4, 4):
        raise ValueError("target must be a 4x4 pose")
    if model.dof == 0:
        raise ValueError("model has no movable joints")

    lower, upper = model.q_bounds(margin_fraction)
    endless = np.isinf(lower) | np.isinf(upper)
    rng = np.random.default_rng() if rng is None else rng

    best: IKResult | None = None
    attempts = max(1, restarts)
    for attempt in range(attempts):
        if attempt == 0 and seed is not None:
            q = np.clip(np.asarray(seed, dtype=float).reshape(-1), lower, upper)
        elif attempt == 0:
            q = np.zeros(model.dof)
            bounded = ~endless
            q[bounded] = (lower[bounded] + upper[bounded]) / 2.0
        else:
            # An unbounded joint cannot be sampled uniformly: numpy raises
            # "Range exceeds valid bounds" for an infinite interval.
            random = np.empty(model.dof)
            bounded = ~endless
            if bounded.any():
                random[bounded] = rng.uniform(lower[bounded], upper[bounded])
            if endless.any():
                random[endless] = rng.normal(0.0, 0.5, size=int(endless.sum()))
            q = random

        iterations = 0
        for iterations in range(1, max_iterations + 1):
            state = forward_kinematics(model, q, tcp_offset)
            position_error, rotation_error = _error(target, state)
            if (
                np.linalg.norm(position_error) <= position_tolerance
                and np.linalg.norm(rotation_error) <= rotation_tolerance
            ):
                break
            jacobian = jacobian_from_state(model, state)
            normal = jacobian @ jacobian.T + (damping**2) * np.eye(6)
            twist = np.concatenate((position_error, rotation_error))
            step = jacobian.T @ np.linalg.solve(normal, twist)
            largest = np.max(np.abs(step))
            if largest > max_step:
                step = step * (max_step / largest)
            q = np.clip(q + step, lower, upper)
            if np.linalg.norm(step) < 1e-12:
                break

        state = forward_kinematics(model, q, tcp_offset)
        position_error, rotation_error = _error(target, state)
        position_norm = float(np.linalg.norm(position_error))
        rotation_norm = float(np.linalg.norm(rotation_error))
        result = IKResult(
            success=position_norm <= position_tolerance
            and rotation_norm <= rotation_tolerance,
            q=q,
            position_error=position_norm,
            rotation_error=rotation_norm,
            iterations=iterations,
            restarts=attempt + 1,
        )
        if result.success:
            return result
        if best is None or result.pose_error < best.pose_error:
            best = result

    assert best is not None
    return best
