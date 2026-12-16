"""Path-continuous IK: a layered graph and dynamic programming (plan 6.3).

Per-point reachability is not enough. A placement can reach every waypoint
individually and still be useless, because the arm would have to flip a joint
between two waypoints. This module solves that:

1. For each waypoint, collect the inverse-kinematics solutions of every spin
   sample. Seeds come from the previous layer first, so the solver tends to
   return the branch that continues the previous pose.
2. Join solutions on neighbouring waypoints when the largest joint change is
   within ``max_joint_jump``. The edge cost is the joint-space distance.
3. Find the cheapest chain through the layers by dynamic programming.

A path is continuous only when every waypoint connects to the waypoint before
it, so path mode always needs a 100% pass rate. ``solve_path`` rejects a lower
``required_waypoint_pass_rate`` instead of reporting a partial path as
feasible.

If a layer has no solution, the failure reason is ``unreachable`` or
``joint_limit``, as in the per-point check. If a layer has solutions but no
legal edge crosses from the previous layer, the reason is ``discontinuous``:
the arm can reach both waypoints, but not in one continuous motion.

A layer is a sample of the solutions, not all of them: the free spin is a
finite grid, so the solver can miss a configuration between two frames. A
failure therefore means "no path at this spin resolution", not "no physical
path" (PROJECT.md 16.9).

Collision is checked when a checker is supplied, at the waypoints and at
sampled states between them. That check is sampled, not continuous
(PROJECT.md 16.4).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from workcellfit.collision.scene import PathCheckSettings
from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.ik import inverse_kinematics
from workcellfit.kinematics.jacobian import jacobian_from_state
from workcellfit.kinematics.manipulability import yoshikawa

from workcellfit.placement.feasibility import (
    DISCONTINUOUS,
    JOINT_LIMIT,
    ORIENTATION,
    UNREACHABLE,
    PlacementCriteria,
    WaypointFailure,
    joint_margin,
    max_reach,
)
from workcellfit.robots.model import RobotModel
from workcellfit.tasks.seam import Seam
from workcellfit.transform import invert

DEFAULT_MAX_JOINT_JUMP = np.radians(40.0)


@dataclass(frozen=True, eq=False)
class PathResult:
    """Outcome of the path-continuous check for one base pose.

    ``q_path`` is the chosen configuration at every waypoint, or ``None``
    when the check did not reach the last waypoint. ``max_joint_step`` is the
    largest single joint change along the chosen path, in radians.

    ``pass_rate`` is the fraction of waypoints reached before the check
    stopped, so on a failure it is a lower bound: the remaining waypoints were
    never tried.
    """

    base_pose: np.ndarray
    pass_rate: float
    failures: tuple[WaypointFailure, ...]
    q_path: tuple[np.ndarray, ...] | None
    max_joint_step: float | None
    reach_margin: float | None
    joint_margin: float | None
    min_manipulability: float | None
    required_pass_rate: float = 1.0
    continuous: bool = False
    collision_checked: bool = False
    collisions: tuple[str, ...] = ()
    collision_settings: PathCheckSettings | None = None
    collision_samples: int = 0
    collision_refined_samples: int = 0
    min_clearance: float | None = None
    closest_pair: str | None = None

    @property
    def feasible(self) -> bool:
        if self.collision_checked and self.collisions:
            return False
        if self.failures:
            return False
        return (
            self.continuous
            and self.pass_rate >= self.required_pass_rate - 1e-12
        )


def continuous_mask(model: RobotModel) -> np.ndarray:
    """True for each joint that may wrap freely, in ``q`` order.

    Only joints declared ``continuous`` wrap. An infinite limit alone is not
    enough: a prismatic joint with infinite limits must not be wrapped by
    2*pi metres, and an ordinary revolute joint at its own limit must not be
    wrapped at all.
    """
    return np.array(
        [joint.kind == "continuous" for joint in model.movable_joints], dtype=bool
    )


def joint_deltas(later, earlier, wrap: np.ndarray) -> np.ndarray:
    """Joint change from ``earlier`` to ``later``, wrapped where ``wrap``."""
    delta = np.asarray(later, dtype=float) - np.asarray(earlier, dtype=float)
    if np.any(wrap):
        delta = np.where(wrap, (delta + np.pi) % (2.0 * np.pi) - np.pi, delta)
    return delta


def _same_configuration(
    a: np.ndarray, b: np.ndarray, wrap: np.ndarray, tolerance: float = 1e-6
) -> bool:
    """True when two joint vectors describe the same pose up to full turns."""
    return bool(np.max(np.abs(joint_deltas(a, b, wrap))) <= tolerance)


def _add_unique(store: list[np.ndarray], q: np.ndarray, wrap: np.ndarray) -> None:
    if not any(_same_configuration(q, existing, wrap) for existing in store):
        store.append(q)


def _layer(
    model: RobotModel,
    frames: np.ndarray,
    seeds: list[np.ndarray],
    *,
    criteria: PlacementCriteria,
    tcp_offset: np.ndarray | None,
    restarts: int,
    rng: np.random.Generator,
    wrap: np.ndarray,
    collision_checker=None,
    base_pose=None,
    process_active: bool = False,
) -> tuple[list[np.ndarray], bool, bool, list[str]]:
    """Distinct valid solutions found at one waypoint, and whether some missed the margin.

    This is not every solution of the waypoint: each call makes at most one IK
    result per seed per spin sample, so the layer holds at most
    ``spin_samples * (len(seeds) + 1)`` configurations.
    """
    found: list[np.ndarray] = []
    limited = False
    collision_limited = False
    collisions: list[str] = []
    for frame in frames:
        for seed in [None, *seeds]:
            result = inverse_kinematics(
                model,
                frame,
                seed=seed,
                tcp_offset=tcp_offset,
                margin_fraction=0.0,
                restarts=restarts,
                rng=rng,
            )
            if not result.success:
                continue
            if not model.within_limits(result.q, criteria.joint_limit_margin):
                limited = True
                continue
            if collision_checker is not None:
                if base_pose is None or np.allclose(
                    base_pose, np.eye(4), atol=1e-12
                ):
                    state_collisions = collision_checker.check_q(result.q, tcp_offset)
                else:
                    state_collisions = collision_checker.check_q(
                        result.q, tcp_offset, base_pose=base_pose
                    )
                if state_collisions:
                    collision_limited = True
                    collisions.extend(state_collisions)
                    continue
            _add_unique(found, result.q, wrap)
    return found, limited, collision_limited, collisions


def _advance(
    previous: np.ndarray,
    previous_costs: np.ndarray,
    current: np.ndarray,
    *,
    wrap: np.ndarray,
    max_joint_jump: float,
) -> tuple[np.ndarray, np.ndarray] | None:
    """One dynamic-programming step from one layer to the next.

    Returns ``(costs, parents)`` for the nodes of ``current``, or ``None``
    when no legal edge reaches any of them. A node that only an unreachable
    (infinite-cost) node can reach keeps cost ``inf`` and parent ``-1``, so a
    later backtrack cannot pass through it.
    """
    previous = np.asarray(previous, dtype=float)
    current = np.asarray(current, dtype=float)
    deltas = joint_deltas(current[None, :, :], previous[:, None, :], wrap)
    steps = np.abs(deltas).max(axis=2)
    distances = np.linalg.norm(deltas, axis=2)
    total = np.where(steps <= max_joint_jump, previous_costs[:, None] + distances, np.inf)
    parent = np.argmin(total, axis=0)
    costs = total[parent, np.arange(len(current))]
    live = np.isfinite(costs)
    if not live.any():
        return None
    return costs, np.where(live, parent, -1)


def _reached_metrics(
    model: RobotModel, q_path: list[np.ndarray], tcp_offset: np.ndarray | None
) -> tuple[float | None, float, float, float]:
    """Metrics of a whole chain, all computed at the tool, not the flange.

    The reach normaliser is :func:`max_reach`, which uses the model's own tool,
    because a per-query offset has no cached maximum.
    """
    reach = max_reach(model)
    states = [forward_kinematics(model, q, tcp_offset) for q in q_path]
    radii = [float(np.linalg.norm(state.position)) for state in states]
    reach_margin = min(radius / reach for radius in radii) if reach > 0.0 else None
    limit_margin = min(joint_margin(model, q) for q in q_path)
    manipulability = min(
        yoshikawa(jacobian_from_state(model, state)) for state in states
    )
    wrap = continuous_mask(model)
    steps = [
        float(np.max(np.abs(joint_deltas(later, earlier, wrap))))
        for earlier, later in zip(q_path, q_path[1:])
    ]
    return reach_margin, limit_margin, manipulability, max(steps, default=0.0)


def solve_path(
    model: RobotModel,
    targets: np.ndarray,
    base_pose: np.ndarray,
    *,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    rng: np.random.Generator | None = None,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
    collision_checker=None,
    collision_settings: PathCheckSettings | None = None,
    tool_validator=None,
    process_active: bool = False,
) -> PathResult:
    """Find the cheapest continuous chain of IK solutions through ``targets``.

    ``targets`` is ``(waypoints, spin_samples, 4, 4)`` in world coordinates.
    ``max_joint_jump`` is the largest allowed change of any single joint
    between two neighbouring waypoints, in radians. ``criteria`` must ask for
    every waypoint: a path needs all of them.
    """
    targets = np.asarray(targets, dtype=float)
    if targets.ndim != 4 or targets.shape[2:] != (4, 4) or targets.shape[0] == 0:
        raise ValueError("targets must be (waypoints, samples, 4, 4)")
    base_pose = np.asarray(base_pose, dtype=float)
    if base_pose.shape != (4, 4):
        raise ValueError("base_pose must be a 4x4 transform")
    if not max_joint_jump > 0.0:
        raise ValueError("max_joint_jump must be positive")
    if int(seeds_per_layer) < 0:
        raise ValueError("seeds_per_layer must not be negative")
    if criteria.required_waypoint_pass_rate < 1.0 - 1e-12:
        raise ValueError(
            "path mode needs criteria.required_waypoint_pass_rate = 1.0: "
            "a continuous path must connect every waypoint"
        )

    rng = np.random.default_rng(0) if rng is None else rng
    into_base = invert(base_pose)
    wrap = continuous_mask(model)

    collision_checked = collision_checker is not None
    early_collisions: list[str] = []

    layers: list[list[np.ndarray]] = []
    costs: list[np.ndarray] = []
    parents: list[np.ndarray] = []

    for index, frames in enumerate(targets):
        seeds: list[np.ndarray] = []
        if costs:
            previous_costs = costs[-1]
            live = np.flatnonzero(np.isfinite(previous_costs))
            ordered = live[np.argsort(previous_costs[live])]
            seeds = [
                layers[-1][int(position)] for position in ordered[: max(0, int(seeds_per_layer))]
            ]
        solutions, limited, collision_limited, layer_collisions = _layer(
            model,
            into_base @ frames,
            seeds,
            criteria=criteria,
            tcp_offset=tcp_offset,
            restarts=restarts,
            rng=rng,
            wrap=wrap,
            collision_checker=collision_checker,
            base_pose=base_pose,
            process_active=process_active,
        )
        early_collisions.extend(layer_collisions)
        if not solutions:
            if collision_limited and not limited:
                reason = "collision"
            elif limited:
                reason = JOINT_LIMIT
            elif collision_limited:
                reason = "collision"
            elif process_active:
                # Only process-valid tool frames were offered at this waypoint.
                reason = ORIENTATION
            else:
                reason = UNREACHABLE
            return PathResult(
                base_pose=base_pose,
                pass_rate=index / len(targets),
                failures=(WaypointFailure(index, reason),),
                q_path=None,
                max_joint_step=None,
                reach_margin=None,
                joint_margin=None,
                min_manipulability=None,
                required_pass_rate=criteria.required_waypoint_pass_rate,
                collision_checked=collision_checked,
                collisions=tuple(dict.fromkeys(early_collisions)),
            )
        layers.append(solutions)

        if index == 0:
            costs.append(np.zeros(len(solutions)))
            parents.append(np.full(len(solutions), -1, dtype=int))
            continue

        step = _advance(
            np.array(layers[-2]),
            costs[-1],
            np.array(solutions),
            wrap=wrap,
            max_joint_jump=max_joint_jump,
        )
        if step is None:
            return PathResult(
                base_pose=base_pose,
                pass_rate=index / len(targets),
                failures=(WaypointFailure(index, DISCONTINUOUS),),
                q_path=None,
                max_joint_step=None,
                reach_margin=None,
                joint_margin=None,
                min_manipulability=None,
                required_pass_rate=criteria.required_waypoint_pass_rate,
                collision_checked=collision_checked,
                collisions=tuple(dict.fromkeys(early_collisions)),
            )
        layer_costs, parent = step
        costs.append(layer_costs)
        parents.append(parent)

    final = costs[-1]
    live = np.flatnonzero(np.isfinite(final))
    # Every step keeps at least one finite node, so this cannot be empty.
    assert live.size > 0
    position = int(live[np.argmin(final[live])])

    q_path: list[np.ndarray] = [layers[-1][position]]
    for index in range(len(layers) - 1, 0, -1):
        position = int(parents[index][position])
        q_path.append(layers[index - 1][position])
    q_path.reverse()

    if tool_validator is not None:
        states = [forward_kinematics(model, q, tcp_offset) for q in q_path]
        tool_poses = np.array([base_pose @ state.tcp for state in states])
        violations = tool_validator(tool_poses)
        if violations:
            first_reason: dict[int, str] = {}
            for violation in violations:
                first_reason.setdefault(int(violation.index), violation.reason)
            failures = tuple(
                WaypointFailure(index, first_reason[index])
                for index in sorted(first_reason)
            )
            return PathResult(
                base_pose=base_pose,
                pass_rate=(len(q_path) - len(failures)) / len(q_path),
                failures=failures,
                q_path=None,
                max_joint_step=None,
                reach_margin=None,
                joint_margin=None,
                min_manipulability=None,
                required_pass_rate=criteria.required_waypoint_pass_rate,
                collision_checked=collision_checked,
            )

    reach_margin, limit_margin, manipulability, max_step = _reached_metrics(
        model, q_path, tcp_offset
    )
    collision_report = None
    if collision_checked and collision_checker is not None:
        states = [forward_kinematics(model, q, tcp_offset) for q in q_path]
        # q_path lets the checker sample between the waypoints too, so a
        # collision in the middle of a move is not missed. The report also
        # says how many states were checked and how close they came.
        if np.allclose(base_pose, np.eye(4), atol=1e-12):
            collision_report = collision_checker.check_path_report(
                states,
                q_path=q_path,
                tcp_offset=tcp_offset,
                settings=collision_settings,
            )
        else:
            collision_report = collision_checker.check_path_report(
                states,
                q_path=q_path,
                tcp_offset=tcp_offset,
                settings=collision_settings,
                base_pose=base_pose,
            )
        path_collisions = collision_report.labels
    else:
        path_collisions = []
    return PathResult(
        base_pose=base_pose,
        pass_rate=1.0,
        failures=(),
        q_path=tuple(q_path),
        max_joint_step=max_step,
        reach_margin=reach_margin,
        joint_margin=limit_margin,
        min_manipulability=manipulability,
        required_pass_rate=criteria.required_waypoint_pass_rate,
        continuous=True,
        collision_checked=collision_checked,
        collisions=tuple(dict.fromkeys(path_collisions)),
        collision_settings=collision_settings,
        collision_samples=(
            0 if collision_report is None else collision_report.samples_checked
        ),
        collision_refined_samples=(
            0 if collision_report is None else collision_report.refined_samples
        ),
        min_clearance=(
            None if collision_report is None else collision_report.min_clearance
        ),
        closest_pair=(
            None if collision_report is None else collision_report.closest_pair
        ),
    )


def evaluate_path(
    model: RobotModel,
    seam: Seam,
    base_pose: np.ndarray,
    *,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    rng: np.random.Generator | None = None,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
    collision_checker=None,
    collision_settings: PathCheckSettings | None = None,
) -> PathResult:
    """Run the path-continuous check for one base pose and one seam."""
    return solve_path(
        model,
        seam.frames(part_pose),
        base_pose,
        criteria=criteria,
        tcp_offset=tcp_offset,
        restarts=restarts,
        rng=rng,
        max_joint_jump=max_joint_jump,
        seeds_per_layer=seeds_per_layer,
        collision_checker=collision_checker,
        collision_settings=collision_settings,
        tool_validator=seam.tool_frame_validator(part_pose),
        process_active=seam.process is not None,
    )
