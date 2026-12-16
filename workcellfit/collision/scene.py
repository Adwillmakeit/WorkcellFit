"""Scene-level collision checking.

A scene combines a robot's collision model with a set of obstacles (fixtures
and the workpiece) and decides, for one robot configuration, whether any
pair of bodies overlaps. Intended tool contact is handled by ignoring
collisions between a named tool link and an obstacle that declares
``allow_tool_contact``.

Path checks do not stop at the waypoints. A controller moves the joints
between two waypoints, so the arm can pass through an obstacle even when both
ends are clear. :meth:`CollisionChecker.check_path_report` inserts joint-space
samples between neighbouring waypoints and checks those too.

Two sampling modes share one code path:

* **uniform** (``adaptive=False``): every segment is split into steps of at
  most ``resolution`` radians, capped at ``max_samples``. This is the original
  behaviour.
* **adaptive** (the default): the same uniform pass runs first. Intervals are
  then refined near an obstacle (minimum clearance at or below
  ``clearance_threshold``), around a collision, or where the sample cap left a
  step larger than ``resolution``. The finest step is ``min_resolution`` and
  the number of rounds is ``max_refinements``.

The result is still a sample. Adaptive refinement moves the samples toward the
places where a collision is most likely; it does not prove that no collision
exists between two samples. Never describe it as continuous collision
detection.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Iterable, Iterator

import numpy as np

from workcellfit.collision.gjk import gjk_distance
from workcellfit.collision.robot import RobotCollisionModel
from workcellfit.kinematics.fk import KinematicState, forward_kinematics
from workcellfit.robots.model import RobotModel

# Largest joint change between two interpolated states, in radians
# (0.10 rad is about 5.7 degrees).
INTERPOLATION_STEP_RAD = 0.10
MAX_INTERPOLATED_SAMPLES = 20
# Finest joint step that adaptive refinement will produce.
MIN_REFINEMENT_STEP_RAD = 0.01
MAX_REFINEMENTS = 4
# A state closer than this to any body is treated as a reason to look again.
CLEARANCE_PROXIMITY_M = 0.02


@dataclass(frozen=True)
class PathCheckSettings:
    """Sampling settings for one path-collision check.

    ``resolution`` is the wanted joint step. ``max_samples`` caps the number
    of interior states per segment, so a long move is sampled more coarsely
    than the resolution asks. ``min_resolution`` is the finest step that
    adaptive refinement may reach, and ``max_refinements`` the number of
    refinement rounds. ``clearance_threshold`` is the distance below which a
    sample is treated as close enough to refine around.
    """

    resolution: float = INTERPOLATION_STEP_RAD
    max_samples: int = MAX_INTERPOLATED_SAMPLES
    adaptive: bool = True
    min_resolution: float = MIN_REFINEMENT_STEP_RAD
    max_refinements: int = MAX_REFINEMENTS
    clearance_threshold: float = CLEARANCE_PROXIMITY_M

    def __post_init__(self) -> None:
        if not self.resolution > 0.0:
            raise ValueError("resolution must be positive")
        if int(self.max_samples) < 1:
            raise ValueError("max_samples must be at least 1")
        if not self.min_resolution > 0.0:
            raise ValueError("min_resolution must be positive")
        if self.min_resolution > self.resolution + 1e-12:
            raise ValueError("min_resolution must not exceed resolution")
        if int(self.max_refinements) < 0:
            raise ValueError("max_refinements must not be negative")
        if self.clearance_threshold < 0.0:
            raise ValueError("clearance_threshold must not be negative")

    def describe(self) -> str:
        """Short stable text for the CLI, the export and the page."""
        mode = "adaptive" if self.adaptive else "uniform"
        return (
            f"{mode}, resolution {self.resolution:.3f} rad, "
            f"max {self.max_samples} samples, "
            f"min resolution {self.min_resolution:.3f} rad"
        )


@dataclass(frozen=True, eq=False)
class Obstacle:
    """A fixed body in the world frame."""

    name: str
    vertices: np.ndarray
    ignore_links: frozenset[str] = frozenset()

    def __post_init__(self) -> None:
        vertices = np.asarray(self.vertices, dtype=float)
        if vertices.ndim != 2 or vertices.shape[1] != 3:
            raise ValueError(f"obstacle {self.name!r}: vertices must be (N, 3)")
        object.__setattr__(self, "vertices", vertices)


@dataclass(frozen=True)
class PathCollision:
    """One colliding pair, and where along the path it was found.

    ``segment`` is ``None`` for a waypoint state (a collision on the waypoint
    itself). Otherwise it is the index of the left waypoint, ``fraction``
    says how far the sample is between waypoint ``segment`` and waypoint
    ``segment + 1`` (0.0 to 1.0), and ``sample`` is the 1-based position of
    that sample among the interior samples of the segment. ``sample`` is
    ``None`` for a waypoint collision.
    """

    pair: str
    segment: int | None = None
    fraction: float = 0.0
    sample: int | None = None

    @property
    def intermediate(self) -> bool:
        return self.segment is not None

    @property
    def label(self) -> str:
        """Stable text used by the export and the page."""
        if self.segment is None:
            return self.pair
        return (
            f"{self.pair} (between waypoints "
            f"{self.segment + 1} and {self.segment + 2})"
        )


@dataclass(frozen=True)
class PathCheckReport:
    """Collisions plus what the sampler actually did.

    ``samples_checked`` counts every robot state checked, waypoints included.
    ``interior_samples`` counts only the states between waypoints, and
    ``refined_samples`` the part of those that adaptive refinement added.
    ``min_clearance`` is the smallest distance seen (``None`` when the robot
    has no body to measure against), with ``closest_pair`` naming that pair.
    """

    collisions: tuple[PathCollision, ...] = ()
    settings: PathCheckSettings = field(default_factory=PathCheckSettings)
    waypoints: int = 0
    segments: int = 0
    samples_checked: int = 0
    interior_samples: int = 0
    refined_samples: int = 0
    min_clearance: float | None = None
    closest_pair: str | None = None

    @property
    def labels(self) -> list[str]:
        return [event.label for event in self.collisions]


@dataclass(frozen=True)
class _Sample:
    """What one checked state showed."""

    collisions: tuple[str, ...]
    clearance: float
    closest: str | None = None


@dataclass
class CollisionChecker:
    """Check one robot configuration against itself and its scene."""

    model: RobotModel
    robot: RobotCollisionModel
    obstacles: tuple[Obstacle, ...] = ()
    self_collision: bool = True
    margin: float = 0.0
    tool_links: frozenset[str] = frozenset({"wrist_3_link"})

    def _place_state(
        self, state: KinematicState, base_pose
    ) -> KinematicState:
        """Express a base-frame state in the world frame of ``base_pose``."""
        base = np.asarray(base_pose, dtype=float)
        if base.shape != (4, 4):
            raise ValueError("base_pose must be a 4x4 transform")
        if np.allclose(base, np.eye(4), atol=1e-12):
            return state
        placed = replace(
            state,
            link_frames=base @ state.link_frames,
        )
        if hasattr(state, "tcp"):
            placed = replace(placed, tcp=base @ state.tcp)
        return placed

    def _pair_distances(self, state: KinematicState) -> Iterator[tuple[str, float]]:
        """Yield ``(pair_name, distance)`` for every pair that is checked.

        A pair is skipped when it touches on purpose (an ignored tool link) or
        when it is two neighbouring links, whose hulls always touch.
        """
        shapes = self.robot.world_shapes(state)
        seen: set[str] = set()

        if self.self_collision:
            for i in range(len(shapes)):
                for j in range(i + 1, len(shapes)):
                    name_i, verts_i, frame_i = shapes[i]
                    name_j, verts_j, frame_j = shapes[j]
                    if abs(frame_i - frame_j) <= 1:
                        continue
                    pair = f"self:{name_i}-{name_j}"
                    if pair in seen:
                        continue
                    seen.add(pair)
                    yield pair, gjk_distance(verts_i, verts_j)

        for obstacle in self.obstacles:
            for name, verts, _frame in shapes:
                if name in obstacle.ignore_links:
                    continue
                pair = f"{obstacle.name}:{name}"
                if pair in seen:
                    continue
                seen.add(pair)
                yield pair, gjk_distance(verts, obstacle.vertices)

    def check_state(
        self, state: KinematicState, base_pose=None
    ) -> list[str]:
        """Return the list of colliding pair names; empty means collision-free.

        ``base_pose`` places the base-frame link frames in the world frame.
        Without it the robot base sits at the world origin.
        """
        if base_pose is not None:
            state = self._place_state(state, base_pose)
        return [
            pair
            for pair, distance in self._pair_distances(state)
            if distance <= self.margin + 1e-9
        ]

    def min_clearance(
        self, state: KinematicState, base_pose=None
    ) -> tuple[float, str | None]:
        """Smallest distance in the scene, and the pair that owns it."""
        if base_pose is not None:
            state = self._place_state(state, base_pose)
        best = math.inf
        closest: str | None = None
        for pair, distance in self._pair_distances(state):
            if distance < best:
                best = float(distance)
                closest = pair
        return (best, closest) if closest is not None else (math.inf, None)

    def check_q(self, q, tcp_offset=None, base_pose=None) -> list[str]:
        state = forward_kinematics(self.model, q, tcp_offset)
        return self.check_state(state, base_pose=base_pose)

    def _joint_delta(self, start, end) -> np.ndarray:
        """Joint change, wrapped for joints that turn freely.

        A continuous joint can go from 3.1 rad to -3.1 rad in 0.08 rad of
        motion. Without wrapping the straight line would sweep the wrong way
        through most of a turn.
        """
        delta = np.asarray(end, dtype=float) - np.asarray(start, dtype=float)
        for index, joint in enumerate(self.model.movable_joints):
            if joint.kind == "continuous":
                delta[index] = (delta[index] + np.pi) % (2.0 * np.pi) - np.pi
        return delta

    def _inspect(self, q: np.ndarray, tcp_offset, base_pose=None) -> _Sample:
        """Check one configuration and remember both hit pairs and clearance."""
        state = forward_kinematics(self.model, q, tcp_offset)
        if base_pose is None:
            collisions = tuple(self.check_state(state))
            clearance, pair = self.min_clearance(state)
        else:
            collisions = tuple(self.check_state(state, base_pose=base_pose))
            clearance, pair = self.min_clearance(state, base_pose=base_pose)
        return _Sample(collisions=collisions, clearance=clearance, closest=pair)

    def check_path_report(
        self,
        states: Iterable[KinematicState],
        *,
        q_path: Iterable[np.ndarray] | None = None,
        tcp_offset: np.ndarray | None = None,
        settings: PathCheckSettings | None = None,
        resolution: float = INTERPOLATION_STEP_RAD,
        max_samples: int = MAX_INTERPOLATED_SAMPLES,
        adaptive: bool = True,
        min_resolution: float = MIN_REFINEMENT_STEP_RAD,
        max_refinements: int = MAX_REFINEMENTS,
        clearance_threshold: float = CLEARANCE_PROXIMITY_M,
        segment_offset: int = 0,
        base_pose=None,
    ) -> PathCheckReport:
        """Check waypoints and the moves between them, with sampling details.

        ``q_path`` holds the joint configuration that produced each state. Only
        when it is given can the moves between waypoints be sampled.
        ``segment_offset`` shifts the waypoint numbers in the label, so a
        segment taken from the middle of a longer seam keeps its real numbers.
        ``base_pose`` places the robot base in the world frame of the scene.
        """
        if settings is None:
            settings = PathCheckSettings(
                resolution=resolution,
                max_samples=max_samples,
                adaptive=adaptive,
                min_resolution=min_resolution,
                max_refinements=max_refinements,
                clearance_threshold=clearance_threshold,
            )
        states = list(states)

        raw: list[tuple[str, int | None, float]] = []
        seen_labels: set[str] = set()
        checked = 0
        interior_total = 0
        refined_total = 0
        best_clearance = math.inf
        closest_pair: str | None = None

        def remember_clearance(clearance: float, pair: str | None) -> None:
            nonlocal best_clearance, closest_pair
            if pair is not None and clearance < best_clearance:
                best_clearance = float(clearance)
                closest_pair = pair

        def add(pair: str, segment: int | None, fraction: float) -> None:
            label = (
                pair
                if segment is None
                else f"{pair} (between waypoints "
                f"{segment + segment_offset + 1} and "
                f"{segment + segment_offset + 2})"
            )
            if label in seen_labels:
                return
            seen_labels.add(label)
            raw.append((pair, segment, fraction))

        waypoint_samples: list[_Sample] = []
        for state in states:
            if base_pose is None:
                collisions = self.check_state(state)
                clearance, pair = self.min_clearance(state)
            else:
                collisions = self.check_state(state, base_pose=base_pose)
                clearance, pair = self.min_clearance(state, base_pose=base_pose)
            waypoint_samples.append(_Sample(tuple(collisions), clearance, pair))
            checked += 1
            remember_clearance(clearance, pair)
            for pair_name in collisions:
                add(pair_name, None, 0.0)

        if q_path is None or len(states) < 2:
            return PathCheckReport(
                collisions=tuple(self._events(raw, {})),
                settings=settings,
                waypoints=len(states),
                segments=0,
                samples_checked=checked,
                interior_samples=0,
                refined_samples=0,
                min_clearance=None if closest_pair is None else best_clearance,
                closest_pair=closest_pair,
            )

        path = [np.asarray(q, dtype=float) for q in q_path]
        if len(path) != len(states):
            raise ValueError("q_path and states must have the same length")

        sample_index: dict[tuple[int, float], int] = {}
        for segment in range(len(path) - 1):
            start, end = path[segment], path[segment + 1]
            delta = self._joint_delta(start, end)
            span = float(np.max(np.abs(delta))) if delta.size else 0.0
            if span <= 0.0:
                continue

            steps = min(
                int(settings.max_samples),
                max(1, int(math.ceil(span / float(settings.resolution)))),
            )
            samples: dict[float, _Sample] = {}

            def evaluate(fraction: float) -> _Sample:
                sliced = self._inspect(
                    start + fraction * delta, tcp_offset, base_pose=base_pose
                )
                remember_clearance(sliced.clearance, sliced.closest)
                for pair_name in sliced.collisions:
                    add(pair_name, segment, fraction)
                return sliced

            for step in range(1, steps):
                fraction = step / steps
                samples[fraction] = evaluate(fraction)
                checked += 1
                interior_total += 1

            if settings.adaptive:
                samples[0.0] = waypoint_samples[segment]
                samples[1.0] = waypoint_samples[segment + 1]
                for _round in range(int(settings.max_refinements)):
                    additions: list[float] = []
                    ordered = sorted(samples.items())
                    for (left_at, left), (right_at, right) in zip(
                        ordered, ordered[1:]
                    ):
                        gap = abs(right_at - left_at) * span
                        near = (
                            min(left.clearance, right.clearance)
                            <= settings.clearance_threshold
                        )
                        hit = bool(left.collisions or right.collisions)
                        if not (near or hit or gap > settings.resolution):
                            continue
                        if gap <= settings.min_resolution:
                            continue
                        additions.append((left_at + right_at) / 2.0)
                    additions = [
                        value
                        for value in sorted(set(additions))
                        if value not in samples
                    ]
                    room = int(settings.max_samples) - len(samples)
                    if room <= 0 or not additions:
                        break
                    for fraction in additions[:room]:
                        samples[fraction] = evaluate(fraction)
                        checked += 1
                        interior_total += 1
                        refined_total += 1
                samples.pop(0.0, None)
                samples.pop(1.0, None)

            for position, fraction in enumerate(sorted(samples), start=1):
                sample_index[(segment, round(fraction, 12))] = position

        return PathCheckReport(
            collisions=tuple(self._events(raw, sample_index)),
            settings=settings,
            waypoints=len(states),
            segments=len(path) - 1,
            samples_checked=checked,
            interior_samples=interior_total,
            refined_samples=refined_total,
            min_clearance=None if closest_pair is None else best_clearance,
            closest_pair=closest_pair,
        )

    @staticmethod
    def _events(
        raw: list[tuple[str, int | None, float]],
        sample_index: dict[tuple[int, float], int],
    ) -> list[PathCollision]:
        events: list[PathCollision] = []
        for pair, segment, fraction in raw:
            sample = (
                None
                if segment is None
                else sample_index.get((segment, round(fraction, 12)))
            )
            events.append(
                PathCollision(
                    pair=pair,
                    segment=segment,
                    fraction=fraction,
                    sample=sample,
                )
            )
        return events

    def check_path_events(
        self,
        states: Iterable[KinematicState],
        *,
        q_path: Iterable[np.ndarray] | None = None,
        tcp_offset: np.ndarray | None = None,
        settings: PathCheckSettings | None = None,
        base_pose=None,
        **overrides,
    ) -> list[PathCollision]:
        """Colliding pairs along the path, as :class:`PathCollision` values."""
        return list(
            self.check_path_report(
                states,
                q_path=q_path,
                tcp_offset=tcp_offset,
                settings=settings,
                base_pose=base_pose,
                **overrides,
            ).collisions
        )

    def check_path(
        self,
        states: Iterable[KinematicState],
        *,
        q_path: Iterable[np.ndarray] | None = None,
        tcp_offset: np.ndarray | None = None,
        settings: PathCheckSettings | None = None,
        base_pose=None,
        **overrides,
    ) -> list[str]:
        """Colliding pair labels along a path, waypoints and in between."""
        report = self.check_path_report(
            states,
            q_path=q_path,
            tcp_offset=tcp_offset,
            settings=settings,
            base_pose=base_pose,
            **overrides,
        )
        return report.labels
