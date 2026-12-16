"""Cross-check the GJK distance against Python-FCL.

This module is validation code, not part of the engine. No engine module
imports it, and it imports ``fcl`` only inside a function, so WorkcellFit runs
without the package. Install it with::

    pip install python-fcl

The comparison is deliberately like-for-like. Both engines receive the same
local vertex cloud and the same 4x4 world transform:

* GJK gets ``transform_vertices(vertices, pose)`` (its own transform code).
* FCL gets ``fcl.Convex(vertices)`` with ``fcl.Transform(R, t)`` taken from
  the same pose.

FCL is a C++ implementation of the same *family* of convex distance
algorithms (GJK with a BVH-backed support function, plus EPA for penetration).
So a match is evidence that our arithmetic, simplex handling and transform
use are right. It is not evidence that the hull, the URDF or the kinematics
match the real robot. Only :mod:`tests.test_collision_ground_truth` gives
results that are independent of both engines.

FCL reports a negative distance for overlapping convex bodies (a penetration
depth). GJK reports zero. :func:`fcl_query` clamps the FCL value at zero and
also records FCL's own collision boolean, so the two conventions stay
visible instead of being hidden.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from workcellfit.collision.geometry import make_box, transform_vertices
from workcellfit.collision.gjk import gjk_distance

#: The engine treats a distance at or below this as a collision.
COLLISION_EPS = 1e-9
#: Distances that differ by more than this are a disagreement, not noise.
DISTANCE_TOLERANCE = 1e-6

FCL_INSTALL_HINT = (
    "python-fcl is not installed. Install it in a separate environment:\n"
    "    pip install python-fcl\n"
    "The engine and the unit tests do not need it."
)


def have_fcl() -> bool:
    """True when the optional validation engine can be imported."""
    try:
        import fcl  # noqa: F401
    except Exception:
        return False
    return True


def fcl_version() -> str | None:
    """Version string of the installed python-fcl, or ``None``."""
    try:
        import fcl
    except Exception:
        return None
    return str(getattr(fcl, "__version__", "unknown"))


@dataclass(frozen=True)
class Pair:
    """One geometry pair with identical local geometry and world poses.

    ``a_vertices`` and ``b_vertices`` are in each body's own frame. ``a_pose``
    and ``b_pose`` are 4x4 world transforms. The pair is only ever queried
    through these, so both engines see exactly the same world geometry.
    """

    name: str
    category: str
    a_vertices: np.ndarray
    a_pose: np.ndarray
    b_vertices: np.ndarray
    b_pose: np.ndarray

    def world(self) -> tuple[np.ndarray, np.ndarray]:
        return (
            transform_vertices(self.a_vertices, self.a_pose),
            transform_vertices(self.b_vertices, self.b_pose),
        )


@dataclass(frozen=True)
class Observation:
    """What one pair produced in one or both engines."""

    name: str
    category: str
    gjk_distance: float
    fcl_distance: float
    fcl_reported_collision: bool
    gjk_seconds: float
    fcl_seconds: float

    @property
    def gjk_collision(self) -> bool:
        return self.gjk_distance <= COLLISION_EPS

    @property
    def fcl_collision(self) -> bool:
        return self.fcl_reported_collision

    @property
    def error(self) -> float:
        return abs(self.gjk_distance - self.fcl_distance)

    @property
    def contact(self) -> bool:
        """True when both engines report zero distance (surface contact)."""
        return self.gjk_distance <= COLLISION_EPS and self.fcl_distance <= COLLISION_EPS


def _rotation_and_translation(pose: np.ndarray):
    pose = np.asarray(pose, dtype=float)
    return pose[:3, :3], pose[:3, 3]


def _convex(vertices: np.ndarray):
    """Build an FCL convex shape from the convex hull of a vertex cloud."""
    import fcl
    from scipy.spatial import ConvexHull

    vertices = np.ascontiguousarray(vertices, dtype=np.float64)
    hull = ConvexHull(vertices)
    triangles = np.ascontiguousarray(hull.simplices, dtype=np.int64)
    # FCL's Convex face list is [count, i, j, k, count, i, j, k, ...].
    counts = np.full((len(triangles), 1), 3, dtype=np.int64)
    faces = np.ascontiguousarray(
        np.concatenate((counts, triangles), axis=1).flatten()
    )
    return fcl.Convex(vertices, len(triangles), faces)


def _collision_object(vertices: np.ndarray, pose: np.ndarray):
    import fcl

    rotation, translation = _rotation_and_translation(pose)
    return fcl.CollisionObject(
        _convex(vertices), fcl.Transform(rotation, translation)
    )


def fcl_query(pair: Pair) -> tuple[float, float, bool]:
    """Return ``(fcl_distance, seconds, fcl_collision)`` for one pair."""
    import fcl

    started = time.perf_counter()
    object_a = _collision_object(pair.a_vertices, pair.a_pose)
    object_b = _collision_object(pair.b_vertices, pair.b_pose)
    distance = fcl.distance(
        object_a,
        object_b,
        fcl.DistanceRequest(),
        fcl.DistanceResult(),
    )
    colliding = bool(
        fcl.collide(
            object_a,
            object_b,
            fcl.CollisionRequest(),
            fcl.CollisionResult(),
        )
    )
    seconds = time.perf_counter() - started
    return max(0.0, float(distance)), seconds, colliding


def gjk_query(pair: Pair) -> tuple[float, float]:
    """Return ``(gjk_distance, seconds)`` for one pair."""
    vertices_a, vertices_b = pair.world()
    started = time.perf_counter()
    distance = gjk_distance(vertices_a, vertices_b)
    seconds = time.perf_counter() - started
    return float(distance), seconds


@dataclass(frozen=True)
class Comparison:
    """Every observation plus the summary numbers the report needs."""

    observations: tuple[Observation, ...] = ()
    seed: int = 0

    @property
    def count(self) -> int:
        return len(self.observations)

    @property
    def agreement(self) -> int:
        return sum(
            1
            for item in self.observations
            if item.gjk_collision == item.fcl_collision
        )

    @property
    def agreement_fraction(self) -> float:
        return self.agreement / self.count if self.count else 0.0

    @property
    def false_negatives(self) -> list[Observation]:
        """GJK says clear, FCL says colliding. This is the dangerous error."""
        return [
            item
            for item in self.observations
            if not item.gjk_collision and item.fcl_collision
        ]

    @property
    def false_positives(self) -> list[Observation]:
        """GJK says colliding, FCL says clear."""
        return [
            item
            for item in self.observations
            if item.gjk_collision and not item.fcl_collision
        ]

    @property
    def contact_mismatches(self) -> list[Observation]:
        """Label differences at exact contact: both distances are zero."""
        return [item for item in self.false_positives if item.contact]

    @property
    def unresolved(self) -> list[Observation]:
        """Label or distance differences that are not explained by contact."""
        explained = {item.name for item in self.contact_mismatches}
        return [
            item
            for item in self.observations
            if item.error > DISTANCE_TOLERANCE
            or (
                item.gjk_collision != item.fcl_collision
                and item.name not in explained
            )
        ]

    @property
    def mean_error(self) -> float:
        return (
            sum(item.error for item in self.observations) / self.count
            if self.count
            else 0.0
        )

    @property
    def max_error(self) -> float:
        return max((item.error for item in self.observations), default=0.0)

    @property
    def gjk_seconds(self) -> float:
        return sum(item.gjk_seconds for item in self.observations)

    @property
    def fcl_seconds(self) -> float:
        return sum(item.fcl_seconds for item in self.observations)

    def categories(self) -> dict[str, list[Observation]]:
        grouped: dict[str, list[Observation]] = {}
        for item in self.observations:
            grouped.setdefault(item.category, []).append(item)
        return grouped


def compare(pairs: list[Pair] | tuple[Pair, ...], seed: int = 0) -> Comparison:
    """Run both engines on every pair and return the observations."""
    observations: list[Observation] = []
    for pair in pairs:
        distance, seconds = gjk_query(pair)
        fcl_distance, fcl_seconds, colliding = fcl_query(pair)
        observations.append(
            Observation(
                name=pair.name,
                category=pair.category,
                gjk_distance=distance,
                fcl_distance=fcl_distance,
                fcl_reported_collision=colliding,
                gjk_seconds=seconds,
                fcl_seconds=fcl_seconds,
            )
        )
    return Comparison(observations=tuple(observations), seed=seed)


# ---------------------------------------------------------------------------
# Deterministic dataset
# ---------------------------------------------------------------------------


def _unit_direction(rng: np.random.Generator) -> np.ndarray:
    """Random direction with every component positive, normalised."""
    raw = rng.uniform(0.05, 1.0, size=3)
    return raw / np.linalg.norm(raw)


def _box_pair(
    name: str,
    category: str,
    size_a: tuple[float, float, float],
    size_b: tuple[float, float, float],
    centre: np.ndarray,
    rpy_a=(0.0, 0.0, 0.0),
    rpy_b=(0.0, 0.0, 0.0),
    pose_offset: np.ndarray | None = None,
) -> Pair:
    from workcellfit.transform import transform

    shift = np.zeros(3) if pose_offset is None else np.asarray(pose_offset, float)
    return Pair(
        name=name,
        category=category,
        a_vertices=make_box(size_a).vertices,
        a_pose=transform(tuple(shift), rpy_a),
        b_vertices=make_box(size_b).vertices,
        b_pose=transform(tuple(np.asarray(centre) + shift), rpy_b),
    )


def _box_pairs(
    rng: np.random.Generator,
    category: str,
    count: int,
    gap_of,
    offset: np.ndarray | None = None,
    rotations: bool = False,
) -> list[Pair]:
    """Axis-aligned box pairs whose per-axis gap is set by ``gap_of``."""
    pairs: list[Pair] = []
    for index in range(count):
        size_a = tuple(rng.uniform(0.02, 0.4, size=3))
        size_b = tuple(rng.uniform(0.02, 0.4, size=3))
        half = (np.array(size_a) + np.array(size_b)) / 2.0
        gap = float(gap_of(index, rng))
        direction = _unit_direction(rng)
        centre = half + gap * direction
        rpy_a = rng.uniform(-np.pi, np.pi, size=3) if rotations else np.zeros(3)
        rpy_b = rng.uniform(-np.pi, np.pi, size=3) if rotations else np.zeros(3)
        if rotations:
            # Rotations break the axis-aligned gap formula, so the category is
            # a blind comparison: neither engine's answer is the reference.
            centre = centre * rng.uniform(0.6, 1.1)
        pairs.append(
            _box_pair(
                name=f"{category}-{index:02d}",
                category=category,
                size_a=size_a,
                size_b=size_b,
                centre=centre,
                rpy_a=rpy_a,
                rpy_b=rpy_b,
                pose_offset=offset,
            )
        )
    return pairs


def _rotated_pairs(rng: np.random.Generator, count: int) -> list[Pair]:
    """Rotated boxes plus random convex hulls, blind to either engine."""
    pairs: list[Pair] = []
    for index in range(count):
        if index % 2 == 0:
            size_a = tuple(rng.uniform(0.05, 0.3, size=3))
            size_b = tuple(rng.uniform(0.05, 0.3, size=3))
            vertices_a = make_box(size_a).vertices
            vertices_b = make_box(size_b).vertices
        else:
            from scipy.spatial import ConvexHull

            points_a = rng.uniform(-0.15, 0.15, size=(10, 3))
            points_b = rng.uniform(-0.15, 0.15, size=(10, 3))
            vertices_a = points_a[ConvexHull(points_a).vertices]
            vertices_b = points_b[ConvexHull(points_b).vertices]
        from workcellfit.transform import transform

        radius = float(
            np.linalg.norm(vertices_a, axis=1).max()
            + np.linalg.norm(vertices_b, axis=1).max()
        )
        direction = _unit_direction(rng)
        centre = direction * radius * rng.uniform(0.85, 1.25)
        pairs.append(
            Pair(
                name=f"rotated-{index:02d}",
                category="rotated",
                a_vertices=np.asarray(vertices_a, dtype=float),
                a_pose=transform((0.0, 0.0, 0.0), rng.uniform(-np.pi, np.pi, 3)),
                b_vertices=np.asarray(vertices_b, dtype=float),
                b_pose=transform(tuple(centre), rng.uniform(-np.pi, np.pi, 3)),
            )
        )
    return pairs


def _robot_pairs(rng: np.random.Generator, count: int) -> list[Pair]:
    """UR10e link hulls against box fixtures at one solved configuration."""
    from workcellfit.collision.robot import load_collision_model
    from workcellfit.kinematics.fk import forward_kinematics
    from workcellfit.robots.catalog import DATA_DIR, load_robot
    from workcellfit.transform import transform

    model = load_robot("ur10e")
    collision_model = load_collision_model(model, DATA_DIR / "ur10e")
    links = [link for link in collision_model.links if link.frame_index >= 2]
    pairs: list[Pair] = []
    offsets = (-0.01, 0.0, 0.01, 0.05)
    for index in range(count):
        lower, upper = model.q_bounds(0.05)
        q = rng.uniform(lower, upper)
        state = forward_kinematics(model, q)
        link = links[int(rng.integers(len(links)))]
        pose_a = state.link_frames[link.frame_index]
        vertices_a = link.shape.vertices
        world = transform_vertices(vertices_a, pose_a)
        anchor = world[int(rng.integers(len(world)))]
        direction = _unit_direction(rng) - 0.5
        direction = direction / np.linalg.norm(direction)
        gap = offsets[index % len(offsets)]
        centre = anchor + direction * (gap + 0.03)
        pairs.append(
            Pair(
                name=f"robot-{index:02d}-{link.link_name}",
                category="robot-link",
                a_vertices=vertices_a,
                a_pose=pose_a,
                b_vertices=make_box((0.06, 0.06, 0.06)).vertices,
                b_pose=transform(tuple(float(v) for v in centre)),
            )
        )
    return pairs


def build_dataset(seed: int = 20261213, robot_pairs: bool = True) -> list[Pair]:
    """A fixed-seed dataset covering the categories in the report.

    Box categories have an analytic expected distance. The rotated, random-hull
    and robot-link categories do not: there, the two engines are compared to
    each other and a disagreement is investigated, not overwritten.
    """
    rng = np.random.default_rng(seed)
    pairs: list[Pair] = []
    pairs += _box_pairs(rng, "separated", 20, lambda _i, r: r.uniform(0.01, 0.5))
    pairs += _box_pairs(
        rng, "near-contact", 12, lambda _i, r: 10.0 ** r.uniform(-7.0, -4.0)
    )
    pairs += _box_pairs(rng, "touching", 4, lambda _i, _r: 0.0)
    pairs += _box_pairs(
        rng, "overlapping", 8, lambda _i, r: -r.uniform(0.001, 0.1)
    )
    pairs += _box_pairs(
        rng,
        "translated",
        10,
        lambda _i, r: r.uniform(0.01, 0.3),
        offset=np.array([3.7, -2.1, 1.3]),
    )
    pairs += _rotated_pairs(rng, 16)
    if robot_pairs:
        pairs += _robot_pairs(rng, 12)
    return pairs


def analytic_gap(pair: Pair) -> float | None:
    """Expected distance for the axis-aligned box categories.

    Returns ``None`` for a pair whose poses include a rotation, where this
    simple formula does not apply.
    """
    if not (
        np.allclose(pair.a_pose[:3, :3], np.eye(3))
        and np.allclose(pair.b_pose[:3, :3], np.eye(3))
    ):
        return None
    if not (len(pair.a_vertices) == 8 and len(pair.b_vertices) == 8):
        return None
    lower_a = pair.a_vertices.min(axis=0) + pair.a_pose[:3, 3]
    upper_a = pair.a_vertices.max(axis=0) + pair.a_pose[:3, 3]
    lower_b = pair.b_vertices.min(axis=0) + pair.b_pose[:3, 3]
    upper_b = pair.b_vertices.max(axis=0) + pair.b_pose[:3, 3]
    gaps = np.maximum(0.0, np.maximum(lower_b - upper_a, lower_a - upper_b))
    return float(np.linalg.norm(gaps))


@dataclass
class Report:
    """Text report for the console and the markdown record."""

    comparison: Comparison
    fcl_version: str | None = None
    analytic_rows: list[tuple[str, float, float, float]] = field(
        default_factory=list
    )

    def lines(self) -> list[str]:
        c = self.comparison
        out = [
            "GJK vs Python-FCL",
            f"  seed: {c.seed}",
            f"  python-fcl: {self.fcl_version or 'not installed'}",
            f"  comparisons: {c.count}",
            f"  agreement: {c.agreement} of {c.count} "
            f"({100.0 * c.agreement_fraction:.1f}%)",
            f"  false negatives (GJK clear, FCL colliding): "
            f"{len(c.false_negatives)}",
            f"  false positives (GJK colliding, FCL clear): "
            f"{len(c.false_positives)}",
            f"  of those, exact-contact label differences: "
            f"{len(c.contact_mismatches)}",
            f"  mean |clearance error|: {c.mean_error * 1000:.6f} mm",
            f"  max  |clearance error|: {c.max_error * 1000:.6f} mm",
            f"  GJK total: {c.gjk_seconds:.3f} s",
            f"  FCL total: {c.fcl_seconds:.3f} s",
            f"  unresolved disagreements: {len(c.unresolved)}",
        ]
        out.append("")
        out.append(
            f"  {'category':<14} {'n':>3} {'agree':>6} {'max err mm':>11} "
            f"{'GJK s':>8} {'FCL s':>8}"
        )
        for category, items in sorted(c.categories().items()):
            agree = sum(1 for item in items if item.gjk_collision == item.fcl_collision)
            error = max(item.error for item in items)
            out.append(
                f"  {category:<14} {len(items):>3} {agree:>6} "
                f"{error * 1000:>11.6f} "
                f"{sum(i.gjk_seconds for i in items):>8.3f} "
                f"{sum(i.fcl_seconds for i in items):>8.3f}"
            )
        if self.analytic_rows:
            out.append("")
            out.append("  analytic gap vs engines (axis-aligned categories)")
            out.append(
                f"  {'pair':<18} {'expected mm':>12} {'GJK mm':>12} "
                f"{'FCL mm':>12}"
            )
            for name, expected, gjk, fcl in self.analytic_rows:
                out.append(
                    f"  {name:<18} {expected * 1000:>12.6f} "
                    f"{gjk * 1000:>12.6f} {fcl * 1000:>12.6f}"
                )
        if c.unresolved:
            out.append("")
            out.append("  unresolved")
            for item in c.unresolved:
                out.append(
                    f"    {item.name}: GJK {item.gjk_distance:.9f} m, "
                    f"FCL {item.fcl_distance:.9f} m, "
                    f"FCL collide={item.fcl_collision}"
                )
        return out


def build_report(seed: int = 20261213, robot_pairs: bool = True) -> Report:
    """Build the dataset, run both engines and collect the text report."""
    pairs = build_dataset(seed=seed, robot_pairs=robot_pairs)
    comparison = compare(pairs, seed=seed)
    rows: list[tuple[str, float, float, float]] = []
    by_name = {item.name: item for item in comparison.observations}
    for pair in pairs:
        expected = analytic_gap(pair)
        if expected is None:
            continue
        item = by_name[pair.name]
        rows.append((pair.name, expected, item.gjk_distance, item.fcl_distance))
    return Report(
        comparison=comparison,
        fcl_version=fcl_version(),
        analytic_rows=rows,
    )


def write_json(report: Report, path: str | Path) -> None:
    """Write the machine-readable record, one row per pair."""
    import json

    document = {
        "seed": report.comparison.seed,
        "fcl_version": report.fcl_version,
        "collision_epsilon_m": COLLISION_EPS,
        "distance_tolerance_m": DISTANCE_TOLERANCE,
        "summary": {
            "comparisons": report.comparison.count,
            "agreement": report.comparison.agreement,
            "false_negatives": len(report.comparison.false_negatives),
            "false_positives": len(report.comparison.false_positives),
            "contact_mismatches": len(report.comparison.contact_mismatches),
            "unresolved": len(report.comparison.unresolved),
            "mean_error_m": report.comparison.mean_error,
            "max_error_m": report.comparison.max_error,
            "gjk_seconds": report.comparison.gjk_seconds,
            "fcl_seconds": report.comparison.fcl_seconds,
        },
        "observations": [
            {
                "name": item.name,
                "category": item.category,
                "gjk_distance_m": item.gjk_distance,
                "fcl_distance_m": item.fcl_distance,
                "fcl_collision": item.fcl_collision,
                "gjk_collision": item.gjk_collision,
                "gjk_seconds": item.gjk_seconds,
                "fcl_seconds": item.fcl_seconds,
            }
            for item in report.comparison.observations
        ],
    }
    Path(path).write_text(json.dumps(document, indent=2), encoding="utf-8")
