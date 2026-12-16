"""Analytic ground truth for the convex distance.

Every expected value here comes from a direct geometric formula on the
vertices, not from GJK and not from another collision library. That makes
these tests independent of the implementation they check.

Units are metres. The engine classifies a pair as colliding when the distance
is at or below ``1e-9`` m (one nanometre).
"""

from __future__ import annotations

import numpy as np
import pytest

from workcellfit.collision import make_box
from workcellfit.collision.geometry import transform_vertices
from workcellfit.collision.gjk import gjk_distance
from workcellfit.transform import transform

COLLISION_EPS = 1e-9


def _box_distance(
    size_a: tuple[float, float, float],
    centre_a,
    size_b: tuple[float, float, float],
    centre_b,
) -> float:
    """Exact distance between two axis-aligned boxes, from the axis gaps.

    For boxes the closest points can be chosen independently per axis, so the
    Euclidean distance is the norm of the three per-axis gaps.
    """
    half_a = np.array(size_a, dtype=float) / 2.0
    half_b = np.array(size_b, dtype=float) / 2.0
    delta = np.abs(np.asarray(centre_a, dtype=float) - np.asarray(centre_b, dtype=float))
    gap = np.maximum(0.0, delta - half_a - half_b)
    return float(np.linalg.norm(gap))


def _world(size, centre, rpy=(0.0, 0.0, 0.0)) -> np.ndarray:
    return transform_vertices(make_box(size).vertices, transform(tuple(centre), rpy))


@pytest.mark.parametrize(
    "offset",
    [
        (1.5, 0.0, 0.0),
        (0.0, 2.0, 0.0),
        (0.0, 0.0, 3.0),
        (-1.25, 0.0, 0.0),
    ],
)
def test_separated_boxes_one_axis(offset):
    a = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    b = _world((1.0, 1.0, 1.0), offset)
    expected = _box_distance((1.0, 1.0, 1.0), (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), offset)
    assert expected == pytest.approx(max(abs(v) for v in offset) - 1.0)
    assert gjk_distance(a, b) == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize(
    "centre_b, size_b",
    [
        ((2.0, 2.0, 0.0), (1.0, 1.0, 1.0)),
        ((3.0, 2.0, 2.0), (1.0, 1.0, 1.0)),
        ((2.0, 2.0, 2.0), (1.0, 1.0, 1.0)),
        ((2.0, 0.0, 0.0), (0.5, 2.0, 3.0)),
    ],
)
def test_separated_boxes_two_or_three_axes(centre_b, size_b):
    a = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    b = _world(size_b, centre_b)
    expected = _box_distance((1.0, 1.0, 1.0), (0.0, 0.0, 0.0), size_b, centre_b)
    assert expected > 0.0
    assert gjk_distance(a, b) == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize(
    "centre_b",
    [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (0.4, 0.3, 0.2), (0.999, 0.0, 0.0)],
)
def test_overlapping_boxes_are_zero(centre_b):
    a = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    b = _world((1.0, 1.0, 1.0), centre_b)
    assert gjk_distance(a, b) == 0.0


def test_boxes_exactly_touching_are_zero_and_classified_as_collision():
    a = _world((0.4, 0.4, 0.4), (0.0, 0.0, 0.0))
    b = _world((0.6, 0.6, 0.6), (0.5, 0.0, 0.0))
    distance = gjk_distance(a, b)
    assert distance == pytest.approx(0.0, abs=1e-12)
    # The engine's rule is conservative: touching counts as a collision.
    assert distance <= COLLISION_EPS


def test_boxes_touching_face_to_face_on_a_second_axis_are_zero():
    a = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    b = _world((1.0, 1.0, 1.0), (1.0, 1.0, 0.0))
    # Faces overlap in x and y, so the boxes share an edge at the origin.
    assert gjk_distance(a, b) == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize("gap", [1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8])
def test_small_clearances_are_measured(gap):
    a = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    b = _world((1.0, 1.0, 1.0), (1.0 + gap, 0.0, 0.0))
    assert gjk_distance(a, b) == pytest.approx(gap, abs=1e-10)


def test_clearance_below_one_nanometre_reads_as_contact():
    """Documented floor: GJK cannot separate a gap below about 1e-9 m."""
    a = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    b = _world((1.0, 1.0, 1.0), (1.0 + 1e-10, 0.0, 0.0))
    assert gjk_distance(a, b) == 0.0


def test_distance_is_symmetric():
    a = _world((0.3, 0.7, 0.2), (0.0, 0.0, 0.0))
    b = _world((0.5, 0.1, 0.4), (0.9, 0.4, 0.2))
    assert gjk_distance(a, b) == pytest.approx(gjk_distance(b, a), abs=1e-12)


def test_translation_of_both_bodies_preserves_the_distance():
    a = _world((0.4, 0.5, 0.6), (0.0, 0.0, 0.0))
    b = _world((0.2, 0.3, 0.1), (0.8, 0.2, 0.1))
    expected = _box_distance((0.4, 0.5, 0.6), (0, 0, 0), (0.2, 0.3, 0.1), (0.8, 0.2, 0.1))
    assert gjk_distance(a, b) == pytest.approx(expected, abs=1e-9)
    for shift in (np.array([1.0, -2.0, 0.5]), np.array([1000.0, 1000.0, 1000.0])):
        assert gjk_distance(a + shift, b + shift) == pytest.approx(expected, abs=1e-9)


def test_rotated_cube_45_degrees_has_known_extent():
    """A cube of half-size h turned 45 degrees about z reaches h*sqrt(2) in x."""
    half = 0.5
    rotated = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, np.pi / 4.0))
    axis_aligned = _world((1.0, 1.0, 1.0), (2.0, 0.0, 0.0))
    expected = 2.0 - half * np.sqrt(2.0) - half
    assert gjk_distance(rotated, axis_aligned) == pytest.approx(expected, abs=1e-9)


def test_two_cubes_rotated_45_degrees_separate_by_their_extents():
    half = 0.5
    a = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, np.pi / 4.0))
    b = _world((1.0, 1.0, 1.0), (3.0, 0.0, 0.0), (0.0, 0.0, np.pi / 4.0))
    expected = 3.0 - 2.0 * half * np.sqrt(2.0)
    assert gjk_distance(a, b) == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize("yaw_deg", [0.0, 20.0, 30.0, 45.0, 60.0, 75.0, 90.0, 123.0])
def test_yaw_rotated_box_separated_along_x_matches_its_extreme_edge(yaw_deg):
    """Exact distance from the rotated body's x-extreme edge to a box face.

    A box turned about z still has a vertical edge at its largest x. Put the
    axis-aligned box so that this edge sits over the middle of its x face,
    one ``gap`` away. The closest points are then the edge and the face, and
    the distance is exactly the gap, read from the vertices and the yaw.
    """
    a_local = make_box((0.6, 0.4, 0.8)).vertices
    b_local = make_box((0.3, 0.9, 0.2)).vertices
    a = transform_vertices(
        a_local, transform((0.0, 0.0, 0.0), (0.0, 0.0, np.radians(yaw_deg)))
    )
    extreme = int(np.argmax(a[:, 0]))
    edge_y = a[extreme, 1]
    gap = 0.037
    shift = np.array([a[:, 0].max() - b_local[:, 0].min() + gap, edge_y, 0.0])
    b = b_local + shift
    assert b[:, 0].min() - a[:, 0].max() == pytest.approx(gap, abs=1e-12)
    assert gjk_distance(a, b) == pytest.approx(gap, abs=1e-9)


def test_freely_rotated_tetrahedron_vertex_to_box_face():
    """Exact distance from one tetrahedron vertex, at any rotation."""
    tetrahedron = np.array(
        [[0.0, 0.0, 0.0], [0.5, 0.0, 0.0], [0.0, 0.4, 0.0], [0.0, 0.0, 0.3]]
    )
    a = transform_vertices(
        tetrahedron, transform((0.2, -0.1, 0.4), (0.3, -0.7, 1.1))
    )
    extreme = int(np.argmax(a[:, 0]))
    gap = 0.0123
    b = make_box((1.0, 1.0, 1.0)).vertices + np.array(
        [a[extreme, 0] + 0.5 + gap, a[extreme, 1], a[extreme, 2]]
    )
    assert gjk_distance(a, b) == pytest.approx(gap, abs=1e-9)
    assert gjk_distance(a, b) > COLLISION_EPS


def test_rotated_octahedron_against_a_box():
    """Octahedron with unit axis vertices: support in x is exactly 1.0."""
    octahedron = np.array(
        [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]],
        dtype=float,
    )
    # Box size 2 means a half-size of 1, so its face is at x = 3 - 1 = 2.
    box = make_box((2.0, 2.0, 2.0)).vertices + np.array([3.0, 0.0, 0.0])
    assert gjk_distance(octahedron, box) == pytest.approx(1.0, abs=1e-9)


def test_rotated_body_touching_a_box_face_reads_as_contact():
    rotated = _world((1.0, 1.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, np.pi / 4.0))
    touch = 0.5 + 0.5 * np.sqrt(2.0)
    box = _world((1.0, 1.0, 1.0), (touch, 0.0, 0.0))
    distance = gjk_distance(rotated, box)
    assert distance == pytest.approx(0.0, abs=1e-9)
    assert distance <= COLLISION_EPS
