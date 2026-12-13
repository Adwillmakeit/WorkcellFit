"""GJK distance between two convex bodies.

Each body is described by a cloud of vertices. The algorithm finds the
shortest distance between the two bodies by working in the Minkowski
difference (all differences of a point in one body and a point in the
other). The origin of that difference space lies inside the difference
body exactly when the two bodies overlap, so a distance of zero means a
collision.

Only the support function is needed: for a direction, the vertex of a body
farthest along that direction. Convexity of the hull is implicit.
"""

from __future__ import annotations

from typing import Tuple

import numpy as np


def _support(vertices: np.ndarray, direction: np.ndarray) -> np.ndarray:
    direction = np.asarray(direction, dtype=float).reshape(3)
    return vertices[int(np.argmax(vertices @ direction))]


def _support_diff(a_vertices: np.ndarray, b_vertices: np.ndarray, direction: np.ndarray) -> np.ndarray:
    return _support(a_vertices, direction) - _support(b_vertices, -direction)


def _closest_point_and_active(points: np.ndarray) -> Tuple[np.ndarray, list[int]]:
    """Closest point of the origin to the convex hull of ``points``.

    Returns the point and the indices of the vertices that take part in it
    (the active set). An empty active set is never returned for non-empty
    input.
    """
    points = np.asarray(points, dtype=float)
    count = len(points)
    if count == 0:
        return np.zeros(3), []
    if count == 1:
        return points[0].copy(), [0]

    best_point = points[0].copy()
    best_active: list[int] = [0]
    best_distance = float(np.dot(best_point, best_point))

    # Try every non-empty subset of vertices. For a subset that forms a face
    # containing the closest point, solve the KKT system for the barycentric
    # weights and accept the result only if every weight is non-negative.
    for mask in range(1, 1 << count):
        indices = [i for i in range(count) if mask & (1 << i)]
        size = len(indices)
        selected = points[indices]
        # Gram matrix G_ij = p_i . p_j
        gram = selected @ selected.T
        # KKT: [G  1][lambda] = [0]
        #      [1^T 0][mu    ]   [1]
        kkt = np.zeros((size + 1, size + 1), dtype=float)
        kkt[:size, :size] = gram
        kkt[:size, size] = 1.0
        kkt[size, :size] = 1.0
        rhs = np.zeros(size + 1, dtype=float)
        rhs[size] = 1.0
        try:
            solution = np.linalg.solve(kkt, rhs)
        except np.linalg.LinAlgError:
            continue
        lambdas = solution[:size]
        if np.any(lambdas < -1e-9):
            continue
        point = (lambdas[:, None] * selected).sum(axis=0)
        distance = float(np.dot(point, point))
        if distance < best_distance - 1e-12:
            best_distance = distance
            best_point = point
            best_active = indices

    return best_point, best_active


def gjk_distance(vertices_a, vertices_b) -> float:
    """Shortest distance between two convex bodies. Zero means collision."""
    a_vertices = np.asarray(vertices_a, dtype=float)
    b_vertices = np.asarray(vertices_b, dtype=float)
    if len(a_vertices) == 0 or len(b_vertices) == 0:
        raise ValueError("both bodies need vertices")

    # Initial direction: from a point in B to a point in A.
    direction = a_vertices[0] - b_vertices[0]
    if float(np.linalg.norm(direction)) < 1e-12:
        direction = np.array([1.0, 0.0, 0.0])
    simplex = [_support_diff(a_vertices, b_vertices, direction)]
    closest, active = _closest_point_and_active(np.asarray(simplex))
    if float(np.linalg.norm(closest)) < 1e-9:
        return 0.0
    simplex = [simplex[i] for i in active]
    direction = -closest

    for _ in range(64):
        new_point = _support_diff(a_vertices, b_vertices, direction)
        if float(np.dot(new_point, direction)) <= float(np.dot(closest, direction)) + 1e-12:
            # No further progress: distance is to the current simplex.
            return float(np.linalg.norm(closest))
        simplex.append(new_point)
        closest, active = _closest_point_and_active(np.asarray(simplex))
        if float(np.linalg.norm(closest)) < 1e-9:
            return 0.0
        simplex = [simplex[i] for i in active]
        direction = -closest

    return float(np.linalg.norm(closest))