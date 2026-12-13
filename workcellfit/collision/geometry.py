"""Collision geometry primitives and mesh loading.

This module provides the shapes that the collision check works on. A shape is
a cloud of vertices that describes a convex body. Concave meshes are replaced
by their convex hull, which is conservative: it can only report a collision
that a finer check might clear, never the other way around. That is the right
direction for a screening tool.

Only binary and ASCII STL files are read. The UR10e collision meshes are STL,
so no new dependency is needed.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True, eq=False)
class Shape:
    """A named convex body, described by its vertices in its own frame.

    ``vertices`` is ``(N, 3)``. The body is the convex hull of those vertices;
    the collision test never needs the hull explicitly, only a support function
    that returns the vertex farthest in a given direction.
    """

    name: str
    vertices: np.ndarray

    def __post_init__(self) -> None:
        vertices = np.asarray(self.vertices, dtype=float)
        if vertices.ndim != 2 or vertices.shape[1] != 3 or vertices.shape[0] < 4:
            raise ValueError(f"shape {self.name!r}: need at least 4 vertices")
        object.__setattr__(self, "vertices", vertices)

    def support(self, direction: np.ndarray) -> np.ndarray:
        """Vertex of this body farthest along ``direction``."""
        direction = np.asarray(direction, dtype=float).reshape(3)
        return self.vertices[int(np.argmax(self.vertices @ direction))]


def make_box(size: tuple[float, float, float], name: str = "box") -> Shape:
    """Axis-aligned box centred at the origin, with the given side lengths."""
    hx, hy, hz = (float(value) / 2.0 for value in size)
    corners = np.array(
        [
            [sx, sy, sz]
            for sx in (-hx, hx)
            for sy in (-hy, hy)
            for sz in (-hz, hz)
        ],
        dtype=float,
    )
    return Shape(name=name, vertices=corners)


def load_stl(path: str | Path) -> np.ndarray:
    """Read an STL file and return its triangle vertices as an ``(M, 3)`` array.

    Both binary and ASCII STL are supported. Only the vertex positions are
    returned; normals and triangle order are ignored because the collision
    test works on the vertex cloud.
    """
    path = Path(path)
    data = path.read_bytes()
    # Binary STL starts with an 80-byte header and a triangle count.
    if len(data) >= 84:
        triangle_count = struct.unpack("<I", data[80:84])[0]
        expected = 84 + triangle_count * 50
        if expected == len(data):
            vertices = []
            offset = 84
            for _ in range(triangle_count):
                # skip normal (12 bytes) + 3 vertices (36 bytes) + attribute (2)
                vertices.append(struct.unpack("<fff", data[offset + 12 : offset + 24]))
                vertices.append(struct.unpack("<fff", data[offset + 24 : offset + 36]))
                vertices.append(struct.unpack("<fff", data[offset + 36 : offset + 48]))
                offset += 50
            return np.asarray(vertices, dtype=float)
    # Fall back to ASCII.
    text = data.decode("ascii", errors="ignore")
    vertices = []
    for line in text.splitlines():
        stripped = line.strip().lower()
        if stripped.startswith("vertex"):
            parts = stripped.split()
            if len(parts) == 4:
                vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
    if not vertices:
        raise ValueError(f"could not read any vertices from {path}")
    return np.asarray(vertices, dtype=float)


def transform_vertices(vertices: np.ndarray, matrix: np.ndarray) -> np.ndarray:
    """Apply a 4x4 transform to a set of ``(N, 3)`` vertices."""
    vertices = np.asarray(vertices, dtype=float)
    matrix = np.asarray(matrix, dtype=float)
    if matrix.shape != (4, 4):
        raise ValueError("transform matrix must be 4x4")
    homogeneous = np.hstack([vertices, np.ones((len(vertices), 1))])
    return (homogeneous @ matrix.T)[:, :3]


def make_shape_from_mesh(
    name: str, path: str | Path, origin: np.ndarray
) -> Shape:
    """Load an STL mesh, reduce it to its convex hull, and apply its origin.

    The hull is conservative: any collision of the real (possibly concave)
    mesh is also a collision of the hull, so the check never misses one. The
    hull has far fewer vertices, which keeps the GJK loop fast.
    """
    from scipy.spatial import ConvexHull

    vertices = load_stl(path)
    try:
        hull = ConvexHull(vertices)
        vertices = vertices[hull.vertices]
    except Exception:
        pass
    vertices = transform_vertices(vertices, origin)
    return Shape(name=name, vertices=vertices)