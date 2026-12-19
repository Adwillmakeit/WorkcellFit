"""Rigid transform helpers.

Conventions follow URDF: a pose is a 4x4 homogeneous matrix, and roll, pitch,
yaw are applied as ``Rz(yaw) @ Ry(pitch) @ Rx(roll)``.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def rot_x(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def skew(vector: np.ndarray) -> np.ndarray:
    """Cross-product matrix, so that ``skew(a) @ b == np.cross(a, b)``."""
    x, y, z = np.asarray(vector, dtype=float).reshape(3)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def rpy_to_matrix(rpy) -> np.ndarray:
    """URDF fixed-axis roll, pitch, yaw to a rotation matrix."""
    roll, pitch, yaw = np.asarray(rpy, dtype=float).reshape(3)
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def rpy_from_matrix(rotation: np.ndarray) -> np.ndarray:
    """URDF fixed-axis roll, pitch, yaw for a rotation matrix."""
    matrix = np.asarray(rotation, dtype=float).reshape(3, 3)
    return Rotation.from_matrix(matrix).as_euler("xyz")


def transform(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)) -> np.ndarray:
    """4x4 transform from a URDF ``xyz rpy`` pair."""
    t = np.eye(4)
    t[:3, :3] = rpy_to_matrix(rpy)
    t[:3, 3] = np.asarray(xyz, dtype=float).reshape(3)
    return t


def rot_about_axis(axis, angle: float) -> np.ndarray:
    """Rodrigues rotation about an arbitrary axis, as a 3x3 matrix."""
    a = np.asarray(axis, dtype=float).reshape(3)
    norm = np.linalg.norm(a)
    if norm == 0.0:
        raise ValueError("rotation axis must be non-zero")
    a = a / norm
    k = skew(a)
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def homogeneous_rotation(rotation: np.ndarray) -> np.ndarray:
    """Lift a 3x3 rotation to a 4x4 transform with zero translation."""
    t = np.eye(4)
    t[:3, :3] = np.asarray(rotation, dtype=float).reshape(3, 3)
    return t


def invert(t: np.ndarray) -> np.ndarray:
    """Inverse of a homogeneous transform."""
    r = t[:3, :3]
    out = np.eye(4)
    out[:3, :3] = r.T
    out[:3, 3] = -r.T @ t[:3, 3]
    return out


def rotation_vector(rotation: np.ndarray) -> np.ndarray:
    """Axis-angle vector for a rotation matrix (angle in radians)."""
    return Rotation.from_matrix(np.asarray(rotation, dtype=float)).as_rotvec()


def position(t: np.ndarray) -> np.ndarray:
    return np.asarray(t, dtype=float)[:3, 3].copy()


def orientation(t: np.ndarray) -> np.ndarray:
    return np.asarray(t, dtype=float)[:3, :3].copy()
