"""Manipulability measures.

Per the project plan these are reported values only; nothing downstream is
allowed to treat them as a pass/fail criterion.
"""

from __future__ import annotations

import numpy as np


def singularity_values(jacobian: np.ndarray) -> np.ndarray:
    """Singular values of the Jacobian, largest first."""
    return np.linalg.svd(np.asarray(jacobian, dtype=float), compute_uv=False)


def yoshikawa(jacobian: np.ndarray) -> float:
    """Yoshikawa's manipulability, ``sqrt(det(J J^T))``.

    This is scale dependent: it changes if lengths are given in millimetres
    rather than metres, so only compare values computed in the same units.
    """
    jacobian = np.asarray(jacobian, dtype=float)
    product = jacobian @ jacobian.T
    determinant = float(np.linalg.det(product))
    return float(np.sqrt(max(determinant, 0.0)))


def min_singular_value(jacobian: np.ndarray) -> float:
    """Smallest singular value; zero exactly at a kinematic singularity."""
    values = singularity_values(jacobian)
    return float(values[-1]) if values.size else 0.0


def condition_number(jacobian: np.ndarray) -> float:
    """Ratio of largest to smallest singular value, infinite at a singularity."""
    values = singularity_values(jacobian)
    if values.size == 0 or values[-1] == 0.0:
        return float("inf")
    return float(values[0] / values[-1])
