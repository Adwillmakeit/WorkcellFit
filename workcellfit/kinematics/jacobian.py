"""Geometric Jacobian of the tool centre point, expressed in the base frame."""

from __future__ import annotations

import numpy as np

from workcellfit.kinematics.fk import KinematicState, forward_kinematics
from workcellfit.robots.model import RobotModel


def jacobian_from_state(model: RobotModel, state: KinematicState) -> np.ndarray:
    """Build the 6 x dof Jacobian from an already computed state."""
    tip = state.position
    jacobian = np.zeros((6, model.dof))
    column = 0
    for index, joint in enumerate(model.joints):
        if not joint.movable:
            continue
        axis = state.joint_axes[index]
        if joint.kind == "prismatic":
            jacobian[:3, column] = axis
        else:
            jacobian[:3, column] = np.cross(axis, tip - state.joint_origins[index])
            jacobian[3:, column] = axis
        column += 1
    return jacobian


def geometric_jacobian(
    model: RobotModel, q, tcp_offset: np.ndarray | None = None
) -> np.ndarray:
    """6 x dof Jacobian mapping joint rates to tool twist ``[linear; angular]``."""
    state = forward_kinematics(model, q, tcp_offset)
    return jacobian_from_state(model, state)
