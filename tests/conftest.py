"""Test robots.

These are synthetic chains, not the UR10e. The planar arm has closed-form
answers so forward kinematics and the Jacobian can be checked against algebra
rather than against another implementation.
"""

from __future__ import annotations

import numpy as np
import pytest

from workcellfit.robots.model import Joint, RobotModel
from workcellfit.transform import transform


def revolute(name, origin, axis, lower=-np.pi, upper=np.pi) -> Joint:
    return Joint(
        name=name,
        kind="revolute",
        origin=origin,
        axis=np.asarray(axis, dtype=float),
        lower=lower,
        upper=upper,
    )


@pytest.fixture
def planar2() -> RobotModel:
    """Two revolute joints about z, unit link lengths, in the xy plane."""
    # A link frame sits at its own joint, so the second unit length lives in
    # the tool offset rather than in a third joint.
    return RobotModel(
        name="planar2",
        base_link="base",
        tip_link="l2",
        joints=(
            revolute("j1", transform(), (0.0, 0.0, 1.0)),
            revolute("j2", transform(xyz=(1.0, 0.0, 0.0)), (0.0, 0.0, 1.0)),
        ),
        tcp=transform(xyz=(1.0, 0.0, 0.0)),
    )


@pytest.fixture
def six_dof_arm() -> RobotModel:
    """A staggered 6R chain with alternating axes, non-singular off the zeros."""
    return RobotModel(
        name="six_dof",
        base_link="base",
        tip_link="tool0",
        joints=(
            revolute("j1", transform(xyz=(0.0, 0.0, 0.0)), (0.0, 0.0, 1.0), -2.9, 2.9),
            revolute("j2", transform(xyz=(0.0, 0.0, 0.25)), (0.0, 1.0, 0.0), -2.5, 2.5),
            revolute("j3", transform(xyz=(0.0, 0.0, 0.55)), (0.0, 1.0, 0.0), -2.5, 2.5),
            revolute("j4", transform(xyz=(0.1, 0.0, 0.45)), (0.0, 0.0, 1.0), -2.5, 2.5),
            revolute("j5", transform(xyz=(0.0, 0.0, 0.15)), (0.0, 1.0, 0.0), -2.5, 2.5),
            revolute("j6", transform(xyz=(0.0, 0.0, 0.12)), (0.0, 0.0, 1.0), -2.5, 2.5),
        ),
    )
