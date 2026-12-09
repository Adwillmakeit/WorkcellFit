"""Forward kinematics for a serial chain."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from workcellfit.robots.model import RobotModel
from workcellfit.transform import rot_about_axis, transform


@dataclass(frozen=True, eq=False)
class KinematicState:
    """Everything one configuration determines.

    ``joint_origins`` and ``joint_axes`` are recorded for every joint of the
    chain, in chain order, expressed in the base frame and taken *before* that
    joint's own displacement -- which is the geometry the geometric Jacobian
    needs. Fixed joints carry a column too; the Jacobian skips them.
    """

    q: np.ndarray
    joint_origins: np.ndarray  # (n_joints, 3)
    joint_axes: np.ndarray  # (n_joints, 3)
    link_frames: np.ndarray  # (n_joints + 1, 4, 4)
    tcp: np.ndarray  # (4, 4)

    @property
    def position(self) -> np.ndarray:
        return self.tcp[:3, 3].copy()

    @property
    def rotation(self) -> np.ndarray:
        return self.tcp[:3, :3].copy()


def forward_kinematics(
    model: RobotModel, q, tcp_offset: np.ndarray | None = None
) -> KinematicState:
    """Pose of every link and of the tool centre point for configuration ``q``.

    ``q`` holds one entry per movable joint, in chain order. ``tcp_offset``
    overrides the model's stored tool transform, which is useful when several
    tools or a weld-gun orientation are being evaluated against one robot.
    """
    q = np.asarray(q, dtype=float).reshape(-1)
    if q.size != model.dof:
        raise ValueError(f"expected {model.dof} joint values, got {q.size}")

    count = len(model.joints)
    origins = np.zeros((count, 3))
    axes = np.zeros((count, 3))
    frames = np.zeros((count + 1, 4, 4))
    frames[0] = np.eye(4)

    current = np.eye(4)
    index = 0
    for position, joint in enumerate(model.joints):
        current = current @ joint.origin
        origins[position] = current[:3, 3]
        axes[position] = current[:3, :3] @ joint.axis
        if joint.movable:
            if joint.kind == "prismatic":
                current = current @ transform(xyz=joint.axis * q[index])
            else:
                current = current @ np.block(
                    [
                        [rot_about_axis(joint.axis, q[index]), np.zeros((3, 1))],
                        [np.zeros((1, 3)), np.ones((1, 1))],
                    ]
                )
            index += 1
        frames[position + 1] = current

    offset = model.tcp if tcp_offset is None else np.asarray(tcp_offset, dtype=float)
    return KinematicState(
        q=q,
        joint_origins=origins,
        joint_axes=axes,
        link_frames=frames,
        tcp=current @ offset,
    )
