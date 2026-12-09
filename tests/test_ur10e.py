"""The UR10e description, checked against the datasheet and an independent model.

Two things are being verified here, and they are different in kind.

*Kinematics*: the URDF chain is compared against the standard UR DH model,
written out independently in this file from the published parameters. That
catches a mis-parsed origin, a flipped axis or a dropped fixed joint, none of
which a self-consistency test would notice.

*Geometry*: the link offsets recovered from the URDF are compared against the
dimensioned drawing in the UR10e datasheet (180.7 / 612.7 / 571.55 / 174.15 /
119.85 mm), and the workspace against the published 1300 mm reach.

The reach figure needs care. UR's e-Series installation manual (Operating
Space) describes the workspace as spherical: inside the "Recommended Reach"
sphere the tool can be placed in any position with almost any orientation, and
the region beyond it is the "Max Working Area", reachable only with a
restricted orientation. The 1300 mm in the datasheet is therefore the
recommended-reach radius, not the arm's maximum extent -- so it is a radius the
reachable set must *enclose*, and the kinematics should exceed it.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.ik import inverse_kinematics
from workcellfit.kinematics.jacobian import jacobian_from_state
from workcellfit.kinematics.manipulability import yoshikawa
from workcellfit.robots.urdf import parse_urdf
from workcellfit.robots.xacro import expand

DESCRIPTION = Path(__file__).resolve().parents[1] / "data" / "robots" / "ur10e"

# Published UR10e DH parameters, written out separately from the URDF.
_D = np.array([0.1807, 0.0, 0.0, 0.17415, 0.11985, 0.11655])
_A = np.array([0.0, -0.6127, -0.57155, 0.0, 0.0, 0.0])
_ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])

# base_link is REP-103 aligned while UR's controller frame has X pointing back.
_BASE_ROTATION = np.diag([-1.0, -1.0, 1.0])


def _dh_fk(q: np.ndarray) -> np.ndarray:
    """Forward kinematics of the standard UR DH chain, base at the shoulder."""
    result = np.eye(4)
    for angle, d, a, alpha in zip(q, _D, _A, _ALPHA):
        ct, st = np.cos(angle), np.sin(angle)
        ca, sa = np.cos(alpha), np.sin(alpha)
        step = np.array(
            [
                [ct, -st * ca, st * sa, a * ct],
                [st, ct * ca, -ct * sa, a * st],
                [0.0, sa, ca, d],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
        result = result @ step
    return result


@pytest.fixture(scope="module")
def ur10e():
    xml = expand(
        DESCRIPTION / "urdf" / "ur.urdf.xacro",
        mappings={"ur_description": DESCRIPTION.resolve()},
        args={"name": "ur10e", "ur_type": "ur10e"},
    )
    return parse_urdf(xml, base_link="base_link", tip_link="tool0", name="ur10e")


def test_chain_has_six_revolute_joints(ur10e):
    assert ur10e.dof == 6
    assert ur10e.tip_link == "tool0"
    names = [joint.name for joint in ur10e.joints if joint.movable]
    assert names == [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]


def test_limits_come_from_the_description_yaml(ur10e):
    """Elbow is deliberately restricted to +-180 deg by the UR description.

    joint_limits.yaml explains why: the shoulder lift physically blocks it past
    roughly +-pi, and the authors halved it to keep planners out of trouble.
    The datasheet claims +-360 deg for the elbow, so this is a description
    choice rather than a datasheet disagreement.
    """
    bounds = {joint.name: (joint.lower, joint.upper) for joint in ur10e.movable_joints}
    assert bounds["elbow_joint"] == (-np.pi, np.pi)
    for name in (
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ):
        assert bounds[name] == (-2 * np.pi, 2 * np.pi)


def test_joint_margin_shrinks_the_range(ur10e):
    """The 5% margin is taken off each end, leaving 90% of the range."""
    lower, upper = ur10e.q_bounds(0.05)
    elbow = 2  # movable order: shoulder_pan, shoulder_lift, elbow, ...
    assert (upper[elbow] - lower[elbow]) == pytest.approx(2 * np.pi * 0.90)
    assert lower[elbow] == pytest.approx(-np.pi * 0.90)
    assert ur10e.within_limits(np.zeros(6), 0.05)
    assert not ur10e.within_limits(np.full(6, np.pi), 0.05)


def test_link_offsets_match_the_datasheet_drawing(ur10e):
    """The dimensioned drawing in the UR10e datasheet, in metres."""
    translation = {joint.name: joint.origin[:3, 3] for joint in ur10e.joints}
    np.testing.assert_allclose(translation["shoulder_pan_joint"], [0, 0, 0.1807], atol=1e-9)
    np.testing.assert_allclose(translation["elbow_joint"], [-0.6127, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(translation["wrist_1_joint"], [-0.57155, 0.0, 0.17415], atol=1e-9)
    np.testing.assert_allclose(translation["wrist_2_joint"], [0.0, -0.11985, 0.0], atol=1e-8)
    np.testing.assert_allclose(translation["wrist_3_joint"], [0.0, 0.11655, 0.0], atol=1e-8)


def test_forward_kinematics_matches_the_independent_dh_model(ur10e):
    rng = np.random.default_rng(20241208)
    worst_position = worst_rotation = 0.0
    for _ in range(300):
        q = rng.uniform(-np.pi, np.pi, 6)
        urdf = forward_kinematics(ur10e, q).tcp
        dh = _dh_fk(q)
        worst_position = max(worst_position, np.linalg.norm(urdf[:3, 3] - _BASE_ROTATION @ dh[:3, 3]))
        worst_rotation = max(
            worst_rotation, np.linalg.norm(urdf[:3, :3] - _BASE_ROTATION @ dh[:3, :3])
        )
    assert worst_position < 1e-9, f"{worst_position * 1e6:.3f} um differs from the DH model"
    assert worst_rotation < 1e-8


def test_tool_pose_at_zero_pose(ur10e):
    """The all-zeros pose, by hand from the offsets above."""
    expected = np.array([1.18425, 0.17415 + 0.11655, 0.1807 - 0.11985])
    np.testing.assert_allclose(forward_kinematics(ur10e, np.zeros(6)).position, expected, atol=1e-9)


def test_workspace_encloses_the_published_reach(ur10e):
    """1300 mm is the recommended-reach sphere, which the arm must enclose.

    Sampling puts the model's maximum radial reach from the base joint at
    about 1.36 m (the Max Working Area), so the published sphere sits a few
    centimetres inside it. Asserting equality would be wrong twice over: the
    published figure is rounded, and it is deliberately smaller than the
    kinematic maximum because it promises an unconstrained orientation at
    every point inside it.
    """
    recommended_reach = 1.300

    rng = np.random.default_rng(5)
    lower, upper = ur10e.q_bounds(0.05)
    radius = 0.0
    for _ in range(20000):
        q = rng.uniform(lower, upper)
        position = forward_kinematics(ur10e, q).position
        radius = max(radius, float(np.hypot(position[0], position[1])))

    # The promised sphere has to be actually reachable.
    assert radius >= recommended_reach, f"workspace only reaches {radius:.4f} m"
    # And the arm should not sprawl far past it: the recommended sphere is
    # meant to be most of the workspace, not a token subset of it.
    assert radius <= recommended_reach * 1.10, (
        f"max working area {radius:.4f} m is implausibly far beyond the recommended sphere"
    )


def test_inverse_kinematics_round_trip(ur10e):
    """Every sampled pose is solved back from a different, random seed."""
    rng = np.random.default_rng(11)
    lower, upper = ur10e.q_bounds(0.05)
    for _ in range(12):
        q_true = rng.uniform(lower, upper)
        target = forward_kinematics(ur10e, q_true).tcp
        result = inverse_kinematics(ur10e, target, seed=rng.uniform(lower, upper), rng=rng)
        assert result.success, f"failed from a reached pose (error {result.pose_error:.2e})"
        assert result.position_error < 1e-6
        assert result.rotation_error < 1e-6
        assert ur10e.within_limits(result.q, 0.05)
        np.testing.assert_allclose(
            forward_kinematics(ur10e, result.q).tcp, target, atol=1e-6
        )


def test_manipulability_is_finite_and_positive_away_from_singularities(ur10e):
    q = np.array([0.3, -1.2, 0.8, 0.5, 1.1, -0.4])
    state = forward_kinematics(ur10e, q)
    value = yoshikawa(jacobian_from_state(ur10e, state))
    assert np.isfinite(value)
    assert value > 0.0
