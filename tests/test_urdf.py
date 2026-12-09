from __future__ import annotations

import numpy as np
import pytest

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.robots.urdf import UrdfError, load_urdf, parse_urdf

PLANAR_URDF = """<?xml version="1.0"?>
<robot name="planar2_with_tool">
  <link name="base_link"/>
  <link name="link1"/>
  <link name="link2"/>
  <link name="tool"/>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="10" velocity="1"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="1 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.0" upper="2.0" effort="10" velocity="1"/>
  </joint>
  <joint name="tool_mount" type="fixed">
    <parent link="link2"/>
    <child link="tool"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/>
  </joint>
</robot>
"""


def test_parses_the_chain_in_order():
    model = parse_urdf(PLANAR_URDF)
    assert model.name == "planar2_with_tool"
    assert model.base_link == "base_link"
    assert model.tip_link == "tool"
    assert [joint.name for joint in model.joints] == ["shoulder", "elbow", "tool_mount"]
    assert model.dof == 2


def test_reads_axes_and_limits():
    model = parse_urdf(PLANAR_URDF)
    shoulder = model.joints[0]
    np.testing.assert_allclose(shoulder.axis, [0.0, 0.0, 1.0])
    assert (shoulder.lower, shoulder.upper) == (-3.0, 3.0)
    lower, upper = model.q_bounds(0.0)
    np.testing.assert_allclose(lower, [-3.0, -2.0])
    np.testing.assert_allclose(upper, [3.0, 2.0])


def test_margin_insets_by_fraction_of_range():
    model = parse_urdf(PLANAR_URDF)
    lower, upper = model.q_bounds(0.05)
    np.testing.assert_allclose(lower, [-3.0 + 0.3, -2.0 + 0.2])
    np.testing.assert_allclose(upper, [3.0 - 0.3, 2.0 - 0.2])


def test_fixed_joint_shifts_the_tcp_without_adding_dof():
    model = parse_urdf(PLANAR_URDF)
    state = forward_kinematics(model, [0.0, 0.0])
    np.testing.assert_allclose(state.position, [1.2, 0.0, 0.0], atol=1e-12)


def test_branching_urdf_requires_a_tip_link():
    branched = PLANAR_URDF.replace(
        "</robot>",
        """
  <link name="finger_a"/>
  <link name="finger_b"/>
  <joint name="finger_a_joint" type="fixed">
    <parent link="tool"/><child link="finger_a"/>
    <origin xyz="0 0.05 0"/>
  </joint>
  <joint name="finger_b_joint" type="fixed">
    <parent link="tool"/><child link="finger_b"/>
    <origin xyz="0 -0.05 0"/>
  </joint>
</robot>""",
    )
    with pytest.raises(UrdfError, match="branches"):
        parse_urdf(branched)
    model = parse_urdf(branched, tip_link="finger_a")
    assert model.tip_link == "finger_a"
    assert model.dof == 2


def test_missing_limits_are_reported():
    broken = PLANAR_URDF.replace(
        '<limit lower="-2.0" upper="2.0" effort="10" velocity="1"/>', ""
    )
    with pytest.raises(UrdfError, match="no lower/upper limit"):
        parse_urdf(broken)


def test_unsupported_joint_type_is_reported():
    floating = PLANAR_URDF.replace('type="fixed"', 'type="floating"')
    with pytest.raises(ValueError, match="unsupported kind"):
        parse_urdf(floating)


def test_unknown_tip_link_is_reported():
    with pytest.raises(UrdfError, match="not reachable"):
        parse_urdf(PLANAR_URDF, tip_link="no_such_link")


def test_load_urdf_reads_from_disk(tmp_path):
    path = tmp_path / "planar.urdf"
    path.write_text(PLANAR_URDF, encoding="utf-8")
    model = load_urdf(path)
    assert model.dof == 2
