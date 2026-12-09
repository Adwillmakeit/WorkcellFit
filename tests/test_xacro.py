"""Tests for the xacro-subset expander."""

from __future__ import annotations

import textwrap

import pytest

from workcellfit.robots.xacro import XacroError, expand


def _write(tmp_path, name: str, text: str):
    path = tmp_path / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(textwrap.dedent(text), encoding="utf-8")
    return path


def test_arguments_properties_and_expressions(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro" name="$(arg name)">
          <xacro:arg name="name" default="bot"/>
          <xacro:arg name="scale" default="2"/>
          <xacro:property name="half" value="${pi/2}"/>
          <link name="$(arg name)_link" size="${pi * 2}" turn="${half}"/>
        </robot>
        """,
    )
    xml = expand(path)
    assert 'name="bot"' in xml
    assert 'name="bot_link"' in xml
    assert 'size="6.283185307179586"' in xml
    assert 'turn="1.5707963267948966"' in xml
    assert "<link" in xml
    assert "${" not in xml and "$(" not in xml


def test_argument_override_wins(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro" name="$(arg name)">
          <xacro:arg name="name" default="default_name"/>
        </robot>
        """,
    )
    assert 'name="chosen"' in expand(path, args={"name": "chosen"})


def test_nested_argument_default(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:arg name="type" default="small"/>
          <xacro:arg name="path" default="config/$(arg type)/file.yaml"/>
          <link name="$(arg path)"/>
        </robot>
        """,
    )
    assert 'name="config/small/file.yaml"' in expand(path)


def test_include_is_spliced_at_any_depth(tmp_path):
    _write(
        tmp_path,
        "pkg/inc/defs.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:macro name="leaf" params="label">
            <link name="${label}"/>
          </xacro:macro>
        </robot>
        """,
    )
    path = _write(
        tmp_path,
        "pkg/main.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:macro name="outer" params="">
            <xacro:include filename="$(find pkg)/inc/defs.xacro"/>
            <xacro:leaf label="from_inside_a_macro"/>
          </xacro:macro>
          <xacro:outer/>
        </robot>
        """,
    )
    assert 'name="from_inside_a_macro"' in expand(path, mappings={"pkg": tmp_path / "pkg"})


def test_if_unless_and_boolean_strings(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:arg name="flag" default="false"/>
          <xacro:if value="$(arg flag)"><link name="yes"/></xacro:if>
          <xacro:unless value="$(arg flag)"><link name="no"/></xacro:unless>
        </robot>
        """,
    )
    assert 'name="no"' in expand(path)
    assert 'name="yes"' not in expand(path)
    assert 'name="yes"' in expand(path, args={"flag": "true"})


def test_block_parameter_is_inserted(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:macro name="wrap" params="name *origin">
            <joint name="${name}"><xacro:insert_block name="origin"/></joint>
          </xacro:macro>
          <xacro:wrap name="j1"><origin xyz="1 2 3" rpy="0 0 0"/></xacro:wrap>
        </robot>
        """,
    )
    xml = expand(path)
    assert '<origin xyz="1 2 3" rpy="0 0 0" />' in xml


def test_property_scope_parent_reaches_the_caller(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:macro name="setter" params="">
            <xacro:property name="leaked" value="7" scope="parent"/>
          </xacro:macro>
          <xacro:macro name="outer" params="">
            <xacro:setter/>
            <link name="seen_${leaked}"/>
          </xacro:macro>
          <xacro:outer/>
        </robot>
        """,
    )
    assert 'name="seen_7"' in expand(path)


def test_yaml_degrees_tag_loads_as_radians(tmp_path):
    _write(tmp_path, "limits.yaml", "joint_limits:\n  j1:\n    max_position: !degrees 180.0\n")
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:property name="cfg" value="${xacro.load_yaml('%s')}"/>
          <link name="${cfg['joint_limits']['j1']['max_position']}"/>
        </robot>
        """
        % (tmp_path / "limits.yaml").as_posix(),
    )
    assert 'name="3.141592653589793"' in expand(path)


def test_unknown_macro_fails_loudly(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:does_not_exist/>
        </robot>
        """,
    )
    with pytest.raises(XacroError, match="unknown macro"):
        expand(path)


def test_missing_required_macro_parameter_fails_loudly(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:macro name="m" params="needed"><link name="${needed}"/></xacro:macro>
          <xacro:m/>
        </robot>
        """,
    )
    with pytest.raises(XacroError, match="missing parameter"):
        expand(path)


def test_missing_package_mapping_fails_loudly(tmp_path):
    path = _write(
        tmp_path,
        "a.xacro",
        """\
        <robot xmlns:xacro="http://wiki.ros.org/xacro">
          <xacro:include filename="$(find nowhere)/x.xacro"/>
        </robot>
        """,
    )
    with pytest.raises(XacroError, match="no package mapping"):
        expand(path)
