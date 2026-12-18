"""Compare WorkcellFit FK, Jacobian and IK with Robotics Toolbox for Python.

These tests skip when the optional ``oracle`` extra is absent. Run them in the
separate validation environment described in ``docs/FK_IK_VALIDATION.md``::

    PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-rtb-venv/Scripts/python" -m pytest \
        tests/test_kinematics_oracle.py

The reference model is expanded by xacrodoc and loaded by Robotics Toolbox.
WorkcellFit's own forward kinematics and Jacobian are not used to build the
reference poses or finite differences.
"""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip("roboticstoolbox", reason="roboticstoolbox-python is optional")
pytest.importorskip("xacrodoc", reason="xacrodoc is part of the optional oracle")

from workcellfit.kinematics.crosscheck import (  # noqa: E402
    DEFAULT_SEED,
    JACOBIAN_TOLERANCE,
    ORIENTATION_TOLERANCE_RAD,
    POSITION_TOLERANCE_M,
    Oracle,
    build_fk_cases,
    build_ik_targets,
    build_jacobian_cases,
    classify_ik_outcome,
    fk_compare,
    jacobian_compare,
    limit_comparison,
    pose_error,
    summarize_errors,
)
from workcellfit.kinematics.fk import forward_kinematics  # noqa: E402
from workcellfit.kinematics.ik import inverse_kinematics  # noqa: E402
from workcellfit.kinematics.jacobian import geometric_jacobian  # noqa: E402
from workcellfit.robots.catalog import load_robot  # noqa: E402
from workcellfit.transform import transform  # noqa: E402


@pytest.fixture(scope="module")
def ur10e():
    return load_robot("ur10e")


@pytest.fixture(scope="module")
def oracle(ur10e):
    return Oracle(ur10e.name)


@pytest.fixture(scope="module")
def ik_targets(ur10e, oracle):
    return build_ik_targets(ur10e, oracle, DEFAULT_SEED)


def test_joint_limits_match_the_reference_loader(ur10e, oracle):
    comparison = limit_comparison(ur10e, oracle)
    assert comparison["max_difference"] <= 1e-12


def test_forward_kinematics_matches_the_reference_on_every_family(ur10e, oracle):
    records = fk_compare(ur10e, oracle, build_fk_cases(ur10e, DEFAULT_SEED))
    summary = summarize_errors(records)
    assert summary["count"] == 746
    assert summary["overall"]["position_m"]["max"] <= POSITION_TOLERANCE_M
    assert summary["overall"]["orientation_rad"]["max"] <= ORIENTATION_TOLERANCE_RAD
    required = {
        "home",
        "reference",
        "random",
        "near_limits",
        "joint_combinations",
        "tcp_frames",
        "base_frames",
    }
    assert required <= set(summary["by_category"])


def test_tcp_offset_and_base_transform_are_not_vacuous(ur10e, oracle):
    q = np.array([0.3, -1.2, 0.8, 0.5, 1.1, -0.4])
    offset = transform(xyz=(0.12, -0.04, 0.18), rpy=(0.4, -0.3, 1.1))
    base = transform(xyz=(0.7, -0.4, 0.3), rpy=(0.2, -0.3, 0.7))
    plain = forward_kinematics(ur10e, q).tcp
    moved = forward_kinematics(ur10e, q, offset).tcp
    placed = base @ moved
    assert not np.allclose(plain, moved)
    assert not np.allclose(moved, placed)
    reference = oracle.fkine(q, offset, base)
    position_error, orientation_error = pose_error(placed, reference)
    assert position_error <= POSITION_TOLERANCE_M
    assert orientation_error <= ORIENTATION_TOLERANCE_RAD


def test_jacobian_matches_reference_finite_differences(ur10e, oracle):
    records = jacobian_compare(
        ur10e, oracle, build_jacobian_cases(ur10e, DEFAULT_SEED)
    )
    assert len(records) == 58
    assert max(record["linear_max_error"] for record in records) <= JACOBIAN_TOLERANCE
    assert max(record["angular_max_error"] for record in records) <= JACOBIAN_TOLERANCE
    categories = {record["category"] for record in records}
    assert {"near_limits", "near_singular", "base_frame", "random"} <= categories


def test_pure_tool_rotation_leaves_jacobian_unchanged(ur10e, oracle):
    q = np.array([-0.6, -1.1, 0.4, 0.9, -0.7, 0.2])
    rotation_only = transform(rpy=(0.2, -0.5, 0.7))
    assert np.allclose(
        geometric_jacobian(ur10e, q, rotation_only),
        geometric_jacobian(ur10e, q),
        atol=1e-12,
    )
    expected = oracle.jacobian_fd(q, rotation_only)
    assert np.max(np.abs(geometric_jacobian(ur10e, q, rotation_only) - expected)) <= (
        JACOBIAN_TOLERANCE
    )


def test_ik_solves_reference_generated_targets(ur10e, oracle, ik_targets):
    selected = [item for item in ik_targets if item.category == "random"][:5]
    selected += [item for item in ik_targets if item.category == "tcp_frames"][:2]
    assert len(selected) == 7
    for index, item in enumerate(selected):
        result = inverse_kinematics(
            ur10e,
            item.target,
            tcp_offset=item.tcp_offset,
            rng=np.random.default_rng(DEFAULT_SEED + 700 + index),
        )
        assert result.success, f"{item.category} target failed"
        assert ur10e.within_limits(result.q, 0.05)
        position_error, orientation_error = pose_error(
            oracle.fkine(result.q, item.tcp_offset), item.target
        )
        assert position_error <= 1e-6
        assert orientation_error <= 1e-6


def test_ik_handles_a_near_singular_reference_target(ur10e, oracle, ik_targets):
    near = [item for item in ik_targets if item.category == "near_singular"]
    assert len(near) == 15
    assert any(item.condition_number > 1e8 for item in near)
    singular = max(near, key=lambda item: item.condition_number)
    # Starting at the generating configuration must recover the pose even at
    # the singular configuration.
    seeded = inverse_kinematics(
        ur10e,
        singular.target,
        seed=singular.q_true,
        tcp_offset=singular.tcp_offset,
        restarts=1,
        rng=np.random.default_rng(0),
    )
    assert seeded.success
    assert ur10e.within_limits(seeded.q, 0.05)
    position_error, orientation_error = pose_error(
        oracle.fkine(seeded.q, singular.tcp_offset), singular.target
    )
    assert position_error <= 1e-6
    assert orientation_error <= 1e-6

    # From its default start, a success must still be valid and a failure is a
    # failed search, not proof of unreachability.
    singular_index = next(
        index for index, item in enumerate(ik_targets) if item is singular
    )
    default = inverse_kinematics(
        ur10e,
        singular.target,
        tcp_offset=singular.tcp_offset,
        rng=np.random.default_rng(DEFAULT_SEED + 1000 + singular_index),
    )
    outcome = classify_ik_outcome(default.success, singular.within_reach_bound)
    assert outcome in ("success", "failed_search")
    if default.success:
        assert ur10e.within_limits(default.q, 0.05)
        position_error, orientation_error = pose_error(
            oracle.fkine(default.q, singular.tcp_offset), singular.target
        )
        assert position_error <= 1e-6
        assert orientation_error <= 1e-6


def test_unreachable_targets_are_proven_by_the_reach_bound(ur10e, oracle, ik_targets):
    unreachable = [item for item in ik_targets if item.category == "unreachable"]
    assert len(unreachable) == 3
    for index, item in enumerate(unreachable):
        assert not item.within_reach_bound
        assert np.linalg.norm(item.target[:3, 3]) > item.reach_bound_m
        result = inverse_kinematics(
            ur10e,
            item.target,
            tcp_offset=item.tcp_offset,
            restarts=2,
            max_iterations=40,
            rng=np.random.default_rng(DEFAULT_SEED + 900 + index),
        )
        assert not result.success
        assert classify_ik_outcome(result.success, item.within_reach_bound) == (
            "proven_unreachable"
        )

    # A reachable target with a deliberately tiny iteration budget is only a
    # failed search, even though the solver returns success=False.
    reachable = next(item for item in ik_targets if item.category == "random")
    failed = inverse_kinematics(
        ur10e,
        reachable.target,
        tcp_offset=reachable.tcp_offset,
        restarts=1,
        max_iterations=1,
        rng=np.random.default_rng(0),
    )
    assert not failed.success
    assert classify_ik_outcome(failed.success, reachable.within_reach_bound) == (
        "failed_search"
    )
