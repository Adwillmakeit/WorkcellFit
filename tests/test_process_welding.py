"""Analytic welding-constraint tests and full-path integration tests.

The expected angles and vectors below are computed directly from the documented
frame convention, without calling the production angle helpers.
"""

from __future__ import annotations

import csv
import json
import math

import numpy as np
import pytest
import yaml

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.cli import main as cli_main
from workcellfit.export import robustness_document
from workcellfit.pathik import evaluate_path, solve_path
from workcellfit.placement import (
    ORIENTATION_FAILURE,
    WaypointFailure,
    evaluate_placement,
    placement_status,
)
from workcellfit.placement.feasibility import ORIENTATION
from workcellfit.robustness import (
    ORIENTATION_FAILURE as ROBUSTNESS_ORIENTATION_FAILURE,
    PROCESS_LABEL,
    PlacementComparison,
    RobustnessReport,
    RobustnessSettings,
)
from workcellfit.processes import (
    ORIENTATION as PROCESS_ORIENTATION,
    WeldingConstraint,
    angles_from_axes,
    axes_from_angles,
    seam_basis,
)
from workcellfit.robots.catalog import load_robot
from workcellfit.scenario import ScenarioError, parse_scenario
from workcellfit.tasks import Seam
from workcellfit.transform import transform


def _expected_axis(work_deg: float, travel_deg: float) -> np.ndarray:
    """Independent formula for T=+X, N=+Z, L=N x T=+Y."""
    work = math.radians(work_deg)
    travel = math.radians(travel_deg)
    axis = -np.array([0.0, 0.0, 1.0])
    axis = axis + math.tan(work) * np.array([0.0, 1.0, 0.0])
    axis = axis + math.tan(travel) * np.array([1.0, 0.0, 0.0])
    return axis / np.linalg.norm(axis)


def test_zero_angles_point_straight_into_surface():
    axis = axes_from_angles([[1, 0, 0]], [[0, 0, 1]], 0.0, 0.0)[0]
    np.testing.assert_allclose(axis, [0.0, 0.0, -1.0], atol=1e-12)
    work, travel = angles_from_axes([[1, 0, 0]], [[0, 0, 1]], axis)
    assert work[0] == pytest.approx(0.0, abs=1e-12)
    assert travel[0] == pytest.approx(0.0, abs=1e-12)


def test_work_angle_is_in_the_transverse_plane():
    # T=+X, N=+Z, L=+Y. A 30 degree work angle gives (0, sin 30, -cos 30).
    axis = axes_from_angles([[1, 0, 0]], [[0, 0, 1]], 30.0, 0.0)[0]
    np.testing.assert_allclose(axis, [0.0, 0.5, -math.sqrt(3.0) / 2.0], atol=1e-12)
    work, travel = angles_from_axes([[1, 0, 0]], [[0, 0, 1]], axis)
    assert work[0] == pytest.approx(30.0, abs=1e-12)
    assert travel[0] == pytest.approx(0.0, abs=1e-12)


def test_travel_angle_is_in_the_longitudinal_plane():
    axis = axes_from_angles([[1, 0, 0]], [[0, 0, 1]], 0.0, 25.0)[0]
    np.testing.assert_allclose(
        axis, [math.sin(math.radians(25.0)), 0.0, -math.cos(math.radians(25.0))], atol=1e-12
    )
    work, travel = angles_from_axes([[1, 0, 0]], [[0, 0, 1]], axis)
    assert work[0] == pytest.approx(0.0, abs=1e-12)
    assert travel[0] == pytest.approx(25.0, abs=1e-12)

    negative = axes_from_angles([[1, 0, 0]], [[0, 0, 1]], 0.0, -25.0)[0]
    assert negative[0] == pytest.approx(-math.sin(math.radians(25.0)), abs=1e-12)
    _, travel_negative = angles_from_axes([[1, 0, 0]], [[0, 0, 1]], negative)
    assert travel_negative[0] == pytest.approx(-25.0, abs=1e-12)


def test_combined_angles_match_the_documented_formula_and_round_trip():
    expected = _expected_axis(20.0, -15.0)
    axis = axes_from_angles([[1, 0, 0]], [[0, 0, 1]], 20.0, -15.0)[0]
    np.testing.assert_allclose(axis, expected, atol=1e-12)
    work, travel = angles_from_axes([[1, 0, 0]], [[0, 0, 1]], axis)
    assert work[0] == pytest.approx(20.0, abs=1e-10)
    assert travel[0] == pytest.approx(-15.0, abs=1e-10)


def test_seam_basis_is_right_handed_and_projects_the_surface_normal():
    tangent = np.array([[1.0, 0.0, 0.0]])
    normal = np.array([[0.3, 0.0, 1.0]])  # not perpendicular to the tangent
    t, lateral, n = seam_basis(tangent, normal)
    np.testing.assert_allclose(t, [[1.0, 0.0, 0.0]], atol=1e-12)
    np.testing.assert_allclose(n, [[0.0, 0.0, 1.0]], atol=1e-12)
    np.testing.assert_allclose(lateral, [[0.0, 1.0, 0.0]], atol=1e-12)
    assert np.dot(t[0], lateral[0]) == pytest.approx(0.0, abs=1e-15)
    assert np.dot(t[0], n[0]) == pytest.approx(0.0, abs=1e-15)
    assert np.dot(lateral[0], n[0]) == pytest.approx(0.0, abs=1e-15)
    # L = N x T, and (T, L, N) has determinant +1.
    np.testing.assert_allclose(np.cross(n[0], t[0]), lateral[0], atol=1e-15)
    assert np.linalg.det(np.column_stack((t[0], lateral[0], n[0]))) == pytest.approx(1.0)


def test_a_normal_parallel_to_the_tangent_is_rejected():
    with pytest.raises(ValueError, match="parallel"):
        seam_basis([[1, 0, 0]], [[1, 0, 0]])


def test_part_pose_transforms_positions_and_tool_axes_rigidly():
    constraint = WeldingConstraint(
        work_angle_deg=30.0,
        travel_angle_deg=10.0,
        work_tolerance_deg=0.0,
        travel_tolerance_deg=0.0,
    )
    seam = Seam(
        positions=[[0.50, 0.0, 0.50], [0.60, 0.0, 0.50]],
        torch_axis=None,
        spin_samples=5,
        surface_normal=[0.0, 0.0, 1.0],
        process=constraint,
    )
    part_pose = transform(xyz=(0.4, -0.2, 1.1), rpy=(0.3, -0.4, 0.7))
    frames = seam.frames(part_pose)
    assert frames.shape == (2, 5, 4, 4)

    expected_local = _expected_axis(30.0, 10.0)
    expected_world_axis = part_pose[:3, :3] @ expected_local
    for waypoint in range(2):
        expected_position = part_pose[:3, :3] @ seam.positions[waypoint] + part_pose[:3, 3]
        for sample in frames[waypoint]:
            np.testing.assert_allclose(sample[:3, 3], expected_position, atol=1e-12)
            np.testing.assert_allclose(sample[:3, 2], expected_world_axis, atol=1e-12)
            np.testing.assert_allclose(sample[:3, :3].T @ sample[:3, :3], np.eye(3), atol=1e-12)
            assert np.linalg.det(sample[:3, :3]) == pytest.approx(1.0, abs=1e-12)
    # Spin changes the x/y axes but not the tool +Z axis.
    assert not np.allclose(frames[0, 0, :3, :3], frames[0, 1, :3, :3])
    np.testing.assert_allclose(frames[0, 0, :3, 2], frames[0, -1, :3, 2], atol=1e-12)


def test_reversed_seam_reverses_travel_and_lateral_axes():
    constraint = WeldingConstraint(
        work_angle_deg=15.0, travel_angle_deg=25.0, work_tolerance_deg=0.0, travel_tolerance_deg=0.0
    )
    forward = Seam(
        positions=[[0.50, 0.0, 0.50], [0.60, 0.0, 0.50]],
        torch_axis=None,
        spin_samples=1,
        surface_normal=[0.0, 0.0, 1.0],
        process=constraint,
    )
    reversed_seam = Seam(
        positions=[[0.60, 0.0, 0.50], [0.50, 0.0, 0.50]],
        torch_axis=None,
        spin_samples=1,
        surface_normal=[0.0, 0.0, 1.0],
        process=constraint,
    )
    forward_axis = _expected_axis(15.0, 25.0)
    # Reversing T also reverses L = N x T, so both signed tilt components flip.
    reversed_axis = _expected_axis(15.0, 25.0) * np.array([-1.0, -1.0, 1.0])
    np.testing.assert_allclose(forward.frames()[0, 0, :3, 2], forward_axis, atol=1e-12)
    np.testing.assert_allclose(reversed_seam.frames()[0, 0, :3, 2], reversed_axis, atol=1e-12)

    # A torch axis valid for the forward seam is outside a narrow reversed limit.
    tight = WeldingConstraint(
        work_angle_deg=15.0, travel_angle_deg=25.0, work_tolerance_deg=2.0, travel_tolerance_deg=2.0
    )
    times = reversed_seam.tangents
    normals = reversed_seam.surface_normal
    reversed_desired = np.array([reversed_axis])
    violations = tight.check(
        reversed_seam.positions,
        times,
        normals,
        np.tile(forward_axis, (2, 1)),
        np.repeat(reversed_desired, 2, axis=0),
    )
    assert violations
    assert violations[0].reason == PROCESS_ORIENTATION


def test_tolerance_boundaries_are_inclusive_and_just_outside_fails():
    constraint = WeldingConstraint(
        work_angle_deg=10.0,
        travel_angle_deg=5.0,
        work_tolerance_deg=5.0,
        travel_tolerance_deg=2.0,
    )
    tangents = [[1.0, 0.0, 0.0]] * 2
    normals = [[0.0, 0.0, 1.0]] * 2
    desired = axes_from_angles(tangents, normals, 10.0, 5.0)
    positions = [[0.5, 0.0, 0.5], [0.6, 0.0, 0.5]]
    at_boundary = axes_from_angles(tangents, normals, 15.0, 7.0)
    assert constraint.check(positions, tangents, normals, at_boundary, desired) == ()

    just_inside = axes_from_angles(tangents, normals, 15.0 - 1e-8, 7.0)
    assert constraint.check(positions, tangents, normals, just_inside, desired) == ()

    outside_work = axes_from_angles(tangents, normals, 15.001, 5.0)
    violations = constraint.check(positions, tangents, normals, outside_work, desired)
    assert [violation.index for violation in violations] == [0, 1]
    assert all(violation.reason == PROCESS_ORIENTATION for violation in violations)
    assert "work angle" in violations[0].detail

    outside_travel = axes_from_angles(tangents, normals, 10.0, 7.001)
    violations = constraint.check(positions, tangents, normals, outside_travel, desired)
    assert violations and "travel angle" in violations[0].detail


def test_candidate_axes_cover_the_tolerance_grid_and_all_pass_the_check():
    constraint = WeldingConstraint(
        work_angle_deg=10.0,
        travel_angle_deg=0.0,
        work_tolerance_deg=5.0,
        travel_tolerance_deg=2.0,
        angle_step_deg=2.0,
    )
    tangents = [[1.0, 0.0, 0.0]]
    normals = [[0.0, 0.0, 1.0]]
    desired = axes_from_angles(tangents, normals, 10.0, 0.0)
    candidates = constraint.candidate_axes(
        [[0.5, 0.0, 0.5]], tangents, normals, desired
    )
    # Work values: 10, 8, 12, 6, 14, 5, 15 (7). Travel: 0, -2, 2 (3).
    assert candidates.shape == (1, 21, 3)
    np.testing.assert_allclose(candidates[0, 0], desired[0], atol=1e-12)
    values = np.array(candidates[0])
    for axis in values:
        assert constraint.check(
            [[0.5, 0.0, 0.5]], tangents, normals, [axis], desired
        ) == ()


def test_invalid_tool_orientations_get_a_clear_orientation_failure():
    constraint = WeldingConstraint(
        work_angle_deg=0.0, travel_angle_deg=0.0, work_tolerance_deg=2.0, travel_tolerance_deg=2.0
    )
    positions = [[0.5, 0.0, 0.5], [0.6, 0.0, 0.5]]
    tangents = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]
    normals = [[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]]
    desired = axes_from_angles(tangents, normals, 0.0, 0.0)
    valid = constraint.check(positions, tangents, normals, desired, desired)
    assert valid == ()
    pointing_away = np.tile([0.0, 0.0, 1.0], (2, 1))
    violations = constraint.check(positions, tangents, normals, pointing_away, desired)
    assert len(violations) == 2
    assert violations[0].reason == "orientation"
    assert "points away" in violations[0].detail
    sideways = axes_from_angles(tangents, normals, 30.0, 0.0)
    violations = constraint.check(positions, tangents, normals, sideways, desired)
    assert violations[0].reason == "orientation"
    assert "outside" in violations[0].detail


def test_welding_constraint_rejects_bad_settings():
    with pytest.raises(ValueError, match="together"):
        WeldingConstraint(work_angle_deg=10.0)
    with pytest.raises(ValueError, match="inside"):
        WeldingConstraint(work_angle_deg=90.0, travel_angle_deg=0.0)
    with pytest.raises(ValueError, match="range"):
        WeldingConstraint(
            work_angle_deg=45.0, travel_angle_deg=0.0, work_tolerance_deg=45.0
        )
    with pytest.raises(ValueError, match="non-negative"):
        WeldingConstraint(work_angle_deg=0.0, travel_angle_deg=0.0, work_tolerance_deg=-1.0)
    with pytest.raises(ValueError, match="positive"):
        WeldingConstraint(
            work_angle_deg=0.0, travel_angle_deg=0.0, angle_step_deg=0.0
        )


@pytest.fixture(scope="module")
def ur10e():
    return load_robot()


def _flat_welding_seam(count=3, constraint=None, spin_samples=3):
    xs = np.linspace(0.50, 0.50 + 0.10 * (count - 1), count)
    positions = np.column_stack((xs, np.zeros(count), np.full(count, 0.50)))
    if constraint is None:
        constraint = WeldingConstraint(
            work_angle_deg=0.0,
            travel_angle_deg=0.0,
            work_tolerance_deg=2.0,
            travel_tolerance_deg=2.0,
        )
    return Seam(
        positions=positions,
        torch_axis=None,
        spin_samples=spin_samples,
        surface_normal=[0.0, 0.0, 1.0],
        process=constraint,
    )


def test_full_path_passes_and_checks_tool_orientation_at_every_waypoint(ur10e):
    seam = _flat_welding_seam(3)
    result = evaluate_path(
        ur10e,
        seam,
        transform((0.0, 0.0, 0.0)),
        restarts=2,
        rng=np.random.default_rng(0),
        max_joint_jump=np.radians(40.0),
    )
    assert result.feasible
    assert result.continuous
    assert result.q_path is not None and len(result.q_path) == 3
    states = [forward_kinematics(ur10e, q) for q in result.q_path]
    assert seam.check_tool_frames(np.array([state.tcp for state in states])) == ()
    # Corrupt the middle tool pose: the check reports that exact waypoint.
    tool_poses = np.array([state.tcp for state in states])
    tool_poses[1] = tool_poses[1] @ transform(rpy=(0.3, 0.0, 0.0))
    violations = seam.check_tool_frames(tool_poses)
    assert [violation.index for violation in violations] == [1]
    assert violations[0].reason == "orientation"


def test_path_solver_rejects_an_orientation_violation_at_a_middle_waypoint(ur10e):
    seam = _flat_welding_seam(3, spin_samples=2)
    targets = seam.frames()
    real_validator = seam.tool_frame_validator()

    def reject_middle(tool_poses):
        violations = real_validator(tool_poses)
        if violations:
            return violations
        # Pretend the middle FK pose does not meet the process requirement.
        return (WaypointFailure(index=1, reason="orientation"),)

    result = solve_path(
        ur10e,
        targets,
        transform((0.0, 0.0, 0.0)),
        restarts=2,
        rng=np.random.default_rng(0),
        tool_validator=reject_middle,
        process_active=True,
    )
    assert not result.feasible
    assert result.q_path is None
    assert result.pass_rate == pytest.approx(2.0 / 3.0)
    assert [failure.index for failure in result.failures] == [1]
    assert result.failures[0].reason == ORIENTATION


def test_impossible_welding_orientation_is_classified_as_orientation_failure(ur10e):
    # At base x = 0.3 m the vertical torch passes kinematics, but a 45 degree
    # travel-angle limit has no reachable orientation at the first waypoint.
    base = transform((0.3, 0.0, 0.0))
    plain = Seam(
        positions=[[0.50, 0.0, 0.50], [0.60, 0.0, 0.50]],
        torch_axis=[0.0, 0.0, -1.0],
        spin_samples=2,
    )
    baseline = evaluate_path(
        ur10e,
        plain,
        base,
        restarts=1,
        rng=np.random.default_rng(0),
        max_joint_jump=np.radians(40.0),
    )
    assert baseline.feasible

    constraint = WeldingConstraint(
        work_angle_deg=0.0,
        travel_angle_deg=45.0,
        work_tolerance_deg=0.0,
        travel_tolerance_deg=0.0,
    )
    seam = _flat_welding_seam(2, constraint=constraint, spin_samples=2)
    result = evaluate_path(
        ur10e,
        seam,
        base,
        restarts=1,
        rng=np.random.default_rng(0),
        max_joint_jump=np.radians(40.0),
    )
    assert not result.feasible
    assert result.failures
    assert result.failures[0].reason == ORIENTATION


def test_grid_check_checks_process_orientation_and_failure_status(ur10e):
    seam = _flat_welding_seam(2, spin_samples=2)
    result = evaluate_placement(
        ur10e,
        seam,
        transform((0.0, 0.0, 0.0)),
        restarts=2,
        rng=np.random.default_rng(0),
    )
    assert result.feasible
    assert result.failures == ()

    far = evaluate_placement(
        ur10e,
        seam,
        transform((3.0, 0.0, 0.0)),
        restarts=1,
        rng=np.random.default_rng(0),
        stop_at_first_failure=False,
    )
    assert not far.feasible
    assert far.failures
    assert all(failure.reason == ORIENTATION for failure in far.failures)
    assert placement_status(far) == ORIENTATION_FAILURE


def test_dense_check_keeps_the_process_constraint(ur10e):
    from workcellfit.validation import check_dense, densify

    seam = _flat_welding_seam(3, spin_samples=2)
    dense = densify(seam, 2)
    assert dense.process is seam.process
    assert dense.n_waypoints == 5
    assert dense.surface_normal is not None
    assert dense.tangents is not None
    result = check_dense(
        ur10e,
        seam,
        transform((0.0, 0.0, 0.0)),
        restarts=2,
        dense_factor=2,
        seed=0,
    )
    assert result.feasible


def _welding_document(**overrides):
    document = {
        "name": "weld",
        "seam": {
            "waypoints_m": [[0.50, 0.0, 0.50], [0.60, 0.0, 0.50]],
            "spin_samples": 4,
        },
        "process": {
            "type": "welding",
            "surface_normal": [0.0, 0.0, 1.0],
            "work_angle_deg": 5.0,
            "travel_angle_deg": 10.0,
            "work_angle_tolerance_deg": 2.0,
            "travel_angle_tolerance_deg": 3.0,
            "angle_step_deg": 1.0,
        },
        "search": {
            "x_m": [0.0, 0.0],
            "y_m": [0.0, 0.0],
            "z_m": [0.0, 0.0],
            "yaw_deg": [0.0, 0.0],
        },
    }
    document.update(overrides)
    return document


def test_scenario_parses_welding_constraint_and_derives_desired_axis():
    scenario = parse_scenario(_welding_document())
    assert scenario.process is not None
    assert scenario.process.name == "welding"
    assert scenario.process.work_angle_deg == pytest.approx(5.0)
    assert scenario.process.travel_angle_deg == pytest.approx(10.0)
    assert scenario.process.work_tolerance_deg == pytest.approx(2.0)
    assert scenario.process.travel_tolerance_deg == pytest.approx(3.0)
    assert scenario.process.angle_step_deg == pytest.approx(1.0)
    assert scenario.seam.desired_axis_explicit is False
    np.testing.assert_allclose(
        scenario.seam.torch_axis[0], _expected_axis(5.0, 10.0), atol=1e-10
    )
    np.testing.assert_allclose(scenario.seam.surface_normal, [[0.0, 0.0, 1.0]] * 2)


def test_scenario_accepts_explicit_desired_axis_and_per_waypoint_axes():
    document = _welding_document()
    del document["process"]["work_angle_deg"]
    del document["process"]["travel_angle_deg"]
    document["seam"]["torch_axis"] = [[0.0, 0.0, -1.0], [0.2, 0.0, -1.0]]
    scenario = parse_scenario(document)
    assert scenario.seam.desired_axis_explicit is True
    assert scenario.seam.torch_axis.shape == (2, 3)
    assert scenario.process.work_angle_deg is None


def test_scenario_rejects_ambiguous_or_unsupported_process_input():
    document = _welding_document()
    document["seam"]["torch_axis"] = [0.0, 0.0, -1.0]
    with pytest.raises(ScenarioError, match="not both"):
        parse_scenario(document)

    document = _welding_document()
    del document["process"]["work_angle_deg"]
    del document["process"]["travel_angle_deg"]
    with pytest.raises(ScenarioError, match="seam.torch_axis"):
        parse_scenario(document)

    document = _welding_document()
    document["process"]["type"] = "painting"
    with pytest.raises(ScenarioError, match="unsupported process"):
        parse_scenario(document)

    document = _welding_document()
    document["process"]["surface_normal"] = [1.0, 0.0, 0.0]
    with pytest.raises(ScenarioError, match="parallel"):
        parse_scenario(document)

    document = _welding_document()
    document["process"]["unknown"] = 1
    with pytest.raises(ScenarioError, match="unknown key"):
        parse_scenario(document)


def test_welding_process_is_selected_by_the_scenario_type():
    document = _welding_document()
    document["seam"]["waypoints_m"] = [[0.5, 0.0, 0.5], [0.6, 0.0, 0.5]]
    scenario = parse_scenario(document)
    assert isinstance(scenario.process, WeldingConstraint)
    assert scenario.seam.process is scenario.process


def test_robustness_reports_process_label_and_orientation_category():
    settings = RobustnessSettings(trials=2)
    report = RobustnessReport(
        settings=settings,
        base_pose=np.eye(4),
        successes=1,
        failure_reasons={"orientation": 1},
        runtime_s=0.05,
        process_enabled=True,
    )
    comparison = PlacementComparison(
        reports=(report,),
        settings=settings,
        feasible_placements=1,
        max_placements=1,
        process_enabled=True,
    )
    assert report.label == PROCESS_LABEL
    assert comparison.label == PROCESS_LABEL
    assert report.failure_categories[ROBUSTNESS_ORIENTATION_FAILURE] == 1
    document = robustness_document(comparison)
    assert document["process_enabled"] is True
    assert document["failure_categories"][ROBUSTNESS_ORIENTATION_FAILURE]["count"] == 1
    assert document["label"] == PROCESS_LABEL


def test_cli_exports_welding_process_configuration_and_checks(tmp_path, capsys):
    document = _welding_document()
    document["name"] = "tiny_weld"
    document["seam"]["waypoints_m"] = [[0.50, 0.0, 0.50], [0.60, 0.0, 0.50]]
    document["seam"]["spin_samples"] = 2
    document["process"] = {
        "type": "welding",
        "surface_normal": [0.0, 0.0, 1.0],
        "work_angle_deg": 0.0,
        "travel_angle_deg": 0.0,
        "work_angle_tolerance_deg": 0.0,
        "travel_angle_tolerance_deg": 0.0,
    }
    document["run"] = {"seed": 0, "restarts": 2}
    path = tmp_path / "tiny_weld.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    out = tmp_path / "out"

    assert cli_main([str(path), "--out", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "Process: welding" in printed
    assert "not industrial welding validation" in printed

    exported = json.loads((out / "tiny_weld.json").read_text(encoding="utf-8"))
    assert exported["process"]["enabled"] is True
    assert exported["process"]["type"] == "welding"
    assert exported["process"]["configuration"]["work_angle_deg"] == 0.0
    assert exported["process"]["configuration"]["surface_normal"] == [[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]]
    assert exported["process"]["conventions"]["work_angle"].startswith("Signed angle")
    assert "work_angle" in exported["checked"]
    assert "travel_angle" in exported["checked"]
    assert "torch_orientation" in exported["checked"]
    assert "work_angle_cone" not in exported["not_checked"]
    assert "continuous_orientation_guarantee" in exported["not_checked"]
    assert "industrial_welding_validation" in exported["not_checked"]
    assert exported["results"][0]["status"] == "feasible"

    with (out / "tiny_weld.csv").open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert rows[0]["process_enabled"] == "true"
    assert rows[0]["process_type"] == "welding"
    assert rows[0]["process_work_angle_deg"] == "0.0"
    assert "work angle" in rows[0]["process_summary"]
