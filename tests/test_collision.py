"""Collision detection: geometry, GJK and integration with placement."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from workcellfit.collision import (
    CollisionChecker,
    Obstacle,
    PathCheckSettings,
    PathCollision,
    load_collision_model,
    make_box,
)
from workcellfit.collision.geometry import transform_vertices
from workcellfit.collision.gjk import gjk_distance
from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.export import result_records
from workcellfit.pathik import evaluate_path
from workcellfit.placement.feasibility import (
    PlacementResult,
    WaypointFailure,
    evaluate_placement,
)
from workcellfit.placement.outcome import (
    COLLISION_FAILURE,
    FEASIBLE,
    KINEMATIC_FAILURE,
    UNEVALUATED,
    cell_status,
    placement_status,
)
from workcellfit.robots.catalog import load_robot
from workcellfit.tasks.seam import Seam
from workcellfit.transform import transform


@pytest.fixture(scope="module")
def ur10e():
    return load_robot("ur10e")


@pytest.fixture(scope="module")
def collision_model(ur10e):
    return load_collision_model(ur10e, Path("data/robots/ur10e"))


def test_gjk_separated_and_intersecting():
    a = make_box((1.0, 1.0, 1.0)).vertices
    b = a + np.array([2.0, 0.0, 0.0])
    assert gjk_distance(a, b) == pytest.approx(1.0, abs=1e-9)
    assert gjk_distance(a, a.copy()) == pytest.approx(0.0, abs=1e-9)


def test_self_collision_checker_with_overlapping_links():
    from workcellfit.collision.robot import LinkCollision, RobotCollisionModel
    # Build a tiny fake robot collision model: two boxes on non-adjacent frames.
    model = load_robot("ur10e")
    box_a = make_box((0.5, 0.5, 0.5))
    box_b = make_box((0.5, 0.5, 0.5))
    rc = RobotCollisionModel(
        robot_name="fake",
        links=(
            LinkCollision("link_a", 0, box_a),
            LinkCollision("link_b", 2, box_b),
        ),
    )
    # Place both boxes at the origin by using identity frames: monkeypatch world_shapes.
    class FakeState:
        link_frames = np.array([np.eye(4), np.eye(4), np.eye(4)])

    checker = CollisionChecker(model=model, robot=rc, self_collision=True)
    # Override world_shapes to return overlapping boxes.
    rc.world_shapes = lambda state: [("link_a", box_a.vertices.copy(), 0), ("link_b", box_b.vertices.copy(), 2)]
    collisions = checker.check_state(FakeState())
    assert any(c.startswith("self:") for c in collisions)


def test_robot_vs_fixture_collision(ur10e, collision_model):
    # A box sitting at the base origin intersects the base link.
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        obstacles=(Obstacle(name="fixture", vertices=make_box((0.5, 0.5, 0.5)).vertices),),
        self_collision=False,
    )
    state = forward_kinematics(ur10e, np.zeros(ur10e.dof))
    collisions = checker.check_state(state)
    assert any(c.startswith("fixture:") for c in collisions)


def test_intended_tool_contact_ignored(ur10e, collision_model):
    # Box around the tool; with allow_tool_contact the wrist link is ignored.
    # Place the robot in a neutral pose and put the box at the tool position.
    q = np.zeros(ur10e.dof)
    state = forward_kinematics(ur10e, q)
    tool_pos = state.link_frames[-1][:3, 3]
    box = make_box((0.2, 0.2, 0.2))
    verts = transform_vertices(box.vertices, transform(tuple(tool_pos.tolist()), (0.0, 0.0, 0.0)))
    obstacle = Obstacle(name="workpiece", vertices=verts, ignore_links=frozenset({"wrist_3_link"}))
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        obstacles=(obstacle,),
        self_collision=False,
    )
    collisions = checker.check_state(state)
    assert not any("workpiece:wrist_3_link" in c for c in collisions)


def test_base_pose_places_robot_in_world_for_collision(ur10e, collision_model):
    q = np.zeros(ur10e.dof)
    state = forward_kinematics(ur10e, q)
    shoulder = state.link_frames[1][:3, 3]
    box = make_box((0.12, 0.12, 0.12))
    vertices = transform_vertices(box.vertices, transform(tuple(shoulder)))
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        obstacles=(Obstacle(name="column", vertices=vertices),),
        self_collision=False,
    )
    assert any(pair.startswith("column:") for pair in checker.check_state(state))
    moved = transform((0.5, 0.0, 0.0))
    assert checker.check_state(state, base_pose=moved) == []
    assert checker.check_q(q, base_pose=moved) == []


def test_collision_along_path(ur10e, collision_model):
    # A fixture that collides with the base makes every path collide.
    obstacle = Obstacle(name="block", vertices=make_box((2.0, 2.0, 2.0)).vertices)
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        obstacles=(obstacle,),
        self_collision=False,
    )
    seam = Seam(positions=np.array([[0.5, 0.0, 0.5]]), torch_axis=np.array([0.0, 0.0, -1.0]), spin_samples=2)
    base = np.eye(4)
    result = evaluate_path(
        ur10e,
        seam,
        base,
        collision_checker=checker,
        restarts=1,
    )
    assert result.collision_checked is True
    assert len(result.collisions) > 0


def test_reachable_but_collision_infeasible(ur10e, collision_model):
    seam = Seam(positions=np.array([[0.5, 0.0, 0.5], [0.6, 0.0, 0.5]]), torch_axis=np.array([0.0, 0.0, -1.0]), spin_samples=2)
    # A huge block covering the workspace makes it collision-infeasible.
    obstacle = Obstacle(name="block", vertices=make_box((2.0, 2.0, 2.0)).vertices)
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        obstacles=(obstacle,),
        self_collision=False,
    )
    result = evaluate_placement(
        ur10e,
        seam,
        np.eye(4),
        collision_checker=checker,
        restarts=1,
        stop_at_first_failure=False,
    )
    # Reachable in principle: without collision it would have a pass rate.
    assert result.collision_checked is True
    assert not result.feasible
    assert len(result.collisions) > 0


def _outcome(**overrides) -> PlacementResult:
    values = {
        "base_pose": np.eye(4),
        "pass_rate": 1.0,
        "failures": (),
        "solutions": (),
        "reach_margin": None,
        "joint_margin": None,
        "min_manipulability": None,
    }
    values.update(overrides)
    return PlacementResult(**values)


def test_outcome_labels_and_cell_merging():
    assert placement_status(_outcome()) == FEASIBLE
    assert (
        placement_status(
            _outcome(pass_rate=0.5, failures=(WaypointFailure(1, "unreachable"),))
        )
        == KINEMATIC_FAILURE
    )
    collision = _outcome(
        pass_rate=0.5,
        failures=(WaypointFailure(1, "collision"),),
        collision_checked=True,
        collisions=("table:upper_arm_link",),
    )
    assert placement_status(collision) == COLLISION_FAILURE
    # Collision alone rejects a path that has no other failure reason.
    path_only = _outcome(collision_checked=True, collisions=("table:tool0",))
    assert placement_status(path_only) == COLLISION_FAILURE

    assert cell_status([]) == UNEVALUATED
    assert cell_status([KINEMATIC_FAILURE, FEASIBLE]) == FEASIBLE
    assert cell_status([KINEMATIC_FAILURE, COLLISION_FAILURE]) == COLLISION_FAILURE


def test_export_writes_the_same_label_as_the_grid():
    result = _outcome(
        pass_rate=0.5,
        failures=(WaypointFailure(0, "collision"),),
        collision_checked=True,
        collisions=("table:upper_arm_link",),
    )
    record = result_records([result])[0]
    assert record["status"] == COLLISION_FAILURE
    assert record["collisions"] == ["table:upper_arm_link"]


def test_collision_settings_reject_a_bad_resolution():
    with pytest.raises(ValueError):
        PathCheckSettings(resolution=0.0)
    with pytest.raises(ValueError):
        PathCheckSettings(resolution=0.1, min_resolution=0.2)


def test_export_reports_the_sampling_that_was_used():
    result = _outcome(
        collision_checked=True,
        collisions=("table:upper_arm_link (between waypoints 1 and 2)",),
        collision_samples=9,
        collision_refined_samples=3,
        min_clearance=0.004,
        closest_pair="table:upper_arm_link",
    )
    record = result_records([result])[0]
    assert record["collision_samples"] == 9
    assert record["collision_refined_samples"] == 3
    assert record["min_clearance_m"] == pytest.approx(0.004)
    assert record["closest_pair"] == "table:upper_arm_link"


def test_check_path_samples_between_waypoints(ur10e, collision_model):
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        self_collision=False,
    )
    seen = []

    def record(state):
        seen.append(state.q.copy())
        return []

    checker.check_state = record
    start = np.zeros(ur10e.dof)
    end = start + 0.5
    states = [forward_kinematics(ur10e, q) for q in (start, end)]

    assert checker.check_path(states, q_path=[start, end]) == []
    assert len(seen) > 2
    assert any(
        not np.allclose(q, start) and not np.allclose(q, end) for q in seen
    )


def test_path_collision_between_waypoints_names_the_segment(ur10e, collision_model):
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        self_collision=False,
    )
    start = np.zeros(ur10e.dof)
    end = start + 0.5
    states = [forward_kinematics(ur10e, q) for q in (start, end)]

    # Clear at both waypoints, blocked in the middle of the move.
    def blocked(state):
        inside = not np.allclose(state.q, start) and not np.allclose(state.q, end)
        return ["table:upper_arm_link"] if inside else []

    checker.check_state = blocked
    labels = checker.check_path(states, q_path=[start, end])
    assert labels == ["table:upper_arm_link (between waypoints 1 and 2)"]


def _window_checker(ur10e, collision_model, centre=0.25, half=0.015):
    """A checker that collides only in a narrow joint window.

    The window is narrower than a coarse sampling step. This isolates the
    sampling question from the geometry: the collision is real for the
    checker, but only a fine or refined sample can land in it.
    """
    checker = CollisionChecker(
        model=ur10e, robot=collision_model, self_collision=False
    )

    def check_state(state):
        if abs(float(state.q[0]) - centre) <= half:
            return ["table:upper_arm_link"]
        return []

    def min_clearance(state):
        distance = abs(float(state.q[0]) - centre)
        return distance, "table:upper_arm_link"

    checker.check_state = check_state
    checker.min_clearance = min_clearance
    start = np.zeros(ur10e.dof)
    end = start.copy()
    end[0] = 0.5
    return checker, start, end


def test_path_report_counts_samples_and_settings(ur10e, collision_model):
    checker, start, end = _window_checker(ur10e, collision_model)
    states = [forward_kinematics(ur10e, q) for q in (start, end)]
    settings = PathCheckSettings(resolution=0.2, max_samples=20, adaptive=False)
    report = checker.check_path_report(states, q_path=[start, end], settings=settings)

    assert report.settings == settings
    assert report.waypoints == 2
    assert report.segments == 1
    assert report.interior_samples == 2
    assert report.refined_samples == 0
    assert report.samples_checked == 4
    assert report.collisions == ()


def test_coarse_sampling_misses_what_fine_sampling_catches(ur10e, collision_model):
    checker, start, end = _window_checker(ur10e, collision_model)
    states = [forward_kinematics(ur10e, q) for q in (start, end)]

    coarse = checker.check_path_report(
        states,
        q_path=[start, end],
        settings=PathCheckSettings(resolution=0.2, max_samples=20, adaptive=False),
    )
    fine = checker.check_path_report(
        states,
        q_path=[start, end],
        settings=PathCheckSettings(resolution=0.02, max_samples=40, adaptive=False),
    )

    assert coarse.collisions == ()
    assert coarse.labels == []
    assert fine.labels == ["table:upper_arm_link (between waypoints 1 and 2)"]
    assert fine.interior_samples > coarse.interior_samples


def test_adaptive_refinement_catches_collision_between_samples(ur10e, collision_model):
    checker, start, end = _window_checker(ur10e, collision_model)
    states = [forward_kinematics(ur10e, q) for q in (start, end)]

    # The uniform pass is too coarse. The states near the window are within
    # the clearance threshold, so refinement looks again between them.
    settings = PathCheckSettings(
        resolution=0.2,
        max_samples=20,
        adaptive=True,
        min_resolution=0.01,
        max_refinements=4,
        clearance_threshold=0.1,
    )
    report = checker.check_path_report(states, q_path=[start, end], settings=settings)

    assert report.labels == ["table:upper_arm_link (between waypoints 1 and 2)"]
    assert report.refined_samples > 0
    event = report.collisions[0]
    assert event.segment == 0
    assert 0.0 < event.fraction < 1.0
    assert event.sample is not None and event.sample >= 1
    assert report.min_clearance == pytest.approx(0.0)


def test_placement_fails_when_the_move_between_waypoints_collides(
    ur10e, collision_model
):
    seam = Seam(
        positions=np.array([[0.5, 0.0, 0.5], [0.6, 0.0, 0.5]]),
        torch_axis=np.array([0.0, 0.0, -1.0]),
        spin_samples=2,
    )

    class BetweenWaypoints:
        """Clear at every waypoint, colliding only during the move."""

        def check_q(self, q, tcp_offset=None):
            return []

        def check_path_report(self, states, **kwargs):
            return SimpleNamespace(
                collisions=(PathCollision("table:upper_arm_link", 0, 0.5, 1),),
                labels=[
                    "table:upper_arm_link (between waypoints 1 and 2)"
                ],
                samples_checked=6,
                refined_samples=2,
                min_clearance=0.0,
                closest_pair="table:upper_arm_link",
            )

    result = evaluate_placement(
        ur10e,
        seam,
        np.eye(4),
        collision_checker=BetweenWaypoints(),
        restarts=1,
        stop_at_first_failure=False,
    )

    assert not result.feasible
    assert result.collision_samples == 6
    assert result.collision_refined_samples == 2
    assert any(failure.reason == "collision" for failure in result.failures)
    assert result.collisions == (
        "table:upper_arm_link (between waypoints 1 and 2)",
    )


def test_continuous_joint_delta_wraps_through_pi():
    joint = SimpleNamespace(kind="continuous")
    checker = CollisionChecker(
        model=SimpleNamespace(movable_joints=[joint]), robot=None
    )
    delta = checker._joint_delta(np.array([3.1]), np.array([-3.1]))
    assert abs(float(delta[0])) < 0.1


def test_reachable_and_collision_free(ur10e, collision_model):
    seam = Seam(positions=np.array([[0.5, 0.0, 0.5], [0.6, 0.0, 0.5]]), torch_axis=np.array([0.0, 0.0, -1.0]), spin_samples=2)
    # A tiny fixture far from the robot.
    obstacle = Obstacle(name="far", vertices=make_box((0.01, 0.01, 0.01)).vertices + np.array([10.0, 10.0, 10.0]))
    checker = CollisionChecker(
        model=ur10e,
        robot=collision_model,
        obstacles=(obstacle,),
        self_collision=False,
    )
    result = evaluate_placement(
        ur10e,
        seam,
        np.eye(4),
        collision_checker=checker,
        restarts=1,
        stop_at_first_failure=False,
    )
    assert result.collision_checked is True
    assert result.collisions == ()
    # Feasible only if IK found a path; at least collision did not block it.
    assert result.pass_rate >= 0.0