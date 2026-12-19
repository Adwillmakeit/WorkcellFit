"""Tests for the custom workcell compiler, editor API and premade compatibility.

Expected transforms are written by hand from the documented frames, so the
tests do not repeat the implementation formulas.
"""

from __future__ import annotations

import contextlib
import copy
import json
import math
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import numpy as np
import pytest

from workcellfit.scenario import load_scenario
from workcellfit.web import scenarios as scenario_catalog
from workcellfit.web import service
from workcellfit.web.server import Handler
from workcellfit.workcell import (
    MAX_FIXTURES,
    WorkcellError,
    compile_workcell,
    export_yaml,
    face_frame,
    normalize_workcell,
    parse_exported_yaml,
    preview_geometry,
    seam_points_part_m,
    workcell_from_scenario,
)


def tiny_spec(name="tiny_custom", **evaluation):
    """A small feasible custom cell: seam from (0.5, 0, 0.45) to (0.6, 0, 0.45)."""
    return {
        "name": name,
        "robot": {
            "search": {
                "x_mm": [0, 0],
                "y_mm": [0, 0],
                "z_mm": [0, 0],
                "yaw_deg": [0, 0],
                "step_mm": 50,
                "step_yaw_deg": 15,
            }
        },
        "workpiece": {
            "size_mm": [100, 60, 30],
            "xyz_mm": [550, 0, 435],
            "in_collision": False,
        },
        "seam": {
            "mode": "straight",
            "face": "top",
            "points_mm": [[-50, 0], [50, 0]],
            "orientation_enabled": False,
            "spin_samples": 2,
        },
        "collision": {"enabled": False},
        "evaluation": {
            "restarts": 1,
            "seed": 1,
            "max_joint_jump_deg": 40,
            "seeds_per_layer": 1,
            **evaluation,
        },
    }


def base_doc(**overrides):
    spec = {"name": "demo"}
    spec.update(overrides)
    return spec


# ------------------------------------------------------------------ frames and transforms


def test_default_compile_uses_normal_parser():
    compiled = compile_workcell(base_doc())
    assert compiled.candidate_count == 25
    assert compiled.scenario.name == "demo"
    assert compiled.scenario.robot == "ur10e"
    assert compiled.scenario.seam.n_waypoints == 2
    assert compiled.scenario.path is not None
    assert compiled.scenario.process is not None
    assert compiled.scenario.collision is not None
    empty = compile_workcell({})
    assert empty.workcell["name"] == "custom_workcell"


def test_workpiece_frame_and_seam_world_transform():
    spec = {
        "name": "pose_check",
        "workpiece": {
            "size_mm": [200, 100, 40],
            "xyz_mm": [500, 100, 200],
            "rpy_deg": [0, 0, 0],
        },
        "seam": {
            "mode": "straight",
            "face": "top",
            "points_mm": [[-50, 10], [50, 10]],
        },
    }
    compiled = compile_workcell(spec)
    local = seam_points_part_m(compiled.workcell["workpiece"], compiled.workcell["seam"])
    assert np.allclose(local, [[-0.05, 0.01, 0.02], [0.05, 0.01, 0.02]])
    assert np.allclose(compiled.scenario.seam.positions, local)
    assert np.allclose(compiled.scenario.part_pose[:3, 3], [0.5, 0.1, 0.2])
    preview = preview_geometry(compiled)
    assert np.allclose(
        preview["seam"]["positions_world_m"],
        [[0.45, 0.11, 0.22], [0.55, 0.11, 0.22]],
        atol=1e-6,
    )
    assert np.allclose(preview["seam"]["surface_normal_world"], [0, 0, 1], atol=1e-6)
    assert np.allclose(preview["workpiece_frame"]["origin_m"], [0.5, 0.1, 0.2], atol=1e-6)

    # Rotate the workpiece frame 90 degrees about world +Z:
    # local (x, y, z) becomes (-y, x, z) in the world rotation.
    spec["workpiece"]["rpy_deg"] = [0, 0, 90]
    rotated = compile_workcell(spec)
    preview = preview_geometry(rotated)
    assert np.allclose(
        preview["seam"]["positions_world_m"],
        [[0.49, 0.05, 0.22], [0.49, 0.15, 0.22]],
        atol=1e-6,
    )
    assert np.allclose(preview["workpiece_frame"]["axes_world"]["x"], [0, 1, 0], atol=1e-6)
    assert np.allclose(preview["workpiece_frame"]["axes_world"]["y"], [-1, 0, 0], atol=1e-6)
    assert np.allclose(preview["workpiece_frame"]["axes_world"]["z"], [0, 0, 1], atol=1e-6)
    assert np.allclose(preview["seam"]["surface_normal_world"], [0, 0, 1], atol=1e-6)


@pytest.mark.parametrize(
    "face, expected_point, expected_normal, expected_u, expected_v",
    [
        ("top", [0.01, 0.02, 0.02], [0, 0, 1], [1, 0, 0], [0, 1, 0]),
        ("bottom", [0.01, 0.02, -0.02], [0, 0, -1], [1, 0, 0], [0, 1, 0]),
        ("right", [0.1, 0.01, 0.02], [1, 0, 0], [0, 1, 0], [0, 0, 1]),
        ("left", [-0.1, 0.01, 0.02], [-1, 0, 0], [0, 1, 0], [0, 0, 1]),
        ("back", [0.01, 0.05, 0.02], [0, 1, 0], [1, 0, 0], [0, 0, 1]),
        ("front", [0.01, -0.05, 0.02], [0, -1, 0], [1, 0, 0], [0, 0, 1]),
    ],
)
def test_each_face_maps_to_expected_local_point(face, expected_point, expected_normal, expected_u, expected_v):
    workpiece = {
        "name": "workpiece",
        "size_mm": [200, 100, 40],
        "xyz_mm": [0, 0, 0],
        "rpy_deg": [0, 0, 0],
        "in_collision": True,
        "allow_tool_contact": True,
    }
    seam = {
        "mode": "straight",
        "face": face,
        "points_mm": [[10, 20], [60, 20]],
        "orientation_enabled": True,
        "work_angle_deg": 10,
        "travel_angle_deg": 10,
        "work_tolerance_deg": 3,
        "travel_tolerance_deg": 3,
        "angle_step_deg": 3,
        "spin_samples": 4,
    }
    normal, u_axis, v_axis = face_frame(workpiece, seam)
    assert np.allclose(normal, expected_normal)
    assert np.allclose(u_axis, expected_u)
    assert np.allclose(v_axis, expected_v)
    points = seam_points_part_m(workpiece, seam)
    # u=10 mm along the u axis, v=20 mm along the v axis, fixed axis at half size.
    assert np.allclose(points[0], expected_point)
    assert np.allclose(points[1] - points[0], [0.05 * u_axis[0], 0.05 * u_axis[1], 0.05 * u_axis[2]])


def test_orientation_enabled_compiles_welding_process():
    spec = base_doc()
    spec["seam"] = {
        "mode": "multi",
        "face": "right",
        "points_mm": [[-20, -10], [0, 0], [20, 10]],
        "orientation_enabled": True,
        "work_angle_deg": 12,
        "travel_angle_deg": -8,
        "work_tolerance_deg": 2.5,
        "travel_tolerance_deg": 1.5,
        "angle_step_deg": 2,
        "spin_samples": 6,
    }
    compiled = compile_workcell(spec)
    process = compiled.document["process"]
    assert process["type"] == "welding"
    assert process["surface_normal"] == [1.0, 0.0, 0.0]
    assert process["work_angle_deg"] == 12
    assert process["travel_angle_deg"] == -8
    assert process["work_angle_tolerance_deg"] == 2.5
    assert process["travel_angle_tolerance_deg"] == 1.5
    assert process["angle_step_deg"] == 2
    assert compiled.scenario.seam.n_waypoints == 3
    assert compiled.scenario.process is not None
    normal = compiled.scenario.seam.surface_normal
    assert normal.shape[-1] == 3 and np.allclose(np.asarray(normal).reshape(-1, 3)[0], [1, 0, 0])
    assert "torch_axis" not in compiled.document["seam"]


def test_orientation_disabled_uses_inward_face_normal():
    spec = base_doc()
    spec["seam"] = {
        "mode": "straight",
        "face": "bottom",
        "points_mm": [[-50, 0], [50, 0]],
        "orientation_enabled": False,
        "work_angle_deg": 10,
        "travel_angle_deg": 10,
        "work_tolerance_deg": 3,
        "travel_tolerance_deg": 3,
        "angle_step_deg": 3,
    }
    compiled = compile_workcell(spec)
    assert "process" not in compiled.document
    assert compiled.scenario.process is None
    assert np.allclose(compiled.scenario.seam.torch_axis, [0, 0, 1])
    preview = preview_geometry(compiled)
    assert np.allclose(preview["seam"]["surface_normal_world"], [0, 0, -1], atol=1e-6)
    assert np.allclose(preview["seam"]["torch_axis_world"], [0, 0, 1], atol=1e-6)

    spec["seam"]["angle_step_deg"] = None
    spec["seam"]["orientation_enabled"] = True
    enabled = compile_workcell(spec)
    assert "angle_step_deg" not in enabled.document["process"]


# ------------------------------------------------------------------ fixtures and preview


def test_fixtures_compile_and_preview_geometry():
    spec = base_doc()
    spec["workpiece"] = {"in_collision": True, "allow_tool_contact": True}
    spec["fixtures"] = [
        {
            "name": "Table",
            "kind": "obstacle",
            "size_mm": [200, 100, 50],
            "xyz_mm": [500, 0, 100],
            "rpy_deg": [0, 0, 90],
            "in_collision": True,
            "allow_tool_contact": False,
        },
        {
            "name": "Lamp",
            "kind": "fixture",
            "size_mm": [40, 40, 80],
            "xyz_mm": [600, 300, 400],
            "in_collision": False,
        },
    ]
    compiled = compile_workcell(spec)
    assert compiled.scenario.collision is not None
    fixtures = {item.name: item for item in compiled.scenario.collision.fixtures}
    assert set(fixtures) == {"workpiece", "Table"}
    table = fixtures["Table"]
    assert np.allclose(table.size_m, [0.2, 0.1, 0.05])
    assert np.allclose(table.xyz, [0.5, 0.0, 0.1])
    # Scenario collision fixtures store the same roll-pitch-yaw values in radians.
    assert np.allclose(table.rpy_deg, [0.0, 0.0, math.radians(90.0)])
    assert table.allow_tool_contact is False

    preview = preview_geometry(compiled)
    shapes = {item["name"]: item for item in preview["fixtures"]}
    assert set(shapes) == {"Table", "Lamp"}
    assert shapes["Lamp"]["in_collision"] is False
    # A 200 x 100 mm box rotated 90 degrees about Z: 100 mm along X, 200 mm along Y.
    table_x = [p[0] for p in shapes["Table"]["footprint_m"]]
    table_y = [p[1] for p in shapes["Table"]["footprint_m"]]
    assert min(table_x) == pytest.approx(0.45, abs=1e-6)
    assert max(table_x) == pytest.approx(0.55, abs=1e-6)
    assert min(table_y) == pytest.approx(-0.10, abs=1e-6)
    assert max(table_y) == pytest.approx(0.10, abs=1e-6)
    assert shapes["Table"]["z_min_m"] == pytest.approx(0.075, abs=1e-6)
    assert shapes["Table"]["z_max_m"] == pytest.approx(0.125, abs=1e-6)
    # The unrotated Lamp footprint is axis aligned.
    lamp_x = [p[0] for p in shapes["Lamp"]["footprint_m"]]
    lamp_y = [p[1] for p in shapes["Lamp"]["footprint_m"]]
    assert (min(lamp_x), max(lamp_x)) == pytest.approx((0.58, 0.62), abs=1e-6)
    assert (min(lamp_y), max(lamp_y)) == pytest.approx((0.28, 0.32), abs=1e-6)
    assert any(item["name"] == "workpiece" for item in [preview["workpiece"]])

    # Workpiece collision flag off removes it from the collision fixtures only.
    spec["workpiece"]["in_collision"] = False
    spec["workpiece"]["allow_tool_contact"] = False
    spec["fixtures"][0]["allow_tool_contact"] = True
    compiled = compile_workcell(spec)
    fixtures = {item.name: item for item in compiled.scenario.collision.fixtures}
    assert set(fixtures) == {"Table"}
    assert fixtures["Table"].allow_tool_contact is True

    # Collision off removes the whole collision block.
    spec["collision"] = {"enabled": False}
    compiled = compile_workcell(spec)
    assert compiled.scenario.collision is None
    assert "collision" not in compiled.document


def test_custom_pose_mounting_is_one_candidate():
    spec = base_doc()
    spec["robot"] = {
        "mounting": "custom_pose",
        "fixed_pose": {"x_mm": 100, "y_mm": -50, "z_mm": 25, "yaw_deg": 30},
        "search": {"step_mm": 75, "step_yaw_deg": 15},
    }
    compiled = compile_workcell(spec)
    assert compiled.candidate_count == 1
    assert compiled.scenario.grid.x_m == pytest.approx((0.1, 0.1))
    assert compiled.scenario.grid.y_m == pytest.approx((-0.05, -0.05))
    assert compiled.scenario.grid.z_m == pytest.approx((0.025, 0.025))
    pose = next(iter(compiled.scenario.grid.poses()))
    assert pose[:3, 3] == pytest.approx([0.1, -0.05, 0.025])
    assert math.atan2(pose[1, 0], pose[0, 0]) == pytest.approx(math.radians(30), abs=1e-9)
    assert np.allclose(pose[:3, 2], [0, 0, 1])  # base +Z stays vertical
    preview = preview_geometry(compiled)
    assert preview["mounting"]["type"] == "custom_pose"
    assert preview["mounting"]["candidates_xy_m"] == [[0.1, -0.05]]


# ------------------------------------------------------------------ export and reload


def test_export_yaml_parses_and_runs_through_normal_parser(tmp_path):
    spec = tiny_spec(
        "export_check",
        robustness_enabled=True,
        robustness_trials=2,
        robustness_max_placements=1,
        dense_enabled=True,
        dense_factor=2,
        dense_max_placements=1,
    )
    compiled = compile_workcell(spec)
    text = export_yaml(spec)
    assert text.startswith("# WorkcellFit custom workcell export.")
    path = tmp_path / "export_check.yaml"
    path.write_text(text, encoding="utf-8")
    from_file = load_scenario(path)
    assert from_file.name == compiled.scenario.name
    assert np.allclose(from_file.seam.positions, compiled.scenario.seam.positions)
    assert from_file.robustness is not None and from_file.robustness.trials == 2
    assert from_file.validation is not None and from_file.validation.dense_factor == 2

    reloaded = parse_exported_yaml(text)
    assert reloaded.workcell == compiled.workcell
    assert reloaded.document == compiled.document
    assert np.allclose(reloaded.scenario.seam.positions, compiled.scenario.seam.positions)
    assert reloaded.scenario.validation.dense_factor == 2

    # The exported file also runs in the command line without special handling.
    from workcellfit.cli import main as cli_main

    out = tmp_path / "out"
    assert cli_main([str(path), "--out", str(out)]) == 0
    exported = json.loads((out / "export_check.json").read_text(encoding="utf-8"))
    assert exported["scenario"]["name"] == "export_check"
    assert len(exported["results"]) == 1


def test_reload_rejects_tampered_yaml_and_metadata():
    spec = base_doc()
    text = export_yaml(spec)
    assert parse_exported_yaml(text).workcell["name"] == "demo"

    tampered_body = text.replace("spin_samples: 4", "spin_samples: 5", 1)
    assert tampered_body != text
    with pytest.raises(WorkcellError, match="does not match"):
        parse_exported_yaml(tampered_body)

    tampered_pose = text.replace("0.55", "0.56", 1)
    with pytest.raises(WorkcellError, match="does not match"):
        parse_exported_yaml(tampered_pose)

    metadata_lines = [line for line in text.splitlines() if line.startswith("# workcellfit-workcell-v1: ")]
    assert len(metadata_lines) == 1
    no_metadata = text.replace(metadata_lines[0] + "\n", "")
    with pytest.raises(WorkcellError, match="no WorkcellFit custom-workcell metadata"):
        parse_exported_yaml(no_metadata)

    body_only = "\n".join(line for line in text.splitlines() if line != metadata_lines[0])
    bad_token = "# workcellfit-workcell-v1: AAAA\n" + body_only
    with pytest.raises(WorkcellError, match="metadata is not valid"):
        parse_exported_yaml(bad_token)

    # Valid metadata for a different workcell does not match the YAML body.
    import base64

    other = base64.b64encode(json.dumps({"workpiece": {"size_mm": [300, 160, 40]}}).encode()).decode()
    wrong_meta = "# workcellfit-workcell-v1: " + other + "\n" + body_only
    with pytest.raises(WorkcellError, match="does not match"):
        parse_exported_yaml(wrong_meta)

    # A premade scenario YAML is valid YAML but has no editor metadata.
    premade_text = (scenario_catalog.project_root() / "scenarios" / "straight_seam.yaml").read_text(
        encoding="utf-8"
    )
    with pytest.raises(WorkcellError, match="no WorkcellFit custom-workcell metadata"):
        parse_exported_yaml(premade_text)

    with pytest.raises(WorkcellError, match="empty"):
        parse_exported_yaml("   ")
    with pytest.raises(WorkcellError, match="mapping at the top level"):
        parse_exported_yaml("- a\n- b\n")
    with pytest.raises(WorkcellError, match="too large"):
        parse_exported_yaml("x" * 100_001)
    with pytest.raises(WorkcellError, match="not valid YAML"):
        parse_exported_yaml("name: [unclosed")
    with pytest.raises(WorkcellError, match="not valid YAML"):
        parse_exported_yaml('!!python/object/apply:os.system ["echo unsafe"]\n')


# ------------------------------------------------------------------ invalid input


@pytest.mark.parametrize(
    "mutate, message",
    [
        (lambda s: s["workpiece"].__setitem__("size_mm", [0, 10, 10]), "positive"),
        (lambda s: s["workpiece"].__setitem__("size_mm", [-5, 10, 10]), "positive"),
        (lambda s: s["workpiece"].__setitem__("xyz_mm", [float("nan"), 0, 0]), "finite"),
        (lambda s: s["workpiece"].__setitem__("xyz_mm", [1, 2]), "list of 3"),
        (lambda s: s["seam"].__setitem__("points_mm", [[-101, 0], [0, 0]]), "outside the top face"),
        (lambda s: s["seam"].__setitem__("points_mm", [[0, 0], [0, 0]]), "too close"),
        (lambda s: s["seam"].__setitem__("points_mm", [[-50, 0], [0, 0], [50, 0]]), "exactly two"),
        (lambda s: s["seam"].update(mode="multi", points_mm=[[0, 0]]), "between 2 and 200"),
        (lambda s: s["seam"].__setitem__("face", "sideways"), "seam.face must be one of"),
        (lambda s: s["seam"].__setitem__("work_angle_deg", 90), "inside \\(-90, 90\\)"),
        (lambda s: s["seam"].update(work_angle_deg=89.5, work_tolerance_deg=0.5), "angle plus tolerance"),
        (lambda s: s["seam"].__setitem__("travel_tolerance_deg", -1), "zero or positive"),
        (lambda s: s["seam"].__setitem__("angle_step_deg", 0), "\\(0, 45\\]"),
        (lambda s: s["seam"].__setitem__("spin_samples", 0), "between 1 and 72"),
        (lambda s: s["seam"].__setitem__("spin_samples", True), "must be a number"),
        (lambda s: s["robot"].__setitem__("mounting", "ceiling"), "mounting must be"),
        (lambda s: s["robot"].__setitem__("model", "ur5e"), "unsupported robot"),
        (lambda s: s["robot"]["search"].__setitem__("z_mm", [-1, 0]), "zero or positive for a floor"),
        (lambda s: s["robot"]["search"].__setitem__("x_mm", [10, -10]), "lower bound exceeds"),
        (
            lambda s: s["robot"]["search"].update(x_mm=[0, 5000], y_mm=[0, 5000], step_mm=50),
            "workcell limit",
        ),
        (lambda s: s["robot"].__setitem__("step_mm", 0), "step_mm must be positive"),
        (lambda s: s.__setitem__("name", "bad name"), "name may only use"),
        (lambda s: s.__setitem__("name", ""), "name must be a non-empty"),
        (lambda s: s.__setitem__("colour", "red"), "unknown key"),
        (lambda s: s.__setitem__("fixtures", [{"name": "workpiece"}]), "reserved"),
        (
            lambda s: s.__setitem__(
                "fixtures", [{"name": "a"}, {"name": "A"}]
            ),
            "duplicate object name",
        ),
        (lambda s: s.__setitem__("fixtures", [{} for _ in range(MAX_FIXTURES + 1)]), "at most 8"),
        (lambda s: s.__setitem__("fixtures", [{"name": "x", "kind": "table"}]), "must be 'fixture' or 'obstacle'"),
        (lambda s: s.__setitem__("fixtures", [{"name": "x", "size_mm": [10, 0, 10]}]), "positive"),
        (lambda s: s["collision"].__setitem__("resolution_rad", 0), "in \\(0, pi\\]"),
        (lambda s: s["collision"].update(resolution_rad=0.01, min_resolution_rad=0.02), "min_resolution_rad"),
        (lambda s: s["collision"].__setitem__("clearance_threshold_mm", 2000), "\\[0, 1000\\]"),
        (lambda s: s["collision"].__setitem__("max_samples", 0), "between 1 and 200"),
        (lambda s: s["evaluation"].__setitem__("joint_limit_margin", 0.5), "\\[0, 0.5\\)"),
        (lambda s: s["evaluation"].__setitem__("restarts", 13), "between 1 and 12"),
        (lambda s: s["evaluation"].__setitem__("seed", -1), "between 0 and"),
        (lambda s: s["evaluation"].__setitem__("max_joint_jump_deg", 0), "in \\(0, 180\\]"),
        (lambda s: s["evaluation"].__setitem__("seeds_per_layer", 7), "between 0 and 6"),
        (
            lambda s: s["evaluation"].update(robustness_enabled=True, robustness_trials=0),
            "between 1 and 10000",
        ),
        (
            lambda s: s["evaluation"].update(robustness_enabled=True, robustness_required_success_rate=1.5),
            "\\[0, 1\\]",
        ),
        (
            lambda s: s["evaluation"].update(robustness_enabled=True, robustness_base_xyz_mm=[-1, 0, 0]),
            "zero or positive",
        ),
        (lambda s: s["evaluation"].update(dense_enabled=True, dense_factor=1), "between 2 and 20"),
        (
            lambda s: s["evaluation"].update(dense_enabled=True, max_tool_deviation_mm=0),
            "\\(0, 1000\\]",
        ),
        (
            lambda s: s["evaluation"].update(robustness_enabled=True, robustness_collision=True),
            "robustness collision is enabled but collision screening is off",
        ),
        (
            lambda s: s["evaluation"].update(path_enabled=False, robustness_enabled=True),
            "need path continuity",
        ),
        (
            lambda s: s["evaluation"].update(path_enabled=False, dense_enabled=True),
            "need path continuity",
        ),
    ],
)
def test_invalid_geometry_pose_and_options_are_rejected(mutate, message):
    spec = copy.deepcopy(tiny_spec())
    mutate(spec)
    with pytest.raises(WorkcellError, match=message):
        compile_workcell(spec)


def test_wall_mounting_normalizes_but_compile_rejects_it():
    spec = base_doc()
    spec["robot"] = {"mounting": "wall"}
    normalized = normalize_workcell(spec)
    assert normalized["robot"]["mounting"] == "wall"
    with pytest.raises(WorkcellError, match="wall mounting is not supported"):
        compile_workcell(spec)


def test_non_mapping_and_unknown_top_level_keys_are_rejected():
    with pytest.raises(WorkcellError, match="must be a mapping"):
        normalize_workcell([1, 2, 3])
    with pytest.raises(WorkcellError, match="unknown key"):
        normalize_workcell({"colour": "red"})
    with pytest.raises(WorkcellError, match="between 1 and 1"):
        normalize_workcell({"schema_version": 2})
    with pytest.raises(WorkcellError, match="whole number"):
        normalize_workcell({"schema_version": 1.5})


# ------------------------------------------------------------------ premade scenarios


def test_all_premade_scenarios_duplicate_without_changing_geometry(tmp_path):
    ids = scenario_catalog.approved_ids()
    assert len(ids) == 8
    for scenario_id in ids:
        scenario, path = scenario_catalog.load_approved(scenario_id)
        spec = workcell_from_scenario(scenario, name=f"{scenario_id}_copy")
        compiled = compile_workcell(spec)
        copy_scenario = compiled.scenario

        assert copy_scenario.grid.count == scenario.grid.count
        assert copy_scenario.seam.n_waypoints == scenario.seam.n_waypoints
        assert copy_scenario.seam.spin_samples == scenario.seam.spin_samples
        assert copy_scenario.path is not None if scenario.path is not None else copy_scenario.path is None
        assert (copy_scenario.process is not None) == (scenario.process is not None)
        assert (copy_scenario.collision is not None) == (scenario.collision is not None)
        assert (copy_scenario.robustness is not None) == (scenario.robustness is not None)
        assert (copy_scenario.validation is not None) == (scenario.validation is not None)
        assert copy_scenario.seed == scenario.seed
        assert copy_scenario.restarts == scenario.restarts
        assert copy_scenario.criteria.joint_limit_margin == pytest.approx(
            scenario.criteria.joint_limit_margin
        )

        # World-frame seam points are unchanged (workpiece box was only added around them).
        original_local = np.asarray(scenario.seam.positions, dtype=float)
        original_world = (scenario.part_pose[:3, :3] @ original_local.T).T + scenario.part_pose[:3, 3]
        copy_local = np.asarray(copy_scenario.seam.positions, dtype=float)
        copy_world = (copy_scenario.part_pose[:3, :3] @ copy_local.T).T + copy_scenario.part_pose[:3, 3]
        assert np.allclose(copy_world, original_world, atol=3e-5)

        # The part orientation (and therefore normals and torch axes) is kept.
        assert np.allclose(copy_scenario.part_pose[:3, :3], scenario.part_pose[:3, :3], atol=1e-6)
        original_axis = np.asarray(scenario.seam.torch_axis, dtype=float)
        copy_axis = np.asarray(copy_scenario.seam.torch_axis, dtype=float)
        assert np.allclose(copy_axis.reshape(-1, 3)[0], original_axis.reshape(-1, 3)[0], atol=1e-4)

        if scenario.collision is not None:
            original_fixtures = {f.name: f for f in scenario.collision.fixtures}
            copy_fixtures = {f.name: f for f in copy_scenario.collision.fixtures}
            assert set(original_fixtures) == set(copy_fixtures)
            for name, fixture in original_fixtures.items():
                other = copy_fixtures[name]
                assert np.allclose(other.size_m, fixture.size_m, atol=1e-6)
                assert np.allclose(other.xyz, fixture.xyz, atol=1e-6)
                assert np.allclose(other.rpy_deg, fixture.rpy_deg, atol=1e-5)
                assert other.allow_tool_contact == fixture.allow_tool_contact
            assert copy_scenario.collision.self_collision == scenario.collision.self_collision
            assert copy_scenario.collision.resolution_rad == pytest.approx(
                scenario.collision.resolution_rad
            )
            assert copy_scenario.collision.clearance_threshold_m == pytest.approx(
                scenario.collision.clearance_threshold_m
            )
        if scenario.path is not None:
            assert copy_scenario.path.max_joint_jump_deg == pytest.approx(
                scenario.path.max_joint_jump_deg
            )
            assert copy_scenario.path.seeds_per_layer == scenario.path.seeds_per_layer
        if scenario.robustness is not None:
            assert copy_scenario.robustness.trials == scenario.robustness.trials
            assert copy_scenario.robustness.seed == scenario.robustness.seed
            assert copy_scenario.robustness.max_placements == scenario.robustness.max_placements
            assert copy_scenario.robustness.required_success_rate == pytest.approx(
                scenario.robustness.required_success_rate
            )
        if scenario.validation is not None:
            assert copy_scenario.validation.dense_factor == scenario.validation.dense_factor
            assert copy_scenario.validation.max_placements == scenario.validation.max_placements
            assert copy_scenario.validation.max_tool_deviation_m == pytest.approx(
                scenario.validation.max_tool_deviation_m
            )

        # Export and safe reload keep the workcell; the premade file is unchanged on disk.
        text = export_yaml(spec)
        reloaded = parse_exported_yaml(text)
        assert reloaded.workcell == compiled.workcell
        detail = service.scenario_payload(scenario_id)
        assert detail["grid"]["count"] == scenario.grid.count
        assert detail["file"] == path.name
        assert detail["constraints"] == {
            "path_continuity": scenario.path is not None,
            "collision": scenario.collision is not None,
            "process": scenario.process is not None,
            "robustness": scenario.robustness is not None,
            "validation": scenario.validation is not None,
        }


def test_premade_evaluation_still_works_unchanged():
    data = service.evaluate_scenario({"scenario": "welding_seam", "base": {}})
    assert data["scenario"] == "welding_seam"
    assert data["result"]["feasible"] is True
    assert data["process_enabled"] is True
    payload = service.duplicate_scenario_payload("welding_seam")
    assert payload["source_scenario"] == "welding_seam"
    assert payload["workcell"]["name"] == "welding_seam_copy"
    plan = service.grid_plan({"scenario": "welding_seam"})
    events = list(service.grid_events(plan))
    assert events[0]["type"] == "start" and events[0]["count"] == 3
    assert events[-1]["type"] == "done" and events[-1]["feasible"] == 2
    with pytest.raises(scenario_catalog.ScenarioNotFound):
        service.duplicate_scenario_payload("missing")
    with pytest.raises(scenario_catalog.ScenarioNotFound):
        service.duplicate_scenario_payload("../README")


# ------------------------------------------------------------------ custom evaluation


def test_workcell_compile_payload_shape_and_limits(monkeypatch):
    payload = service.workcell_compile_payload({"workcell": tiny_spec()})
    assert set(payload) == {"workcell", "scenario", "compiled", "yaml", "preview", "limits", "candidate_limit_exceeded"}
    assert payload["scenario"]["custom"] is True
    assert payload["scenario"]["grid"]["count"] == 1
    assert payload["candidate_limit_exceeded"] is False
    with pytest.raises(ValueError, match="workcell is required"):
        service.workcell_compile_payload({})
    with pytest.raises(WorkcellError, match="seam.face"):
        service.workcell_compile_payload({"workcell": {"seam": {"face": "nope"}}})

    monkeypatch.setenv("WORKCELLFIT_MAX_CANDIDATES", "1")
    limited = service.workcell_compile_payload({"workcell": base_doc()})
    assert limited["candidate_limit_exceeded"] is True
    assert limited["limits"]["max_candidates"] == 1
    with pytest.raises(service.LimitError, match="at most 1"):
        service.evaluate_scenario({"workcell": base_doc(), "base": {}})
    with pytest.raises(service.LimitError, match="at most 1"):
        service.grid_plan({"workcell": base_doc()})


def test_custom_workcell_evaluate_and_grid_compare():
    spec = tiny_spec()
    single = service.evaluate_scenario(
        {"workcell": spec, "base": {"x_mm": 0, "y_mm": 0, "z_mm": 0, "yaw_deg": 0}}
    )
    result = single["result"]
    assert single["scenario"] == "tiny_custom"
    assert single["path_enabled"] is True
    assert single["collision_enabled"] is False
    assert single["process_enabled"] is False
    assert result["feasible"] is True
    assert result["checks"] == {
        "kinematics": "passed",
        "joint_limits": "passed",
        "path_continuity": "passed",
        "process_orientation": "not_applicable",
        "collision": "not_checked",
        "robustness": "not_evaluated",
    }

    plan = service.grid_plan({"workcell": spec})
    events = list(service.grid_events(plan))
    assert events[0]["type"] == "start" and events[0]["count"] == 1
    candidate = events[1]["candidate"]
    assert events[1]["type"] == "candidate"
    assert events[-1]["type"] == "done" and events[-1]["feasible"] == 1
    assert candidate["feasible"] is True
    assert candidate["status"] == result["status"]
    assert candidate["pass_rate"] == pytest.approx(result["pass_rate"])
    assert candidate["reach_fraction"] == pytest.approx(result["reach_fraction"])
    assert candidate["joint_margin"] == pytest.approx(result["joint_margin"])
    assert candidate["max_joint_step_deg"] == pytest.approx(result["max_joint_step_deg"])

    with pytest.raises(WorkcellError, match="seam.points_mm"):
        service.evaluate_scenario({"workcell": {"seam": {"points_mm": [[0, 0], [0, 0]]}}, "base": {}})


def test_custom_workcell_robustness_and_dense_validation():
    robust_spec = tiny_spec(
        "tiny_robust_custom",
        robustness_enabled=True,
        robustness_trials=2,
        robustness_seed=5,
        robustness_max_placements=1,
        robustness_collision=False,
    )
    robust = service.robustness_payload({"workcell": robust_spec, "trials": 2, "seed": 5})
    assert robust["scenario"] == "tiny_robust_custom"
    assert robust["requested"] == {"trials": 2, "seed": 5, "max_placements": 1, "collision": False}
    assert robust["robustness"]["trials"] == 2
    assert robust["robustness"]["tested_placements"] == 1
    placement = robust["robustness"]["placements"][0]
    assert placement["successes"] + placement["failures"] == 2

    dense_spec = tiny_spec(
        "tiny_dense_custom",
        dense_enabled=True,
        dense_factor=2,
        dense_max_placements=1,
    )
    dense = service.validation_payload({"workcell": dense_spec, "dense_factor": 2, "max_placements": 1})
    assert dense["scenario"] == "tiny_dense_custom"
    assert dense["validation"]["dense_factor"] == 2
    assert dense["validation"]["tested_placements"] == 1
    first = dense["validation"]["placements"][0]
    assert first["dense_waypoints"] > first["sparse_waypoints"]

    with pytest.raises(ValueError, match="no robustness block"):
        service.robustness_payload({"workcell": tiny_spec(), "trials": 1})
    with pytest.raises(ValueError, match="no validation block"):
        service.validation_payload({"workcell": tiny_spec(), "dense_factor": 2})


# ------------------------------------------------------------------ HTTP layer


@contextlib.contextmanager
def running_server():
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_address[1]}"
    finally:
        server.shutdown()
        server.server_close()


def http(url, method="GET", payload=None, raw: bytes | None = None):
    data = raw
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
    request = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(request, timeout=120) as response:
            return response.status, response.read(), dict(response.headers)
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read(), dict(exc.headers)


def test_http_custom_workcell_endpoints():
    spec = tiny_spec(
        "http_custom",
        robustness_enabled=True,
        robustness_trials=2,
        robustness_max_placements=1,
        dense_enabled=True,
        dense_factor=2,
        dense_max_placements=1,
    )
    with running_server() as base:
        status, body, headers = http(f"{base}/workcell.js")
        assert status == 200
        assert len(body) > 1000
        assert "javascript" in {k.lower(): v for k, v in headers.items()}["content-type"]
        status, body, _ = http(f"{base}/")
        assert status == 200 and b"/workcell.js" in body and b"Custom workcell" in body

        status, body, _ = http(f"{base}/api/workcells/compile", method="POST", payload={"workcell": spec})
        assert status == 200
        bundle = json.loads(body)
        assert bundle["workcell"]["name"] == "http_custom"
        assert bundle["scenario"]["grid"]["count"] == 1
        assert "preview" in bundle and "yaml" in bundle

        status, body, _ = http(f"{base}/api/workcells/validate", method="POST", payload={"yaml": bundle["yaml"]})
        assert status == 200
        assert json.loads(body)["workcell"] == bundle["workcell"]

        tampered = bundle["yaml"].replace("spin_samples: 2", "spin_samples: 3", 1)
        status, body, _ = http(f"{base}/api/workcells/validate", method="POST", payload={"yaml": tampered})
        assert status == 400
        assert "does not match" in json.loads(body)["error"]

        status, body, _ = http(
            f"{base}/api/workcells/validate",
            method="POST",
            payload={"yaml": '!!python/object/apply:os.system ["echo unsafe"]'},
        )
        assert status == 400
        assert "error" in json.loads(body)

        status, body, _ = http(
            f"{base}/api/workcells/compile",
            method="POST",
            payload={"workcell": {"robot": {"mounting": "wall"}}},
        )
        assert status == 400
        assert "wall mounting is not supported" in json.loads(body)["error"]

        status, body, _ = http(
            f"{base}/api/workcells/compile",
            method="POST",
            payload={"workcell": {"seam": {"points_mm": [[-999, 0], [0, 0]]}}},
        )
        assert status == 400
        assert "outside the top face" in json.loads(body)["error"]

        status, body, _ = http(f"{base}/api/scenarios/welding_seam/workcell")
        assert status == 200
        duplicate = json.loads(body)
        assert duplicate["source_scenario"] == "welding_seam"
        assert duplicate["workcell"]["name"] == "welding_seam_copy"
        status, _, _ = http(f"{base}/api/scenarios/missing/workcell")
        assert status == 404
        status, _, _ = http(f"{base}/api/scenarios/..%2FREADME/workcell")
        assert status == 404

        status, body, _ = http(
            f"{base}/api/evaluate",
            method="POST",
            payload={"workcell": spec, "base": {"x_mm": 0, "y_mm": 0, "z_mm": 0, "yaw_deg": 0}},
        )
        assert status == 200
        evaluation = json.loads(body)
        assert evaluation["scenario"] == "http_custom"
        assert evaluation["result"]["feasible"] is True

        status, body, _ = http(f"{base}/api/grid", method="POST", payload={"workcell": spec})
        assert status == 200
        lines = [json.loads(line) for line in body.decode("utf-8").splitlines() if line.strip()]
        assert [line["type"] for line in lines] == ["start", "candidate", "done"]
        assert lines[-1]["feasible"] == 1

        status, body, _ = http(
            f"{base}/api/robustness",
            method="POST",
            payload={"workcell": spec, "trials": 2, "seed": 5},
        )
        assert status == 200
        assert json.loads(body)["robustness"]["trials"] == 2

        status, body, _ = http(
            f"{base}/api/validation",
            method="POST",
            payload={"workcell": spec, "dense_factor": 2, "max_placements": 1},
        )
        assert status == 200
        assert json.loads(body)["validation"]["tested_placements"] == 1

        # Premade endpoints still work beside the custom routes.
        status, body, _ = http(f"{base}/api/scenarios/welding_seam")
        assert status == 200
        assert json.loads(body)["grid"]["count"] == 3
        status, body, _ = http(
            f"{base}/api/evaluate",
            method="POST",
            payload={"scenario": "welding_seam", "base": {"x_mm": 0, "y_mm": 0, "z_mm": 0, "yaw_deg": 0}},
        )
        assert status == 200
        assert json.loads(body)["result"]["feasible"] is True

        huge = b'{"workcell":"' + b"x" * (service.MAX_BODY_BYTES + 10) + b'"}'
        status, body, _ = http(f"{base}/api/workcells/compile", method="POST", raw=huge)
        assert status == 413
        assert "too large" in json.loads(body)["error"]
