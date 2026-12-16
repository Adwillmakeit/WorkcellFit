"""Scenario parsing: defaults, resampling and clear rejection of bad input."""

import numpy as np
import pytest
import yaml

from workcellfit.scenario import ScenarioError, load_scenario, parse_scenario


def minimal():
    return {
        "name": "test_seam",
        "seam": {"waypoints_m": [[0.5, 0.0, 0.5], [0.6, 0.0, 0.5]]},
        "search": {
            "x_m": [0.0, 0.1],
            "y_m": [0.0, 0.0],
            "z_m": [0.0, 0.0],
            "yaw_deg": [0.0, 0.0],
        },
    }


def test_defaults():
    scenario = parse_scenario(minimal())
    assert scenario.name == "test_seam"
    assert scenario.robot == "ur10e"
    assert scenario.seam.n_waypoints == 2
    assert scenario.seam.spin_samples == 12
    assert scenario.criteria.required_waypoint_pass_rate == 1.0
    assert scenario.criteria.joint_limit_margin == 0.05
    assert scenario.seed == 0
    assert scenario.restarts == 3
    assert scenario.grid.step_m == 0.05


def test_unknown_key_is_rejected():
    document = minimal()
    document["collision"] = {"min_clearance_m": 0.01}
    with pytest.raises(ScenarioError, match="collision"):
        parse_scenario(document)


def test_missing_search_axis_is_rejected():
    document = minimal()
    del document["search"]["yaw_deg"]
    with pytest.raises(ScenarioError):
        parse_scenario(document)


def test_reversed_bounds_are_rejected():
    document = minimal()
    document["search"]["x_m"] = [0.2, 0.0]
    with pytest.raises(ScenarioError, match="x_m"):
        parse_scenario(document)


def test_path_block_is_optional():
    assert parse_scenario(minimal()).path is None
    document = minimal()
    document["path"] = {"max_joint_jump_deg": 30.0, "seeds_per_layer": 1}
    settings = parse_scenario(document).path
    assert settings.max_joint_jump_deg == 30.0
    assert settings.seeds_per_layer == 1


def test_path_mode_requires_every_waypoint():
    document = minimal()
    document["path"] = {}
    document["criteria"] = {"required_waypoint_pass_rate": 0.9}
    with pytest.raises(ScenarioError, match="required_waypoint_pass_rate"):
        parse_scenario(document)


def test_path_block_rejects_a_bad_jump():
    document = minimal()
    document["path"] = {"max_joint_jump_deg": 0.0}
    with pytest.raises(ScenarioError, match="max_joint_jump_deg"):
        parse_scenario(document)


def test_name_cannot_escape_a_directory():
    document = minimal()
    document["name"] = "../escape"
    with pytest.raises(ScenarioError):
        parse_scenario(document)


def test_part_pose_moves_the_seam():
    document = minimal()
    document["part"] = {"pose": {"xyz": [0.0, 0.0, 0.2], "rpy_deg": [0.0, 0.0, 0.0]}}
    scenario = parse_scenario(document)
    assert scenario.part_pose[2, 3] == pytest.approx(0.2)
    frames = scenario.seam.frames(scenario.part_pose)
    assert frames[0, 0, 2, 3] == pytest.approx(0.7)


def test_spacing_resamples_the_polyline():
    document = minimal()
    document["seam"]["waypoints_m"] = [[0.0, 0.0, 0.0], [0.10, 0.0, 0.0]]
    document["seam"]["spacing_m"] = 0.025
    scenario = parse_scenario(document)
    assert scenario.seam.n_waypoints == 5
    assert scenario.seam.positions[-1, 0] == pytest.approx(0.10)


def test_spacing_needs_a_non_degenerate_seam():
    document = minimal()
    document["seam"]["waypoints_m"] = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    document["seam"]["spacing_m"] = 0.01
    with pytest.raises(ScenarioError):
        parse_scenario(document)


def test_torch_axis_is_normalised():
    document = minimal()
    document["seam"]["torch_axis"] = [0.0, 0.0, -2.0]
    scenario = parse_scenario(document)
    assert np.allclose(scenario.seam.torch_axis[0], [0.0, 0.0, -1.0])


def test_load_from_yaml_file(tmp_path):
    path = tmp_path / "scenario.yaml"
    path.write_text(yaml.safe_dump(minimal()), encoding="utf-8")
    scenario = load_scenario(path)
    assert scenario.seam.n_waypoints == 2


def test_validation_block_needs_a_path_block():
    document = minimal()
    document["validation"] = {"dense_factor": 2}
    with pytest.raises(ScenarioError, match="path block"):
        parse_scenario(document)


def test_validation_defaults_and_values_are_parsed():
    document = minimal()
    document["path"] = {}
    document["validation"] = {}
    settings = parse_scenario(document).validation
    assert settings.dense_factor == 2
    assert settings.max_placements == 3
    assert settings.max_tool_deviation_m is None

    document["validation"] = {
        "dense_factor": 5,
        "max_placements": 2,
        "max_tool_deviation_m": 0.001,
    }
    settings = parse_scenario(document).validation
    assert settings.dense_factor == 5
    assert settings.max_placements == 2
    assert settings.max_tool_deviation_m == pytest.approx(0.001)


def test_validation_rejects_a_bad_factor_and_unknown_key():
    document = minimal()
    document["path"] = {}
    document["validation"] = {"dense_factor": 1}
    with pytest.raises(ScenarioError, match="dense_factor"):
        parse_scenario(document)
    document["validation"] = {"spacing": 2}
    with pytest.raises(ScenarioError, match="unknown key"):
        parse_scenario(document)


def test_robustness_block_needs_a_path_block():
    document = minimal()
    document["robustness"] = {"trials": 5}
    with pytest.raises(ScenarioError, match="path block"):
        parse_scenario(document)


def test_robustness_ranges_and_seed_are_parsed():
    document = minimal()
    document["path"] = {}
    document["run"] = {"seed": 7}
    document["robustness"] = {
        "trials": 20,
        "base": {"xyz_m": [[-0.01, 0.01], [0.0, 0.0], [0.0, 0.0]]},
    }
    settings = parse_scenario(document).robustness
    assert settings.trials == 20
    assert settings.seed == 7  # follows run.seed when not set
    assert settings.base.xyz_m[0] == (-0.01, 0.01)
    assert settings.base.xyz_m[1] == (0.0, 0.0)
    assert settings.part.is_zero


def test_robustness_threshold_and_placement_cap_are_parsed():
    document = minimal()
    document["path"] = {}
    document["robustness"] = {"trials": 10, "required_success_rate": 0.8, "max_placements": 3}
    settings = parse_scenario(document).robustness
    assert settings.trials == 10
    assert settings.required_success_rate == pytest.approx(0.8)
    assert settings.max_placements == 3


def test_robustness_rejects_a_threshold_above_one():
    document = minimal()
    document["path"] = {}
    document["robustness"] = {"required_success_rate": 1.5}
    with pytest.raises(ScenarioError, match="required_success_rate"):
        parse_scenario(document)


def test_robustness_rejects_a_bad_placement_cap():
    document = minimal()
    document["path"] = {}
    document["robustness"] = {"max_placements": 0}
    with pytest.raises(ScenarioError, match="max_placements"):
        parse_scenario(document)


def test_robustness_rejects_a_reversed_range():
    document = minimal()
    document["path"] = {}
    document["robustness"] = {"base": {"xyz_m": [[0.02, -0.02], [0.0, 0.0], [0.0, 0.0]]}}
    with pytest.raises(ScenarioError, match="lower bound"):
        parse_scenario(document)


def test_robustness_collision_flag_follows_the_collision_block():
    document = minimal()
    document["path"] = {}
    document["robustness"] = {"trials": 2}
    assert parse_scenario(document).robustness.collision is False

    document["collision"] = {}
    assert parse_scenario(document).robustness.collision is True

    document["robustness"] = {"trials": 2, "collision": False}
    assert parse_scenario(document).robustness.collision is False


def test_robustness_rejects_collision_without_a_collision_block():
    document = minimal()
    document["path"] = {}
    document["robustness"] = {"trials": 2, "collision": True}
    with pytest.raises(ScenarioError, match="no collision block"):
        parse_scenario(document)

    document["collision"] = {}
    document["robustness"] = {"trials": 2, "collision": "yes"}
    with pytest.raises(ScenarioError, match="true or false"):
        parse_scenario(document)


def test_load_rejects_broken_yaml(tmp_path):
    path = tmp_path / "scenario.yaml"
    path.write_text("seam: [unclosed\n", encoding="utf-8")
    with pytest.raises(ScenarioError, match="YAML"):
        load_scenario(path)
