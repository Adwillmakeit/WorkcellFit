"""End-to-end: a YAML scenario in, JSON and CSV out, same bytes on a rerun."""

import csv
import json

import yaml

from workcellfit.cli import main

SCENARIO = {
    "name": "tiny",
    "robot": "ur10e",
    "seam": {
        "waypoints_m": [[0.50, 0.0, 0.45], [0.60, 0.0, 0.45]],
        "torch_axis": [0.0, 0.0, -1.0],
        "spin_samples": 2,
    },
    "search": {
        "x_m": [0.0, 0.0],
        "y_m": [0.0, 0.0],
        "z_m": [0.0, 0.0],
        "yaw_deg": [0.0, 0.0],
    },
    "run": {"seed": 1, "restarts": 1},
}


def write_scenario(tmp_path):
    path = tmp_path / "tiny.yaml"
    path.write_text(yaml.safe_dump(SCENARIO), encoding="utf-8")
    return path


def robust_scenario():
    document = {
        **SCENARIO,
        "name": "tiny_robust",
        "path": {"max_joint_jump_deg": 40.0, "seeds_per_layer": 1},
        "robustness": {
            "trials": 2,
            "required_success_rate": 0.9,
            "max_placements": 1,
            "base": {"xyz_m": [[-0.01, 0.01], [0.0, 0.0], [0.0, 0.0]]},
        },
    }
    return document


def write_robust_scenario(tmp_path):
    path = tmp_path / "tiny_robust.yaml"
    path.write_text(yaml.safe_dump(robust_scenario()), encoding="utf-8")
    return path


def strip_runtime(node):
    """Drop the measured runtime, the only value that changes on a rerun."""
    if isinstance(node, dict):
        return {key: strip_runtime(value) for key, value in node.items() if key != "runtime_s"}
    if isinstance(node, list):
        return [strip_runtime(value) for value in node]
    return node


def test_cli_exports_json_and_csv(tmp_path, capsys):
    path = write_scenario(tmp_path)
    out = tmp_path / "out"

    assert main([str(path), "--out", str(out)]) == 0

    document = json.loads((out / "tiny.json").read_text(encoding="utf-8"))
    assert document["scenario"]["name"] == "tiny"
    assert document["scenario"]["robot"] == "ur10e"
    assert document["scenario"]["seed"] == 1
    assert document["not_checked"] == ["collision", "work_angle_cone"]
    assert document["checked"] == ["reach", "joint_limits"]
    assert document["summary"]["candidates"] == 1
    assert len(document["results"]) == 1

    with (out / "tiny.csv").open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 1
    assert rows[0]["index"] == "0"
    assert rows[0]["feasible"] in ("true", "false")
    assert rows[0]["pass_rate"] in ("0.0", "0.5", "1.0")

    assert "Collision and path continuity are not checked." in capsys.readouterr().out


def test_cli_is_reproducible(tmp_path):
    path = write_scenario(tmp_path)
    first = tmp_path / "first"
    second = tmp_path / "second"

    assert main([str(path), "--out", str(first)]) == 0
    assert main([str(path), "--out", str(second)]) == 0

    for name in ("tiny.json", "tiny.csv"):
        assert (first / name).read_bytes() == (second / name).read_bytes()


def test_cli_exports_the_robustness_report(tmp_path, capsys):
    path = write_robust_scenario(tmp_path)
    out = tmp_path / "out"

    assert main([str(path), "--out", str(out), "--seed", "5"]) == 0
    printed = capsys.readouterr().out
    assert "preliminary kinematic robustness only" in printed
    assert "Threshold: 90%" in printed
    assert "Seed: 5" in printed
    assert "Collision: disabled" in printed
    assert "Collision is not checked." in printed

    document = json.loads((out / "tiny_robust.json").read_text(encoding="utf-8"))
    robustness = document["robustness"]
    assert robustness["label"] == "preliminary kinematic robustness only"
    assert robustness["collision_enabled"] is False
    assert robustness["collision_sampling"] is None
    assert document["collision"]["enabled"] is False
    assert robustness["seed"] == 5  # follows the --seed override
    assert robustness["trials"] == 2
    assert robustness["required_success_rate"] == 0.9
    assert robustness["base_ranges"]["xyz_m"][0] == [-0.01, 0.01]
    assert robustness["tested_placements"] == 1
    assert robustness["runtime_s"] >= 0.0
    assert "not a confidence level" in robustness["statistical_note"]
    placement = robustness["placements"][0]
    assert placement["successes"] + placement["failures"] == 2
    assert placement["success_rate"] == placement["successes"] / 2
    assert placement["verdict"] in ("pass", "fail")
    assert "preliminary_robustness" in document["checked"]
    assert "statistical_guarantee" in document["not_checked"]

    interval = placement["success_rate_interval"]
    assert interval["low"] <= placement["success_rate"] <= interval["high"]
    assert interval["confidence"] == 0.95

    with (out / "tiny_robust_robustness.csv").open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 1
    assert rows[0]["required_success_rate"] == "0.9"
    assert rows[0]["trials"] == "2"
    assert rows[0]["seed"] == "5"
    assert rows[0]["verdict"] == placement["verdict"]
    assert rows[0]["ci_low"] != "" and rows[0]["ci_high"] != ""
    assert rows[0]["collision_enabled"] == "false"
    assert rows[0]["collision_failure_pct"] != ""

    second = tmp_path / "second"
    assert main([str(path), "--out", str(second), "--seed", "5"]) == 0
    first_document = strip_runtime(json.loads((out / "tiny_robust.json").read_text(encoding="utf-8")))
    second_document = strip_runtime(json.loads((second / "tiny_robust.json").read_text(encoding="utf-8")))
    assert first_document == second_document


def collision_robust_scenario(collision_enabled=True):
    document = robust_scenario()
    document["name"] = "tiny_robust_collision"
    document["collision"] = {
        "self_collision": False,
        "resolution_rad": 0.2,
        "adaptive": True,
        "min_resolution_rad": 0.05,
        "max_samples": 4,
        "max_refinements": 0,
        "clearance_threshold_m": 0.0,
        "fixtures": [
            {
                "name": "far_post",
                "size_m": [0.05, 0.05, 0.05],
                "xyz": [10.0, 10.0, 10.0],
            }
        ],
    }
    document["robustness"]["collision"] = collision_enabled
    return document


def test_cli_exports_collision_configuration_and_categories(tmp_path, capsys):
    path = tmp_path / "tiny_robust_collision.yaml"
    path.write_text(yaml.safe_dump(collision_robust_scenario()), encoding="utf-8")
    out = tmp_path / "out"

    assert main([str(path), "--out", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "preliminary robustness with sampled collision screening" in printed
    assert "Collision: enabled" in printed
    assert "Collision sampling: adaptive" in printed
    assert "Failure categories:" in printed
    assert "Collision samples:" in printed
    assert "Collision is checked at the stated sampling settings." in printed

    document = json.loads(
        (out / "tiny_robust_collision.json").read_text(encoding="utf-8")
    )
    assert document["collision"]["enabled"] is True
    assert document["collision"]["self_collision"] is False
    assert document["collision"]["fixtures"][0]["name"] == "far_post"
    assert document["collision"]["fixtures"][0]["xyz_m"] == [10.0, 10.0, 10.0]
    assert document["collision"]["sampling"]["resolution_rad"] == 0.2
    assert "robustness_collision" in document["checked"]

    robustness = document["robustness"]
    assert robustness["collision_enabled"] is True
    assert robustness["collision_sampling"]["resolution_rad"] == 0.2
    assert robustness["collision_sampling"]["adaptive"] is True
    assert robustness["collision_sampling"]["max_samples"] == 4
    assert set(robustness["failure_categories"]) == {
        "kinematic_failure",
        "joint_limit_failure",
        "path_discontinuity",
        "orientation_failure",
        "collision_failure",
        "evaluation_error",
    }
    placement = robustness["placements"][0]
    assert placement["collision_enabled"] is True
    assert placement["collision_sampling"]["resolution_rad"] == 0.2
    assert placement["collision_samples"] >= 0
    assert placement["collision_refined_samples"] >= 0
    assert placement["failure_categories"]["collision_failure"]["count"] == 0

    with (out / "tiny_robust_collision.csv").open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert rows[0]["collision_enabled"] == "true"
    assert rows[0]["collision_resolution_rad"] == "0.2"
    assert rows[0]["collision_max_samples"] == "4"
    assert "far_post" in rows[0]["collision_fixtures"]

    with (out / "tiny_robust_collision_robustness.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        robust_rows = list(csv.DictReader(handle))
    assert robust_rows[0]["collision_enabled"] == "true"
    assert robust_rows[0]["collision_adaptive"] == "true"
    assert robust_rows[0]["collision_resolution_rad"] == "0.2"
    assert robust_rows[0]["collision_failure_pct"] != ""
    assert robust_rows[0]["kinematic_failure_pct"] != ""


def test_cli_can_disable_collision_in_robustness_only(tmp_path, capsys):
    path = tmp_path / "tiny_robust_kinematic.yaml"
    path.write_text(
        yaml.safe_dump(collision_robust_scenario(collision_enabled=False)),
        encoding="utf-8",
    )
    out = tmp_path / "out"

    assert main([str(path), "--out", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "Collision: disabled" in printed
    assert "Collision is not checked." in printed

    document = json.loads(
        (out / "tiny_robust_collision.json").read_text(encoding="utf-8")
    )
    assert document["collision"]["enabled"] is True
    assert document["robustness"]["collision_enabled"] is False
    assert document["robustness"]["placements"][0]["collision_enabled"] is False
    with (out / "tiny_robust_collision_robustness.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        rows = list(csv.DictReader(handle))
    assert rows[0]["collision_enabled"] == "false"


def test_cli_exports_the_dense_validation(tmp_path, capsys):
    document = {
        "name": "tiny_dense",
        "robot": "ur10e",
        "seam": {
            "waypoints_m": [[0.50, 0.0, 0.50], [0.60, 0.0, 0.50]],
            "torch_axis": [0.0, 0.0, -1.0],
            "spin_samples": 2,
        },
        "search": {
            "x_m": [0.0, 0.0],
            "y_m": [0.0, 0.0],
            "z_m": [0.0, 0.0],
            "yaw_deg": [0.0, 0.0],
        },
        "path": {"max_joint_jump_deg": 40.0, "seeds_per_layer": 1},
        "validation": {"dense_factor": 2, "max_placements": 1},
        "run": {"seed": 0, "restarts": 2},
    }
    path = tmp_path / "tiny_dense.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    out = tmp_path / "out"

    assert main([str(path), "--out", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "Dense continuity" in printed
    assert "not a proof" in printed

    exported = json.loads((out / "tiny_dense.json").read_text(encoding="utf-8"))
    assert "dense_continuity" in exported["checked"]
    report = exported["validation"]
    assert report["dense_factor"] == 2
    assert report["tested_placements"] == 1
    assert report["tested_all_feasible_placements"] is True
    assert report["scope"].startswith("Dense-checked all 1")
    assert "dense_continuity_for_untested_placements" not in exported["not_checked"]
    assert report["placements"][0]["dense_waypoints"] > report["placements"][0]["sparse_waypoints"]
    assert report["placements"][0]["verdict"] in ("pass", "fail")

    with (out / "tiny_dense_dense.csv").open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 1
    assert rows[0]["dense_factor"] == "2"


def test_cli_does_not_claim_a_dense_check_it_did_not_run(tmp_path):
    document = {
        "name": "far_dense",
        "robot": "ur10e",
        "seam": {
            "waypoints_m": [[5.0, 0.0, 0.5], [5.1, 0.0, 0.5]],
            "torch_axis": [0.0, 0.0, -1.0],
            "spin_samples": 2,
        },
        "search": {
            "x_m": [0.0, 0.0],
            "y_m": [0.0, 0.0],
            "z_m": [0.0, 0.0],
            "yaw_deg": [0.0, 0.0],
        },
        "path": {"max_joint_jump_deg": 40.0, "seeds_per_layer": 1},
        "validation": {"dense_factor": 2, "max_placements": 1},
        "run": {"seed": 0, "restarts": 1},
    }
    path = tmp_path / "far_dense.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    out = tmp_path / "out"

    assert main([str(path), "--out", str(out)]) == 0

    exported = json.loads((out / "far_dense.json").read_text(encoding="utf-8"))
    assert exported["summary"]["feasible"] == 0
    assert "dense_continuity" in exported["not_checked"]
    assert "dense_continuity" not in exported["checked"]
    report = exported["validation"]
    assert report["tested_placements"] == 0
    assert report["scope"].startswith("No placement was dense-checked")


def test_cli_rejects_a_bad_scenario(tmp_path, capsys):
    path = tmp_path / "bad.yaml"
    path.write_text("seam: {waypoints_m: [[0, 0, 0]]}\n", encoding="utf-8")

    assert main([str(path)]) == 2
    assert "error:" in capsys.readouterr().err
