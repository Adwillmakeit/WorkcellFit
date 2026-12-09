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


def test_cli_rejects_a_bad_scenario(tmp_path, capsys):
    path = tmp_path / "bad.yaml"
    path.write_text("seam: {waypoints_m: [[0, 0, 0]]}\n", encoding="utf-8")

    assert main([str(path)]) == 2
    assert "error:" in capsys.readouterr().err
