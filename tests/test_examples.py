"""The shipped scenarios must stay valid, and the CLI must run one of them."""

from pathlib import Path

import pytest

from workcellfit.cli import main
from workcellfit.robots.catalog import load_robot
from workcellfit.scenario import load_scenario

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = sorted((ROOT / "scenarios").glob("*.yaml"))


def test_there_are_example_scenarios():
    assert SCENARIOS


@pytest.mark.parametrize("path", SCENARIOS, ids=lambda path: path.stem)
def test_example_scenario_parses(path):
    scenario = load_scenario(path)
    assert scenario.name == path.stem
    assert scenario.seam.n_waypoints >= 2


def test_path_seam_scenario_runs_end_to_end(tmp_path):
    out = tmp_path / "out"

    assert main([str(ROOT / "scenarios" / "path_seam.yaml"), "--out", str(out)]) == 0
    assert (out / "path_seam.json").is_file()
    assert (out / "path_seam.csv").is_file()
    assert (out / "path_seam_dense.csv").is_file()


def test_missing_robot_directory_is_a_clear_error(tmp_path):
    absent = tmp_path / "absent"

    with pytest.raises(FileNotFoundError, match="--robot-dir"):
        load_robot("ur10e", absent)
