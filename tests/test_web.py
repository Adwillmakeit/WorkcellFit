"""Tests for the scenario-driven web API.

Unit tests use tiny temporary scenarios so the suite stays fast. One parity
test compares the browser API grid result with the CLI JSON export through the
same engine calls. HTTP tests start the real handler on an ephemeral port.
"""

from __future__ import annotations

import contextlib
import json
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest
import yaml

from workcellfit.cli import main as cli_main
from workcellfit.web import scenarios as scenario_catalog
from workcellfit.web import service
from workcellfit.web.server import Handler


def tiny_document(name="tiny_web", **extra):
    document = {
        "name": name,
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
    document.update(extra)
    return document


@pytest.fixture
def temp_scenarios(tmp_path, monkeypatch):
    folder = tmp_path / "scenarios"
    folder.mkdir()
    files = {
        "tiny_web.yaml": tiny_document("tiny_web"),
        "tiny_path.yaml": tiny_document(
            "tiny_path", path={"max_joint_jump_deg": 40.0, "seeds_per_layer": 1}
        ),
        "tiny_robust.yaml": tiny_document(
            "tiny_robust",
            path={"max_joint_jump_deg": 40.0, "seeds_per_layer": 1},
            robustness={
                "trials": 2,
                "required_success_rate": 0.9,
                "max_placements": 1,
                "base": {"xyz_m": [[-0.01, 0.01], [0.0, 0.0], [0.0, 0.0]]},
            },
        ),
        "tiny_dense.yaml": tiny_document(
            "tiny_dense",
            path={"max_joint_jump_deg": 40.0, "seeds_per_layer": 1},
            validation={"dense_factor": 2, "max_placements": 1},
        ),
    }
    for filename, document in files.items():
        (folder / filename).write_text(yaml.safe_dump(document), encoding="utf-8")
    monkeypatch.setenv("WORKCELLFIT_SCENARIOS", str(folder))
    scenario_catalog._approved_paths.cache_clear()
    yield folder
    scenario_catalog._approved_paths.cache_clear()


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


# ------------------------------------------------------------------ bundled catalog


def test_bundled_scenarios_are_listed_without_paths():
    scenario_catalog._approved_paths.cache_clear()
    payload = service.list_scenarios_payload()
    ids = [item["id"] for item in payload["scenarios"]]
    assert {
        "welding_seam",
        "welding_orientation_failure",
        "collision_seam",
        "robust_collision_demo",
        "path_seam",
    } <= set(ids)
    for item in payload["scenarios"]:
        assert set(item) == {
            "id",
            "name",
            "file",
            "description",
            "robot",
            "waypoints",
            "candidates",
            "constraints",
        }
        assert "/" not in item["file"] and "\\" not in item["file"]
    detail = service.scenario_payload("welding_seam")
    assert detail["constraints"] == {
        "path_continuity": True,
        "collision": False,
        "process": True,
        "robustness": False,
        "validation": False,
    }
    assert detail["process"]["enabled"] is True
    assert detail["process"]["configuration"]["desired_work_angle_deg"][0] == pytest.approx(
        10.0, abs=1e-3
    )
    assert detail["collision"]["enabled"] is False
    assert detail["plot"]["seam_world_m"][0][0] == pytest.approx(0.45)
    assert detail["grid"]["count"] == 3


def test_demo_scenario_filter(temp_scenarios, monkeypatch):
    monkeypatch.setenv("WORKCELLFIT_DEMO_SCENARIOS", "tiny_path, tiny_web, unknown")
    assert scenario_catalog.approved_ids() == ["tiny_path", "tiny_web"]
    # A filter that matches nothing falls back to the full list.
    monkeypatch.setenv("WORKCELLFIT_DEMO_SCENARIOS", "unknown")
    assert scenario_catalog.approved_ids() == [
        "tiny_dense",
        "tiny_path",
        "tiny_robust",
        "tiny_web",
    ]
    # A filtered-out scenario is rejected even if it exists on disk.
    monkeypatch.setenv("WORKCELLFIT_DEMO_SCENARIOS", "tiny_web")
    with pytest.raises(ValueError):
        service.scenario_payload("tiny_path")
    monkeypatch.delenv("WORKCELLFIT_DEMO_SCENARIOS")


@pytest.mark.parametrize(
    "scenario_id",
    ["../README", "scenarios/welding_seam", "missing", "", "welding_seam.yaml"],
)
def test_only_approved_scenario_ids_are_accepted(scenario_id):
    with pytest.raises(ValueError):
        service.scenario_payload(scenario_id)
    with pytest.raises(ValueError):
        service.evaluate_scenario({"scenario": scenario_id, "base": {}})


# ------------------------------------------------------------------ scenario API


def test_scenario_evaluate_reports_honest_checks(temp_scenarios):
    data = service.evaluate_scenario(
        {
            "scenario": "tiny_web",
            "base": {"x_mm": 0, "y_mm": 0, "z_mm": 0, "yaw_deg": 0},
        }
    )
    result = data["result"]
    assert result["feasible"] is True
    assert result["status"] == "feasible"
    assert result["checks"] == {
        "kinematics": "passed",
        "joint_limits": "passed",
        "path_continuity": "not_checked",
        "process_orientation": "not_applicable",
        "collision": "not_checked",
        "robustness": "not_evaluated",
    }
    assert data["path_enabled"] is False
    assert data["collision_enabled"] is False
    assert data["process_enabled"] is False
    assert result["collision_samples"] == 0
    assert result["min_clearance_m"] is None


def test_scenario_evaluate_rejects_bad_base_values(temp_scenarios):
    with pytest.raises(ValueError, match="base.x_mm"):
        service.evaluate_scenario({"scenario": "tiny_web", "base": {"x_mm": "abc"}})
    with pytest.raises(ValueError, match="base.yaw_deg"):
        service.evaluate_scenario({"scenario": "tiny_web", "base": {"yaw_deg": None}})
    with pytest.raises(ValueError, match="scenario id is required"):
        service.evaluate_scenario({"base": {}})


def test_path_scenario_checks_path_continuity(temp_scenarios):
    data = service.evaluate_scenario({"scenario": "tiny_path", "base": {}})
    assert data["result"]["feasible"] is True
    assert data["result"]["checks"]["path_continuity"] == "passed"
    assert data["result"]["max_joint_step_deg"] is not None


def test_grid_stream_matches_cli_export(temp_scenarios, tmp_path):
    out = tmp_path / "out"
    assert cli_main([str(temp_scenarios / "tiny_path.yaml"), "--out", str(out)]) == 0
    exported = json.loads((out / "tiny_path.json").read_text(encoding="utf-8"))

    plan = service.grid_plan({"scenario": "tiny_path"})
    events = list(service.grid_events(plan))
    assert events[0]["type"] == "start"
    assert events[0]["count"] == 1
    assert events[0]["path_enabled"] is True
    candidate = events[1]["candidate"]
    assert events[1]["type"] == "candidate"
    assert events[2]["type"] == "done"
    assert events[2]["feasible"] == 1
    assert events[2]["runtime_s"] >= 0.0

    record = exported["results"][0]
    assert candidate["feasible"] == record["feasible"]
    assert candidate["status"] == record["status"]
    assert candidate["x_mm"] == pytest.approx(record["x_m"] * 1000.0, abs=0.01)
    assert candidate["pass_rate"] == pytest.approx(record["pass_rate"])
    assert candidate["reach_fraction"] == pytest.approx(record["reach_fraction"])
    assert candidate["joint_margin"] == pytest.approx(record["joint_margin"])
    assert candidate["min_manipulability"] == pytest.approx(record["min_manipulability"])
    assert candidate["max_joint_step_deg"] == pytest.approx(
        record["max_joint_step_deg"], abs=1e-3
    )
    assert candidate["collision_samples"] == record["collision_samples"]


def test_individual_evaluate_matches_grid_candidate(temp_scenarios):
    plan = service.grid_plan({"scenario": "tiny_path"})
    candidate = list(service.grid_events(plan))[1]["candidate"]
    single = service.evaluate_scenario({"scenario": "tiny_path", "base": {}})["result"]
    for key in (
        "feasible",
        "status",
        "pass_rate",
        "reach_fraction",
        "joint_margin",
        "min_manipulability",
        "max_joint_step_deg",
    ):
        assert single[key] == candidate[key]


# ------------------------------------------------------------------ robustness and dense


def test_robustness_runs_and_reports_settings(temp_scenarios):
    data = service.robustness_payload({"scenario": "tiny_robust", "trials": 2, "seed": 5})
    robustness = data["robustness"]
    assert data["requested"]["trials"] == 2
    assert data["requested"]["seed"] == 5
    assert robustness["trials"] == 2
    assert robustness["seed"] == 5
    assert robustness["collision_enabled"] is False
    assert robustness["process_enabled"] is False
    assert robustness["tested_placements"] == 1
    placement = robustness["placements"][0]
    assert placement["successes"] + placement["failures"] == 2
    interval = placement["success_rate_interval"]
    assert interval["low"] <= placement["success_rate"] <= interval["high"]
    assert set(robustness["failure_categories"]) == {
        "kinematic_failure",
        "joint_limit_failure",
        "path_discontinuity",
        "orientation_failure",
        "collision_failure",
        "evaluation_error",
    }
    assert robustness["statistical_note"]
    assert "not a confidence level" in robustness["statistical_note"]


def test_robustness_does_not_silently_reduce_trials(temp_scenarios, monkeypatch):
    monkeypatch.setenv("WORKCELLFIT_MAX_TRIALS", "1")
    with pytest.raises(service.LimitError, match="will not reduce"):
        service.robustness_payload({"scenario": "tiny_robust", "trials": 2})
    # The scenario default (2) also exceeds the limit and is rejected, not cut.
    with pytest.raises(service.LimitError, match="allows at most 1"):
        service.robustness_payload({"scenario": "tiny_robust"})
    data = service.robustness_payload({"scenario": "tiny_robust", "trials": 1})
    assert data["requested"]["trials"] == 1
    assert data["robustness"]["placements"][0]["trials"] == 1


def test_robustness_rejects_bad_overrides_and_missing_block(temp_scenarios):
    with pytest.raises(ValueError, match="no robustness block"):
        service.robustness_payload({"scenario": "tiny_web"})
    with pytest.raises(ValueError, match="whole number"):
        service.robustness_payload({"scenario": "tiny_robust", "trials": 2.5})
    with pytest.raises(ValueError, match="between 1 and 10000"):
        service.robustness_payload({"scenario": "tiny_robust", "trials": 0})
    with pytest.raises(ValueError, match="collision block"):
        service.robustness_payload({"scenario": "tiny_robust", "collision": True})
    with pytest.raises(ValueError, match="seed must be between 0"):
        service.robustness_payload({"scenario": "tiny_robust", "trials": 2, "seed": -1})


def test_robustness_placement_limit_is_reported(temp_scenarios, monkeypatch):
    monkeypatch.setenv("WORKCELLFIT_MAX_ROBUSTNESS_PLACEMENTS", "1")
    with pytest.raises(service.LimitError, match="allows at most 1"):
        service.robustness_payload({"scenario": "tiny_robust", "max_placements": 2})


def test_dense_validation_payload(temp_scenarios):
    data = service.validation_payload(
        {"scenario": "tiny_dense", "dense_factor": 2, "max_placements": 1}
    )
    validation = data["validation"]
    assert validation["dense_factor"] == 2
    assert validation["tested_placements"] == 1
    assert validation["placements"][0]["dense_waypoints"] > validation["placements"][0][
        "sparse_waypoints"
    ]
    assert validation["note"]
    with pytest.raises(ValueError, match="no validation block"):
        service.validation_payload({"scenario": "tiny_web"})
    with pytest.raises(ValueError, match="between 2 and 20"):
        service.validation_payload({"scenario": "tiny_dense", "dense_factor": 1})


def test_concurrency_limit_returns_busy(monkeypatch):
    monkeypatch.setenv("WORKCELLFIT_MAX_CONCURRENT_JOBS", "1")
    with service.job_slot():
        with pytest.raises(service.BusyError):
            with service.job_slot():
                pass


# ------------------------------------------------------------------ HTTP layer


def test_http_health_static_and_api(temp_scenarios):
    with running_server() as base:
        status, body, headers = http(f"{base}/api/health")
        assert status == 200
        health = json.loads(body)
        assert health["status"] == "ok"
        assert health["service"] == "workcellfit"
        assert health["robot"] == "ur10e"
        assert health["scenarios"] == 4

        status, body, headers = http(f"{base}/")
        assert status == 200
        assert b"WorkcellFit" in body
        assert b"/app.js" in body
        lowered = {k.lower(): v for k, v in headers.items()}
        assert lowered["x-content-type-options"] == "nosniff"
        assert lowered["x-frame-options"] == "DENY"
        assert "default-src 'self'" in lowered["content-security-policy"]

        for path in ("/app.js", "/style.css"):
            status, body, _ = http(f"{base}{path}")
            assert status == 200 and len(body) > 100

        status, body, _ = http(f"{base}/api/scenarios")
        assert status == 200
        listing = json.loads(body)
        assert {item["id"] for item in listing["scenarios"]} == {
            "tiny_web",
            "tiny_path",
            "tiny_robust",
            "tiny_dense",
        }
        assert listing["limits"]["max_candidates"] >= 1

        status, body, _ = http(f"{base}/api/scenarios/tiny_path")
        assert status == 200
        detail = json.loads(body)
        assert detail["constraints"]["path_continuity"] is True

        status, body, _ = http(f"{base}/api/scenarios/nope")
        assert status == 404
        status, body, _ = http(f"{base}/api/scenarios/..%2FREADME")
        assert status == 404

        status, body, _ = http(f"{base}/api/nope")
        assert status == 404

        status, body, _ = http(
            f"{base}/api/evaluate",
            method="POST",
            payload={"scenario": "tiny_web", "base": {"x_mm": 0, "y_mm": 0, "yaw_deg": 0}},
        )
        assert status == 200
        assert json.loads(body)["result"]["feasible"] is True

        # Legacy typed payload still works.
        status, body, _ = http(
            f"{base}/api/evaluate",
            method="POST",
            payload={
                "seam": {
                    "start": [500, 0, 450],
                    "end": [600, 0, 450],
                    "axis": [0, 0, -1],
                    "waypoints": 2,
                    "spin_samples": 2,
                },
                "base": {"x": 0, "y": 0, "z": 0, "yaw": 0},
                "restarts": 1,
            },
        )
        assert status == 200
        assert json.loads(body)["feasible"] is True

        status, body, _ = http(f"{base}/api/grid", method="POST", payload={"scenario": "tiny_web"})
        assert status == 200
        lines = [json.loads(line) for line in body.decode("utf-8").splitlines() if line.strip()]
        assert [line["type"] for line in lines] == ["start", "candidate", "done"]

        status, body, _ = http(
            f"{base}/api/robustness",
            method="POST",
            payload={"scenario": "tiny_robust", "trials": 2},
        )
        assert status == 200
        assert json.loads(body)["robustness"]["trials"] == 2

        status, body, _ = http(
            f"{base}/api/validation",
            method="POST",
            payload={"scenario": "tiny_dense", "max_placements": 1},
        )
        assert status == 200
        assert json.loads(body)["validation"]["tested_placements"] == 1


def test_http_error_cases(temp_scenarios):
    with running_server() as base:
        status, body, _ = http(f"{base}/api/evaluate", method="POST", raw=b"{not json")
        assert status == 400
        assert "error" in json.loads(body)

        status, body, _ = http(f"{base}/api/evaluate", method="POST", payload=["list"])
        assert status == 400

        status, body, _ = http(
            f"{base}/api/evaluate",
            method="POST",
            payload={"scenario": "missing", "base": {}},
        )
        assert status == 404

        status, body, _ = http(
            f"{base}/api/robustness",
            method="POST",
            payload={"scenario": "tiny_web"},
        )
        assert status == 400
        assert "no robustness block" in json.loads(body)["error"]

        huge = b'{"scenario":"tiny_web","pad":"' + b"x" * (service.MAX_BODY_BYTES + 10) + b'"}'
        status, body, _ = http(f"{base}/api/evaluate", method="POST", raw=huge)
        assert status == 413
        assert "too large" in json.loads(body)["error"]
