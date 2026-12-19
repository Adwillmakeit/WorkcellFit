"""Web UI and JSON API for WorkcellFit.

The server is a thin standard-library layer in front of the existing Python
engine. The scenario-driven endpoints use the same YAML parser, path solver,
welding constraints, collision checker, robustness and dense validation as the
command line. The original typed-form endpoints are kept for compatibility.

Routes
------

``GET /api/health``
    Liveness check with the robot name and the number of bundled scenarios.

``GET /api/scenarios``
    Metadata for the approved scenarios in the repository ``scenarios/`` folder.

``GET /api/scenarios/<id>``
    Parsed configuration and plan-view geometry for one approved scenario.

``GET /api/scenarios/<id>/workcell``
    An editable custom-workcell definition copied from one approved scenario.

``POST /api/workcells/compile``
    Validate an engineering workcell mapping, compile it into scenario YAML and
    return its preview geometry. The result also passes the normal parser.

``POST /api/workcells/validate``
    Safely reload a YAML export made by the custom-workcell editor.

``POST /api/evaluate``
    One base pose with every check enabled in the scenario. A payload with a
    ``scenario`` key uses the approved scenario; a payload with a ``workcell``
    key uses a custom workcell; a payload without either uses the legacy typed
    seam form.

``POST /api/grid``
    Newline-delimited JSON stream: one ``start`` event, one ``candidate`` event
    per grid base pose, then ``done``. Uses the scenario's full engine path.

``POST /api/robustness``
    Run the scenario's robustness experiment. ``trials``, ``seed``,
    ``max_placements`` and ``collision`` may be overridden within server limits.

``POST /api/validation``
    Run the scenario's dense continuity check.

``POST /api/search``
    Legacy streamed grid for the typed form.

Limits are enforced on the server: approved scenarios only (no server paths),
a body-size cap, a grid candidate cap, trial and placement caps, and a small
number of concurrent heavy jobs. A request above a limit receives a clear
error; requested trial counts are never reduced silently.
"""

from __future__ import annotations

import json
import math
import os
import threading
import webbrowser
from dataclasses import dataclass
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Iterator

import numpy as np

from workcellfit.collision import (
    CollisionChecker,
    Obstacle,
    PathCheckSettings,
    load_collision_model,
    make_box,
)
from workcellfit.collision.geometry import transform_vertices
from workcellfit.placement import (
    BaseGrid,
    PlacementCriteria,
    evaluate_placement,
    iter_placements,
)
from workcellfit.placement.outcome import placement_status
from workcellfit.robots.urdf import parse_urdf
from workcellfit.robots.xacro import expand
from workcellfit.tasks import Seam
from workcellfit.transform import transform
from workcellfit.web import service
from workcellfit.web.scenarios import (
    ScenarioNotFound,
    approved_ids,
    project_root,
    scenario_detail,
)

STATIC_DIR = Path(__file__).resolve().parent / "static"
ROBOT_DIR = project_root() / "data" / "robots" / "ur10e"
MAX_CANDIDATES = 400
MAX_WAYPOINTS = 200
MAX_FIXTURES = 8

FILE_MAP = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/workcell.js": ("workcell.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}


@lru_cache(maxsize=1)
def ur10e_collision():
    """Collision shapes for the same chain, loaded once per process."""
    return load_collision_model(ur10e(), ROBOT_DIR)


def _collision_checker(payload: dict):
    """Build a checker from the page's ``collision`` block, or return ``None``.

    Fixtures are boxes in millimetres, as the rest of the page is. The
    geometry is simplified on purpose: a real fixture model can be smaller or
    larger than its box, so a clear result is screening, not proof.
    """
    spec = payload.get("collision") or {}
    if not isinstance(spec, dict):
        raise ValueError("collision must be an object")
    if not spec.get("enabled", False):
        return None

    raw = spec.get("fixtures") or []
    if not isinstance(raw, list):
        raise ValueError("collision.fixtures must be a list")
    if len(raw) > MAX_FIXTURES:
        raise ValueError(f"at most {MAX_FIXTURES} fixtures are allowed")
    obstacles = []
    for index, item in enumerate(raw):
        where = f"collision.fixtures[{index}]"
        if not isinstance(item, dict):
            raise ValueError(f"{where} must be an object")
        name = item.get("name") or f"fixture-{index + 1}"
        if not isinstance(name, str) or not name:
            raise ValueError(f"{where}.name must be a non-empty string")
        size = _vector(item.get("size", [300.0, 300.0, 100.0]), f"{where}.size") / 1000.0
        if np.any(size <= 0.0):
            raise ValueError(f"{where}.size must be positive")
        xyz = _vector(item.get("xyz", [0.0, 0.0, 0.0]), f"{where}.xyz") / 1000.0
        rpy = np.radians(_vector(item.get("rpy_deg", [0.0, 0.0, 0.0]), f"{where}.rpy_deg"))
        allow = item.get("allow_tool_contact", False)
        if not isinstance(allow, bool):
            raise ValueError(f"{where}.allow_tool_contact must be true or false")
        vertices = transform_vertices(
            make_box((float(size[0]), float(size[1]), float(size[2]))).vertices,
            transform(tuple(float(v) for v in xyz), tuple(float(v) for v in rpy)),
        )
        obstacles.append(
            Obstacle(
                name=name,
                vertices=vertices,
                ignore_links=frozenset({"wrist_3_link"}) if allow else frozenset(),
            )
        )

    self_collision = spec.get("self_collision", True)
    if not isinstance(self_collision, bool):
        raise ValueError("collision.self_collision must be true or false")
    return CollisionChecker(
        model=ur10e(),
        robot=ur10e_collision(),
        obstacles=tuple(obstacles),
        self_collision=self_collision,
    )


@lru_cache(maxsize=1)
def ur10e():
    """The UR10e chain, expanded from the pinned description under ``data/``."""
    xml = expand(
        ROBOT_DIR / "urdf" / "ur.urdf.xacro",
        mappings={"ur_description": ROBOT_DIR.resolve()},
        args={"name": "ur10e", "ur_type": "ur10e"},
    )
    return parse_urdf(xml, base_link="base_link", tip_link="tool0", name="ur10e")


def _vector(value, name: str, size: int = 3) -> np.ndarray:
    try:
        array = np.asarray(value, dtype=float).reshape(-1)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be {size} finite numbers") from None
    if array.size != size or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must be {size} finite numbers")
    return array


def _number(value, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a finite number") from None
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def _pair(value, name: str) -> tuple[float, float]:
    low, high = (float(part) for part in _vector(value, name, 2))
    return (low, high) if low <= high else (high, low)


def _seam(payload: dict) -> Seam:
    seam = payload.get("seam") or {}
    start = _vector(seam.get("start"), "seam.start")
    end = _vector(seam.get("end"), "seam.end")
    count = int(_number(seam.get("waypoints", 5), "seam.waypoints"))
    if not 2 <= count <= MAX_WAYPOINTS:
        raise ValueError(f"seam.waypoints must be between 2 and {MAX_WAYPOINTS}")
    spin = int(_number(seam.get("spin_samples", 12), "seam.spin_samples"))
    if not 1 <= spin <= 72:
        raise ValueError("seam.spin_samples must be between 1 and 72")
    fractions = np.linspace(0.0, 1.0, count)[:, None]
    return Seam(
        positions=(start + (end - start) * fractions) / 1000.0,
        torch_axis=_vector(seam.get("axis", [0.0, 0.0, -1.0]), "seam.axis"),
        spin_samples=spin,
    )


def _base_pose(base: dict) -> np.ndarray:
    xyz = _vector([base.get("x"), base.get("y"), base.get("z")], "base x, y, z")
    yaw = _number(base.get("yaw", 0.0), "base.yaw")
    return transform(xyz / 1000.0, (0.0, 0.0, math.radians(yaw)))


def _settings(payload: dict) -> tuple[PlacementCriteria, int]:
    criteria = payload.get("criteria") or {}
    margin = _number(criteria.get("joint_limit_margin", 0.05), "joint_limit_margin")
    if not 0.0 <= margin < 0.5:
        raise ValueError("joint_limit_margin must be in [0, 0.5)")
    restarts = int(_number(payload.get("restarts", 3), "restarts"))
    if not 1 <= restarts <= 12:
        raise ValueError("restarts must be between 1 and 12")
    return PlacementCriteria(joint_limit_margin=margin), restarts


def _metrics(result) -> dict:
    return {
        "feasible": bool(result.feasible),
        "pass_rate": float(result.pass_rate),
        "reach_fraction": None if result.reach_margin is None else float(result.reach_margin),
        "joint_margin": None if result.joint_margin is None else float(result.joint_margin),
        "min_manipulability": (
            None if result.min_manipulability is None else float(result.min_manipulability)
        ),
    }


def _collision_sampling(payload: dict):
    """Path-sampling settings for the page, or ``None`` when collision is off."""
    spec = payload.get("collision") or {}
    if not isinstance(spec, dict) or not spec.get("enabled", False):
        return None
    resolution = _number(
        spec.get("resolution_rad", 0.10), "collision.resolution_rad"
    )
    adaptive = spec.get("adaptive", True)
    if not isinstance(adaptive, bool):
        raise ValueError("collision.adaptive must be true or false")
    try:
        return PathCheckSettings(resolution=resolution, adaptive=adaptive)
    except ValueError as exc:
        raise ValueError(str(exc)) from None


def _details(result) -> dict:
    return {
        "status": placement_status(result),
        "required_pass_rate": float(result.required_pass_rate),
        "collision_checked": bool(getattr(result, "collision_checked", False)),
        "collisions": list(getattr(result, "collisions", ())),
        "failures": [{"index": f.index, "reason": f.reason} for f in result.failures],
        "collision_samples": int(getattr(result, "collision_samples", 0)),
        "collision_refined_samples": int(
            getattr(result, "collision_refined_samples", 0)
        ),
        "min_clearance": (
            None
            if getattr(result, "min_clearance", None) is None
            else float(result.min_clearance)
        ),
        "closest_pair": getattr(result, "closest_pair", None),
    }


def _evaluate_json(result) -> dict:
    return {**_metrics(result), **_details(result)}


def _candidate_json(result) -> dict:
    pose = result.base_pose
    return {
        "x": round(float(pose[0, 3]) * 1000.0, 2),
        "y": round(float(pose[1, 3]) * 1000.0, 2),
        "yaw": round(math.degrees(math.atan2(pose[1, 0], pose[0, 0])), 2),
        **_metrics(result),
        **_details(result),
    }


def evaluate(payload: dict) -> dict:
    """Legacy typed-form check: one seam from one base pose."""
    criteria, restarts = _settings(payload)
    result = evaluate_placement(
        ur10e(),
        _seam(payload),
        _base_pose(payload.get("base") or {}),
        criteria=criteria,
        restarts=restarts,
        collision_checker=_collision_checker(payload),
        collision_settings=_collision_sampling(payload),
    )
    return _evaluate_json(result)


@dataclass(frozen=True)
class SearchPlan:
    """A validated legacy typed-form search request."""

    seam: Seam
    grid: BaseGrid
    criteria: PlacementCriteria
    restarts: int
    collision_checker: CollisionChecker | None = None
    collision_settings: PathCheckSettings | None = None


def search_plan(payload: dict) -> SearchPlan:
    """Validate a legacy search request fully, before any bytes are streamed."""
    seam = _seam(payload)
    criteria, restarts = _settings(payload)
    base = payload.get("base") or {}
    spec = payload.get("grid") or {}

    z_m = _number(base.get("z", 0.0), "base.z") / 1000.0
    x_low, x_high = _pair(spec.get("x"), "grid.x")
    y_low, y_high = _pair(spec.get("y"), "grid.y")
    yaw_low, yaw_high = _pair(spec.get("yaw"), "grid.yaw")
    step_m = _number(spec.get("step", 200.0), "grid.step") / 1000.0
    yaw_step = _number(spec.get("yaw_step", 30.0), "grid.yaw_step")
    if step_m <= 0.0 or yaw_step <= 0.0:
        raise ValueError("grid steps must be positive")

    grid = BaseGrid(
        x_m=(x_low / 1000.0, x_high / 1000.0),
        y_m=(y_low / 1000.0, y_high / 1000.0),
        z_m=(z_m, z_m),
        yaw_deg=(yaw_low, yaw_high),
        step_m=step_m,
        step_yaw_deg=yaw_step,
    )
    if grid.count > MAX_CANDIDATES:
        raise ValueError(
            f"grid has {grid.count} candidates; the limit is {MAX_CANDIDATES}. "
            "Increase the step or narrow the bounds."
        )
    return SearchPlan(
        seam=seam,
        grid=grid,
        criteria=criteria,
        restarts=restarts,
        collision_checker=_collision_checker(payload),
        collision_settings=_collision_sampling(payload),
    )


def search_events(plan: SearchPlan) -> Iterator[dict]:
    """One ``start`` event, one event per candidate, then ``done``."""
    yield {
        "type": "start",
        "count": plan.grid.count,
        "collision_checked": plan.collision_checker is not None,
        "collision_sampling": (
            None
            if plan.collision_settings is None
            else plan.collision_settings.describe()
        ),
    }
    feasible = 0
    for done, result in enumerate(
        iter_placements(
            ur10e(),
            plan.seam,
            plan.grid,
            criteria=plan.criteria,
            restarts=plan.restarts,
            collision_checker=plan.collision_checker,
            collision_settings=plan.collision_settings,
        ),
        1,
    ):
        candidate = _candidate_json(result)
        feasible += candidate["feasible"]
        yield {"type": "candidate", "done": done, "candidate": candidate}
    yield {"type": "done", "feasible": feasible}


API = {"/api/evaluate": evaluate}


class Handler(BaseHTTPRequestHandler):
    server_version = "WorkcellFit/1.0"

    def do_GET(self) -> None:  # noqa: N802 (stdlib naming)
        path = self.path.split("?", 1)[0]
        if path == "/api/health":
            try:
                payload = {
                    "status": "ok",
                    "service": "workcellfit",
                    "robot": "ur10e",
                    "scenarios": len(approved_ids()),
                    "demo_mode": service.limits()["demo_mode"],
                }
                self._send_json(200, payload)
            except Exception as exc:  # pragma: no cover - defensive
                self._send_json(500, {"status": "error", "error": str(exc)})
            return
        if path == "/api/scenarios":
            try:
                self._send_json(200, service.list_scenarios_payload())
            except Exception as exc:
                self._send_json(500, {"error": f"internal error: {exc}"})
            return
        if path.startswith("/api/scenarios/"):
            rest = path[len("/api/scenarios/") :]
            if rest.endswith("/workcell"):
                scenario_id = rest[: -len("/workcell")]
                try:
                    if "/" in scenario_id or not scenario_id:
                        raise ScenarioNotFound("unknown scenario")
                    payload = service.duplicate_scenario_payload(scenario_id)
                except ScenarioNotFound as exc:
                    self._send_json(404, {"error": str(exc)})
                except ValueError as exc:
                    self._send_json(400, {"error": str(exc)})
                except Exception as exc:
                    self._send_json(500, {"error": f"internal error: {exc}"})
                else:
                    self._send_json(200, payload)
                return
            scenario_id = rest
            try:
                if "/" in scenario_id or not scenario_id:
                    raise ScenarioNotFound("unknown scenario")
                payload = scenario_detail(scenario_id, service.limits())
            except (ScenarioNotFound, ValueError):
                self._send_json(404, {"error": "unknown scenario"})
            except Exception as exc:
                self._send_json(500, {"error": f"internal error: {exc}"})
            else:
                self._send_json(200, payload)
            return
        entry = FILE_MAP.get(path)
        if entry is None:
            self._send(404, "text/plain; charset=utf-8", b"not found")
            return
        name, content_type = entry
        try:
            data = (STATIC_DIR / name).read_bytes()
        except OSError:
            self._send(500, "text/plain; charset=utf-8", b"static file missing")
            return
        self._send(200, content_type, data)

    def do_POST(self) -> None:  # noqa: N802 (stdlib naming)
        path = self.path.split("?", 1)[0]
        stream = None
        try:
            length_header = self.headers.get("Content-Length")
            try:
                length = int(length_header or 0)
            except ValueError:
                raise ValueError("invalid Content-Length") from None
            if length < 0:
                raise ValueError("invalid Content-Length")
            if length > service.MAX_BODY_BYTES:
                self._send_json(
                    413,
                    {
                        "error": (
                            f"request body is too large; the limit is "
                            f"{service.MAX_BODY_BYTES} bytes"
                        )
                    },
                )
                return
            payload = json.loads(self.rfile.read(length) or b"{}") if length else {}
            if not isinstance(payload, dict):
                raise ValueError("request body must be a JSON object")

            if path == "/api/grid":
                plan = service.grid_plan(payload)
                stream = service.grid_events(plan)
                self._stream_events(stream)
                stream = None
                return
            if path == "/api/workcells/compile":
                data = service.workcell_compile_payload(payload)
                self._send_json(200, data)
                return
            if path == "/api/workcells/validate":
                data = service.workcell_validate_payload(payload)
                self._send_json(200, data)
                return
            if path == "/api/robustness":
                with service.job_slot():
                    data = service.robustness_payload(payload)
                self._send_json(200, data)
                return
            if path == "/api/validation":
                with service.job_slot():
                    data = service.validation_payload(payload)
                self._send_json(200, data)
                return
            if path == "/api/evaluate":
                data = (
                    service.evaluate_scenario(payload)
                    if "scenario" in payload or "workcell" in payload
                    else evaluate(payload)
                )
                self._send_json(200, data)
                return
            if path == "/api/search":
                if "scenario" in payload:
                    raise ValueError("use /api/grid for scenario searches")
                plan = search_plan(payload)
                self._stream_events(search_events(plan))
                return
            self._send_json(404, {"error": "unknown endpoint"})
        except service.LimitError as exc:
            self._send_json(400, {"error": str(exc)})
        except service.BusyError as exc:
            self._send_json(429, {"error": str(exc)})
        except ScenarioNotFound as exc:
            self._send_json(404, {"error": str(exc)})
        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self._send_json(400, {"error": str(exc) or exc.__class__.__name__})
        except Exception as exc:  # report rather than dropping the connection
            self._send_json(500, {"error": f"internal error: {exc}"})
        finally:
            if stream is not None:
                close = getattr(stream, "close", None)
                if close is not None:
                    close()

    def _stream_events(self, events: Iterator[dict]) -> None:
        """Send an NDJSON stream; heavy endpoints hold a job slot while streaming."""
        self.send_response(200)
        self.send_header("Content-Type", "application/x-ndjson; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.close_connection = True
        semaphore = service.job_semaphore()
        if not semaphore.acquire(blocking=False):
            self._line(
                {"type": "error", "error": "the server is busy with other checks; try again shortly"}
            )
            return
        try:
            while True:
                try:
                    event = next(events)
                except StopIteration:
                    return
                except Exception as exc:  # the page gets a reason, not a dead socket
                    self._line({"type": "error", "error": f"check failed: {exc}"})
                    return
                self._line(event)
        finally:
            semaphore.release()

    def _line(self, payload: dict) -> None:
        self.wfile.write(json.dumps(payload, allow_nan=False).encode("utf-8") + b"\n")

    def _send(self, status: int, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self' data:; style-src 'self' 'unsafe-inline'; "
            "script-src 'self'; connect-src 'self'; frame-ancestors 'none'",
        )
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _send_json(self, status: int, payload: dict) -> None:
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        self._send(status, "application/json; charset=utf-8", body)


def serve(host: str | None = None, port: int | None = None, open_browser: bool = False) -> None:
    """Start the HTTP server. Host and port default to env or localhost."""
    if host is None:
        host = os.environ.get("WORKCELLFIT_HOST") or os.environ.get("HOST") or "127.0.0.1"
    if port is None:
        raw_port = os.environ.get("PORT")
        try:
            port = int(raw_port) if raw_port else 8000
        except ValueError:
            port = 8000
    print("Loading UR10e ...", flush=True)
    service.preload()
    print("Robot ready.", flush=True)
    httpd = ThreadingHTTPServer((host, port), Handler)
    httpd.daemon_threads = True
    url = f"http://{host}:{port}/"
    print(f"WorkcellFit web UI on {url} (Ctrl+C to stop)", flush=True)
    if open_browser:
        threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        httpd.server_close()
