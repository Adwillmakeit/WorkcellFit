"""Local web UI for the placement check.

One page and two endpoints, standard library only: no new dependencies, and
the numerics are the same calls the tests exercise.

``POST /api/evaluate`` checks one base pose and answers with one JSON object.

``POST /api/search`` streams newline-delimited JSON, one event per candidate,
so the page can paint the grid while the search runs::

    {"type": "start", "count": 27}
    {"type": "candidate", "done": 1, "candidate": {...}}
    {"type": "done", "feasible": 18}

Limits are the plan's, not the browser's: a placement passes only when every
waypoint passes (plan 16.3), with the joint-limit margin as the one tuning
knob exposed. Collisions, path continuity and the work-angle cone are still
not checked, so "feasible" here means "reachable and inside the joint limits".
"""

from __future__ import annotations

import json
import math
import threading
import webbrowser
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Iterator

import numpy as np

from workcellfit.placement import (
    BaseGrid,
    PlacementCriteria,
    evaluate_placement,
    iter_placements,
    max_reach,
)
from workcellfit.robots.urdf import parse_urdf
from workcellfit.robots.xacro import expand
from workcellfit.tasks import Seam
from workcellfit.transform import transform

STATIC_DIR = Path(__file__).resolve().parent / "static"
ROBOT_DIR = Path(__file__).resolve().parents[2] / "data" / "robots" / "ur10e"
MAX_CANDIDATES = 400
MAX_WAYPOINTS = 200

FILE_MAP = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}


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


def _evaluate_json(result) -> dict:
    return {
        **_metrics(result),
        "required_pass_rate": float(result.required_pass_rate),
        "failures": [{"index": f.index, "reason": f.reason} for f in result.failures],
    }


def _candidate_json(result) -> dict:
    pose = result.base_pose
    return {
        "x": round(float(pose[0, 3]) * 1000.0, 2),
        "y": round(float(pose[1, 3]) * 1000.0, 2),
        "yaw": round(math.degrees(math.atan2(pose[1, 0], pose[0, 0])), 2),
        **_metrics(result),
    }


def evaluate(payload: dict) -> dict:
    """Check the page's seam from the page's base pose."""
    criteria, restarts = _settings(payload)
    result = evaluate_placement(
        ur10e(),
        _seam(payload),
        _base_pose(payload.get("base") or {}),
        criteria=criteria,
        restarts=restarts,
    )
    return _evaluate_json(result)


def search_plan(payload: dict) -> tuple[Seam, BaseGrid, PlacementCriteria, int]:
    """Validate a search request fully, before any bytes are streamed."""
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
    return seam, grid, criteria, restarts


def search_events(plan) -> Iterator[dict]:
    """One ``start`` event, one event per candidate, then ``done``."""
    seam, grid, criteria, restarts = plan
    yield {"type": "start", "count": grid.count}
    feasible = 0
    for done, result in enumerate(
        iter_placements(ur10e(), seam, grid, criteria=criteria, restarts=restarts), 1
    ):
        candidate = _candidate_json(result)
        feasible += candidate["feasible"]
        yield {"type": "candidate", "done": done, "candidate": candidate}
    yield {"type": "done", "feasible": feasible}


API = {"/api/evaluate": evaluate}


class Handler(BaseHTTPRequestHandler):
    server_version = "WorkcellFit/0.1"

    def do_GET(self) -> None:  # noqa: N802 (stdlib naming)
        entry = FILE_MAP.get(self.path.split("?", 1)[0])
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
        try:
            length = int(self.headers.get("Content-Length") or 0)
            payload = json.loads(self.rfile.read(length) or b"{}") if length else {}
            if not isinstance(payload, dict):
                raise ValueError("request body must be a JSON object")
            if path == "/api/search":
                self._stream_search(payload)
                return
            handler = API.get(path)
            if handler is None:
                self._send_json(404, {"error": "unknown endpoint"})
                return
            data = handler(payload)
        except (ValueError, TypeError, KeyError) as exc:
            self._send_json(400, {"error": str(exc) or exc.__class__.__name__})
        except Exception as exc:  # report rather than dropping the connection
            self._send_json(500, {"error": f"internal error: {exc}"})
        else:
            self._send_json(200, data)

    def _stream_search(self, payload: dict) -> None:
        plan = search_plan(payload)  # a bad request raises before any output
        self.send_response(200)
        self.send_header("Content-Type", "application/x-ndjson; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.close_connection = True
        events = search_events(plan)
        while True:
            try:
                event = next(events)
            except StopIteration:
                return
            except Exception as exc:  # the page gets a reason, not a dead socket
                self._line({"type": "error", "error": f"search failed: {exc}"})
                return
            self._line(event)

    def _line(self, payload: dict) -> None:
        self.wfile.write(json.dumps(payload, allow_nan=False).encode("utf-8") + b"\n")

    def _send(self, status: int, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, status: int, payload: dict) -> None:
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        self._send(status, "application/json; charset=utf-8", body)


def serve(host: str = "127.0.0.1", port: int = 8000, open_browser: bool = False) -> None:
    print("Loading UR10e ...", flush=True)
    max_reach(ur10e())  # cached; paid here so the first streamed result is quick
    print("Robot ready.", flush=True)
    httpd = ThreadingHTTPServer((host, port), Handler)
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
