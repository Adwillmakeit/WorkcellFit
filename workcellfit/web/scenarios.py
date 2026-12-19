"""Approved example scenarios for the browser interface.

The browser can only ask for a scenario by its short id (the file name without
``.yaml``) from the bundled ``scenarios/`` directory. No request may name a
server path: the id is checked against the fixed allowlist built at start-up.

All parsing and validation goes through :mod:`workcellfit.scenario`, the same
loader the command line uses. This module only adds display metadata that is
derived from the parsed scenario object.
"""

from __future__ import annotations

import math
import os
from functools import lru_cache
from pathlib import Path

import numpy as np

from workcellfit.export import collision_document, process_document
from workcellfit.placement import max_reach
from workcellfit.processes.welding import angles_from_axes
from workcellfit.robots.catalog import load_robot
from workcellfit.scenario import Scenario, load_scenario
from workcellfit.transform import transform


def project_root() -> Path:
    """Directory that holds ``scenarios/`` and ``data/``.

    Order: ``WORKCELLFIT_ROOT``, the repository beside the package (editable
    install or source checkout), then the current working directory (a normal
    install run from the clone).
    """
    override = os.environ.get("WORKCELLFIT_ROOT")
    if override:
        return Path(override).resolve()
    package_root = Path(__file__).resolve().parents[2]
    candidates = [package_root, Path.cwd()]
    for candidate in candidates:
        if (candidate / "data" / "robots" / "ur10e").is_dir() and (
            candidate / "scenarios"
        ).is_dir():
            return candidate.resolve()
    return package_root


def scenarios_dir() -> Path:
    override = os.environ.get("WORKCELLFIT_SCENARIOS")
    if override:
        return Path(override).resolve()
    return project_root() / "scenarios"


@lru_cache(maxsize=1)
def _approved_paths() -> dict[str, Path]:
    folder = scenarios_dir()
    if not folder.is_dir():
        return {}
    return {path.stem: path for path in sorted(folder.glob("*.yaml")) if path.is_file()}


def approved_ids() -> list[str]:
    """Sorted ids of the bundled example scenarios.

    ``WORKCELLFIT_DEMO_SCENARIOS`` may name a comma-separated subset for a
    public demo. Unknown names are ignored; a filter that matches nothing
    falls back to the full bundled list so a typo cannot hide every scenario.
    """
    ids = sorted(_approved_paths())
    raw = os.environ.get("WORKCELLFIT_DEMO_SCENARIOS", "").strip()
    if not raw:
        return ids
    wanted = [part.strip() for part in raw.split(",") if part.strip()]
    selected = [scenario_id for scenario_id in ids if scenario_id in wanted]
    return selected or ids


class ScenarioNotFound(ValueError):
    """The requested id is not one of the bundled example scenarios."""


def _description(path: Path) -> str:
    """Short text from the leading comment block of a scenario file."""
    lines: list[str] = []
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return ""
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped.startswith("#"):
            if stripped:
                break
            continue
        comment = stripped.lstrip("#").strip()
        if not comment or comment.startswith("Run:"):
            continue
        lines.append(comment)
        if len(lines) >= 4:
            break
    text_out = " ".join(lines)
    if text_out and not text_out.endswith((".", "!", "?")):
        text_out = text_out.rstrip(",;: ") + " …"
    return text_out


def load_approved(scenario_id: str) -> tuple[Scenario, Path]:
    """Load one bundled scenario by id through the normal YAML parser."""
    if (
        not isinstance(scenario_id, str)
        or scenario_id not in _approved_paths()
        or scenario_id not in approved_ids()
    ):
        raise ScenarioNotFound(
            f"unknown scenario {scenario_id!r}; available: {', '.join(approved_ids())}"
        )
    path = _approved_paths()[scenario_id]
    return load_scenario(path), path


def _grid_axes(grid) -> dict:
    """Grid axis values, matching :meth:`BaseGrid.poses`."""
    def values(bounds, step):
        low, high = (float(value) for value in bounds)
        count = int(math.floor((high - low) / step + 1e-9)) + 1
        return [round(low + index * step, 6) for index in range(count)]

    return {
        "xs_m": values(grid.x_m, grid.step_m),
        "ys_m": values(grid.y_m, grid.step_m),
        "zs_m": values(grid.z_m, grid.step_m),
        "yaws_deg": values(grid.yaw_deg, grid.step_yaw_deg),
        "count": grid.count,
    }


def _footprint(vertices: np.ndarray) -> list[list[float]]:
    """Two-dimensional convex hull of a fixture in the world xy plane."""
    points = sorted({(round(float(x), 6), round(float(y), 6)) for x, y, _ in vertices})
    if len(points) <= 1:
        return [list(point) for point in points]

    def cross(origin, a, b):
        return (a[0] - origin[0]) * (b[1] - origin[1]) - (a[1] - origin[1]) * (b[0] - origin[0])

    lower: list[tuple[float, float]] = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    hull = lower[:-1] + upper[:-1]
    return [list(point) for point in hull]


def _plot(scenario: Scenario) -> dict:
    """Plan-view geometry for the page: only values the engine computed."""
    from workcellfit.collision import make_box
    from workcellfit.collision.geometry import transform_vertices

    positions = np.asarray(scenario.seam.positions, dtype=float)
    world = (scenario.part_pose[:3, :3] @ positions.T).T + scenario.part_pose[:3, 3]
    fixtures = []
    if scenario.collision is not None:
        for fixture in scenario.collision.fixtures:
            box = make_box(fixture.size_m)
            vertices = transform_vertices(
                box.vertices, transform(fixture.xyz, fixture.rpy_deg)
            )
            fixtures.append(
                {
                    "name": fixture.name,
                    "footprint_m": _footprint(vertices),
                    "z_min_m": round(float(vertices[:, 2].min()), 4),
                    "z_max_m": round(float(vertices[:, 2].max()), 4),
                }
            )
    axis = np.asarray(scenario.seam.torch_axis, dtype=float)
    return {
        "seam_world_m": [[round(float(v), 5) for v in point] for point in world],
        "seam_part_m": [[round(float(v), 5) for v in point] for point in positions],
        "torch_axis": [
            [round(float(v), 5) for v in row]
            for row in (axis if axis.ndim == 2 else axis[None, :])
        ],
        "fixtures": fixtures,
        "part_xyz_m": [round(float(v), 5) for v in scenario.part_pose[:3, 3]],
        "reach_m": round(float(max_reach(load_robot(scenario.robot))), 4),
        "top_view_note": (
            "Plan view in the world xy plane. The seam is shown at the tool "
            "position for the part pose. Height (z) is not shown."
        ),
    }


def _process_detail(scenario: Scenario, process_doc: dict) -> dict:
    detail = dict(process_doc)
    if scenario.process is None:
        return detail
    seam = scenario.seam
    config = dict(process_doc.get("configuration") or {})
    tangents = seam.tangents
    normals = seam.surface_normal
    if tangents is not None and normals is not None:
        try:
            work, travel = angles_from_axes(tangents, normals, seam.torch_axis)
            config["desired_work_angle_deg"] = [round(float(v), 4) for v in work]
            config["desired_travel_angle_deg"] = [round(float(v), 4) for v in travel]
        except ValueError:
            pass
    detail["configuration"] = config
    return detail


def _constraints(scenario: Scenario) -> dict:
    return {
        "path_continuity": scenario.path is not None,
        "collision": scenario.collision is not None,
        "process": scenario.process is not None,
        "robustness": scenario.robustness is not None,
        "validation": scenario.validation is not None,
    }


def scenario_summary(scenario_id: str) -> dict:
    """Short metadata for the selector, derived from the parsed scenario."""
    scenario, path = load_approved(scenario_id)
    return {
        "id": scenario_id,
        "name": scenario.name,
        "file": path.name,
        "description": _description(path),
        "robot": scenario.robot,
        "waypoints": scenario.seam.n_waypoints,
        "candidates": scenario.grid.count,
        "constraints": _constraints(scenario),
    }


def scenario_detail(scenario_id: str, limits: dict | None = None) -> dict:
    """Everything the page shows about one scenario, from the parsed data."""
    scenario, path = load_approved(scenario_id)
    return scenario_detail_for(
        scenario,
        scenario_id,
        file_name=path.name,
        description=_description(path),
        limits=limits,
    )


def scenario_detail_for(
    scenario: Scenario,
    scenario_id: str,
    *,
    file_name: str = "custom-workcell.yaml",
    description: str = "",
    limits: dict | None = None,
) -> dict:
    """Display detail for a parsed scenario that has no catalog file."""
    process_doc = _process_detail(scenario, process_document(scenario))
    collision_doc = collision_document(scenario)
    robust = None
    if scenario.robustness is not None:
        settings = scenario.robustness
        robust = {
            "trials": settings.trials,
            "seed": settings.seed,
            "required_success_rate": settings.required_success_rate,
            "max_placements": settings.max_placements,
            "collision": bool(settings.collision and scenario.collision is not None),
            "base_ranges": {
                "xyz_m": [list(pair) for pair in settings.base.xyz_m],
                "rpy_deg": [list(pair) for pair in settings.base.rpy_deg],
                "text": settings.base.describe(),
            },
            "part_ranges": {
                "xyz_m": [list(pair) for pair in settings.part.xyz_m],
                "rpy_deg": [list(pair) for pair in settings.part.rpy_deg],
                "text": settings.part.describe(),
            },
        }
    validation = None
    if scenario.validation is not None:
        settings = scenario.validation
        validation = {
            "dense_factor": settings.dense_factor,
            "max_placements": settings.max_placements,
            "max_tool_deviation_m": settings.max_tool_deviation_m,
        }
    seam = scenario.seam
    axis = seam.torch_axis
    return {
        "id": scenario_id,
        "name": scenario.name,
        "file": file_name,
        "description": description,
        "robot": scenario.robot,
        "waypoints": scenario.seam.n_waypoints,
        "candidates": scenario.grid.count,
        "constraints": _constraints(scenario),
        "run": {"seed": scenario.seed, "restarts": scenario.restarts},
        "criteria": {
            "required_waypoint_pass_rate": scenario.criteria.required_waypoint_pass_rate,
            "joint_limit_margin": scenario.criteria.joint_limit_margin,
        },
        "seam": {
            "waypoints_m": [[round(float(v), 6) for v in point] for point in seam.positions],
            "torch_axis": (
                [[round(float(v), 6) for v in row] for row in (axis if axis.ndim == 2 else axis[None, :])]
            ),
            "spin_samples": seam.spin_samples,
            "surface_normal": (
                None
                if seam.surface_normal is None
                else [
                    [round(float(v), 6) for v in row]
                    for row in (
                        seam.surface_normal
                        if seam.surface_normal.ndim == 2
                        else seam.surface_normal[None, :]
                    )
                ]
            ),
            "desired_axis_explicit": bool(seam.desired_axis_explicit),
            "desired_axis_source": (
                "seam.torch_axis" if seam.desired_axis_explicit else "nominal_work_and_travel_angles"
            ),
        },
        "grid": {
            **_grid_axes(scenario.grid),
            "bounds_m": {
                "x": list(scenario.grid.x_m),
                "y": list(scenario.grid.y_m),
                "z": list(scenario.grid.z_m),
                "yaw_deg": list(scenario.grid.yaw_deg),
            },
            "step_m": scenario.grid.step_m,
            "step_yaw_deg": scenario.grid.step_yaw_deg,
        },
        "path": (
            None
            if scenario.path is None
            else {
                "max_joint_jump_deg": scenario.path.max_joint_jump_deg,
                "seeds_per_layer": scenario.path.seeds_per_layer,
            }
        ),
        "process": process_doc,
        "collision": collision_doc,
        "robustness": robust,
        "validation": validation,
        "plot": _plot(scenario),
        "limits": limits or {},
    }
