"""Result export: one JSON document and one CSV table (plan 5.3).

Both files are written from the same records, and the records carry the seed
but no clock time, so the same scenario and seed give byte-identical files.
That is what makes a run reproducible (plan 9).
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

from workcellfit.placement import PlacementResult
from workcellfit.scenario import Scenario

CSV_FIELDS = (
    "index",
    "x_m",
    "y_m",
    "z_m",
    "yaw_deg",
    "feasible",
    "pass_rate",
    "required_pass_rate",
    "reach_fraction",
    "joint_margin",
    "min_manipulability",
    "max_joint_step_deg",
    "failures",
)


def result_records(results: list[PlacementResult]) -> list[dict]:
    """One flat record per candidate, in grid order."""
    records = []
    for index, result in enumerate(results):
        pose = result.base_pose
        records.append(
            {
                "index": index,
                "x_m": round(float(pose[0, 3]), 6),
                "y_m": round(float(pose[1, 3]), 6),
                "z_m": round(float(pose[2, 3]), 6),
                "yaw_deg": round(
                    math.degrees(math.atan2(float(pose[1, 0]), float(pose[0, 0]))), 4
                ),
                "feasible": bool(result.feasible),
                "pass_rate": float(result.pass_rate),
                "required_pass_rate": float(result.required_pass_rate),
                "reach_fraction": (
                    None if result.reach_margin is None else float(result.reach_margin)
                ),
                "joint_margin": None if result.joint_margin is None else float(result.joint_margin),
                "min_manipulability": (
                    None
                    if result.min_manipulability is None
                    else float(result.min_manipulability)
                ),
                "max_joint_step_deg": (
                    None
                    if getattr(result, "max_joint_step", None) is None
                    else round(float(result.max_joint_step) * 180.0 / math.pi, 4)
                ),
                "failures": [{"index": item.index, "reason": item.reason} for item in result.failures],
            }
        )
    return records


def results_document(scenario: Scenario, results: list[PlacementResult]) -> dict:
    """The full JSON export: what was asked, what was found, what was not checked."""
    records = result_records(results)
    return {
        "scenario": {
            "name": scenario.name,
            "robot": scenario.robot,
            "seed": scenario.seed,
            "restarts": scenario.restarts,
            "waypoints": scenario.seam.n_waypoints,
            "spin_samples": scenario.seam.spin_samples,
            "criteria": {
                "required_waypoint_pass_rate": scenario.criteria.required_waypoint_pass_rate,
                "joint_limit_margin": scenario.criteria.joint_limit_margin,
            },
        },
        "not_checked": ["collision", "work_angle_cone"],
        "checked": ["reach", "joint_limits"]
        + (["path_continuity"] if scenario.path is not None else []),
        "summary": {
            "candidates": len(records),
            "feasible": sum(record["feasible"] for record in records),
        },
        "results": records,
    }


def _csv_value(value) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, list):
        return ";".join(f"{item['index']}:{item['reason']}" for item in value)
    return str(value)


def write_results(
    directory: str | Path,
    scenario: Scenario,
    results: list[PlacementResult],
) -> tuple[Path, Path]:
    """Write ``<name>.json`` and ``<name>.csv`` into ``directory``."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    document = results_document(scenario, results)

    json_path = directory / f"{scenario.name}.json"
    json_path.write_text(
        json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )

    csv_path = directory / f"{scenario.name}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for record in document["results"]:
            writer.writerow({field: _csv_value(record[field]) for field in CSV_FIELDS})
    return json_path, csv_path
