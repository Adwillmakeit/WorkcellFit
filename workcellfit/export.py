"""Result export: one JSON document and one CSV table (plan 5.3).

Both files are written from the same records. The placement records carry the
seed but no clock time, so the same scenario and seed give byte-identical
files. The optional robustness report also carries a measured runtime, so a
rerun gives the same results but not the same runtime.

The robustness export repeats the CLI wording: the observed success rate is
not a confidence level, and the threshold is an acceptance rule.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

from workcellfit.placement import PlacementResult
from workcellfit.robustness import (
    PRELIMINARY_LABEL,
    STATISTICAL_NOTE,
    PlacementComparison,
)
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

ROBUSTNESS_CSV_FIELDS = (
    "index",
    "x_m",
    "y_m",
    "z_m",
    "yaw_deg",
    "trials",
    "seed",
    "required_success_rate",
    "successes",
    "failures",
    "success_rate",
    "verdict",
    "failure_reasons",
    "runtime_s",
    "label",
)


def _pose(transform_matrix) -> dict:
    return {
        "x_m": round(float(transform_matrix[0, 3]), 6),
        "y_m": round(float(transform_matrix[1, 3]), 6),
        "z_m": round(float(transform_matrix[2, 3]), 6),
        "yaw_deg": round(
            math.degrees(
                math.atan2(float(transform_matrix[1, 0]), float(transform_matrix[0, 0]))
            ),
            4,
        ),
    }


def result_records(results: list[PlacementResult]) -> list[dict]:
    """One flat record per candidate, in grid order."""
    records = []
    for index, result in enumerate(results):
        records.append(
            {
                "index": index,
                **_pose(result.base_pose),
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


def _ranges_record(ranges) -> dict:
    return {
        "xyz_m": [list(pair) for pair in ranges.xyz_m],
        "rpy_deg": [list(pair) for pair in ranges.rpy_deg],
    }


def robustness_document(comparison: PlacementComparison) -> dict:
    """What was tested, with which ranges, and what came out."""
    settings = comparison.settings
    placements = []
    for index, report in enumerate(comparison.reports):
        placements.append(
            {
                "index": index,
                **_pose(report.base_pose),
                "trials": report.trials,
                "seed": settings.seed,
                "required_success_rate": report.required_success_rate,
                "successes": report.successes,
                "failures": report.failures,
                "success_rate": round(report.success_fraction, 6),
                "verdict": report.verdict,
                "failure_reasons": dict(report.failure_reasons),
                "runtime_s": round(report.runtime_s, 3),
                "label": report.label,
            }
        )
    return {
        "label": PRELIMINARY_LABEL,
        "statistical_note": STATISTICAL_NOTE,
        "seed": settings.seed,
        "trials": settings.trials,
        "required_success_rate": settings.required_success_rate,
        "base_ranges": _ranges_record(settings.base),
        "part_ranges": _ranges_record(settings.part),
        "feasible_placements": comparison.feasible_placements,
        "max_placements": comparison.max_placements,
        "tested_placements": len(placements),
        "runtime_s": round(comparison.runtime_s, 3),
        "placements": placements,
    }


def results_document(
    scenario: Scenario,
    results: list[PlacementResult],
    comparison: PlacementComparison | None = None,
) -> dict:
    """The full JSON export: what was asked, what was found, what was not checked."""
    records = result_records(results)
    checked = ["reach", "joint_limits"] + (
        ["path_continuity"] if scenario.path is not None else []
    )
    not_checked = ["collision", "work_angle_cone"]
    if comparison is not None:
        checked.append("preliminary_robustness")
        not_checked.append("statistical_confidence")
    document = {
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
        "not_checked": not_checked,
        "checked": checked,
        "summary": {
            "candidates": len(records),
            "feasible": sum(record["feasible"] for record in records),
        },
        "results": records,
    }
    if comparison is not None:
        document["robustness"] = robustness_document(comparison)
    return document


def _csv_value(value) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, dict):
        return ";".join(f"{key}:{value[key]}" for key in sorted(value))
    if isinstance(value, list):
        return ";".join(f"{item['index']}:{item['reason']}" for item in value)
    return str(value)


def _write_csv(path: Path, fields, rows) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: _csv_value(row.get(field)) for field in fields})


def write_results(
    directory: str | Path,
    scenario: Scenario,
    results: list[PlacementResult],
    comparison: PlacementComparison | None = None,
) -> tuple[Path, ...]:
    """Write the JSON and CSV files into ``directory``.

    Returns the paths written: the results JSON and CSV, plus the robustness
    CSV when a comparison is given.
    """
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    document = results_document(scenario, results, comparison)

    json_path = directory / f"{scenario.name}.json"
    json_path.write_text(
        json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )

    csv_path = directory / f"{scenario.name}.csv"
    _write_csv(csv_path, CSV_FIELDS, document["results"])

    paths = [json_path, csv_path]
    if comparison is not None:
        robustness_path = directory / f"{scenario.name}_robustness.csv"
        _write_csv(robustness_path, ROBUSTNESS_CSV_FIELDS, document["robustness"]["placements"])
        paths.append(robustness_path)
    return tuple(paths)
