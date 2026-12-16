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
from workcellfit.placement.outcome import placement_status
from workcellfit.robustness import (
    FAILURE_CATEGORIES,
    STATISTICAL_NOTE,
    PlacementComparison,
)
from workcellfit.scenario import Scenario
from workcellfit.validation import DENSE_LABEL, DENSE_NOTE, DenseValidation

PROCESS_CSV_FIELDS = (
    "process_enabled",
    "process_type",
    "process_summary",
    "process_surface_normal",
    "process_desired_orientation_source",
    "process_work_angle_deg",
    "process_travel_angle_deg",
    "process_work_angle_tolerance_deg",
    "process_travel_angle_tolerance_deg",
    "process_angle_step_deg",
)

CSV_FIELDS = (
    "index",
    "x_m",
    "y_m",
    "z_m",
    "yaw_deg",
    "feasible",
    "status",
    "pass_rate",
    "required_pass_rate",
    "reach_fraction",
    "joint_margin",
    "min_manipulability",
    "max_joint_step_deg",
    "failures",
    "collisions",
    "collision_samples",
    "collision_refined_samples",
    "min_clearance_m",
    "closest_pair",
    *PROCESS_CSV_FIELDS,
    "collision_enabled",
    "collision_self_collision",
    "collision_fixtures",
    "collision_adaptive",
    "collision_resolution_rad",
    "collision_min_resolution_rad",
    "collision_max_samples",
    "collision_max_refinements",
    "collision_clearance_threshold_m",
)

COLLISION_CONFIG_CSV_FIELDS = (
    "collision_enabled",
    "collision_self_collision",
    "collision_fixtures",
    "collision_adaptive",
    "collision_resolution_rad",
    "collision_min_resolution_rad",
    "collision_max_samples",
    "collision_max_refinements",
    "collision_clearance_threshold_m",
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
    "ci_low",
    "ci_high",
    "runtime_s",
    "label",
    "collision_samples",
    "collision_refined_samples",
    "kinematic_failures",
    "kinematic_failure_pct",
    "joint_limit_failures",
    "joint_limit_failure_pct",
    "path_discontinuity_failures",
    "path_discontinuity_pct",
    "orientation_failures",
    "orientation_failure_pct",
    "collision_failures",
    "collision_failure_pct",
    "evaluation_error_failures",
    "evaluation_error_pct",
    *PROCESS_CSV_FIELDS,
    *COLLISION_CONFIG_CSV_FIELDS,
)

_CATEGORY_COLUMNS = {
    "kinematic_failure": ("kinematic_failures", "kinematic_failure_pct"),
    "joint_limit_failure": (
        "joint_limit_failures",
        "joint_limit_failure_pct",
    ),
    "path_discontinuity": (
        "path_discontinuity_failures",
        "path_discontinuity_pct",
    ),
    "orientation_failure": (
        "orientation_failures",
        "orientation_failure_pct",
    ),
    "collision_failure": (
        "collision_failures",
        "collision_failure_pct",
    ),
    "evaluation_error": (
        "evaluation_error_failures",
        "evaluation_error_pct",
    ),
}

DENSE_CSV_FIELDS = (
    "index",
    "x_m",
    "y_m",
    "z_m",
    "yaw_deg",
    "dense_factor",
    "sparse_waypoints",
    "dense_waypoints",
    "feasible",
    "verdict",
    "rejected_by",
    "pass_rate",
    "max_joint_step_deg",
    "max_tool_deviation_mm",
    "max_tool_angle_deg",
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
                # The same label the web grid paints, so the export and the
                # page cannot disagree about a candidate.
                "status": placement_status(result),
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
                "collisions": list(result.collisions),
                "collision_samples": int(getattr(result, "collision_samples", 0)),
                "collision_refined_samples": int(
                    getattr(result, "collision_refined_samples", 0)
                ),
                "min_clearance_m": (
                    None
                    if getattr(result, "min_clearance", None) is None
                    else round(float(result.min_clearance), 6)
                ),
                "closest_pair": getattr(result, "closest_pair", None),
            }
        )
    return records


def _ranges_record(ranges) -> dict:
    return {
        "xyz_m": [list(pair) for pair in ranges.xyz_m],
        "rpy_deg": [list(pair) for pair in ranges.rpy_deg],
    }


def process_document(scenario: Scenario) -> dict:
    """The scenario process constraint, its conventions and whether it is on."""
    process = scenario.process
    if process is None:
        return {
            "enabled": False,
            "type": None,
            "failure_reason": None,
            "configuration": None,
            "conventions": None,
            "summary": None,
            "note": "No process-specific orientation constraint is active.",
        }
    config = dict(process.describe())
    config["desired_orientation_source"] = (
        "seam.torch_axis"
        if scenario.seam.desired_axis_explicit
        else "nominal_work_and_travel_angles"
    )
    if scenario.seam.surface_normal is not None:
        config["surface_normal"] = [
            [round(float(value), 6) for value in normal]
            for normal in scenario.seam.surface_normal
        ]
    if scenario.seam.torch_axis is not None:
        config["desired_torch_axis"] = [
            [round(float(value), 6) for value in axis]
            for axis in scenario.seam.torch_axis
        ]
    return {
        "enabled": True,
        "type": process.name,
        "failure_reason": process.failure_reason,
        "configuration": config,
        "conventions": process.conventions(),
        "summary": process.summary(),
        "note": (
            "Orientation constraints are checked at every seam waypoint on the "
            "sampled candidate axes. This is not industrial welding validation."
        ),
    }


def _process_csv_fields(process: dict) -> dict:
    """Flat process configuration columns for a CSV row."""
    config = process.get("configuration") or {}
    normals = config.get("surface_normal")
    return {
        "process_enabled": process.get("enabled"),
        "process_type": process.get("type"),
        "process_summary": process.get("summary"),
        "process_surface_normal": (
            json.dumps(normals, sort_keys=True) if normals else ""
        ),
        "process_desired_orientation_source": config.get(
            "desired_orientation_source"
        ),
        "process_work_angle_deg": config.get("work_angle_deg"),
        "process_travel_angle_deg": config.get("travel_angle_deg"),
        "process_work_angle_tolerance_deg": config.get("work_tolerance_deg"),
        "process_travel_angle_tolerance_deg": config.get("travel_tolerance_deg"),
        "process_angle_step_deg": config.get("angle_step_deg"),
    }


def _sampling_record(settings) -> dict | None:
    """Collision sampling settings as a JSON-friendly record."""
    if settings is None:
        return None
    return {
        "resolution_rad": settings.resolution,
        "adaptive": bool(settings.adaptive),
        "min_resolution_rad": settings.min_resolution,
        "max_samples": int(settings.max_samples),
        "max_refinements": int(settings.max_refinements),
        "clearance_threshold_m": settings.clearance_threshold,
    }


def collision_document(scenario: Scenario) -> dict:
    """The scenario collision configuration, including whether it is enabled."""
    collision = scenario.collision
    if collision is None:
        return {
            "enabled": False,
            "self_collision": None,
            "fixtures": [],
            "sampling": None,
            "note": "Collision is disabled for this scenario.",
        }
    return {
        "enabled": True,
        "self_collision": bool(collision.self_collision),
        "fixtures": [
            {
                "name": fixture.name,
                "size_m": list(fixture.size_m),
                "xyz_m": list(fixture.xyz),
                "rpy_deg": [round(math.degrees(value), 6) for value in fixture.rpy_deg],
                "allow_tool_contact": bool(fixture.allow_tool_contact),
            }
            for fixture in collision.fixtures
        ],
        "sampling": {
            "resolution_rad": collision.resolution_rad,
            "adaptive": bool(collision.adaptive),
            "min_resolution_rad": collision.min_resolution_rad,
            "max_samples": int(collision.max_samples),
            "max_refinements": int(collision.max_refinements),
            "clearance_threshold_m": collision.clearance_threshold_m,
        },
        "note": (
            "Sampled, not continuous. A thin obstacle can still sit between "
            "two checked states."
        ),
    }


def _collision_csv_fields(collision: dict) -> dict:
    """Flat collision configuration columns for a CSV row."""
    sampling = collision.get("sampling") or {}
    fixtures = collision.get("fixtures") or []
    return {
        "collision_enabled": collision.get("enabled"),
        "collision_self_collision": collision.get("self_collision"),
        "collision_fixtures": json.dumps(fixtures, sort_keys=True) if fixtures else "",
        "collision_adaptive": sampling.get("adaptive"),
        "collision_resolution_rad": sampling.get("resolution_rad"),
        "collision_min_resolution_rad": sampling.get("min_resolution_rad"),
        "collision_max_samples": sampling.get("max_samples"),
        "collision_max_refinements": sampling.get("max_refinements"),
        "collision_clearance_threshold_m": sampling.get("clearance_threshold_m"),
    }


def _category_record(counts: dict[str, int], trials: int) -> dict:
    return {
        category: {
            "count": counts.get(category, 0),
            "fraction": (
                round(counts.get(category, 0) / trials, 6) if trials else 0.0
            ),
            "percent": (
                round(100.0 * counts.get(category, 0) / trials, 2)
                if trials
                else 0.0
            ),
        }
        for category in FAILURE_CATEGORIES
    }


def robustness_document(comparison: PlacementComparison) -> dict:
    """What was tested, with which ranges, and what came out."""
    settings = comparison.settings
    collision_enabled = comparison.collision_enabled
    collision_settings = (
        comparison.reports[0].collision_settings if comparison.reports else None
    )
    placements = []
    for index, report in enumerate(comparison.reports):
        low, high = report.success_rate_interval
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
                "success_rate_interval": {
                    "confidence": report.confidence,
                    "low": round(low, 6),
                    "high": round(high, 6),
                },
                "verdict": report.verdict,
                "failure_reasons": dict(report.failure_reasons),
                "failure_categories": _category_record(
                    report.failure_categories, report.trials
                ),
                "collision_enabled": report.collision_enabled,
                "process_enabled": report.process_enabled,
                "collision_sampling": _sampling_record(report.collision_settings),
                "collision_samples": report.collision_samples,
                "collision_refined_samples": report.collision_refined_samples,
                "evaluation_errors": dict(report.evaluation_errors),
                "runtime_s": round(report.runtime_s, 3),
                "label": report.label,
            }
        )
    return {
        "label": comparison.label,
        "statistical_note": STATISTICAL_NOTE,
        "confidence_level": 0.95,
        "seed": settings.seed,
        "trials": settings.trials,
        "required_success_rate": settings.required_success_rate,
        "base_ranges": _ranges_record(settings.base),
        "part_ranges": _ranges_record(settings.part),
        "collision_enabled": collision_enabled,
        "process_enabled": comparison.process_enabled,
        "collision_sampling": _sampling_record(collision_settings),
        "collision_samples": comparison.collision_samples,
        "collision_refined_samples": comparison.collision_refined_samples,
        "failure_categories": _category_record(
            comparison.failure_categories, comparison.trials
        ),
        "feasible_placements": comparison.feasible_placements,
        "max_placements": comparison.max_placements,
        "tested_placements": len(placements),
        "runtime_s": round(comparison.runtime_s, 3),
        "placements": placements,
    }


def _dense_scope(validation: DenseValidation) -> str:
    """What the dense report covers: which placements, at which spacing."""
    tested = len(validation.reports)
    feasible = validation.feasible_placements
    factor = validation.settings.dense_factor
    if tested == 0:
        return "No placement was dense-checked, so there is nothing to report."
    if tested < feasible:
        return (
            f"Dense-checked {tested} of {feasible} feasible placements at "
            f"dense_factor={factor}. The other {feasible - tested} were not "
            "dense-checked, and no other spacing was tried."
        )
    return (
        f"Dense-checked all {feasible} feasible placements at "
        f"dense_factor={factor}. No other spacing was tried."
    )


def dense_document(validation: DenseValidation) -> dict:
    """What was dense-checked, at which spacing, and what came out."""
    settings = validation.settings
    placements = []
    for index, report in enumerate(validation.reports):
        placements.append(
            {
                "index": index,
                **_pose(report.base_pose),
                "dense_factor": report.dense_factor,
                "sparse_waypoints": report.sparse_waypoints,
                "dense_waypoints": report.dense_waypoints,
                "feasible": bool(report.feasible),
                "verdict": report.verdict,
                "rejected_by": report.rejected_by,
                "pass_rate": round(report.pass_rate, 6),
                "max_joint_step_deg": (
                    None
                    if report.max_joint_step is None
                    else round(math.degrees(report.max_joint_step), 4)
                ),
                "max_tool_deviation_mm": (
                    None
                    if report.max_tool_deviation_m is None
                    else round(report.max_tool_deviation_m * 1000.0, 4)
                ),
                "max_tool_angle_deg": (
                    None
                    if report.max_tool_angle_deg is None
                    else round(report.max_tool_angle_deg, 4)
                ),
                "rejection": (
                    None
                    if report.rejection is None
                    else {
                        "index": report.rejection.index,
                        "reason": report.rejection.reason,
                    }
                ),
                "runtime_s": round(report.runtime_s, 3),
                "label": report.label,
            }
        )
    return {
        "label": DENSE_LABEL,
        "note": DENSE_NOTE,
        "scope": _dense_scope(validation),
        "dense_factor": settings.dense_factor,
        "max_tool_deviation_m": settings.max_tool_deviation_m,
        "feasible_placements": validation.feasible_placements,
        "max_placements": settings.max_placements,
        "tested_placements": len(placements),
        "tested_all_feasible_placements": len(placements) >= validation.feasible_placements,
        "passed": validation.passed,
        "runtime_s": round(validation.runtime_s, 3),
        "placements": placements,
    }


def results_document(
    scenario: Scenario,
    results: list[PlacementResult],
    comparison: PlacementComparison | None = None,
    validation: DenseValidation | None = None,
) -> dict:
    """The full JSON export: what was asked, what was found, what was not checked."""
    records = result_records(results)
    checked = ["reach", "joint_limits"]
    not_checked: list[str] = []
    if scenario.collision is not None:
        checked.append("collision")
        not_checked.append("continuous_collision_guarantee")
    else:
        not_checked.append("collision")
    if scenario.process is not None:
        checked.extend(["work_angle", "travel_angle", "torch_orientation"])
        not_checked.extend(
            ["continuous_orientation_guarantee", "industrial_welding_validation"]
        )
    else:
        not_checked.append("work_angle_cone")
    if scenario.path is not None:
        checked.append("path_continuity")
    if comparison is not None:
        checked.append("preliminary_robustness")
        if comparison.collision_enabled:
            checked.append("robustness_collision")
        not_checked.append("statistical_guarantee")
    if validation is not None:
        # Only claim the check when at least one placement was tested. The
        # scope field says how many of the feasible placements it covers.
        if validation.reports:
            checked.append("dense_continuity")
        else:
            not_checked.append("dense_continuity")
        if len(validation.reports) < validation.feasible_placements:
            not_checked.append("dense_continuity_for_untested_placements")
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
        "collision": collision_document(scenario),
        "process": process_document(scenario),
    }
    if scenario.collision is not None:
        document["collision_sampling"] = {
            **document["collision"]["sampling"],
            "note": document["collision"]["note"],
        }
    if comparison is not None:
        document["robustness"] = robustness_document(comparison)
    if validation is not None:
        document["validation"] = dense_document(validation)
    return document


def _csv_value(value) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, dict):
        return ";".join(f"{key}:{value[key]}" for key in sorted(value))
    if isinstance(value, list):
        if value and isinstance(value[0], str):
            return ";".join(value)
        if value and isinstance(value[0], dict) and "index" in value[0]:
            return ";".join(f"{item['index']}:{item['reason']}" for item in value)
        return ";".join(str(item) for item in value)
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
    validation: DenseValidation | None = None,
) -> tuple[Path, ...]:
    """Write the JSON and CSV files into ``directory``.

    Returns the paths written: the results JSON and CSV, plus the robustness
    and dense CSV when those reports are given.
    """
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    document = results_document(scenario, results, comparison, validation)

    json_path = directory / f"{scenario.name}.json"
    json_path.write_text(
        json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )

    csv_path = directory / f"{scenario.name}.csv"
    collision_csv = _collision_csv_fields(document["collision"])
    process_csv = _process_csv_fields(document["process"])
    _write_csv(
        csv_path,
        CSV_FIELDS,
        [{**record, **process_csv, **collision_csv} for record in document["results"]],
    )

    paths = [json_path, csv_path]
    if comparison is not None:
        robustness_path = directory / f"{scenario.name}_robustness.csv"
        # The interval and categories are nested in the JSON; flatten them.
        rows = []
        for record in document["robustness"]["placements"]:
            interval = record["success_rate_interval"]
            row = {
                **record,
                "ci_low": interval["low"],
                "ci_high": interval["high"],
                **process_csv,
                **collision_csv,
                "collision_enabled": record["collision_enabled"],
            }
            categories = record["failure_categories"]
            for category, (count_field, percent_field) in _CATEGORY_COLUMNS.items():
                entry = categories.get(category, {"count": 0, "percent": 0.0})
                row[count_field] = entry["count"]
                row[percent_field] = entry["percent"]
            rows.append(row)
        _write_csv(robustness_path, ROBUSTNESS_CSV_FIELDS, rows)
        paths.append(robustness_path)
    if validation is not None:
        dense_path = directory / f"{scenario.name}_dense.csv"
        _write_csv(dense_path, DENSE_CSV_FIELDS, document["validation"]["placements"])
        paths.append(dense_path)
    return tuple(paths)
