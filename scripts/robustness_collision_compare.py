"""Compare kinematic-only and collision-enabled robustness on the same samples.

Run one scenario twice with the same placements, perturbation ranges and seed:
once with collision disabled (kinematic-only) and once with collision enabled
at the scenario's collision sampling settings. The report gives the success
rate, failure categories, additional failures and collision samples for both
runs, plus their runtimes.

    ./.venv/Scripts/python scripts/robustness_collision_compare.py \
        scenarios/robust_collision_demo.yaml --trials 200 --json results/ab.json

This is a sampled screening experiment, not a reliability guarantee.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import sys
from pathlib import Path

import numpy as np

from workcellfit.cli import build_collision_checker
from workcellfit.export import collision_document
from workcellfit.pathik import evaluate_path
from workcellfit.placement import search_placements
from workcellfit.robots.catalog import load_robot
from workcellfit.robustness import (
    COLLISION_LABEL,
    FAILURE_CATEGORIES,
    PRELIMINARY_LABEL,
    STATISTICAL_NOTE,
    PlacementComparison,
    run_robustness_ab_comparison,
    wilson_interval,
)
from workcellfit.scenario import load_scenario


def _path_check_settings(scenario):
    from workcellfit.collision import PathCheckSettings

    if scenario.collision is None:
        return None
    return PathCheckSettings(
        resolution=scenario.collision.resolution_rad,
        max_samples=scenario.collision.max_samples,
        adaptive=scenario.collision.adaptive,
        min_resolution=scenario.collision.min_resolution_rad,
        max_refinements=scenario.collision.max_refinements,
        clearance_threshold=scenario.collision.clearance_threshold_m,
    )


def _grid_results(model, scenario, checker, settings):
    """Grid results, same method as the CLI for a scenario with a path block."""
    if scenario.path is None:
        return search_placements(
            model,
            scenario.seam,
            scenario.grid,
            part_pose=scenario.part_pose,
            criteria=scenario.criteria,
            tcp_offset=scenario.tcp_offset,
            restarts=scenario.restarts,
            seed=scenario.seed,
            collision_checker=checker,
            collision_settings=settings,
        )
    rng = np.random.default_rng(scenario.seed)
    return [
        evaluate_path(
            model,
            scenario.seam,
            base_pose,
            part_pose=scenario.part_pose,
            criteria=scenario.criteria,
            tcp_offset=scenario.tcp_offset,
            restarts=scenario.restarts,
            rng=rng,
            max_joint_jump=np.radians(scenario.path.max_joint_jump_deg),
            seeds_per_layer=scenario.path.seeds_per_layer,
            collision_checker=checker,
            collision_settings=settings,
        )
        for base_pose in scenario.grid.poses()
    ]


def _ranges_record(ranges) -> dict:
    return {
        "xyz_m": [list(pair) for pair in ranges.xyz_m],
        "rpy_deg": [list(pair) for pair in ranges.rpy_deg],
    }


def _sampling_record(settings) -> dict | None:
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


def _category_totals(counts: dict[str, int], trials: int) -> dict:
    return {
        category: {
            "count": counts.get(category, 0),
            "percent": (
                round(100.0 * counts.get(category, 0) / trials, 2)
                if trials
                else 0.0
            ),
        }
        for category in FAILURE_CATEGORIES
    }


def _side_document(comparison: PlacementComparison, label: str) -> dict:
    trials = comparison.trials
    successes = comparison.successes
    low, high = wilson_interval(successes, trials) if trials else (0.0, 0.0)
    placements = []
    for index, report in enumerate(comparison.reports):
        pose = report.base_pose
        low_report, high_report = report.success_rate_interval
        placements.append(
            {
                "index": index,
                "x_m": round(float(pose[0, 3]), 6),
                "y_m": round(float(pose[1, 3]), 6),
                "z_m": round(float(pose[2, 3]), 6),
                "yaw_deg": round(
                    float(np.degrees(np.arctan2(pose[1, 0], pose[0, 0]))), 4
                ),
                "trials": report.trials,
                "successes": report.successes,
                "failures": report.failures,
                "success_rate": round(report.success_fraction, 6),
                "success_rate_interval": {
                    "low": round(low_report, 6),
                    "high": round(high_report, 6),
                },
                "failure_reasons": dict(report.failure_reasons),
                "failure_categories": _category_totals(
                    report.failure_categories, report.trials
                ),
                "collision_enabled": report.collision_enabled,
                "collision_samples": report.collision_samples,
                "collision_refined_samples": report.collision_refined_samples,
                "runtime_s": round(report.runtime_s, 3),
            }
        )
    return {
        "label": label,
        "tested_placements": len(placements),
        "total_trials": trials,
        "successes": successes,
        "failures": trials - successes,
        "success_rate": round(successes / trials, 6) if trials else 0.0,
        "success_rate_interval": {
            "confidence": 0.95,
            "low": round(low, 6),
            "high": round(high, 6),
        },
        "failure_categories": _category_totals(
            comparison.failure_categories, trials
        ),
        "collision_samples": comparison.collision_samples,
        "collision_refined_samples": comparison.collision_refined_samples,
        "runtime_s": round(comparison.runtime_s, 3),
        "placements": placements,
    }


def comparison_document(scenario, ab, results) -> dict:
    kinematic = _side_document(ab.kinematic, PRELIMINARY_LABEL)
    collision = _side_document(ab.collision, COLLISION_LABEL)
    trials = collision["total_trials"]
    additional = ab.additional_failures
    overhead = collision["runtime_s"] - kinematic["runtime_s"]
    ratio = (
        collision["runtime_s"] / kinematic["runtime_s"]
        if kinematic["runtime_s"] > 0.0
        else None
    )
    collision_config = collision_document(scenario)
    collision_config["sampling"] = _sampling_record(ab.collision_settings)
    return {
        "scenario": scenario.name,
        "robot": scenario.robot,
        "seed": scenario.robustness.seed,
        "trials_per_placement": scenario.robustness.trials,
        "tested_placements": len(ab.kinematic.reports),
        "total_trials": trials,
        "candidates": len(results),
        "feasible_candidates": sum(result.feasible for result in results),
        "base_ranges": _ranges_record(scenario.robustness.base),
        "part_ranges": _ranges_record(scenario.robustness.part),
        "collision_configuration": collision_config,
        "collision_sampling": _sampling_record(ab.collision_settings),
        "additional_failures_caused_by_collision": additional,
        "additional_failure_percent": (
            round(100.0 * additional / trials, 2) if trials else 0.0
        ),
        "collision_failures": ab.collision_failures,
        "collision_samples_evaluated": collision["collision_samples"],
        "collision_refined_samples": collision["collision_refined_samples"],
        "runtime_kinematic_only_s": kinematic["runtime_s"],
        "runtime_collision_enabled_s": collision["runtime_s"],
        "runtime_overhead_s": round(overhead, 3),
        "runtime_ratio": None if ratio is None else round(ratio, 3),
        "kinematic_only": kinematic,
        "collision_enabled": collision,
        "statistical_note": STATISTICAL_NOTE,
        "limitations": [
            "Collision is sampled at the stated settings, not continuous.",
            "The same perturbation sequence is reused for the two runs and the "
            "IK random stream is shared across trials, so the Wilson interval "
            "is approximate and trials are not fully independent.",
            "A finite trial count bounds the observed rate only; it does not "
            "guarantee a real-world reliability percentage.",
            "Robot links are convex hulls and fixtures are boxes; one robot, "
            "one scenario and one seed are shown.",
            "Runtime includes Python and engine overhead and depends on the "
            "machine.",
        ],
    }


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Compare kinematic-only and collision-enabled robustness."
    )
    parser.add_argument("scenario", help="YAML scenario with robustness and collision blocks")
    parser.add_argument("--trials", type=int, help="override robustness.trials")
    parser.add_argument("--seed", type=int, help="override robustness.seed")
    parser.add_argument("--placements", type=int, help="override max_placements")
    parser.add_argument("--json", dest="json_path", help="write the report as JSON")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    scenario = load_scenario(args.scenario)
    if scenario.robustness is None:
        print("error: scenario needs a robustness block", file=sys.stderr)
        return 2
    if scenario.collision is None:
        print("error: scenario needs a collision block", file=sys.stderr)
        return 2
    changes = {}
    if args.trials is not None:
        changes["trials"] = args.trials
    if args.seed is not None:
        changes["seed"] = args.seed
    if args.placements is not None:
        changes["max_placements"] = args.placements
    if changes:
        try:
            scenario = dataclasses.replace(
                scenario,
                robustness=dataclasses.replace(scenario.robustness, **changes),
            )
        except ValueError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2

    model = load_robot(scenario.robot)
    checker = build_collision_checker(model, scenario)
    path_settings = _path_check_settings(scenario)
    results = _grid_results(model, scenario, checker, path_settings)
    ab = run_robustness_ab_comparison(
        model,
        scenario.seam,
        results,
        settings=scenario.robustness,
        collision_checker=checker,
        part_pose=scenario.part_pose,
        criteria=scenario.criteria,
        tcp_offset=scenario.tcp_offset,
        restarts=scenario.restarts,
        max_joint_jump=np.radians(scenario.path.max_joint_jump_deg),
        seeds_per_layer=scenario.path.seeds_per_layer,
        collision_settings=path_settings,
    )
    document = comparison_document(scenario, ab, results)

    print(f"Scenario: {document['scenario']} ({document['robot']})")
    print(
        f"Trials: {document['total_trials']} "
        f"({document['trials_per_placement']} x {document['tested_placements']} placements)"
        f"   Seed: {document['seed']}"
    )
    print("Collision sampling: " + path_settings.describe())
    kinematic = document["kinematic_only"]
    collision = document["collision_enabled"]
    print(
        f"Kinematic only: {kinematic['successes']}/{kinematic['total_trials']} "
        f"({kinematic['success_rate']:.1%})   "
        f"interval {kinematic['success_rate_interval']['low']:.1%} to "
        f"{kinematic['success_rate_interval']['high']:.1%}"
    )
    print(
        f"With collision: {collision['successes']}/{collision['total_trials']} "
        f"({collision['success_rate']:.1%})   "
        f"interval {collision['success_rate_interval']['low']:.1%} to "
        f"{collision['success_rate_interval']['high']:.1%}"
    )
    print(
        f"Additional failures with collision: {document['additional_failures_caused_by_collision']}"
        f" ({document['additional_failure_percent']:.1f}% of trials)"
    )
    print("Failure categories (kinematic / collision):")
    for category in FAILURE_CATEGORIES:
        k = kinematic["failure_categories"][category]
        c = collision["failure_categories"][category]
        print(
            f"  {category}: {k['count']} ({k['percent']:.1f}%) / "
            f"{c['count']} ({c['percent']:.1f}%)"
        )
    print(
        f"Collision samples evaluated: {document['collision_samples_evaluated']} "
        f"({document['collision_refined_samples']} refined)"
    )
    print(
        f"Runtime: kinematic {document['runtime_kinematic_only_s']:.3f} s, "
        f"collision {document['runtime_collision_enabled_s']:.3f} s, "
        f"ratio {document['runtime_ratio']}"
    )
    print(f"  {STATISTICAL_NOTE}")
    print("  Collision is sampled, not continuous. The pass rate is observed, not guaranteed.")

    if args.json_path:
        path = Path(args.json_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(document, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(f"Wrote {path}")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
