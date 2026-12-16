"""Command line: run one scenario file and export the result.

    python -m workcellfit scenarios/straight_seam.yaml --out results/

The CLI is a thin wrapper: scenario loading, the grid search, the robustness
test and the export all live in their modules. What it adds is one summary on
stdout, exit codes (0 success, 2 a bad scenario or file), and optional
overrides for the seed, the restarts and the robot description directory.
"""

from __future__ import annotations

import argparse
import dataclasses
import sys

import numpy as np

from pathlib import Path

from workcellfit.collision import (
    CollisionChecker,
    Obstacle,
    PathCheckSettings,
    load_collision_model,
    make_box,
)
from workcellfit.collision.geometry import transform_vertices
from workcellfit.export import write_results
from workcellfit.pathik import evaluate_path
from workcellfit.placement import search_placements
from workcellfit.robots.catalog import DATA_DIR, load_robot
from workcellfit.robustness import (
    STATISTICAL_NOTE,
    PlacementComparison,
    run_robustness_comparison,
)
from workcellfit.scenario import ScenarioError, load_scenario
from workcellfit.transform import transform
from workcellfit.validation import (
    DENSE_LABEL,
    DENSE_NOTE,
    DenseValidation,
    run_dense_validation,
)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m workcellfit",
        description="Search base placements for one welding scenario.",
    )
    parser.add_argument("scenario", help="YAML scenario file")
    parser.add_argument("--out", help="directory for the JSON and CSV results")
    parser.add_argument("--robot-dir", help="robot description directory (default: data/robots/ur10e)")
    parser.add_argument("--seed", type=int, help="override run.seed")
    parser.add_argument("--restarts", type=int, help="override run.restarts")
    return parser


def _best(results):
    feasible = [result for result in results if result.feasible]
    if not feasible:
        return None
    with_quality = [result for result in feasible if result.min_manipulability is not None]
    if not with_quality:
        return feasible[0]
    return max(with_quality, key=lambda result: result.min_manipulability)


def _path_check_settings(scenario):
    """Sampling settings for the collision checker, or ``None`` when off."""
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


def build_collision_checker(model, scenario, robot_dir=None):
    """Build the scenario's collision checker, or return ``None`` when off."""
    if scenario.collision is None:
        return None
    root = Path(robot_dir) if robot_dir is not None else DATA_DIR / scenario.robot
    robot_collision = load_collision_model(model, root)
    obstacles = []
    for fixture in scenario.collision.fixtures:
        box = make_box(fixture.size_m)
        matrix = transform(fixture.xyz, fixture.rpy_deg)
        vertices = transform_vertices(box.vertices, matrix)
        ignore = (
            frozenset({"wrist_3_link"}) if fixture.allow_tool_contact else frozenset()
        )
        obstacles.append(
            Obstacle(name=fixture.name, vertices=vertices, ignore_links=ignore)
        )
    return CollisionChecker(
        model=model,
        robot=robot_collision,
        obstacles=tuple(obstacles),
        self_collision=scenario.collision.self_collision,
    )


def _robustness(model, scenario, results, collision_checker=None, collision_settings=None) -> PlacementComparison:
    """Run the robustness comparison with the path settings of the scenario."""
    return run_robustness_comparison(
        model,
        scenario.seam,
        results,
        settings=scenario.robustness,
        part_pose=scenario.part_pose,
        criteria=scenario.criteria,
        tcp_offset=scenario.tcp_offset,
        restarts=scenario.restarts,
        max_joint_jump=np.radians(scenario.path.max_joint_jump_deg),
        seeds_per_layer=scenario.path.seeds_per_layer,
        collision_checker=(
            collision_checker if scenario.robustness.collision else None
        ),
        collision_settings=(
            collision_settings
            if scenario.robustness.collision and collision_checker is not None
            else None
        ),
    )


def _print_robustness(comparison: PlacementComparison) -> None:
    """Print the label, the settings and one line group per placement."""
    settings = comparison.settings
    print(f"Robustness ({comparison.label})")
    print(
        f"  Trials: {settings.trials}   Seed: {settings.seed}   "
        f"Threshold: {settings.required_success_rate:.0%}"
    )
    print(f"  Base ranges: {settings.base.describe()}")
    print(f"  Part ranges: {settings.part.describe()}")
    print(
        f"  Tested {len(comparison.reports)} of {comparison.feasible_placements} "
        f"feasible placements (max {comparison.max_placements})"
    )
    if not comparison.reports:
        print("  Skipped: no feasible placement to test.")
        return
    collision_enabled = comparison.collision_enabled
    print(f"  Collision: {'enabled' if collision_enabled else 'disabled'}")
    if collision_enabled and comparison.reports[0].collision_settings is not None:
        print(
            f"  Collision sampling: "
            f"{comparison.reports[0].collision_settings.describe()}"
        )
    for index, report in enumerate(comparison.reports):
        pose = report.base_pose
        yaw = float(np.degrees(np.arctan2(pose[1, 0], pose[0, 0])))
        reasons = ", ".join(
            f"{reason}={count}" for reason, count in report.failure_reasons.items()
        )
        print(
            f"  Placement {index}: x={pose[0, 3]:.3f} m, y={pose[1, 3]:.3f} m, "
            f"z={pose[2, 3]:.3f} m, yaw={yaw:.1f} deg"
        )
        low, high = report.success_rate_interval
        print(
            f"    Successes: {report.successes}/{report.trials} "
            f"({report.success_fraction:.0%})   Failures: {report.failures}   "
            f"Verdict: {report.verdict} against "
            f"{report.required_success_rate:.0%}"
        )
        print(
            f"    95% interval: {low:.0%} to {high:.0%} "
            "(Wilson, approximate)"
        )
        print(f"    Failure reasons: {reasons or 'none'}")
        categories = ", ".join(
            f"{category}={report.failure_categories[category]} "
            f"({report.category_percent(category):.0f}%)"
            for category in report.failure_categories
        )
        print(f"    Failure categories: {categories}")
        if report.collision_enabled:
            print(
                f"    Collision samples: {report.collision_samples} "
                f"({report.collision_refined_samples} refined)"
            )
    rates = [report.success_fraction for report in comparison.reports]
    print(
        f"  Observed rates: min {min(rates):.0%}, max {max(rates):.0%}   "
        f"Passed {comparison.passed} of {len(comparison.reports)}"
    )
    print(f"  Runtime: {comparison.runtime_s:.2f} s total")
    print(f"  {STATISTICAL_NOTE}")
    if collision_enabled:
        print(
            "  Collision is checked at the stated sampling settings. "
            "It is sampled, not continuous."
        )
    else:
        print("  Collision is not checked.")


def _dense_validation(
    model, scenario, results, collision_checker=None, collision_settings=None
) -> DenseValidation:
    """Dense-check the placements with the path settings of the scenario."""
    return run_dense_validation(
        model,
        scenario.seam,
        results,
        settings=scenario.validation,
        part_pose=scenario.part_pose,
        criteria=scenario.criteria,
        tcp_offset=scenario.tcp_offset,
        restarts=scenario.restarts,
        max_joint_jump=np.radians(scenario.path.max_joint_jump_deg),
        seeds_per_layer=scenario.path.seeds_per_layer,
        seed=scenario.seed,
        collision_checker=collision_checker,
        collision_settings=collision_settings,
    )


def _print_dense(validation: DenseValidation) -> None:
    """Print the spacing, one block per placement, and the honest note."""
    settings = validation.settings
    print(f"Dense continuity ({DENSE_LABEL})")
    print(
        f"  Factor: {settings.dense_factor}   Tool-deviation gate: "
        f"{settings.max_tool_deviation_m if settings.max_tool_deviation_m is not None else 'reported only'}"
    )
    print(
        f"  Tested {len(validation.reports)} of {validation.feasible_placements} "
        f"feasible placements (max {settings.max_placements})"
    )
    if not validation.reports:
        print("  Skipped: no feasible placement to test.")
        return
    for index, report in enumerate(validation.reports):
        pose = report.base_pose
        yaw = float(np.degrees(np.arctan2(pose[1, 0], pose[0, 0])))
        print(
            f"  Placement {index}: x={pose[0, 3]:.3f} m, y={pose[1, 3]:.3f} m, "
            f"z={pose[2, 3]:.3f} m, yaw={yaw:.1f} deg"
        )
        print(
            f"    Waypoints: {report.sparse_waypoints} to {report.dense_waypoints}   "
            f"Verdict: {report.verdict}"
        )
        if report.rejected_by == "path" and report.rejection is not None:
            print(
                f"    No dense path: waypoint {report.rejection.index} "
                f"({report.rejection.reason})"
            )
        if report.max_joint_step is not None:
            print(
                f"    Max joint step: {np.degrees(report.max_joint_step):.2f} deg"
            )
        if report.max_tool_deviation_m is not None:
            print(
                f"    Max tool deviation: {report.max_tool_deviation_m * 1000.0:.4f} mm, "
                f"{report.max_tool_angle_deg:.4f} deg"
            )
        if report.rejected_by == "tool_deviation":
            print("    Rejected: the tool left the seam chord by more than the limit.")
    print(
        f"  Passed {validation.passed} of {len(validation.reports)}   "
        f"Runtime: {validation.runtime_s:.2f} s total"
    )
    print(f"  {DENSE_NOTE}")


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        scenario = load_scenario(args.scenario)
        if args.seed is not None:
            previous_seed = scenario.seed
            scenario = dataclasses.replace(scenario, seed=args.seed)
            # robustness.seed follows run.seed unless the file set it.
            if (
                scenario.robustness is not None
                and scenario.robustness.seed == previous_seed
            ):
                scenario = dataclasses.replace(
                    scenario,
                    robustness=dataclasses.replace(
                        scenario.robustness, seed=args.seed
                    ),
                )
        if args.restarts is not None:
            scenario = dataclasses.replace(scenario, restarts=args.restarts)
        model = load_robot(scenario.robot, args.robot_dir)

        collision_checker = build_collision_checker(model, scenario, args.robot_dir)

        if scenario.path is None:
            results = search_placements(
                model,
                scenario.seam,
                scenario.grid,
                part_pose=scenario.part_pose,
                criteria=scenario.criteria,
                tcp_offset=scenario.tcp_offset,
                restarts=scenario.restarts,
                seed=scenario.seed,
                collision_checker=collision_checker,
                collision_settings=_path_check_settings(scenario),
            )
        else:
            rng = np.random.default_rng(scenario.seed)
            results = [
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
                    collision_checker=collision_checker,
                    collision_settings=_path_check_settings(scenario),
                )
                for base_pose in scenario.grid.poses()
            ]
    except (ScenarioError, ValueError, FileNotFoundError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    feasible = sum(result.feasible for result in results)
    print(f"Scenario: {scenario.name} ({scenario.robot})")
    if scenario.process is not None:
        print(f"Process: {scenario.process.name} ({scenario.process.summary()})")
    print(f"Candidates: {len(results)}   Feasible: {feasible}")
    best = _best(results)
    if best is not None:
        pose = best.base_pose
        yaw = float(np.degrees(np.arctan2(pose[1, 0], pose[0, 0])))
        line = (
            f"Best feasible: x={pose[0, 3]:.3f} m, y={pose[1, 3]:.3f} m, "
            f"z={pose[2, 3]:.3f} m, yaw={yaw:.1f} deg, pass={best.pass_rate:.0%}"
        )
        if best.min_manipulability is not None:
            line += f", min manipulability={best.min_manipulability:.4f}"
        print(line)
    if scenario.path is None:
        if scenario.collision is not None:
            print("Collision is checked. Path continuity is not checked.")
        else:
            print("Collision and path continuity are not checked.")
    else:
        if scenario.collision is not None:
            print(
                "Collision is checked between waypoints. Path continuity is "
                "checked, and every waypoint must connect."
            )
        else:
            print(
                "Collision is not checked. Path continuity is checked, and every "
                "waypoint must connect."
            )

    if scenario.collision is not None:
        settings = _path_check_settings(scenario)
        print(f"Collision sampling: {settings.describe()}.")
    if scenario.process is not None:
        print(
            "Process orientation is checked at every waypoint on sampled candidate "
            "axes. This is not industrial welding validation."
        )

    comparison = None
    if scenario.robustness is not None:
        comparison = _robustness(
            model,
            scenario,
            results,
            collision_checker=collision_checker,
            collision_settings=_path_check_settings(scenario),
        )
        _print_robustness(comparison)

    validation = None
    if scenario.validation is not None:
        validation = _dense_validation(
            model,
            scenario,
            results,
            collision_checker=collision_checker,
            collision_settings=_path_check_settings(scenario),
        )
        _print_dense(validation)

    if args.out:
        paths = write_results(args.out, scenario, results, comparison, validation)
        for path in paths:
            print(f"Wrote {path}")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
