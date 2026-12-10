"""Command line: run one scenario file and export the result.

    python -m workcellfit scenarios/straight_seam.yaml --out results/

The CLI is a thin wrapper: scenario loading, the grid search and the export
all live in their modules. What it adds is one summary on stdout, exit codes
(0 success, 2 a bad scenario or file), and optional overrides for the seed,
the restarts and the robot description directory.
"""

from __future__ import annotations

import argparse
import dataclasses
import sys

import numpy as np

from workcellfit.export import write_results
from workcellfit.pathik import evaluate_path
from workcellfit.placement import search_placements
from workcellfit.robots.catalog import load_robot
from workcellfit.scenario import ScenarioError, load_scenario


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


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        scenario = load_scenario(args.scenario)
        if args.seed is not None:
            scenario = dataclasses.replace(scenario, seed=args.seed)
        if args.restarts is not None:
            scenario = dataclasses.replace(scenario, restarts=args.restarts)
        model = load_robot(scenario.robot, args.robot_dir)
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
                )
                for base_pose in scenario.grid.poses()
            ]
    except (ScenarioError, ValueError, FileNotFoundError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    feasible = sum(result.feasible for result in results)
    print(f"Scenario: {scenario.name} ({scenario.robot})")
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
        print("Collision and path continuity are not checked.")
    else:
        print(
            "Collision is not checked. Path continuity is checked, and every "
            "waypoint must connect."
        )

    if args.out:
        json_path, csv_path = write_results(args.out, scenario, results)
        print(f"Wrote {json_path}")
        print(f"Wrote {csv_path}")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
