"""Measure how free-spin sampling changes the path check.

A finer spin grid is a closer look at the same physical task, so a coarse
grid can miss a path that a finer grid finds (PROJECT.md 16.9).

Run from the project root:

    ./.venv/Scripts/python scripts/spin_sensitivity.py

All runs use the same random seed, so the output repeats.
"""

import time

import numpy as np

from workcellfit.pathik import evaluate_path
from workcellfit.robots.catalog import load_robot
from workcellfit.tasks import Seam
from workcellfit.transform import transform

AXIS = np.array([0.0, 0.0, -1.0])
SPINS = (1, 2, 3, 4, 6, 8, 12, 18, 24, 36, 72)
GRID_SPINS = (1, 2, 4, 12)

# A seam well inside the workspace, and one near the 1.3 m reach limit.
SEAMS = {
    "comfortable": np.array(
        [[0.50, 0.0, 0.50], [0.60, 0.0, 0.50], [0.70, 0.0, 0.50]]
    ),
    "near_reach": np.array(
        [[1.00, 0.0, 0.50], [1.10, 0.0, 0.50], [1.20, 0.0, 0.50]]
    ),
}

BASES = tuple(
    transform((x, y, 0.0)) for x in (-0.3, 0.0, 0.3) for y in (-0.3, 0.0, 0.3)
)


def run(model, positions, spin, base, restarts):
    """One path check, with its runtime in seconds."""
    seam = Seam(positions, AXIS, spin_samples=spin)
    start = time.perf_counter()
    result = evaluate_path(
        model,
        seam,
        base,
        restarts=restarts,
        rng=np.random.default_rng(0),
        max_joint_jump=np.radians(40.0),
    )
    return result, time.perf_counter() - start


def seam_table(model, name, positions):
    """One base pose at the origin: path result against spin count."""
    print(f"\n{name}: one base pose at the origin, 3 waypoints, restarts=2")
    print(f"{'spin':>4} {'step_deg':>9} {'runtime_s':>10} {'continuous':>10} {'pass':>5}")
    for spin in SPINS:
        result, runtime = run(model, positions, spin, transform(), restarts=2)
        step = "none" if result.max_joint_step is None else f"{np.degrees(result.max_joint_step):.2f}"
        print(
            f"{spin:>4} {step:>9} {runtime:>10.3f} "
            f"{str(result.continuous):>10} {result.pass_rate:>5.0%}"
        )


def grid_table(model, name, positions):
    """Nine base poses: how many pass, and the total runtime."""
    print(f"\n{name}: 9 base poses (x,y in -0.3,0,0.3), restarts=1")
    print(f"{'spin':>4} {'feasible/9':>10} {'runtime_s':>10}")
    for spin in GRID_SPINS:
        start = time.perf_counter()
        feasible = sum(
            run(model, positions, spin, base, restarts=1)[0].continuous
            for base in BASES
        )
        print(f"{spin:>4} {feasible:>10} {time.perf_counter() - start:>10.3f}")


def main():
    model = load_robot()
    for name, positions in SEAMS.items():
        seam_table(model, name, positions)
        grid_table(model, name, positions)


if __name__ == "__main__":
    main()
