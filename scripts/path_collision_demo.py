"""Before-and-after demonstration of path-collision sampling.

The script builds one real UR10e move and one small box obstacle. The box sits
on the arc of a link, between the states that a coarse uniform sampler checks.
Then it runs the same path at several sampling settings and prints what each
one found, how many states it checked, and how long it took.

The case is found deterministically: the script tries link frames and box sizes
until it has a box that the 0.10 rad uniform pass misses. It prefers a box that
also comes close to the arm at a coarse sample, so adaptive refinement has a
reason to look again.

Run from the project root:

    ./.venv/Scripts/python scripts/path_collision_demo.py

What the numbers mean: they show that the answer depends on the sampling, and
that finer sampling costs time. They are not a proof that the path is safe or
unsafe. The box is a simplified obstacle, and every method here is sampled.
"""

from __future__ import annotations

import time

import numpy as np

from workcellfit.collision import (
    CollisionChecker,
    Obstacle,
    PathCheckSettings,
    load_collision_model,
    make_box,
)
from workcellfit.collision.geometry import transform_vertices
from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.robots.catalog import DATA_DIR, load_robot
from workcellfit.transform import transform


def _checker(model, collision_model, point, size):
    vertices = transform_vertices(
        make_box((size, size, size)).vertices,
        transform(tuple(float(v) for v in point), (0.0, 0.0, 0.0)),
    )
    return CollisionChecker(
        model=model,
        robot=collision_model,
        obstacles=(Obstacle(name="thin-obstacle", vertices=vertices),),
        self_collision=False,
    )


def _run(checker, states, q_path, settings):
    started = time.perf_counter()
    report = checker.check_path_report(
        states, q_path=q_path, settings=settings
    )
    return report, time.perf_counter() - started


def find_case(model, collision_model):
    """Find a joint move and a box that the coarse uniform pass misses.

    The box is moved outward from the link at 0.75 rad. At that joint angle
    the arm touches it. At the coarse samples (0.70 and 0.80 rad) the link
    has swept past, and the radial offset keeps the box clear.
    """
    start = np.zeros(model.dof)
    end = start.copy()
    end[0] = 1.4
    states = [forward_kinematics(model, q) for q in (start, end)]

    middle = start + (0.75 / 1.4) * (end - start)
    middle_state = forward_kinematics(model, middle)
    neighbours = [start + fraction * (end - start) for fraction in (0.5, 0.6)]

    for frame in (5, 6, 7):
        point = middle_state.link_frames[frame][:3, 3]
        radial = np.array([point[0], point[1], 0.0])
        length = float(np.linalg.norm(radial))
        if length <= 0.0:
            continue
        radial = radial / length
        for offset in np.arange(0.0, 0.161, 0.01):
            centre = point + radial * offset
            for size in (0.04, 0.06, 0.08, 0.10):
                checker = _checker(model, collision_model, centre, size)
                if not checker.check_state(middle_state):
                    continue
                clearances = []
                for q in [start, end, *neighbours]:
                    state = forward_kinematics(model, q)
                    if checker.check_state(state):
                        clearances = []
                        break
                    clearances.append(checker.min_clearance(state)[0])
                if not clearances or min(clearances) > 0.05:
                    continue
                coarse, _ = _run(
                    checker,
                    states,
                    [start, end],
                    PathCheckSettings(0.10, adaptive=False),
                )
                if coarse.collisions:
                    continue
                fine, _ = _run(
                    checker,
                    states,
                    [start, end],
                    PathCheckSettings(0.01, max_samples=400, adaptive=False),
                )
                if fine.collisions:
                    return start, end, states, checker, centre, size, frame
    return None


def main() -> int:
    model = load_robot("ur10e")
    collision_model = load_collision_model(model, DATA_DIR / "ur10e")
    case = find_case(model, collision_model)
    if case is None:
        print("No demonstration case found on this machine.")
        return 1
    start, end, states, checker, point, size, frame = case

    print("Demonstration case")
    print(f"  Robot: {model.name}, joint 1 moves 0.00 to 1.40 rad")
    print(
        f"  Obstacle: {size * 1000:.0f} mm box near link #{frame}, "
        "at 0.75 rad and just outside the link surface"
    )
    print(f"  Box centre (m): {np.round(point, 3).tolist()}")
    print("  Both endpoint configurations are clear.\n")

    settings = [
        (
            "uniform 0.100 rad (old default)",
            PathCheckSettings(0.10, adaptive=False),
        ),
        (
            "adaptive 0.100 rad",
            PathCheckSettings(0.10, adaptive=True, clearance_threshold=0.05),
        ),
        ("uniform 0.050 rad", PathCheckSettings(0.05, adaptive=False)),
        (
            "adaptive 0.050 rad",
            PathCheckSettings(0.05, adaptive=True, clearance_threshold=0.05),
        ),
        (
            "uniform 0.010 rad",
            PathCheckSettings(0.01, max_samples=400, adaptive=False),
        ),
    ]

    print(
        f"{'configuration':<32} {'found':<6} {'interior':>8} "
        f"{'refined':>7} {'clearance':>10} {'runtime':>8}"
    )
    for name, config in settings:
        report, seconds = _run(checker, states, [start, end], config)
        found = "yes" if report.collisions else "no"
        clearance = (
            "n/a" if report.min_clearance is None else f"{report.min_clearance * 1000:.1f} mm"
        )
        print(
            f"{name:<32} {found:<6} {report.interior_samples:>8} "
            f"{report.refined_samples:>7} {clearance:>10} {seconds:>7.2f}s"
        )
        if report.collisions:
            event = report.collisions[0]
            print(
                f"    -> {event.label}, sample {event.sample} at "
                f"{event.fraction:.3f} of the move"
            )

    print(
        "\nEvery method here is sampled. A 'no' means no collision at these "
        "states, not no collision."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
