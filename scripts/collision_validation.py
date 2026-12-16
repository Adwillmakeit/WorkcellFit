"""Compare the WorkcellFit GJK distance with Python-FCL.

Both engines get the same local vertex cloud and the same 4x4 world pose for
every pair, so the comparison tests our GJK arithmetic and our transform use,
not the order of operations.

Run with the normal project environment to see the install blocker:

    ./.venv/Scripts/python scripts/collision_validation.py

Run in an isolated environment that has ``python-fcl`` installed:

    PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-fcl-venv/Scripts/python" \
        scripts/collision_validation.py --json results/collision_validation.json

The dataset is fixed by ``--seed``. Categories with a closed-form distance
(axis-aligned boxes) print the analytic gap beside both engines. Rotated,
random-hull and robot-link pairs have no analytic reference: there the engines
are compared to each other and every disagreement is printed.

This script never edits the engine and never imports ``fcl`` at module level.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from workcellfit.collision.crosscheck import (  # noqa: E402
    FCL_INSTALL_HINT,
    build_report,
    have_fcl,
    write_json,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, default=20261213, help="dataset seed")
    parser.add_argument(
        "--no-robot",
        action="store_true",
        help="skip the UR10e link and fixture pairs",
    )
    parser.add_argument("--json", type=Path, default=None, help="write every row")
    args = parser.parse_args(argv)

    if not have_fcl():
        print(FCL_INSTALL_HINT)
        print("\nNo comparison was run. The analytic tests still apply:")
        print("    ./.venv/Scripts/python -m pytest tests/test_collision_ground_truth.py")
        return 2

    report = build_report(seed=args.seed, robot_pairs=not args.no_robot)
    for line in report.lines():
        print(line)
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        write_json(report, args.json)
        print(f"\nwrote {args.json}")
    return 0 if not report.comparison.unresolved else 1


if __name__ == "__main__":
    raise SystemExit(main())
