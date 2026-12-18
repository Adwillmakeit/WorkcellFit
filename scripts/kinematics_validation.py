"""Compare WorkcellFit FK, Jacobian and IK with Robotics Toolbox for Python.

Run in the separate environment that has the optional ``oracle`` extra::

    PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-rtb-venv/Scripts/python" \
        scripts/kinematics_validation.py --json results/kinematics_validation.json

Without Robotic Toolbox the script prints the install hint and exits with 2.
The report is reproducible from ``--seed``. ``--json`` writes every statistic,
the per-target IK outcomes and the check booleans.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from workcellfit.kinematics.crosscheck import (  # noqa: E402
    DEFAULT_SEED,
    ORACLE_INSTALL_HINT,
    build_report,
    have_oracle,
)


def _format_stat(label: str, stats: dict, unit: str) -> str:
    if stats["count"] == 0:
        return f"  {label}: no samples"
    return (
        f"  {label}: n={stats['count']} mean={stats['mean']:.3e} "
        f"median={stats['median']:.3e} p95={stats['p95']:.3e} "
        f"p99={stats['p99']:.3e} max={stats['max']:.3e} {unit}"
    )


def print_report(report: dict) -> None:
    ref = report["reference"]
    print(f"Reference: {ref['library']} {ref['version']} "
          f"(spatialmath {ref['spatialmath']}, xacrodoc {ref['xacrodoc']})")
    model = report["model"]
    print(f"Model: {model['name']} {model['base_link']} -> {model['tip_link']}, "
          f"{model['dof']} joints: {', '.join(model['joints'])}")
    print(f"Seed: {report['settings']['seed']}")

    print("\nFK validation")
    fk = report["fk"]
    _format_stat("position error", fk["overall"]["position_m"], "m")
    _format_stat("orientation error", fk["overall"]["orientation_rad"], "rad")
    print(f"  configurations tested: {fk['count']}")
    for category, values in fk["by_category"].items():
        position = values["position_m"]
        orientation = values["orientation_rad"]
        print(
            f"  {category}: n={position['count']} "
            f"max position={position['max']:.3e} m "
            f"max orientation={orientation['max']:.3e} rad"
        )

    print("\nJacobian validation")
    jacobian = report["jacobian"]
    overall = jacobian["overall"]
    print(f"  configurations tested: {overall['count']}")
    print(f"  max linear error: {overall['linear_max_error']:.3e}")
    print(f"  max angular error: {overall['angular_max_error']:.3e}")
    print(f"  max error: {overall['max_error']:.3e}")
    for category, values in jacobian["by_category"].items():
        print(
            f"  {category}: n={values['count']} "
            f"linear={values['linear_max_error']:.3e} "
            f"angular={values['angular_max_error']:.3e}"
        )
    for row in jacobian.get("step_study", []):
        print(
            f"  step={row['step_rad']:.0e}: linear={row['linear_max_error']:.3e} "
            f"angular={row['angular_max_error']:.3e}"
        )

    print("\nIK validation")
    ik = report["ik"]
    print(f"  targets: {ik['targets_total']} "
          f"({ik['reachable_targets']} reachable, "
          f"{ik['unreachable_targets']} unreachable)")
    print(f"  outcomes: {ik['outcomes']}")
    rate = ik["success_rate_reachable"]
    print(f"  reachable success: {ik['success']}/{ik['reachable_targets']} "
          f"({0.0 if rate is None else 100.0 * rate:.1f}%)")
    print(f"  runtime: {ik['runtime_s']:.2f} s")
    _format_stat("solution position error", ik["position_error_m"], "m")
    _format_stat("solution orientation error", ik["orientation_error_rad"], "rad")
    _format_stat("oracle FK position check", ik["oracle_position_error_m"], "m")
    _format_stat("oracle FK orientation check", ik["oracle_orientation_error_rad"], "rad")
    print(f"  joint-limit violations (5% margin / raw): "
          f"{ik['joint_limit_violations_margin']} / "
          f"{ik['joint_limit_violations_raw']}")
    for category, values in ik["by_category"].items():
        print(
            f"  {category}: {values['success']}/{values['tested']} success, "
            f"{values['failed_search']} failed search, "
            f"{values['proven_unreachable']} proven unreachable"
        )
    for retry in ik["retry_without_margin"]:
        print(
            f"  retry without margin: target {retry['index']} "
            f"({retry['category']}) success={retry['success_without_margin']} "
            f"position_error={retry['position_error_m']:.3e}"
        )
    for item in ik["failure_investigation"]:
        print(
            f"  investigate target {item['index']} ({item['category']}): "
            f"20 restarts={item['more_restarts']['success']}, "
            f"500 iterations={item['more_iterations']['success']}, "
            f"from q_true={item['from_true_seed']['success']}"
        )
    seed_study = ik["seed_study"]
    print(f"  single-start seed study on {seed_study['targets']} targets:")
    for mode, values in seed_study["results"].items():
        print(f"    {mode}: {values['success']}/{seed_study['targets']}")

    print("\nChecks")
    for name, value in report["checks"].items():
        print(f"  {name}: {'PASS' if value else 'FAIL'}")
    print(f"Status: {report['status'].upper()}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED, help="dataset seed")
    parser.add_argument("--json", type=Path, default=None, help="write the full report")
    args = parser.parse_args(argv)

    if not have_oracle():
        print(ORACLE_INSTALL_HINT)
        print("\nNo independent comparison was run. The engine does not need the oracle.")
        return 2

    report = build_report(seed=args.seed)
    print_report(report)
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"\nwrote {args.json}")
    return 0 if report["status"] == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
