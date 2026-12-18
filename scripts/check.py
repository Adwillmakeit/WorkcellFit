"""One local check: compile, lint when available, test, parse scenarios.

Run from the project root:

    python scripts/check.py

Windows with the repository environment:

    ./.venv/Scripts/python scripts/check.py

The script uses the standard library and the project. It returns 0 only when
every step passes. `ruff` is optional: the lint step is skipped when the tool
is not installed.
"""

from __future__ import annotations

import compileall
import importlib.util
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _step(name: str, function) -> int:
    print(f"== {name}")
    code = function()
    print("   ok" if code == 0 else "   FAILED")
    return code


def _compile() -> int:
    ok = True
    for folder in ("workcellfit", "tests", "scripts"):
        ok = compileall.compile_dir(ROOT / folder, quiet=1) and ok
    return 0 if ok else 1


def _lint() -> int:
    if importlib.util.find_spec("ruff") is None:
        print("   ruff is not installed; skipped")
        return 0
    return subprocess.call([sys.executable, "-m", "ruff", "check", str(ROOT)])


def _tests() -> int:
    return subprocess.call([sys.executable, "-m", "pytest", str(ROOT / "tests")])


def _collision_validation() -> int:
    from workcellfit.collision.crosscheck import have_fcl

    if not have_fcl():
        print("   python-fcl is not installed; skipped (optional validation extra)")
        return 0
    return subprocess.call(
        [sys.executable, str(ROOT / "scripts" / "collision_validation.py")]
    )


def _kinematics_validation() -> int:
    from workcellfit.kinematics.crosscheck import have_oracle

    if not have_oracle():
        print("   roboticstoolbox-python is not installed; skipped (optional oracle extra)")
        return 0
    return subprocess.call(
        [sys.executable, str(ROOT / "scripts" / "kinematics_validation.py")]
    )


def _scenarios() -> int:
    from workcellfit.scenario import load_scenario

    paths = sorted((ROOT / "scenarios").glob("*.yaml"))
    if not paths:
        print("   no scenario files found")
        return 1
    for path in paths:
        load_scenario(path)
        print(f"   parsed {path.name}")
    return 0


def main() -> int:
    codes = [
        _step("compile", _compile),
        _step("lint", _lint),
        _step("tests", _tests),
        _step("kinematics validation", _kinematics_validation),
        _step("collision validation", _collision_validation),
        _step("scenarios", _scenarios),
    ]
    return 1 if any(codes) else 0


if __name__ == "__main__":
    raise SystemExit(main())
