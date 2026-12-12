"""Named robot models, loaded from the pinned description under ``data/``.

The web page and the command line both need the same UR10e chain. This module
is the engine-side loader; the web module keeps its own private copy because
that layer is frozen (PROJECT.md 16.5).
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

from workcellfit.robots.model import RobotModel
from workcellfit.robots.urdf import parse_urdf
from workcellfit.robots.xacro import expand

DATA_DIR = Path(__file__).resolve().parents[2] / "data" / "robots"
AVAILABLE = ("ur10e",)


@lru_cache(maxsize=None)
def _load(root: Path, name: str) -> RobotModel:
    xml = expand(
        root / "urdf" / "ur.urdf.xacro",
        mappings={"ur_description": root.resolve()},
        args={"name": name, "ur_type": name},
    )
    return parse_urdf(xml, base_link="base_link", tip_link="tool0", name=name)


def load_robot(name: str = "ur10e", directory: str | Path | None = None) -> RobotModel:
    """Return the kinematic chain for ``name``.

    ``directory`` overrides the default ``data/robots/<name>`` location. The
    chain is cached, so repeated calls in one process are cheap.
    """
    if name not in AVAILABLE:
        raise ValueError(f"unknown robot {name!r}; available: {', '.join(AVAILABLE)}")
    root = Path(directory) if directory is not None else DATA_DIR / name
    if not root.is_dir():
        raise FileNotFoundError(
            f"robot description not found: {root}. Run from the repository "
            "root, or pass --robot-dir with the description directory."
        )
    return _load(root, name)
