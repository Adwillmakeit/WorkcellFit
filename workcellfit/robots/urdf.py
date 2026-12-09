"""URDF loading for the kinematic chain.

Only what the planner needs is read: the serial chain of joints, their zero
poses, axes and limits, plus an optional tool offset. Meshes and collision
geometry are ignored here; a future collision stage reads the URDF itself.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np

from workcellfit.robots.model import Joint, RobotModel
from workcellfit.transform import transform


class UrdfError(ValueError):
    """Raised when a URDF cannot be turned into a serial kinematic chain."""


def _xyz_rpy(element: ET.Element | None, tag: str = "origin"):
    if element is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    origin = element.find(tag)
    if origin is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    xyz = _vector(origin.get("xyz"), (0.0, 0.0, 0.0))
    rpy = _vector(origin.get("rpy"), (0.0, 0.0, 0.0))
    return xyz, rpy


def _vector(text: str | None, default) -> np.ndarray:
    if text is None or not text.strip():
        return np.asarray(default, dtype=float)
    values = np.array([float(part) for part in text.split()], dtype=float)
    if values.size != 3:
        raise UrdfError(f"expected three numbers, got {text!r}")
    return values


def _joint_from_element(element: ET.Element) -> tuple[Joint, str, str]:
    name = element.get("name")
    kind = element.get("type")
    if not name or not kind:
        raise UrdfError("joint is missing a name or type")
    xyz, rpy = _xyz_rpy(element)
    axis_element = element.find("axis")
    axis = _vector(
        None if axis_element is None else axis_element.get("xyz"), (1.0, 0.0, 0.0)
    )
    lower = upper = None
    if kind in ("revolute", "prismatic"):
        limit = element.find("limit")
        if limit is None or limit.get("lower") is None or limit.get("upper") is None:
            raise UrdfError(f"joint {name!r} has no lower/upper limit")
        lower = float(limit.get("lower"))
        upper = float(limit.get("upper"))
    parent = element.find("parent")
    child = element.find("child")
    if parent is None or child is None:
        raise UrdfError(f"joint {name!r} is missing a parent or child link")
    joint = Joint(
        name=name,
        kind=kind,
        origin=transform(xyz, rpy),
        axis=axis,
        lower=lower,
        upper=upper,
    )
    return joint, parent.get("link"), child.get("link")


def parse_urdf(
    xml: str | bytes,
    *,
    name: str | None = None,
    base_link: str | None = None,
    tip_link: str | None = None,
    tcp_xyz=(0.0, 0.0, 0.0),
    tcp_rpy=(0.0, 0.0, 0.0),
) -> RobotModel:
    """Parse URDF text into a serial :class:`RobotModel`.

    ``base_link`` and ``tip_link`` default to the chain's root and leaf. A
    branched URDF (a gripper with two fingers, for example) must name the
    desired tip, since only one serial path is modelled.
    """
    root = ET.fromstring(xml)
    child_to_joint: dict[str, tuple[Joint, str]] = {}
    links: set[str] = {link.get("name") for link in root.findall("link")} - {None}

    for element in root.findall("joint"):
        joint, parent_link, child_link = _joint_from_element(element)
        if child_link in child_to_joint:
            raise UrdfError(f"link {child_link!r} has more than one parent joint")
        child_to_joint[child_link] = (joint, parent_link)
        links.update((parent_link, child_link))

    if not child_to_joint:
        raise UrdfError("URDF has no joints")

    roots = sorted(links - set(child_to_joint))
    if len(roots) != 1:
        raise UrdfError(f"expected exactly one root link, found {roots}")
    current = base_link or roots[0]
    if current not in links:
        raise UrdfError(f"base link {current!r} is not in the URDF")

    edges: dict[str, list[tuple[str, Joint]]] = {}
    for child_link, (joint, parent_link) in child_to_joint.items():
        edges.setdefault(parent_link, []).append((child_link, joint))

    chain, tip = _chain_to_tip(edges, current, tip_link)

    return RobotModel(
        name=name or root.get("name") or "robot",
        joints=tuple(chain),
        base_link=current,
        tip_link=tip,
        tcp=transform(tcp_xyz, tcp_rpy),
    )


def _chain_to_tip(
    edges: dict[str, list[tuple[str, Joint]]], base_link: str, tip_link: str | None
) -> tuple[list[Joint], str]:
    """Joints along the path from ``base_link`` to ``tip_link``.

    A real robot URDF branches (the UR wrist carries ``ft_frame``, ``flange``
    and friends), so naming a tip means searching for it rather than taking the
    first child that happens to be listed.
    """
    if tip_link is None:
        chain: list[Joint] = []
        node = base_link
        while node in edges:
            branches = edges[node]
            if len(branches) > 1:
                raise UrdfError(
                    f"link {node!r} branches into {sorted(link for link, _ in branches)}; "
                    "pass tip_link to choose a serial path"
                )
            child, joint = branches[0]
            chain.append(joint)
            node = child
        return chain, node

    if tip_link == base_link:
        return [], base_link
    parents: dict[str, tuple[str, Joint] | None] = {base_link: None}
    queue = deque([base_link])
    while queue:
        node = queue.popleft()
        for child, joint in edges.get(node, []):
            if child not in parents:
                parents[child] = (node, joint)
                queue.append(child)
    if tip_link not in parents:
        raise UrdfError(f"tip link {tip_link!r} is not reachable from {base_link!r}")
    chain = []
    node = tip_link
    while parents[node] is not None:
        parent, joint = parents[node]
        chain.append(joint)
        node = parent
    chain.reverse()
    return chain, tip_link


def load_urdf(path: str | Path, **kwargs) -> RobotModel:
    """Read a ``.urdf`` file and parse it."""
    path = Path(path)
    return parse_urdf(path.read_text(encoding="utf-8"), **kwargs)
