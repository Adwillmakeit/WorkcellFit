"""Collision geometry for a robot, loaded from its URDF.

The kinematic model in :mod:`workcellfit.robots.model` does not carry
meshes. This module reads the expanded URDF separately and attaches one
convex shape (the convex hull of an STL mesh) to each link frame that the
forward-kinematics module already produces. No new dependency is needed:
STL files are parsed here and SciPy is already available.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from workcellfit.collision.geometry import Shape, make_shape_from_mesh, transform_vertices
from workcellfit.kinematics.fk import KinematicState
from workcellfit.robots.model import RobotModel
from workcellfit.robots.xacro import expand
from workcellfit.transform import transform

PACKAGE_PREFIX = "package://ur_description/"


@dataclass(frozen=True, eq=False)
class LinkCollision:
    """Collision geometry attached to one link frame."""

    link_name: str
    frame_index: int
    shape: Shape


@dataclass(eq=False)
class RobotCollisionModel:
    """Convex collision shapes for every link of one robot."""

    robot_name: str
    links: tuple[LinkCollision, ...]

    def world_shapes(self, state: KinematicState) -> list[tuple[str, np.ndarray, int]]:
        """Return ``(link_name, vertices, frame_index)`` for every link, in world frame."""
        frames = state.link_frames
        result: list[tuple[str, np.ndarray, int]] = []
        for link in self.links:
            if link.frame_index >= len(frames):
                continue
            vertices = transform_vertices(link.shape.vertices, frames[link.frame_index])
            result.append((link.link_name, vertices, link.frame_index))
        return result


def _chain_link_names(xml: str, base_link: str, tip_link: str) -> list[str]:
    """Link names along the serial chain, base first."""
    root = ET.fromstring(xml)
    child_to_parent: dict[str, str] = {}
    for element in root.findall("joint"):
        parent = element.find("parent")
        child = element.find("child")
        if parent is None or child is None:
            continue
        child_to_parent[child.get("link")] = parent.get("link")
    children: dict[str, list[str]] = {}
    for child, parent in child_to_parent.items():
        children.setdefault(parent, []).append(child)
    chain: list[str] = []
    node = base_link
    seen: set[str] = set()
    while node is not None and node not in seen:
        seen.add(node)
        chain.append(node)
        next_nodes = children.get(node, [])
        if not next_nodes:
            break
        node = next_nodes[0]
    return chain


def _origin_matrix(element) -> np.ndarray:
    origin = element.find("origin") if element is not None else None
    xyz = (0.0, 0.0, 0.0)
    rpy = (0.0, 0.0, 0.0)
    if origin is not None:
        if origin.get("xyz"):
            xyz = tuple(float(part) for part in origin.get("xyz").split())
        if origin.get("rpy"):
            rpy = tuple(float(part) for part in origin.get("rpy").split())
    return transform(xyz, rpy)


def load_collision_model(model: RobotModel, root: str | Path) -> RobotCollisionModel:
    """Build the collision model for ``model`` from the description under ``root``."""
    root = Path(root)
    xml = expand(
        root / "urdf" / "ur.urdf.xacro",
        mappings={"ur_description": root.resolve()},
        args={"name": model.name, "ur_type": model.name},
    )
    chain = _chain_link_names(xml, model.base_link, model.tip_link)
    index_of = {name: index for index, name in enumerate(chain)}

    urdf_root = ET.fromstring(xml)

    links: list[LinkCollision] = []
    for link in urdf_root.findall("link"):
        link_name = link.get("name")
        if link_name not in index_of:
            continue
        for collision in link.findall("collision"):
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            mesh = geometry.find("mesh")
            if mesh is None:
                continue
            filename = mesh.get("filename", "")
            if filename.startswith(PACKAGE_PREFIX):
                relative = filename[len(PACKAGE_PREFIX):]
            else:
                relative = filename
            mesh_path = root / relative
            if not mesh_path.is_file():
                continue
            origin = _origin_matrix(collision)

            shape = make_shape_from_mesh(
                name=f"{link_name}_collision",
                path=mesh_path,
                origin=origin,
            )
            links.append(
                LinkCollision(
                    link_name=link_name,
                    frame_index=index_of[link_name],
                    shape=shape,
                )
            )
    return RobotCollisionModel(robot_name=model.name, links=tuple(links))