"""Collision checking for WorkcellFit.

Submodules:
- ``geometry``: shapes, STL loading, boxes.
- ``gjk``: distance between convex bodies.
- ``robot``: robot collision model from a URDF.
- ``scene``: scene-level checks and intended tool contact.
"""

from workcellfit.collision.geometry import Shape, make_box, load_stl
from workcellfit.collision.robot import RobotCollisionModel, load_collision_model
from workcellfit.collision.scene import (
    CollisionChecker,
    Obstacle,
    PathCheckReport,
    PathCheckSettings,
    PathCollision,
)

__all__ = [
    "Shape",
    "make_box",
    "load_stl",
    "RobotCollisionModel",
    "load_collision_model",
    "CollisionChecker",
    "Obstacle",
    "PathCheckReport",
    "PathCheckSettings",
    "PathCollision",
]