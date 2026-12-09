"""Base placement: per-waypoint feasibility and the exhaustive grid search."""

from workcellfit.placement.feasibility import (
    DISCONTINUOUS,
    JOINT_LIMIT,
    UNREACHABLE,
    PlacementCriteria,
    PlacementResult,
    WaypointFailure,
    evaluate_placement,
    evaluate_targets,
    joint_margin,
    max_reach,
)
from workcellfit.placement.grid import BaseGrid, iter_placements, search_placements

__all__ = [
    "BaseGrid",
    "DISCONTINUOUS",
    "JOINT_LIMIT",
    "UNREACHABLE",
    "PlacementCriteria",
    "PlacementResult",
    "WaypointFailure",
    "evaluate_placement",
    "evaluate_targets",
    "iter_placements",
    "joint_margin",
    "max_reach",
    "search_placements",
]
