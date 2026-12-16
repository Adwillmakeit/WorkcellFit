"""Base placement: per-waypoint feasibility and the exhaustive grid search."""

from workcellfit.placement.feasibility import (
    DISCONTINUOUS,
    JOINT_LIMIT,
    ORIENTATION,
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
from workcellfit.placement.outcome import (
    COLLISION_FAILURE,
    FEASIBLE,
    KINEMATIC_FAILURE,
    ORIENTATION_FAILURE,
    UNEVALUATED,
    ORIENTATION_REASON,
    cell_status,
    placement_status,
)

__all__ = [
    "BaseGrid",
    "COLLISION_FAILURE",
    "FEASIBLE",
    "KINEMATIC_FAILURE",
    "ORIENTATION_FAILURE",
    "UNEVALUATED",
    "ORIENTATION_REASON",
    "cell_status",
    "placement_status",
    "DISCONTINUOUS",
    "JOINT_LIMIT",
    "ORIENTATION",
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
