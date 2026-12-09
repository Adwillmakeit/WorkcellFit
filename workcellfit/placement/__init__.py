"""Base placement: per-waypoint feasibility and the exhaustive grid search."""

from workcellfit.placement.feasibility import (
    PlacementCriteria,
    PlacementResult,
    WaypointFailure,
    evaluate_placement,
    evaluate_targets,
    max_reach,
)
from workcellfit.placement.grid import BaseGrid, iter_placements, search_placements

__all__ = [
    "BaseGrid",
    "PlacementCriteria",
    "PlacementResult",
    "WaypointFailure",
    "evaluate_placement",
    "evaluate_targets",
    "iter_placements",
    "max_reach",
    "search_placements",
]
