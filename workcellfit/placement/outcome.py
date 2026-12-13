"""Outcome labels shared by the grid display and the export.

The web grid paints one colour per cell and the JSON/CSV export writes one row
per candidate. Both must mean the same thing, so both use
:func:`placement_status` and :func:`cell_status` from here.

Four states are enough:

- ``feasible``: the result passes every check that was run.
- ``collision_failure``: the result is blocked by a collision (at a waypoint,
  or between two waypoints on a path).
- ``kinematic_failure``: the result is blocked by reach, joint limits or a
  joint jump.
- ``unevaluated``: no result yet. Only the live grid has this state; an export
  is written after the search finishes.
"""

from __future__ import annotations

from typing import Iterable

FEASIBLE = "feasible"
KINEMATIC_FAILURE = "kinematic_failure"
COLLISION_FAILURE = "collision_failure"
UNEVALUATED = "unevaluated"

STATUSES = (FEASIBLE, KINEMATIC_FAILURE, COLLISION_FAILURE, UNEVALUATED)
COLLISION_REASON = "collision"


def placement_status(result) -> str:
    """Label one result as feasible, a collision failure or a kinematic failure.

    A result can carry both kinds of failure when the scan did not stop at the
    first one. The collision label wins only when collision is a stated reason,
    or when collision is the only reason the result fails. Otherwise the
    kinematic label wins, so a discontinuity is not reported as a collision
    just because some other waypoint also collided.
    """
    if bool(getattr(result, "feasible", False)):
        return FEASIBLE
    failures = tuple(getattr(result, "failures", ()) or ())
    collisions = tuple(getattr(result, "collisions", ()) or ())
    reasons = {failure.reason for failure in failures}
    if COLLISION_REASON in reasons:
        return COLLISION_FAILURE
    if not failures and collisions:
        return COLLISION_FAILURE
    return KINEMATIC_FAILURE


def cell_status(statuses: Iterable[str]) -> str:
    """Label one grid cell from the labels of its candidates.

    A cell holds one candidate per yaw. One feasible candidate makes the cell
    feasible. Otherwise one collision failure makes the cell red, so a
    collision is never hidden behind a kinematic failure at another yaw.
    """
    seen = list(statuses)
    if not seen:
        return UNEVALUATED
    if FEASIBLE in seen:
        return FEASIBLE
    if COLLISION_FAILURE in seen:
        return COLLISION_FAILURE
    if KINEMATIC_FAILURE in seen:
        return KINEMATIC_FAILURE
    return UNEVALUATED
