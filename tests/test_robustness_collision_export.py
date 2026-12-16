"""Exports for a collision-enabled robustness report keep the configuration."""

import numpy as np
import pytest

from workcellfit.collision.scene import PathCheckSettings
from workcellfit.export import robustness_document
from workcellfit.robustness import (
    COLLISION_FAILURE,
    PlacementComparison,
    RobustnessReport,
    RobustnessSettings,
)


def test_robustness_document_reports_collision_state_and_categories():
    settings = RobustnessSettings(trials=4, seed=2)
    path_settings = PathCheckSettings(
        resolution=0.05, max_samples=8, adaptive=True, clearance_threshold=0.01
    )
    report = RobustnessReport(
        settings=settings,
        base_pose=np.eye(4),
        successes=2,
        failure_reasons={"collision": 1, "unreachable": 1},
        runtime_s=0.5,
        collision_enabled=True,
        collision_settings=path_settings,
        collision_samples=12,
        collision_refined_samples=3,
    )
    comparison = PlacementComparison(
        reports=(report,),
        settings=settings,
        feasible_placements=1,
        max_placements=1,
    )
    document = robustness_document(comparison)
    assert document["collision_enabled"] is True
    assert document["collision_sampling"]["resolution_rad"] == pytest.approx(0.05)
    assert document["collision_sampling"]["max_samples"] == 8
    assert document["collision_sampling"]["clearance_threshold_m"] == pytest.approx(0.01)
    assert document["collision_samples"] == 12
    assert document["collision_refined_samples"] == 3
    categories = document["failure_categories"]
    assert categories[COLLISION_FAILURE]["count"] == 1
    assert categories[COLLISION_FAILURE]["percent"] == pytest.approx(25.0)
    assert categories["kinematic_failure"]["count"] == 1
    assert categories["kinematic_failure"]["percent"] == pytest.approx(25.0)
    placement = document["placements"][0]
    assert placement["collision_enabled"] is True
    assert placement["failure_categories"][COLLISION_FAILURE]["count"] == 1
    assert placement["label"].startswith("preliminary robustness with sampled collision")


def test_robustness_document_keeps_kinematic_only_configuration_clear():
    settings = RobustnessSettings(trials=2)
    report = RobustnessReport(
        settings=settings,
        base_pose=np.eye(4),
        successes=2,
        failure_reasons={},
        runtime_s=0.1,
    )
    comparison = PlacementComparison(
        reports=(report,), settings=settings, feasible_placements=1, max_placements=1
    )
    document = robustness_document(comparison)
    assert document["collision_enabled"] is False
    assert document["collision_sampling"] is None
    assert document["collision_samples"] == 0
    assert document["placements"][0]["collision_enabled"] is False
