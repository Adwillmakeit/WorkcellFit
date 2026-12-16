"""Cross-check GJK against Python-FCL when the optional package is present.

These tests skip when ``python-fcl`` is not installed. That is deliberate:
FCL is a validation-only extra and never a runtime dependency. Run them in
the isolated environment described in ``BENCHMARKS.md``.
"""

from __future__ import annotations

import numpy as np
import pytest

fcl = pytest.importorskip("fcl", reason="python-fcl is an optional validation extra")

from workcellfit.collision import make_box  # noqa: E402
from workcellfit.collision.crosscheck import (  # noqa: E402
    DISTANCE_TOLERANCE,
    Pair,
    build_dataset,
    compare,
    fcl_query,
    gjk_query,
)
from workcellfit.transform import transform  # noqa: E402

SEED = 4242


def _pairs(categories: tuple[str, ...]) -> list[Pair]:
    return [
        pair
        for pair in build_dataset(seed=SEED, robot_pairs=False)
        if pair.category in categories
    ]


def test_same_transform_is_seen_by_both_engines():
    """One pair, one pose: both engines must measure the same gap."""
    pair = Pair(
        name="single",
        category="manual",
        a_vertices=make_box((0.2, 0.3, 0.4)).vertices,
        a_pose=transform((0.0, 0.0, 0.0), (0.0, 0.0, 0.3)),
        b_vertices=make_box((0.5, 0.1, 0.2)).vertices,
        b_pose=transform((0.8, 0.1, 0.0), (0.2, 0.0, -0.4)),
    )
    gjk_distance, _ = gjk_query(pair)
    fcl_distance, _, _ = fcl_query(pair)
    assert gjk_distance == pytest.approx(fcl_distance, abs=DISTANCE_TOLERANCE)


def test_box_categories_have_no_false_negative():
    comparison = compare(_pairs(("separated", "near-contact", "touching", "overlapping")))
    assert comparison.count > 0
    assert comparison.false_negatives == []
    assert comparison.max_error <= DISTANCE_TOLERANCE


def test_label_agreement_outside_exact_contact():
    comparison = compare(_pairs(("separated", "near-contact", "overlapping", "translated")))
    assert comparison.agreement == comparison.count
    assert comparison.false_positives == []
    assert comparison.unresolved == []


def test_exact_contact_is_the_only_label_difference():
    comparison = compare(_pairs(("touching",)))
    assert comparison.count > 0
    for item in comparison.observations:
        assert item.gjk_distance == pytest.approx(0.0, abs=1e-9)
        assert item.fcl_distance == pytest.approx(0.0, abs=1e-9)
        assert item.contact
    # The engine calls touching a collision; FCL's collide() needs overlap.
    assert all(item.gjk_collision for item in comparison.observations)
    assert len(comparison.contact_mismatches) == len(comparison.false_positives)


def test_rotated_pairs_agree():
    comparison = compare(_pairs(("rotated",)))
    assert comparison.count > 0
    assert comparison.false_negatives == []
    assert comparison.max_error <= DISTANCE_TOLERANCE
    assert comparison.unresolved == []


def test_robot_link_pairs_agree():
    pairs = [
        pair for pair in build_dataset(seed=SEED) if pair.category == "robot-link"
    ]
    assert pairs
    comparison = compare(pairs)
    assert comparison.false_negatives == []
    assert comparison.max_error <= DISTANCE_TOLERANCE
    assert comparison.unresolved == []


def test_comparison_is_repeatable():
    pairs = _pairs(("separated",))
    first = compare(pairs)
    second = compare(pairs)
    assert [item.gjk_distance for item in first.observations] == [
        item.gjk_distance for item in second.observations
    ]
    assert np.isclose(first.mean_error, second.mean_error)
