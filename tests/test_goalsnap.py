# -*- coding: utf-8 -*-
"""终点摆正 (goal heading snap): the two gates, and the sense rule.

The numbers are the ArcMap build's: 20 m to the nearest fence edge, 5 degrees of
rotation. Everything here is a case that build had to get right, expressed as an
assertion so the QGIS port cannot drift.
"""
from __future__ import print_function

import math

from port_planner.core import goalsnap as G


def _edge(y=0.0, x0=0.0, x1=10.0):
    return [[(x0, y), (x1, y)]]


def test_a_small_shift_is_snapped_onto_the_edge():
    phi, dist, snapped, shift = G.snap_goal_heading(5.0, 1.0, math.radians(1.0),
                                                    _edge())
    assert snapped, (phi, dist, shift)
    assert abs(phi) < 1e-9, phi
    assert abs(dist - 1.0) < 1e-9, dist
    assert abs(shift + math.radians(1.0)) < 1e-6, shift


def test_a_large_shift_is_refused_but_the_amount_is_reported():
    phi = math.radians(11.5)
    new_phi, dist, snapped, shift = G.snap_goal_heading(5.0, 1.0, phi, _edge())
    assert not snapped
    assert new_phi == phi
    assert abs(shift - (-phi)) < 1e-6, shift
    assert abs(math.degrees(shift)) > 11.0


def test_the_5_degree_boundary_is_inclusive():
    just_inside = math.radians(4.9)
    just_outside = math.radians(5.1)
    assert G.snap_goal_heading(5.0, 1.0, just_inside, _edge())[2] is True
    assert G.snap_goal_heading(5.0, 1.0, just_outside, _edge())[2] is False


def test_a_far_edge_is_refused_even_when_the_angle_is_perfect():
    _phi, dist, snapped, _shift = G.snap_goal_heading(5.0, 25.0, 0.0, _edge())
    assert snapped is False
    assert abs(dist - 25.0) < 1e-9, dist


def test_the_20_metre_boundary():
    assert G.snap_goal_heading(5.0, 19.9, 0.0, _edge())[2] is True
    assert G.snap_goal_heading(5.0, 20.1, 0.0, _edge())[2] is False


def test_the_drawn_sense_is_kept_not_reversed():
    """A parked rig faces the way it was drawn. Rotating onto the edge's axis must
    never flip it 180 degrees -- that would ask a forward-only planner for a
    U-turn at the goal."""
    phi = math.pi + math.radians(2.0)          # facing -x, 2 degrees off
    new_phi, _dist, snapped, _shift = G.snap_goal_heading(5.0, 1.0, phi, _edge())
    assert snapped
    assert abs(abs(new_phi) - math.pi) < 1e-9, new_phi
    assert math.cos(new_phi) < 0.0, "the goal must still face -x"


def test_no_rings_means_no_snap_and_no_distance():
    phi = 0.3
    new_phi, dist, snapped, shift = G.snap_goal_heading(1.0, 1.0, phi, [])
    assert (new_phi, dist, snapped, shift) == (phi, None, False, None)


def test_degenerate_rings_are_ignored():
    rings = [[(0.0, 0.0)], [(1.0, 1.0), (1.0, 1.0)]]
    assert G.nearest_edge_heading(5.0, 1.0, rings) == (None, None)


def test_the_nearest_edge_wins_over_a_further_one():
    """Two edges at right angles: the one the goal actually sits against is the
    one that says anything about the parking direction."""
    rings = [[(0.0, 0.0), (10.0, 0.0)], [(0.0, 0.0), (0.0, 10.0)]]
    phi, dist = G.nearest_edge_heading(0.5, 5.0, rings)
    assert abs(dist - 0.5) < 1e-9, dist
    assert abs(abs(phi) - math.pi / 2) < 1e-9, phi


def test_an_open_ring_closes_back_to_its_first_vertex():
    """Rings arrive WITHOUT the repeated closing vertex, so the last edge must be
    implied -- forgetting it leaves a gap exactly where a corner often is."""
    ring = [[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]]
    phi, dist = G.nearest_edge_heading(9.0, -0.5, ring)
    assert abs(dist - 0.5) < 1e-9, dist
    assert abs(phi) < 1e-9 or abs(abs(phi) - math.pi) < 1e-9, phi


def test_describe_explains_a_refusal():
    text = G.describe(5.0, 25.0, 0.0, _edge())
    assert u"摆正" in text and u"20 m" in text, text
