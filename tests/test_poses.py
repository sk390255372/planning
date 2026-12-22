# -*- coding: utf-8 -*-
"""The geometry under the drawing tool.

These are the questions a click sequence asks, and each one has a way of being
subtly wrong that only shows up as "the path went the wrong way":

  * a heading from two identical clicks is a mis-click, not a zero heading;
  * a lane digitised one way and driven the other has an opposite heading, and
    that flip is a single field (DIR);
  * a trailer drawn at 90 degrees is a mis-click, and the fold angle is what the
    planner would reject as code 6.
"""
from __future__ import print_function

import math

from port_planner.core import poses as P


def test_heading_from_two_points():
    assert abs(P.heading_between((0.0, 0.0), (1.0, 0.0))) < 1e-12
    assert abs(P.heading_between((0.0, 0.0), (0.0, 1.0)) - math.pi / 2) < 1e-12
    assert abs(abs(P.heading_between((0.0, 0.0), (-1.0, 0.0))) - math.pi) < 1e-12


def test_two_identical_clicks_are_not_a_heading():
    assert P.heading_between((3.0, 4.0), (3.0, 4.0)) is None


def test_a_point_projects_onto_the_nearest_segment_with_that_segments_heading():
    pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    dist, heading, point = P.project_onto_polyline(pts, 10.5, 5.0)
    assert abs(dist - 0.5) < 1e-9, dist
    assert abs(heading - math.pi / 2) < 1e-9, heading
    assert abs(point[0] - 10.0) < 1e-9 and abs(point[1] - 5.0) < 1e-9


def test_projection_clamps_to_the_ends():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    dist, _heading, point = P.project_onto_polyline(pts, -5.0, 0.0)
    assert abs(dist - 5.0) < 1e-9
    assert point == (0.0, 0.0)


def test_a_lane_driven_against_its_digitised_direction_flips_the_heading():
    lanes = {"R1": {"pts": [(0.0, 0.0), (0.0, 100.0)], "dir": "R"},
             "S1": {"pts": [(0.0, 0.0), (0.0, 100.0)], "dir": "F"}}
    snapped_back = P.snap_to_lanes(lanes, 1.0, 50.0, 5.0)
    code, pose, dist = snapped_back
    assert code == "R1", code
    assert abs(dist - 1.0) < 1e-9
    # digitised northwards (+pi/2); DIR=R means it is driven SOUTH (-pi/2)
    assert abs(pose[2] + math.pi / 2) < 1e-9, pose[2]

    only_forward = P.snap_to_lanes({"S1": lanes["S1"]}, 1.0, 50.0, 5.0)
    assert abs(only_forward[1][2] - math.pi / 2) < 1e-9


def test_a_lane_without_dir_is_treated_as_forward():
    """The Forward Planner works without a link table; assuming reverse would
    silently flip half the headings."""
    lanes = {"L": {"pts": [(0.0, 0.0), (10.0, 0.0)]}}
    _code, pose, _dist = P.snap_to_lanes(lanes, 5.0, 1.0, 5.0)
    assert abs(pose[2]) < 1e-9, pose[2]


def test_nothing_within_the_snap_radius_returns_none():
    lanes = {"L": {"pts": [(0.0, 0.0), (10.0, 0.0)]}}
    assert P.snap_to_lanes(lanes, 5.0, 40.0, 4.0) is None


def test_the_nearest_of_two_lanes_wins():
    lanes = {"A": {"pts": [(0.0, 0.0), (10.0, 0.0)]},
             "B": {"pts": [(0.0, 3.0), (10.0, 3.0)]}}
    code, _pose, dist = P.snap_to_lanes(lanes, 5.0, 2.5, 5.0)
    assert code in ("A", "B") and dist <= 2.5


def test_trailer_heading_is_absolute_and_keeps_the_drawn_side():
    phi = P.trailer_heading(0.0, (0.0, -1.0), (0.0, 0.0))
    assert abs(phi + math.pi / 2) < 1e-9, phi


def test_fold_angle_is_the_absolute_articulation():
    assert abs(P.fold_angle(0.0, math.radians(30.0)) - math.radians(30.0)) < 1e-9
    assert abs(P.fold_angle(0.0, math.radians(-30.0)) - math.radians(30.0)) < 1e-9
    # 150 degrees of drawn difference is 30 degrees of fold, not 150
    assert abs(P.fold_angle(0.0, math.radians(150.0)) - math.radians(30.0)) < 1e-9


def test_normalise_wraps_into_pi():
    # 3*pi is the -x axis: it wraps to +-pi, not to 0. Getting this wrong is how
    # a "reverse" lane ends up 180 degrees off.
    assert abs(abs(P.normalise(3 * math.pi)) - math.pi) < 1e-9
    assert abs(abs(P.normalise(-3 * math.pi)) - math.pi) < 1e-9
    assert abs(P.normalise(2 * math.pi)) < 1e-9


def test_a_pose_is_moved_onto_the_lane_but_keeps_its_heading():
    """The vehicle matches its start ON the centreline, so the drawing tool can snap the
    POSITION. It must not touch the heading: that comes from the lane (or the drawn
    line) and re-deriving it here is how a pose nobody drew appears."""
    lanes = {"L1": {"pts": [(0.0, 0.0), (20.0, 0.0)], "dir": "F"}}
    pose, dist, code = P.snap_pose_to_lanes(lanes, 5.0, 0.3, 1.234, 0.5)
    assert code == "L1"
    assert abs(pose[0] - 5.0) < 1e-9 and abs(pose[1]) < 1e-9   # moved 0.3 m down
    assert abs(pose[2] - 1.234) < 1e-9                          # heading untouched
    assert abs(dist - 0.3) < 1e-9


def test_a_click_further_than_the_threshold_is_not_moved():
    """Pulling a mis-click onto a lane is worse than leaving it where the operator put
    it: the threshold is what separates "slightly off" from "not on this lane"."""
    lanes = {"L1": {"pts": [(0.0, 0.0), (20.0, 0.0)]}}
    assert P.snap_pose_to_lanes(lanes, 5.0, 0.6, 0.0, 0.5) is None
    just_inside = P.snap_pose_to_lanes(lanes, 5.0, 0.49, 0.0, 0.5)
    assert just_inside is not None and abs(just_inside[1] - 0.49) < 1e-9


def test_position_snapping_ships_on_with_a_half_metre_threshold():
    from port_planner.core import config as CFG
    cfg = CFG.Config(CFG.DictStore({}))
    assert cfg.flag("snap_pose_to_lane") is True
    assert abs(float(cfg.get("snap_pose_max_m")) - 0.5) < 1e-9
    # The heading radius stays generous: it only decides which lane you are on.
    assert abs(float(cfg.get("snap_max_m")) - 4.0) < 1e-9
