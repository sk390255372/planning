# -*- coding: utf-8 -*-
"""pathmodes: arc vs crab, and where the machine has to stop."""
import math

from port_planner.core import pathmodes as PM


def _arc(n=40, radius=7.99, step_deg=1.0):
    """Points on a CCW circle, heading = tangent (a flatbed full-eight arc)."""
    out = []
    for i in range(n):
        phi = math.radians(step_deg * i)
        out.append((radius * math.cos(phi), radius * math.sin(phi),
                    phi + math.pi / 2.0))
    return out


def _straight(length=5.0, heading=0.0, n=11):
    ux, uy = math.cos(heading), math.sin(heading)
    return [(ux * length * i / (n - 1), uy * length * i / (n - 1), heading)
            for i in range(n)]


def _crab(length=3.0, heading=0.0, crab_deg=28.0, n=7):
    ux, uy = math.cos(math.radians(crab_deg)), math.sin(math.radians(crab_deg))
    hx, hy = math.cos(heading), math.sin(heading)
    # start where the previous section ended; caller stitches with a shift
    return [(ux * length * i / (n - 1), uy * length * i / (n - 1), heading)
            for i in range(n)]


def _stitch(*parts):
    out = []
    for part in parts:
        if out and part:
            dx = out[-1][0] - part[0][0]
            dy = out[-1][1] - part[0][1]
            part = [(x + dx, y + dy, h) for x, y, h in part]
        out.extend(part)
    return out


def test_a_pure_arc_has_no_crab_and_no_stop():
    """The chord of an arc lies half a heading step off the tangent; the
    midpoint convention removes it, so a full-eight arc is not mistaken for a
    crab section."""
    result = PM.analyse(_arc())
    assert result["crab_n"] == 0, result
    assert result["stops_n"] == 0, result
    assert result["crab_m"] == 0.0, result
    assert result["length_m"] > 0.0


def test_a_crab_run_is_found_and_needs_one_start_stop():
    path = _crab(length=4.0, crab_deg=28.0)
    result = PM.analyse(path)
    assert result["crab_n"] == 1, result
    assert abs(result["crab_m"] - 4.0) < 1e-6, result
    run = result["crab_runs"][0]
    assert abs(run["crab_deg"] - 28.0) < 1e-6, run
    assert abs(run["length_m"] - 4.0) < 1e-6, run
    assert abs(run["start_s"]) < 1e-9, run
    assert abs(run["end_s"] - 4.0) < 1e-6, run
    # The path STARTS in crab: the machine has to steer before it moves.
    assert result["stops_n"] == 1, result
    assert result["stops"][0]["mode_from"] == PM.MODE_START
    assert result["stops"][0]["mode_to"] == PM.MODE_CRAB


def test_a_crab_section_between_straights_has_two_stops():
    path = _stitch(_straight(5.0), _crab(3.0), _straight(5.0))
    result = PM.analyse(path)
    assert result["crab_n"] == 1, result
    assert abs(result["crab_m"] - 3.0) < 1e-6, result
    assert result["stops_n"] == 2, result
    modes = [(s["mode_from"], s["mode_to"]) for s in result["stops"]]
    assert modes == [(PM.MODE_ARC, PM.MODE_CRAB),
                     (PM.MODE_CRAB, PM.MODE_ARC)], modes
    # The stop poses are the two ends of the crab section.
    assert abs(result["stops"][0]["s_m"] - 5.0) < 1e-6, result["stops"]
    assert abs(result["stops"][1]["s_m"] - 8.0) < 1e-6, result["stops"]


def test_a_crab_run_that_ends_at_the_goal_has_no_extra_stop():
    path = _stitch(_straight(4.0), _crab(3.0))
    result = PM.analyse(path)
    assert result["crab_n"] == 1
    # One stop at the arc->crab boundary; the goal itself is already a stop.
    assert result["stops_n"] == 1, result
    assert result["stops"][0]["mode_to"] == PM.MODE_CRAB


def test_two_crab_runs_are_two_runs_and_four_stops():
    path = _stitch(_straight(3.0), _crab(2.0), _straight(3.0), _crab(2.0),
                   _straight(3.0))
    result = PM.analyse(path)
    assert result["crab_n"] == 2, result
    assert abs(result["crab_m"] - 4.0) < 1e-6, result
    assert result["stops_n"] == 4, result


def test_a_short_path_is_empty_not_an_exception():
    assert PM.analyse([])["crab_n"] == 0
    assert PM.analyse([(0.0, 0.0, 0.0)])["stops_n"] == 0


def test_an_arc_with_a_half_lock_is_still_arc():
    """At 14 deg lock the chord angle is ~0.9 deg, far below the threshold."""
    result = PM.analyse(_arc(step_deg=0.9))
    assert result["crab_n"] == 0, result
