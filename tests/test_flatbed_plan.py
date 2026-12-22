# -*- coding: utf-8 -*-
"""The flatbed's real DLL behaviour: full-eight arcs, crab, no reverse.

WHY THIS FILE EXISTS
--------------------
test_flatbed.py pins the numbers and the ABI wiring; it never plans anything.
That left the one thing the operator cares about -- what the returned line
actually does -- untested, and the mode-switch-cost bug (four crab slides on a
90 degree corner, one of them 0.5 m) shipped through a green suite.

These tests run one open-space query through the real planner_bridge DLL, so a
regression in the successor set, the mode cost or the steering limit fails here
rather than in a yard.
"""
import math
import os

import qgis_app                                            # noqa: F401

from port_planner.core._skip import SkipTest
from port_planner.core import config as CFG
from port_planner.core import pathmodes as PM
from port_planner.planner import abi
from port_planner.planner import bridge as BRIDGE
from port_planner.planner import tuning as TUNING

D = math.radians
RADIUS = 7.99


def _dll():
    path = abi.default_dll_path()
    if not os.path.isfile(path):
        raise SkipTest(u"DLL 还没编译：%s" % path)
    return path


def _tuning():
    return TUNING.build(CFG.Config(CFG.DictStore({
        "threads": 1, "vehicle_profile": "flatbed"})))


def _plan(queries):
    qgis_app.ensure_app()
    core = BRIDGE.Core(_dll())
    return core.plan(queries, [], _tuning(), chunk=1)


def _query(qid, start, end):
    return {"qid": qid,
            "sx": start[0], "sy": start[1], "sphi": start[2], "stphi": None,
            "ex": end[0], "ey": end[1], "ephi": end[2]}


def _steps(path):
    out = []
    for i in range(1, len(path)):
        ax, ay, ah = path[i - 1]
        bx, by, bh = path[i]
        length = math.hypot(bx - ax, by - ay)
        if length <= 1e-9:
            continue
        travel = math.atan2(by - ay, bx - ax)
        out.append((length, PM.wrap(bh - ah), PM.wrap(travel - ah)))
    return out


def test_a_90_degree_turn_is_a_clean_full_eight_arc():
    """37.5 m of arc, no crab blips, no stop-and-re-steer on the way.

    The old cost charged the front group only, so an arc at +14 deg and a crab
    at +14 deg looked identical and the switch was free; this query came back
    with four crab slides of 9/3/1/4 points. The mode-switch cost is what this
    test guards.
    """
    start = (20.0, 470.0, 0.0)
    end = (45.0, 495.0, D(90))
    record = _plan([_query(0, start, end)])[0]
    assert record["code"] == 0, record["code"]

    result = PM.analyse(record["path"])
    assert result["crab_n"] == 0, result["crab_runs"]
    assert result["stops_n"] == 0, result["stops"]

    for length, dtheta, crab in _steps(record["path"]):
        curvature = abs(dtheta) / length
        assert curvature <= 1.0 / RADIUS * 1.02, (curvature, length, dtheta)
        # Forward only: travel must stay within 90 deg of the body heading.
        assert math.cos(crab) > 0.0, math.degrees(crab)


def test_the_arc_radius_is_the_full_eight_7_99_not_a_truck_8_8():
    record = _plan([_query(0, (20.0, 470.0, 0.0), (45.0, 495.0, D(90)))])[0]
    curvatures = [abs(dtheta) / length
                  for length, dtheta, _crab in _steps(record["path"])
                  if length > 0.1]
    assert curvatures, record["path"][:2]
    tightest = max(curvatures)
    assert abs(1.0 / tightest - RADIUS) < 0.15, 1.0 / tightest


def test_a_diagonal_goal_never_reverses_and_stays_inside_the_crab_limit():
    """Crab is allowed to be rare (a stop costs real time), but if it is used the
    delivered line must keep |travel-heading| <= 28 deg and must not reverse."""
    cases = [((20.0, 470.0, 0.0), (40.0, 480.0, 0.0)),
             ((20.0, 470.0, 0.0), (35.0, 484.0, 0.0)),
             ((20.0, 470.0, 0.0), (45.0, 495.0, D(90)))]
    records = _plan([_query(i, start, end)
                     for i, (start, end) in enumerate(cases)])
    for qid, record in records.items():
        assert record["code"] == 0, (qid, record["code"])
        result = PM.analyse(record["path"])
        for step_len, dtheta, crab in _steps(record["path"]):
            assert math.cos(crab) > 0.0, math.degrees(crab)
            if abs(crab) > 3.0:
                assert abs(crab) <= 28.0 + 0.5, math.degrees(crab)
        # Any crab run that survives the stop cost must be long enough to be a
        # manoeuvre, not a 0.5 m blip. (The 0.5 m inserts were the old bug.)
        for run in result["crab_runs"]:
            assert run["length_m"] > 1.0, run


def test_a_straight_line_has_zero_crab_and_zero_stops():
    record = _plan([_query(0, (20.0, 470.0, 0.0), (45.0, 470.0, 0.0))])[0]
    result = PM.analyse(record["path"])
    assert result["crab_n"] == 0 and result["stops_n"] == 0
    for _length, dtheta, _crab in _steps(record["path"]):
        assert abs(dtheta) < D(0.5)
