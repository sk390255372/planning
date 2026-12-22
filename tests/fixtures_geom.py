# -*- coding: utf-8 -*-
"""The trial yard, rebuilt in memory -- no shapefiles, no locks, no GIS.

This is a direct port of ``generate_new/tests/test_bay_planner.py`` (helpers V /
V_THROUGH / H / trial, BAY_SKIP=3). The numbers it produces are the ones the
ArcMap build recorded, so the ported core can be checked against them without
opening a single file:

    16 lanes -> 72 groups (8 head + 8 second + 56 plain)
    T1 -> R1 start pose (433.0, 310.0) facing west (180 deg)
    every turn is 90 degrees, and the head bay is SEQ 1

Layout, from the fixture script's own description:

        堆场A(围栏)                堆场B(围栏)
      ┌──────────┐              ┌──────────┐
      │          │  R1 R2 M2 M1            │
      └──────────┘   ↑  ↑  ↑  ↑
        贝位排 YC.A                贝位排 YC.A2

      上方 T1..T4 西行   下方 B1..B4 东行   左侧 L1 L2 南行   右侧 S1 S2 北行
"""
from __future__ import print_function

import math

#: Positions at the head of a bay row that are NOT bays, because they sit inside
#: the turn off the entry lane. Kept in step with the ArcMap fixture script; part
#: E of the original test checks the real fixture reflects it. The bug the whole
#: test file missed was a head bay taken at the lane mouth.
BAY_SKIP = 3


def V(x, d="R"):
    """A lane that stops at the fence edges -- R1, R2, M2, M1."""
    return {"pts": [(x, 0.0), (x, 300.0)], "dir": d}


def V_THROUGH(x, d="R"):
    """A lane that runs THROUGH its junctions, as the real survey does.

    When L1/L2 and S1/S2 stopped at y 0..300 the corner they share with the
    horizontal bands was the end of the lane rather than a junction, and the
    bottom-left corner then behaved nothing like the top-left one: identical
    local geometry, and one planned in 2230 nodes while the other did not plan.
    """
    return {"pts": [(x, -40.0), (x, 340.0)], "dir": d}


def H(y, d="F"):
    return {"pts": [(-20.0, y), (890.0, y)], "dir": d}


def trial():
    """(lane_rows, links, bays) for the trial yard."""
    lane_rows = {}
    for i in range(4):
        lane_rows["T%d" % (i + 1)] = H(310.0 + i * 10)
        lane_rows["B%d" % (i + 1)] = H(-10.0 - i * 10)
    lane_rows["L1"], lane_rows["L2"] = V_THROUGH(-10.0), V_THROUGH(-20.0)
    lane_rows["S1"], lane_rows["S2"] = (V_THROUGH(880.0, "F"),
                                        V_THROUGH(890.0, "F"))
    for code, x in (("R1", 410.0), ("R2", 420.0), ("M2", 450.0), ("M1", 460.0)):
        lane_rows[code] = V(x)

    feeds = {}
    for t in ("T1", "T2", "T3", "T4"):
        feeds[t] = "L1;L2;R1;R2;M2;M1"
    for l in ("L1", "L2"):
        feeds[l] = "B1;B2;B3;B4"
    for m in ("R1", "R2", "M2", "M1"):
        feeds[m] = "B1;B2;B3;B4"
    for b in ("B1", "B2", "B3", "B4"):
        feeds[b] = "S1;S2"
    for s in ("S1", "S2"):
        feeds[s] = "T1;T2;T3;T4"

    dirs = dict((c, "R") for c in
                ("T1", "T2", "T3", "T4", "L1", "L2", "R1", "R2", "M2", "M1"))
    dirs.update(dict((c, "F") for c in ("B1", "B2", "B3", "B4", "S1", "S2")))
    links = [{"lane_code": k, "dir": dirs[k], "out_ids": feeds[k], "note": u""}
             for k in sorted(feeds)]

    bays = []
    for code, row in (("R1", "YC.A"), ("M1", "YC.A2")):
        for i in range(BAY_SKIP, 31):
            bays.append({"row": row, "seq": i - BAY_SKIP + 1,
                         "heading": -math.pi / 2, "lane_id": code,
                         "pt": (lane_rows[code]["pts"][0][0], 300.0 - i * 10)})
    return lane_rows, links, bays


def trial_lanes():
    """The merged lane dict, i.e. what read_lanes + merge_lanes produce."""
    from port_planner.core import bay_core as C
    lane_rows, links, bays = trial()
    return C.merge_lanes(lane_rows, links, bays), links, bays
