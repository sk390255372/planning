# -*- coding: utf-8 -*-
"""make_bay_fixture -- an aisle with PERPENDICULAR bays, the case that matters.

WHY THE SIX-LANE FIXTURE WAS NOT ENOUGH
---------------------------------------
A six-lane road has bays sitting ON the lanes, so "enter the first bay" means "stop on
the lane" -- no turn, no manoeuvre, nothing to test. Real yards stack containers
perpendicular to the aisle: the truck runs along the aisle, then TURNS into slot 1 or
2 and aligns; on the way out it turns from the last slot back onto a lane. That is the
manoeuvre the 入栏规划器 has to derive, and only a perpendicular layout exercises it.

LAYOUT (metres, local metric)

        slots (north side, GROUP = G1)
        +----+----+----+----+----+----+
        | 01 | 02 | 03 | 04 | 05 | 06 |
        +----+----+----+----+----+----+
     y=8  ========== aisle (centre y=4) ==========   x -60 .. 120
     y=0  +----+----+----+----+----+----+
        | 01 | 02 | 03 | 04 | 05 | 06 |   slots (south, GROUP = G2)
        +----+----+----+----+----+----+

BAY ATTRIBUTES
--------------
GROUP        the yard block a bay belongs to; the FIRST bay of a group (SEQ 1) is
             第一贝位 and the LAST (highest SEQ) is 尾贝. The planner derives entry
             from the group's first bays and exit from its last bay, so no index
             constant has to be configured per yard.
SEQ          1..N along the group, increasing eastwards
HEADING      radians, pointing INTO the slot (north for G1, south for G2)
LANE_CODE    the aisle the group is served from
"""
from __future__ import print_function

import math
import os

AISLE_Y = (0.0, 8.0)          # south and north edges of the driving aisle
AISLE_X = (-60.0, 120.0)
SLOT_W = 6.0                  # bay pitch along the aisle
SLOT_D = 12.0                 # how deep a slot is (perpendicular)
COUNT = 6                     # bays per group
STEP = 5.0                    # boundary survey spacing
LANE = u"AS1"                 # lane name, must match the LC layer


def boundary_points():
    """Two boundaries of the aisle: y=0 (S) and y=8 (N)."""
    rows = []
    for side, y in ((u"L", AISLE_Y[1]), (u"R", AISLE_Y[0])):
        bound_id = u"%s-%s" % (LANE, side)
        count = int(round((AISLE_X[1] - AISLE_X[0]) / STEP)) + 1
        for index in range(count):
            x = AISLE_X[0] + index * STEP
            node = u"%s-%03d" % (bound_id, index)
            rows.append({
                "NODE_ID": node,
                "PARENT_ID": u"%s-%03d" % (bound_id, index - 1) if index else u"",
                "CHILD_ID": (u"%s-%03d" % (bound_id, index + 1)
                             if index + 1 < count else u""),
                "BOUND_ID": bound_id,
                "SIDE": side,
                "LANE_NAME": LANE,
                "x": x, "y": y,
            })
    return rows


def bays():
    """Perpendicular bays on both sides, tagged with GROUP and SEQ."""
    rows = []
    for group, side, sign in ((u"G1", u"N", 1.0), (u"G2", u"S", -1.0)):
        for seq in range(1, COUNT + 1):
            x = (seq - 1) * SLOT_W + SLOT_W / 2.0
            edge = AISLE_Y[1] if side == u"N" else AISLE_Y[0]
            y = edge + sign * (SLOT_D / 2.0)
            rows.append({
                "ROW": group,
                "SEQ": seq,
                "HEADING": math.pi / 2.0 if side == u"N" else -math.pi / 2.0,
                "LANE_CODE": LANE,
                "GROUP": group,
                "SIDE": side,
                "x": x, "y": y,
            })
    return rows


def stacks():
    """The wall behind each slot row, with a gap at every slot mouth."""
    rings = []
    north = AISLE_Y[1] + SLOT_D
    south = AISLE_Y[0] - SLOT_D
    rings.append((u"north", [(-60.0, north), (120.0, north),
                             (120.0, north + 20.0), (-60.0, north + 20.0)]))
    rings.append((u"south", [(-60.0, south - 20.0), (120.0, south - 20.0),
                             (120.0, south), (-60.0, south)]))
    return rings


def build(out_dir=None):
    from port_planner.qgisio import crs as CRS
    from port_planner.qgisio import write as WRITE

    out_dir = out_dir or os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        u"fixtures", u"BAY_TURN")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    crs = CRS.local_metric_crs()

    points_path = os.path.join(out_dir, u"boundary_points.gpkg")
    WRITE.create_feature_layer(
        points_path, u"boundary_points", u"point",
        ((u"NODE_ID", u"TEXT", 32), (u"PARENT_ID", u"TEXT", 32),
         (u"CHILD_ID", u"TEXT", 32), (u"BOUND_ID", u"TEXT", 32),
         (u"SIDE", u"TEXT", 4), (u"LANE_NAME", u"TEXT", 16)),
        crs,
        [(u"POINT (%.3f %.3f)" % (r["x"], r["y"]),
          [r["NODE_ID"], r["PARENT_ID"], r["CHILD_ID"],
           r["BOUND_ID"], r["SIDE"], r["LANE_NAME"]])
         for r in boundary_points()])

    bays_path = os.path.join(out_dir, u"bays.gpkg")
    WRITE.create_feature_layer(
        bays_path, u"bays", u"point",
        ((u"ROW", u"TEXT", 8), (u"SEQ", u"INTEGER", 0),
         (u"HEADING", u"DOUBLE", 0), (u"LANE_CODE", u"TEXT", 16),
         (u"GROUP", u"TEXT", 8), (u"SIDE", u"TEXT", 4)),
        crs,
        [(u"POINT (%.3f %.3f)" % (r["x"], r["y"]),
          [r["ROW"], r["SEQ"], r["HEADING"], r["LANE_CODE"],
           r["GROUP"], r["SIDE"]])
         for r in bays()])

    yard_path = os.path.join(out_dir, u"yard.gpkg")
    WRITE.create_feature_layer(
        yard_path, u"yard", u"polygon", ((u"NAME", u"TEXT", 32),), crs,
        [(u"POLYGON ((%s, %.3f %.3f))" % (
            u", ".join(u"%.3f %.3f" % p for p in ring), ring[0][0], ring[0][1]),
          [name]) for name, ring in stacks()])
    return {"boundary_points": points_path, "bays": bays_path, "yard": yard_path}


if __name__ == "__main__":
    from qgis.core import QgsApplication

    app = QgsApplication([], True)
    app.initQgis()
    try:
        for name, path in sorted(build().items()):
            print("%-16s %s" % (name, path))
    finally:
        app.exitQgis()
