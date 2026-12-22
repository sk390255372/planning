# -*- coding: utf-8 -*-
"""make_six_lane_fixture -- two stacks with a SIX-LANE road between them.

WHY THIS CASE
-------------
Every aisle so far carried one lane, so the pairing problem was "L and R of the same
corridor". A six-lane road shares its painted lines: the line between lane 3 and lane
4 belongs to BOTH. The survey resolves that by tagging each point with the lane it
bounds, so the internal lines appear twice (once as R of lane k, once as L of lane
k+1) -- which is exactly what this generator writes.

    stacks                 stacks
    |                 |                 |
    x=0  3.5  7.0 10.5 14.0 17.5 21.0   <- 7 painted lines, 6 lanes of 3.5 m
       lane1 .. lane6                   <- 6 centre lines expected, 3.5 m apart

The answer is known by construction: six straight centre lines at x = 1.75, 5.25,
8.75, 12.25, 15.75, 19.25, each 3.5 m from both of its boundaries.
"""
from __future__ import print_function

import os

LANE_W = 3.5
LANES = 6
ROAD_W = LANE_W * LANES           # 21.0 m between the stacks
LENGTH = 200.0                    # along the road
STEP = 5.0                        # survey spacing
JITTER = 0.10


def boundary_points():
    """Six lanes x two sides; shared internal lines are surveyed per lane."""
    rows = []
    for lane in range(1, LANES + 1):
        for side, offset in ((u"L", (lane - 1) * LANE_W),
                            (u"R", lane * LANE_W)):
            bound_id = u"L%d-%s" % (lane, side)
            count = int(round(LENGTH / STEP)) + 1
            for index in range(count):
                x = offset + (JITTER if index % 2 else -JITTER) * (
                    1 if index not in (0, count - 1) else 0)
                y = index * STEP
                node = u"%s-%03d" % (bound_id, index)
                rows.append({
                    "NODE_ID": node,
                    "PARENT_ID": u"%s-%03d" % (bound_id, index - 1) if index else u"",
                    "CHILD_ID": (u"%s-%03d" % (bound_id, index + 1)
                                 if index + 1 < count else u""),
                    "BOUND_ID": bound_id,
                    "SIDE": side,
                    "LANE_NAME": u"L%d" % lane,
                    "x": x,
                    "y": y,
                })
    return rows


def bays():
    rows = []
    for lane in range(1, LANES + 1):
        centre = (lane - 0.5) * LANE_W
        for seq, y in enumerate((30.0, 90.0, 150.0), start=1):
            rows.append({"ROW": u"L%d" % lane, "SEQ": seq, "HEADING": 1.5707963,
                         "LANE_CODE": u"L%d" % lane, "x": centre, "y": y})
    return rows


def stacks():
    """Two long blocks leaving the 21 m road between them."""
    return (
        (u"west", [(0.0 - 40.0, -20.0), (0.0, -20.0), (0.0, LENGTH + 20.0),
                   (-40.0, LENGTH + 20.0)]),
        (u"east", [(ROAD_W, -20.0), (ROAD_W + 40.0, -20.0),
                   (ROAD_W + 40.0, LENGTH + 20.0), (ROAD_W, LENGTH + 20.0)]),
    )


def build(out_dir=None):
    from port_planner.qgisio import crs as CRS
    from port_planner.qgisio import write as WRITE

    out_dir = out_dir or os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        u"fixtures", u"SIX_LANE")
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
        [(u"POINT (%.3f %.3f)" % (row["x"], row["y"]),
          [row["NODE_ID"], row["PARENT_ID"], row["CHILD_ID"],
           row["BOUND_ID"], row["SIDE"], row["LANE_NAME"]])
         for row in boundary_points()])

    bays_path = os.path.join(out_dir, u"bays.gpkg")
    WRITE.create_feature_layer(
        bays_path, u"bays", u"point",
        ((u"ROW", u"TEXT", 8), (u"SEQ", u"INTEGER", 0),
         (u"HEADING", u"DOUBLE", 0), (u"LANE_CODE", u"TEXT", 16)),
        crs,
        [(u"POINT (%.3f %.3f)" % (row["x"], row["y"]),
          [row["ROW"], row["SEQ"], row["HEADING"], row["LANE_CODE"]])
         for row in bays()])

    yard_path = os.path.join(out_dir, u"yard.gpkg")
    WRITE.create_feature_layer(
        yard_path, u"yard", u"polygon", ((u"NAME", u"TEXT", 32),), crs,
        # the ring must be CLOSED: OGR reported "Points of LinearRing do not form a
        # closed linestring" and drew nothing, which looked like the stacks were
        # missing from the yard
        [(u"POLYGON ((%s, %.3f %.3f))" % (
            u", ".join(u"%.3f %.3f" % point for point in ring),
            ring[0][0], ring[0][1]), [name])
         for name, ring in stacks()])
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
