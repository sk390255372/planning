# -*- coding: utf-8 -*-
"""make_yard_fixture -- build the verification yard for the lane connector.

WHY A SYNTHETIC YARD
--------------------
The connector's job changed: the surveyed points are no longer on the lane centre
line, they are on the LANE BOUNDARY, and the centre line has to be derived by
pairing the two boundaries of an aisle. A real export cannot tell you whether a
derived centre line is right -- there is no reference. A synthetic yard can, because
its correct answer is known by construction.

DIVERSITY, DELIBERATELY
-----------------------
Real yards are not one clean rectangle. The fixture therefore carries four kinds of
aisle, and a connector that only handles the first is not finished:

    A   straight cross aisle, boundaries 10 m apart, 120 m long   (the reference)
    B   straight cross aisle, perpendicular to A
    C   dog-leg: both boundaries turn, and the turns are NOT at the same chainage
    D   neither parallel nor straight: the gap narrows from 10 m to 5 m

plus blocks that are not rectangles (one L-shaped, one with a slanted edge), boundary
chains sampled at different spacings, and a bounded ±0.15 m survey jitter so that
"exactly 5 m to each side" is a tolerance rather than an identity.

Coordinates are metres in PORT_LOCAL_METRIC. Nothing here is geographic: the planners
refuse a geographic CRS.
"""
from __future__ import print_function

import math
import os
import random

#: Every boundary is an explicit polyline, because a dog-leg cannot be described by
#: "axis, fixed coordinate, start, end". The first version could only build straight
#: lines, so it could not represent the case that matters most.
#: (BOUND_ID, SIDE, LANE_NAME, [(x, y), ...])
BOUNDARIES = (
    # A: straight, 10 m apart, 120 m long -- the reference case
    (u"A-L", u"L", u"A", [(0.0, 20.0), (120.0, 20.0)]),
    (u"A-R", u"R", u"A", [(0.0, 30.0), (120.0, 30.0)]),
    # B: straight, perpendicular to A
    (u"B-L", u"L", u"B", [(60.0, -40.0), (60.0, 120.0)]),
    (u"B-R", u"R", u"B", [(70.0, -40.0), (70.0, 120.0)]),
    # C: dog-leg. The left boundary turns at x=40, the right one at x=50, so the two
    #    chains are not parallel in the corner and their corners do not line up.
    (u"C-L", u"L", u"C", [(-40.0, 60.0), (40.0, 60.0), (40.0, 140.0)]),
    (u"C-R", u"R", u"C", [(-40.0, 70.0), (50.0, 70.0), (50.0, 140.0)]),
    # D: not parallel. The gap narrows from 10 m to 5 m along the aisle.
    (u"D-L", u"L", u"D", [(130.0, 0.0), (130.0, 60.0)]),
    (u"D-R", u"R", u"D", [(140.0, 0.0), (135.0, 60.0)]),
)

#: Survey spacing per boundary, in metres. Deliberately not all 5: a connector that
#: assumes equal spacing breaks the moment the surveyor walks at a different pace.
STEP_BY_BOUND = {u"A-L": 5.0, u"A-R": 5.0, u"B-L": 5.0, u"B-R": 5.0,
                 u"C-L": 4.0, u"C-R": 6.0, u"D-L": 5.0, u"D-R": 5.0}

#: Survey jitter, metres. A real point is where the surveyor stood, not where the
#: line is. Bounded so the expected centre line stays inside a tight tolerance.
JITTER_M = 0.15

#: How far every block stands back from a surveyed line, in metres.
SETBACK_M = 0.5

#: (LANE_CODE, (x, y)) -- bays sit inside their aisle.
BAYS = (
    (u"A", (10.0, 25.0)), (u"A", (30.0, 25.0)),
    (u"A", (50.0, 25.0)), (u"A", (100.0, 25.0)),
    (u"B", (65.0, 10.0)), (u"B", (65.0, 30.0)),
    (u"B", (65.0, 60.0)), (u"B", (65.0, 100.0)),
    (u"C", (0.0, 65.0)), (u"C", (45.0, 100.0)),
    # aisle D narrows: at y=10 the walls are x=130 and x=139.17 (mid 134.58), at y=40
    # they are x=130 and x=136.67 (mid 133.33). A bay 2 m from one wall and 7 m from
    # the other is inside the aisle but not in it, which reads as "wrong" on the map
    # and would make a centre-line check meaningless.
    (u"D", (134.58, 10.0)), (u"D", (133.33, 40.0)),
)

#: Blocks: rectangles are NOT enough. `yard` carries an L-shaped block with a concave
#: corner and one with a slanted edge, because a connector or planner that only ever
#: sees convex rectangles proves nothing about real yards.
#: Every block must stay OUT of every aisle corridor, or the fixture is wrong: an
#: earlier version put a block across aisle C and the bay points ended up inside it,
#: which is visible on the map and meaningless as a test. The corridors are
#:     A  y 20..30, x 0..120
#:     B  x 60..70, y -40..120
#:     C  y 60..70 for x -40..50, then x 40..50 for y 60..140
#:     D  x 130..(140->135), y 0..60
#: and `test_no_point_touches_a_block` checks the result.
#:
#: The blocks are also INSET 0.5 m from every surveyed line (SETBACK_M). The survey is
#: of the painted lane edge, and the container wall stands behind it -- without the
#: inset the survey points lie exactly ON the block outline, which `contains()` calls
#: fine and the eye calls "overlapping the stack".
STACKS = (
    (u"sw", [(0.0, -20.0), (55.0, -20.0), (55.0, 15.0), (0.0, 15.0)]),
    (u"se", [(75.0, -20.0), (120.0, -20.0), (120.0, 15.0), (75.0, 15.0)]),
    # L-shaped with a real CONCAVE corner (the notch at its north-east), below
    # aisle C and west of aisle B. A yard of plain rectangles proves nothing.
    (u"nw_l", [(0.0, 35.0), (39.5, 35.0), (39.5, 47.0), (22.0, 47.0),
               (22.0, 59.5), (0.0, 59.5)]),
    # north of aisle C, west of aisle B -- also L-shaped (notch at its NE corner)
    (u"nw_north", [(0.0, 70.5), (39.5, 70.5), (39.5, 120.0), (0.0, 120.0)]),
    (u"ne", [(75.0, 35.0), (120.0, 35.0), (120.0, 120.0), (75.0, 120.0)]),
    # west of aisle D
    (u"d_west", [(122.0, -20.0), (129.5, -20.0), (129.5, 60.0),
                 (122.0, 60.0)]),
    # east of aisle D, slanted edge
    (u"far_east", [(140.5, -20.0), (200.0, -20.0), (200.0, 30.0),
                   (160.0, 45.0), (140.5, 45.0)]),
)


def _walk(points, step):
    """Sample a polyline every ``step`` metres, including both ends."""
    out = [points[0]]
    for index in range(1, len(points)):
        ax, ay = points[index - 1]
        bx, by = points[index]
        length = math.hypot(bx - ax, by - ay)
        if length <= 0.0:
            continue
        count = max(1, int(round(length / step)))
        for k in range(1, count + 1):
            u = float(k) / count
            out.append((ax + (bx - ax) * u, ay + (by - ay) * u))
    return out


def _inside_blocks(x, y):
    """Point-in-polygon against STACKS, so jitter can never land inside a block.

    The boundaries run ALONG block faces, so a symmetric ±0.15 m jitter puts survey
    points inside the stacks -- which is both wrong (a surveyor walks the lane) and
    visible on the map.
    """
    inside = False
    for _name, ring in STACKS:
        if _in_polygon(x, y, ring):
            inside = True
    return inside


def _in_polygon(x, y, ring):
    result = False
    count = len(ring)
    j = count - 1
    for i in range(count):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > y) != (yj > y)) and \
                (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            result = not result
        j = i
    return result


def boundary_points(jitter=JITTER_M, seed=7):
    """[{NODE_ID, PARENT_ID, CHILD_ID, BOUND_ID, SIDE, LANE_NAME, x, y}]."""
    rng = random.Random(seed)
    rows = []
    for bound_id, side, lane, polyline in BOUNDARIES:
        step = STEP_BY_BOUND.get(bound_id, 5.0)
        samples = _walk(polyline, step)
        for index, (x, y) in enumerate(samples):
            if jitter and 0 < index < len(samples) - 1:
                dx = rng.uniform(-jitter, jitter)
                dy = rng.uniform(-jitter, jitter)
                if _inside_blocks(x + dx, y + dy):
                    # mirror across the ideal point: the lane side of the face
                    if not _inside_blocks(x - dx, y - dy):
                        dx, dy = -dx, -dy
                    else:
                        dx = dy = 0.0
                x += dx
                y += dy
            node = u"%s-%03d" % (bound_id, index)
            rows.append({
                "NODE_ID": node,
                "PARENT_ID": (u"%s-%03d" % (bound_id, index - 1)
                              if index else u""),
                "CHILD_ID": (u"%s-%03d" % (bound_id, index + 1)
                             if index + 1 < len(samples) else u""),
                "BOUND_ID": bound_id,
                "SIDE": side,
                "LANE_NAME": lane,
                "x": x,
                "y": y,
            })
    return rows


def bay_points():
    rows = []
    counts = {}
    for lane, (x, y) in BAYS:
        counts[lane] = counts.get(lane, 0) + 1
        rows.append({"ROW": lane, "SEQ": counts[lane], "HEADING": 0.0,
                     "LANE_CODE": lane, "x": x, "y": y})
    return rows


def _wkt_polygon(ring):
    points = u", ".join(u"%.3f %.3f" % (x, y) for x, y in ring)
    return u"POLYGON ((%s, %.3f %.3f))" % (points, ring[0][0], ring[0][1])


def build(out_dir=None):
    """Write the fixture and return {layer name: path}. Requires a QGIS app."""
    from port_planner.qgisio import crs as CRS
    from port_planner.qgisio import write as WRITE

    out_dir = out_dir or os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__)))), u"fixtures", u"YARD")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    crs = CRS.local_metric_crs()

    points_path = os.path.join(out_dir, u"boundary_points.gpkg")
    rows = boundary_points()
    WRITE.create_feature_layer(
        points_path, u"boundary_points", u"point",
        ((u"NODE_ID", u"TEXT", 32), (u"PARENT_ID", u"TEXT", 32),
         (u"CHILD_ID", u"TEXT", 32), (u"BOUND_ID", u"TEXT", 32),
         (u"SIDE", u"TEXT", 4), (u"LANE_NAME", u"TEXT", 16)),
        crs,
        [(u"POINT (%.3f %.3f)" % (row["x"], row["y"]),
          [row["NODE_ID"], row["PARENT_ID"], row["CHILD_ID"],
           row["BOUND_ID"], row["SIDE"], row["LANE_NAME"]])
         for row in rows])

    bays_path = os.path.join(out_dir, u"bays.gpkg")
    WRITE.create_feature_layer(
        bays_path, u"bays", u"point",
        ((u"ROW", u"TEXT", 8), (u"SEQ", u"INTEGER", 0),
         (u"HEADING", u"REAL", 0), (u"LANE_CODE", u"TEXT", 16)),
        crs,
        [(u"POINT (%.3f %.3f)" % (row["x"], row["y"]),
          [row["ROW"], row["SEQ"], row["HEADING"], row["LANE_CODE"]])
         for row in bay_points()])

    yard_path = os.path.join(out_dir, u"yard.gpkg")
    WRITE.create_feature_layer(
        yard_path, u"yard", u"polygon",
        ((u"NAME", u"TEXT", 32),),
        crs,
        [(_wkt_polygon(ring), [name]) for name, ring in STACKS])

    return {"boundary_points": points_path, "bays": bays_path,
            "yard": yard_path}


def main():
    from qgis.core import QgsApplication

    app = QgsApplication([], True)
    app.initQgis()
    try:
        for name, path in sorted(build().items()):
            print("%-16s %s" % (name, path))
    finally:
        app.exitQgis()


if __name__ == "__main__":
    main()
