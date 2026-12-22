# -*- coding: utf-8 -*-
"""make_wanhai_like -- a small yard modelled on the MEASURED wanhai.qgz geometry.

WHAT WAS WRONG BEFORE
---------------------
The first version drew one big polygon as FE and a T of lanes inside it -- i.e. it
treated FE as "the drivable area". In wanhai FE is the OPPOSITE: 95 obstacle polygons
(the median one is 25 m2 -- a bollard; the biggest is a 240x315 m container block).
The lanes are the gaps BETWEEN those blocks. Getting that backwards put every lane and
every bay "inside the yard", which is exactly what the operator saw and rejected.

MEASURED NUMBERS THIS COPIES
----------------------------
    yard extent          ~940 x 972 m   -> here 400 x 300 m (a corner of it)
    biggest FE block     240 x 315 m    -> here 120 x 80 m blocks
    LC length            median 38 m, max 419 m -> here 120 m segments
    BP pitch along lane  ~7 m           -> here 7 m
    BP heading           along the lane -> copied
    BP.laneID            names its lane -> copied

LAYOUT
------
    y
    314 +--------+  +--------+  +--------+
        | block  |  | block  |  | block  |      6 blocks, 120 x 80
    234 +--------+  +--------+  +--------+
        ===== lane ===== 14 m =====              3 horizontal lanes (y=227)
    208 +--------+  +--------+  +--------+
        | block  |  | block  |  | block  |
    128 +--------+  +--------+  +--------+
        ===== lane ===== 14 m =====              3 horizontal lanes (y=121)
     94 +--------+  +--------+  +--------+
        | block  |  | block  |  | block  |
     14 +--------+  +--------+  +--------+
      x 0      120   134     254  268    388
"""
from __future__ import print_function

import math
import os

BLOCK_W = 120.0
BLOCK_H = 80.0
#: Between two stack blocks there is a ROAD, and a real yard road carries several
#: lanes (trucks overtake, wait, and queue). One lane per gap was the earlier version
#: and it is not what a yard looks like.
ROAD_W = 24.0
LANES_PER_ROAD = 4
COLS = 3
ROWS = 3
ORIGIN = (0.0, 0.0)
LANE_W = 3.5
BAY_PITCH = 7.0
BAY_LEN = 12.0


def blocks():
    """FE obstacles: a 3x3 grid of stack blocks with 14 m roads between them."""
    out = []
    for row in range(ROWS):
        for col in range(COLS):
            x0 = ORIGIN[0] + col * (BLOCK_W + ROAD_W)
            y0 = ORIGIN[1] + row * (BLOCK_H + ROAD_W)
            out.append((u"B%d%d" % (row + 1, col + 1),
                        [(x0, y0), (x0 + BLOCK_W, y0),
                         (x0 + BLOCK_W, y0 + BLOCK_H), (x0, y0 + BLOCK_H)]))
    return out


def lanes():
    """One lane per road gap: 3 horizontal, 3 vertical, ~120 m each."""
    out = []
    total_w = COLS * BLOCK_W + (COLS - 1) * ROAD_W
    total_h = ROWS * BLOCK_H + (ROWS - 1) * ROAD_W
    def _offsets():
        span = (LANES_PER_ROAD - 1) * LANE_W
        start = -span / 2.0
        return [start + index * LANE_W for index in range(LANES_PER_ROAD)]

    for row in range(ROWS - 1):
        base = (ORIGIN[1] + (row + 1) * BLOCK_H + row * ROAD_W + ROAD_W / 2.0)
        for col in range(COLS):
            x0 = ORIGIN[0] + col * (BLOCK_W + ROAD_W)
            for index, dy in enumerate(_offsets(), start=1):
                name = u"H%d%dL%d" % (row + 1, col + 1, index)
                out.append({"name": name, "laneID": name,
                            "heading": 0.0 if index <= LANES_PER_ROAD // 2
                                       else math.pi,
                            "points": [(x0, base + dy),
                                       (x0 + BLOCK_W, base + dy)]})
    for col in range(COLS - 1):
        base = (ORIGIN[0] + (col + 1) * BLOCK_W + col * ROAD_W + ROAD_W / 2.0)
        for row in range(ROWS):
            y0 = ORIGIN[1] + row * (BLOCK_H + ROAD_W)
            for index, dx in enumerate(_offsets(), start=1):
                name = u"V%d%dL%d" % (row + 1, col + 1, index)
                out.append({"name": name, "laneID": name,
                            "heading": math.pi / 2.0
                                       if index <= LANES_PER_ROAD // 2
                                       else -math.pi / 2.0,
                            "points": [(base + dx, y0),
                                       (base + dx, y0 + BLOCK_H)]})
    return out, total_w, total_h


#: Only the lanes NEXT TO a stack carry bays: a truck stops alongside the block. The
#: inner lanes of a wide road are through lanes -- no container to stop at, so no bay.
#: In wanhai the same holds: 1071 bays against 1030 lanes, and the bays cluster on the
#: lanes that run along the blocks.
BAY_LANES = (1, 4)


def bays(lane_rows):
    """Bays ON the block-side lane centre lines, every 7 m, heading along the lane."""
    out = []
    for lane in lane_rows:
        index = int(lane["laneID"][-1]) if lane["laneID"][-1].isdigit() else 0
        if index not in BAY_LANES:
            continue
        (x0, y0), (x1, y1) = lane["points"]
        length = math.hypot(x1 - x0, y1 - y0)
        count = int(length // BAY_PITCH)
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        for index in range(count):
            along = (index + 0.5) * BAY_PITCH
            out.append({
                "name": u"%s-%02d" % (lane["name"], index + 1),
                "roadID": lane["laneID"],
                "length": BAY_LEN,
                "width": LANE_W,
                "heading": lane["heading"],
                "type": 1,
                "descriptio": u"row %d" % (index + 1),
                "status_1": 0,
                "laneID": lane["laneID"],
                "x": x0 + ux * along,
                "y": y0 + uy * along,
            })
    return out


def link_rows(lane_rows, max_gap=40.0):
    """The lane connectivity, specified BY HAND for this fixture.

    In the real project a human fills this in: which lane can a truck turn into from
    which lane. Here it is derived from geometry -- each lane connects to the
    perpendicular lanes whose nearest end is within ``max_gap`` -- because the point
    is the FORMAT and the manoeuvre, not the yard's traffic plan.
    """
    out = []
    for lane in lane_rows:
        (x0, y0), (x1, y1) = lane["points"]
        mine = [(x0, y0), (x1, y1)]
        partners = []
        for other in lane_rows:
            if other is lane:
                continue
            (ax, ay), (bx, by) = other["points"]
            # perpendicular only
            horizontal = abs(y1 - y0) < 1e-6
            if horizontal == (abs(by - ay) < 1e-6):
                continue
            gap = min(math.hypot(mx - ox, my - oy)
                      for mx, my in mine for ox, oy in [(ax, ay), (bx, by)])
            if gap <= max_gap:
                partners.append((gap, other["laneID"]))
        partners.sort()
        out.append({"laneID": lane["laneID"], "DIR": u"F",
                    "OUT_IDS": u",".join(lid for _gap, lid in partners[:2])})
    return out


def build(out_dir=None):
    from port_planner.qgisio import crs as CRS
    from port_planner.qgisio import write as WRITE

    out_dir = out_dir or os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        u"fixtures", u"WANHAI_LIKE")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    crs = CRS.local_metric_crs()
    lane_rows, total_w, total_h = lanes()

    def _line(points):
        return u"LINESTRING (%s)" % u", ".join(
            u"%.3f %.3f" % (x, y) for x, y in points)

    fe = os.path.join(out_dir, u"FE.gpkg")
    WRITE.create_feature_layer(
        fe, u"FE", u"polygon",
        ((u"area_name", u"TEXT", 32), (u"area_type", u"TEXT", 16),
         (u"type", u"INTEGER", 0), (u"name", u"TEXT", 32), (u"z", u"DOUBLE", 0)),
        crs,
        [(u"POLYGON ((%s, %.3f %.3f))" % (
            u", ".join(u"%.3f %.3f" % p for p in ring), ring[0][0], ring[0][1]),
          [name, u"stack", 1, name, 0.0]) for name, ring in blocks()])

    lc = os.path.join(out_dir, u"LC.gpkg")
    WRITE.create_feature_layer(
        lc, u"LC", u"line",
        ((u"name", u"TEXT", 32), (u"laneID", u"TEXT", 32), (u"laneIdEx", u"TEXT", 32),
         (u"laneNo", u"INTEGER", 0), (u"roadId", u"TEXT", 32),
         (u"dierect", u"TEXT", 16), (u"virtual", u"INTEGER", 0),
         (u"laneKeep", u"INTEGER", 0), (u"priority", u"INTEGER", 0),
         (u"width", u"DOUBLE", 0)),
        crs,
        [(_line(row["points"]),
          [row["name"], row["laneID"], u"", 1, row["laneID"], u"FORWARD",
           0, 0, 0, LANE_W]) for row in lane_rows])

    # boundaries: half a road width either side of each lane centre line
    boundary_rows = []
    for lane in lane_rows:
        (x0, y0), (x1, y1) = lane["points"]
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / length, dx / length
        half = LANE_W / 2.0
        for direction, sign in ((u"L", 1.0), (u"R", -1.0)):
            boundary_rows.append({
                "laneID": lane["laneID"], "direction": direction,
                "boundID": u"%s-%s" % (lane["laneID"], direction),
                "points": [(x0 + nx * half * sign, y0 + ny * half * sign),
                           (x1 + nx * half * sign, y1 + ny * half * sign)]})
    lb = os.path.join(out_dir, u"LC_Boundary.gpkg")
    WRITE.create_feature_layer(
        lb, u"LC_Boundary", u"line",
        ((u"laneID", u"TEXT", 32), (u"direction", u"TEXT", 8),
         (u"boundID", u"TEXT", 32)),
        crs,
        [(_line(row["points"]), [row["laneID"], row["direction"], row["boundID"]])
         for row in boundary_rows])

    bp = os.path.join(out_dir, u"BP.gpkg")
    rows = bays(lane_rows)
    WRITE.create_feature_layer(
        bp, u"BP", u"point",
        ((u"name", u"TEXT", 32), (u"roadID", u"TEXT", 32), (u"length", u"DOUBLE", 0),
         (u"width", u"DOUBLE", 0), (u"heading", u"DOUBLE", 0),
         (u"type", u"INTEGER", 0), (u"descriptio", u"TEXT", 64),
         (u"status_1", u"INTEGER", 0), (u"laneID", u"TEXT", 32)),
        crs,
        [(u"POINT (%.3f %.3f)" % (row["x"], row["y"]),
          [row["name"], row["roadID"], row["length"], row["width"],
           row["heading"], row["type"], row["descriptio"], row["status_1"],
           row["laneID"]]) for row in rows])
    # the link table: one row per lane, OUT_IDS says which lane it can turn into
    links = link_rows(lane_rows)
    lk = os.path.join(out_dir, u"lane_links.gpkg")
    WRITE.create_feature_layer(
        lk, u"lane_links", u"none",
        ((u"laneID", u"TEXT", 32), (u"DIR", u"TEXT", 4), (u"OUT_IDS", u"TEXT", 254)),
        None,
        [(None, [row["laneID"], row["DIR"], row["OUT_IDS"]]) for row in links])
    return {"FE": fe, "LC": lc, "LC_Boundary": lb, "BP": bp,
            "lane_links": lk}
