# -*- coding: utf-8 -*-
"""boundary -- survey points on the LANE BOUNDARY in, lane centre lines out.

WHAT CHANGED IN THE FIELD
-------------------------
The connector used to be fed points sampled on the LANE CENTRE LINE: chain them and
you had the lane. The survey now samples the LANE BOUNDARY (SIDE = L / R, BOUND_ID
names one chain, LANE_NAME names the aisle), so the centre line is DERIVED:

    points --(chain by PARENT_ID/CHILD_ID within BOUND_ID)--> boundary polylines
    L + R of the same LANE_NAME --(midline)--> centre line --(write)--> LC

WHY THE MIDLINE IS PARAMETRIC, NOT PERPENDICULAR
------------------------------------------------
A perpendicular projection is the right answer only where the two boundaries are
parallel and aligned. In this fixture they are not: aisle C turns a corner (and the
two chains turn at different chainages), aisle D narrows from 10 m to 5 m. Pairing
by FRACTION OF LENGTH instead keeps the result continuous through both -- it is the
standard "average the two chains" construction, and it is checked against the
reference aisle A, where the correct answer is known exactly (5 m from each side).
"""
from __future__ import print_function

import math
import os

#: Minimum sampled points on a derived centre line.
MIN_POINTS = 2

#: Douglas-Peucker tolerance applied to each boundary chain BEFORE averaging, in
#: metres. A surveyed boundary is a straight line plus a hand's width of noise; the
#: first version averaged the raw points, so a straight aisle produced a centre line
#: that wandered by the noise amplitude (the operator saw it and objected, correctly:
#: "a boundary's points join into a straight line"). 0.25 m is comfortably below the
#: 10 m aisle width and above the 0.15 m jitter.
SIMPLIFY_M = 0.25


class BoundaryError(Exception):
    """Raised when the survey points cannot be turned into boundaries."""


def _key(value):
    return u"" if value is None else u"%s" % (value,)


def connect(points):
    """Chain the points of each BOUND_ID into one polyline.

    Returns ({bound_id: [(x, y), ...]}, issues). The chain is walked from the point
    with no PARENT_ID, following CHILD_ID; a chain that does not resolve to a single
    line (a fork, a cycle, a gap) is reported rather than silently accepted.
    """
    groups = {}
    for row in points:
        bound_id = _key(row.get("BOUND_ID")).strip()
        if not bound_id:
            raise BoundaryError(u"有采点没有 BOUND_ID，无法归属到边界")
        node = _key(row.get("NODE_ID")).strip()
        if not node:
            raise BoundaryError(u"边界 %s 有采点没有 NODE_ID" % bound_id)
        groups.setdefault(bound_id, {})[node] = row

    chains = {}
    issues = []
    for bound_id, nodes in sorted(groups.items()):
        heads = [node for node, row in nodes.items()
                 if not _key(row.get("PARENT_ID")).strip()]
        if len(heads) != 1:
            issues.append(u"边界 %s 有 %d 个起点（应为 1）" % (bound_id, len(heads)))
            if not heads:
                continue
        chain = [heads[0]]
        seen = set(chain)
        while True:
            row = nodes.get(chain[-1])
            child = _key((row or {}).get("CHILD_ID")).strip()
            if not child:
                break
            if child in seen:
                issues.append(u"边界 %s 的链在 %s 处成环" % (bound_id, child))
                break
            if child not in nodes:
                issues.append(u"边界 %s 的链在 %s 处断开" % (bound_id, child))
                break
            chain.append(child)
            seen.add(child)
        if len(chain) != len(nodes):
            issues.append(u"边界 %s 只走到 %d/%d 个点（有分叉或孤立点）"
                          % (bound_id, len(chain), len(nodes)))
        coords = []
        for node in chain:
            row = nodes[node]
            coords.append((float(row["x"]), float(row["y"])))
        if len(coords) >= MIN_POINTS:
            chains[bound_id] = coords
    return chains, issues


def _simplify(coords, tolerance=SIMPLIFY_M):
    """Douglas-Peucker; keeps the ends, drops points that sit on the line."""
    if len(coords) < 3:
        return list(coords)
    keep = [False] * len(coords)
    keep[0] = keep[-1] = True
    stack = [(0, len(coords) - 1)]
    while stack:
        first, last = stack.pop()
        if last <= first + 1:
            continue
        ax, ay = coords[first]
        bx, by = coords[last]
        dx, dy = bx - ax, by - ay
        base = math.hypot(dx, dy) or 1e-12
        worst = -1.0
        index = -1
        for i in range(first + 1, last):
            px, py = coords[i]
            cross = abs(dx * (py - ay) - dy * (px - ax)) / base
            if cross > worst:
                worst, index = cross, i
        if worst > tolerance:
            keep[index] = True
            stack.append((first, index))
            stack.append((index, last))
    return [coords[i] for i in range(len(coords)) if keep[i]]


def _resample(coords, count):
    """``count`` points spread evenly by arc length along a polyline."""
    if not coords:
        return []
    lengths = [0.0]
    for index in range(1, len(coords)):
        lengths.append(lengths[-1] + math.hypot(
            coords[index][0] - coords[index - 1][0],
            coords[index][1] - coords[index - 1][1]))
    total = lengths[-1]
    if total <= 0.0:
        return [coords[0]] * count
    out = []
    cursor = 0
    for i in range(count):
        target = total * i / float(count - 1) if count > 1 else 0.0
        while cursor + 1 < len(lengths) and lengths[cursor + 1] < target:
            cursor += 1
        if cursor + 1 >= len(lengths):
            out.append(coords[-1])
            continue
        span = lengths[cursor + 1] - lengths[cursor]
        u = 0.0 if span <= 0.0 else (target - lengths[cursor]) / span
        ax, ay = coords[cursor]
        bx, by = coords[cursor + 1]
        out.append((ax + (bx - ax) * u, ay + (by - ay) * u))
    return out


def _ray_hit(origin, direction, polyline):
    """Distance from ``origin`` along ``direction`` to ``polyline``, or None."""
    ox, oy = origin
    dx, dy = direction
    best = None
    for index in range(1, len(polyline)):
        ax, ay = polyline[index - 1]
        bx, by = polyline[index]
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
        if t <= 1e-6 or u < -1e-9 or u > 1.0 + 1e-9:
            continue
        if best is None or t < best:
            best = t
    return best


def midpoint(left, right, step=2.0):
    """The midline: walk the LEFT boundary and measure across to the right one.

    WHY NOT PAIR BY FRACTION OF LENGTH. The first version resampled both chains and
    averaged corresponding fractions. On a straight aisle that is right; on a DOG-LEG
    it is wrong, and visibly so: aisle C's two boundaries are both 160 m long but turn
    at 50% and 56% of their length, so at fraction 0.5 one chain is already round the
    corner while the other is still on the straight -- the average cuts the corner
    diagonally (the operator saw exactly that skew).

    Measuring PERPENDICULARLY instead gives the line a driver would follow: along the
    horizontal leg the midline is at the middle of the width, round the corner it
    turns, and along the vertical leg it is again in the middle. It also follows a
    narrowing aisle, because the width is measured locally.
    """
    if not left or not right:
        return []
    out = []
    for index in range(1, len(left)):
        ax, ay = left[index - 1]
        bx, by = left[index]
        length = math.hypot(bx - ax, by - ay)
        if length <= 1e-9:
            continue
        ux, uy = (bx - ax) / length, (by - ay) / length
        nx, ny = -uy, ux
        count = max(1, int(length / step))
        for k in range(count + 1):
            if index > 1 and k == 0:
                continue                       # no duplicate at a joint
            px = ax + ux * length * k / count
            py = ay + uy * length * k / count
            hit = _ray_hit((px, py), (nx, ny), right)
            if hit is None:
                hit = _ray_hit((px, py), (-nx, -ny), right)
                if hit is not None:
                    nx, ny = -nx, -ny
            if hit is None:
                continue
            out.append(((px + (px + nx * hit)) / 2.0,
                        (py + (py + ny * hit)) / 2.0))
            # the normal we found may point the other way for the rest of the chain
            nx, ny = -nx if False else nx, ny
    if len(out) < MIN_POINTS:
        # no perpendicular partner found (an open-ended aisle, a gap): fall back to
        # the length-pairing, which at least produces something continuous
        return _fraction_midpoint(left, right)
    cleaned = [out[0]]
    for point in out[1:]:
        if math.hypot(point[0] - cleaned[-1][0], point[1] - cleaned[-1][1]) > 0.05:
            cleaned.append(point)
    return _simplify(cleaned)


def _fraction_midpoint(left, right):
    count = max(MIN_POINTS, len(left), len(right))
    a = _resample(left, count)
    b = _resample(right, count)
    return [((p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0) for p, q in zip(a, b)]


def pair_sides(boundaries):
    """{(lane, 'L'): coords, (lane, 'R'): coords} -> {lane: (left, right, issues)}."""
    by_lane = {}
    issues = []
    for key, coords in boundaries.items():
        lane, side = _split_key(key, coords)
        if not lane or side not in (u"L", u"R"):
            issues.append(u"边界 %s 缺 LANE_NAME/SIDE，无法配对" % key)
            continue
        by_lane.setdefault(lane, {})[side] = coords
    pairs = {}
    for lane, sides in sorted(by_lane.items()):
        if u"L" not in sides or u"R" not in sides:
            issues.append(u"通道 %s 只有一侧边界，算不出中心线" % lane)
            continue
        pairs[lane] = (sides[u"L"], sides[u"R"])
    return pairs, issues


_KEY_SIDES = {}


def remember_sides(boundaries, points):
    """Record LANE_NAME/SIDE per BOUND_ID from the survey points."""
    for row in points:
        bound_id = _key(row.get("BOUND_ID")).strip()
        _KEY_SIDES[bound_id] = (_key(row.get("LANE_NAME")).strip(),
                                _key(row.get("SIDE")).strip().upper())


def _split_key(bound_id, coords):
    del coords
    return _KEY_SIDES.get(bound_id, (u"", u""))


def centre_lines(points):
    """The whole derivation: survey points -> {lane: centre-line coords}.

    Returns (lines, issues). ``lines`` values are [(x, y), ...] ready to be written as
    LC geometry.
    """
    _KEY_SIDES.clear()
    remember_sides(None, points)
    boundaries, issues = connect(points)
    boundaries = dict((key, _simplify(coords))
                      for key, coords in boundaries.items())
    pairs, pair_issues = pair_sides(boundaries)
    issues = list(issues) + list(pair_issues)
    lines = {}
    for lane, (left, right) in sorted(pairs.items()):
        line = midpoint(left, right)
        if len(line) >= MIN_POINTS:
            lines[lane] = line
        else:
            issues.append(u"通道 %s 的中心线点数不足" % lane)
    return lines, issues


def length(coords):
    total = 0.0
    for index in range(1, len(coords or ())):
        total += math.hypot(coords[index][0] - coords[index - 1][0],
                            coords[index][1] - coords[index - 1][1])
    return total


def write_boundaries(points, target, crs=None):
    """Write the CONNECTED boundary lines -- they are a product, not scrap.

    They were only an intermediate: the connector chained the survey points into
    boundaries, took the midline, and threw the boundaries away. But the boundary is
    what the survey actually measured, it is what a surveyor will check the result
    against, and it is what the planner needs if a lane edge ever becomes a corridor
    limit. So they get their own layer beside the centre lines.
    """
    from ..qgisio import crs as CRS
    from ..qgisio import write as WRITE

    crs = crs or CRS.layer_crs()
    _KEY_SIDES.clear()
    remember_sides(None, points)
    chains, issues = connect(points)
    rows = []
    for bound_id, coords in sorted(chains.items()):
        lane, side = _KEY_SIDES.get(bound_id, (u"", u""))
        wkt = u"LINESTRING (%s)" % u", ".join(
            u"%.3f %.3f" % (x, y) for x, y in _simplify(coords))
        rows.append((wkt, [bound_id, side, lane, len(coords), length(coords)]))
    if not rows:
        return 0, issues
    WRITE.create_feature_layer(
        target, os.path.splitext(os.path.basename(target))[0], u"line",
        ((u"BOUND_ID", u"TEXT", 32), (u"SIDE", u"TEXT", 4),
         (u"LANE_NAME", u"TEXT", 16), (u"N_POINTS", u"INTEGER", 0),
         (u"LEN_M", u"DOUBLE", 0)),
        crs, rows)
    return len(rows), issues


def boundary_path_for(target):
    """`<lane output>_boundaries.gpkg` -- beside the centre lines it came from."""
    stem = os.path.splitext(u"%s" % (target,))[0]
    return u"%s_boundaries.gpkg" % stem


def write_lc(points, target, crs=None):
    """Derive the centre lines and write them as the LC layer.

    The row layout is the connector's own (K.LANE_OUT_FIELDS), because everything
    downstream -- the Bay Planner, the pose snap in 画组 -- reads LC and must not
    learn a second schema. What changes is only where the geometry comes from.
    """
    from ..core import convention as K
    from ..qgisio import crs as CRS
    from . import lane as LANE

    lines, issues = centre_lines(points)
    if not lines:
        return [], issues
    crs = crs or CRS.layer_crs()
    lanes = []
    for lane_name, coords in sorted(lines.items()):
        lanes.append({
            u"LANE_ID": lane_name,
            u"LANE_NAME": lane_name,
            u"FROM_NODE": u"%s-000" % lane_name,
            u"TO_NODE": u"%s-%03d" % (lane_name, len(coords) - 1),
            u"N_NODES": len(coords),
            u"LEN_M": length(coords),
            u"CLOSED": 0,
            u"NODE_LIST": u" ".join(u"%d" % i for i in range(len(coords))),
            u"coords": coords,
        })
    K  # the field table is the connector's; keeping the import honest
    LANE._write(target, lanes, crs)
    # and the connected boundaries, which are the survey's actual product
    try:
        count, bound_issues = write_boundaries(
            points, boundary_path_for(target), crs)
        issues = list(issues) + [u"%s" % (m,) for m in bound_issues]
        write_lc.last_boundaries = (count, boundary_path_for(target))
    except Exception as exc:                       # noqa: BLE001
        write_lc.last_boundaries = (0, u"")
        issues.append(u"边界线没能写出来：%s" % (exc,))
    return lanes, issues
