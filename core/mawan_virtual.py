# -*- coding: utf-8 -*-
"""mawan_virtual -- learn the original map virtual=1 routes, without QGIS.

THE IDEA
--------
On the MW map, virtual=0 rows are the real lane centre lines and virtual=1 rows
are the virtual connecting paths the map already carries: they start on a V0
lane end and end on another V0 lane start.  The operator calls them the selected
points and the driven route: the virtual chains are the original map own answer
to "which V0 lane leads to which V0 lane, and from which end".

We do NOT copy the virtual polyline into the planner.  Those lines often turn
with abrupt angles, and Forward Planner is asked to produce a better, straightened
path.  What we take is only the pair of V0 lanes and the side (start/end) at each
end.  That is the part that says which manoeuvre exists; the geometry of the
manoeuvre remains the planner job.

WHY THIS MODULE IS PURE
-----------------------
The extraction is testable on a list of lane dicts.  Reading LC/BP/FE stays in
qgisio.read; this module must not import qgis or arcpy.
"""
from __future__ import division, print_function

import collections
import hashlib
import math

#: A virtual endpoint this close to a V0 lane end is the same point.
#: The map virtual lines are drawn to touch the V0 end exactly; 1.0 m keeps
#: survey rounding while staying far below a lane width (3.6 m).
V1_JOIN_M = 1.0

#: The widest tolerance still accepted as a direct V0->V0 route.  A match here
#: is a medium-confidence route: the virtual line was trimmed/short or the V0
#: endpoint is not drawn exactly.  It is never silently promoted to high.
V1_MAX_JOIN_M = 3.0

#: A route at/above this confidence is enabled by default when it is E->S and
#: OPEN.  Non-E->S, CLOSE, ambiguous, interior and abnormal-turn routes are
#: written disabled for review.
V1_MIN_CONFIDENCE = 0.8

#: The virtual line own maximum turn is evidence, not a rule.  A 90-degree
#: connector is ordinary; a near-reversal usually means a duplicate/reversed
#: drawing, so it drops to review rather than being trusted.
V1_MAX_TURN_WARN_DEG = 120.0

#: A virtual route whose first/last segment does not agree with the V0 lane
#: travel heading is probably anchored at the wrong end of a shared mouth.
#: 45 degrees admits a curving connector and rejects a reverse/mis-sided one.
V1_HEADING_WARN_DEG = 45.0

SIDE_START = u"S"
SIDE_END = u"E"

_OPEN = u"OPEN"
_CLOSE = u"CLOSE"


def _text(value):
    if value is None:
        return u""
    if isinstance(value, bytes):
        value = value.decode("utf-8", "replace")
    out = (u"%s" % (value,)).strip()
    if out.upper() in (u"NULL", u"NONE", u"<NULL>"):
        return u""
    return out


def _points(row):
    out = []
    for point in (row or {}).get("pts") or ():
        try:
            out.append((float(point[0]), float(point[1])))
        except (TypeError, ValueError, IndexError):
            continue
    return out


def _length(pts):
    total = 0.0
    for i in range(1, len(pts)):
        total += math.hypot(pts[i][0] - pts[i - 1][0],
                            pts[i][1] - pts[i - 1][1])
    return total


def _max_turn_deg(pts):
    """Largest heading change between consecutive non-degenerate segments."""
    best = 0.0
    previous = None
    for i in range(1, len(pts)):
        dx = pts[i][0] - pts[i - 1][0]
        dy = pts[i][1] - pts[i - 1][1]
        if abs(dx) < 1e-12 and abs(dy) < 1e-12:
            continue
        heading = math.atan2(dy, dx)
        if previous is not None:
            delta = abs((heading - previous + math.pi) % (2.0 * math.pi)
                        - math.pi)
            if delta > best:
                best = delta
        previous = heading
    return math.degrees(best)


def _heading(pts, at_end):
    """Heading of the first/last non-degenerate segment, radians."""
    if not pts or len(pts) < 2:
        return None
    pairs = ((pts[-2], pts[-1]) if at_end else (pts[0], pts[1]))
    a, b = pairs
    if abs(b[0] - a[0]) < 1e-12 and abs(b[1] - a[1]) < 1e-12:
        if at_end:
            for i in range(len(pts) - 1, 1, -1):
                a, b = pts[i - 1], pts[i]
                if abs(b[0] - a[0]) > 1e-12 or abs(b[1] - a[1]) > 1e-12:
                    break
        else:
            for i in range(1, len(pts)):
                a, b = pts[i - 1], pts[i]
                if abs(b[0] - a[0]) > 1e-12 or abs(b[1] - a[1]) > 1e-12:
                    break
    if abs(b[0] - a[0]) < 1e-12 and abs(b[1] - a[1]) < 1e-12:
        return None
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _angle_diff_deg(a, b):
    if a is None or b is None:
        return None
    return abs(math.degrees((b - a + math.pi) % (2.0 * math.pi) - math.pi))


def _is_reverse(lane):
    direction = _text((lane or {}).get("direction")).upper()
    reverse = _text((lane or {}).get("reverse")).upper()
    return (direction in (u"BACKWARD", u"REVERSE", u"R")
            or reverse in (u"1", u"TRUE", u"YES", u"R", u"REVERSE"))


def _travel_heading(lane, side):
    """Heading of traffic at the lane's physical start/end.

    The endpoint side here is the raw S/E side of the polyline, because that is
    what the V1 line actually touches.  When the lane is marked reverse, the
    traffic direction at that physical end is the opposite of the drawing
    direction.
    """
    pts = lane.get("pts") or ()
    raw_start = _heading(pts, False)
    raw_end = _heading(pts, True)
    if raw_start is None or raw_end is None:
        return None
    if _is_reverse(lane):
        return (raw_end + math.pi) if side == SIDE_START else (raw_start + math.pi)
    return raw_start if side == SIDE_START else raw_end


def _endpoint_candidates(point, lanes, tolerance, desired_heading=None,
                         prefer_side=None):
    """Every V0 endpoint within tolerance, best first.

    A junction often has several V0 lanes starting/ending at the same point.
    Distance alone then picks a parallel lane and invents a route.  The V1
    line's own first/last heading is the strongest disambiguator: at a shared
    mouth the lane leaving in that direction is the intended one.  Side
    (E for a source, S for a target) is a soft preference, not a hard filter,
    because a few genuine routes use the other side.
    """
    out = []
    for lane in lanes:
        pts = lane.get("pts") or ()
        if len(pts) < 2:
            continue
        for side, p in ((SIDE_START, pts[0]), (SIDE_END, pts[-1])):
            distance = math.hypot(point[0] - p[0], point[1] - p[1])
            if distance > tolerance:
                continue
            travel = _travel_heading(lane, side)
            heading_diff = _angle_diff_deg(desired_heading, travel)
            side_penalty = 0.0
            if prefer_side and side != prefer_side:
                side_penalty = 45.0
            score = distance * 2.0 + side_penalty
            if heading_diff is not None:
                score += heading_diff
            out.append({
                u"lane": lane,
                u"laneID": _text(lane.get("laneID")),
                u"side": side,
                u"point": (p[0], p[1]),
                u"distance": distance,
                u"heading_diff": heading_diff,
                u"score": score,
            })
    out.sort(key=lambda item: (item[u"score"], item[u"distance"],
                               item[u"laneID"], item[u"side"]))
    return out


def _project_on_lane(point, lane):
    """(distance, foot) to the nearest point on a V0 polyline, or None."""
    pts = lane.get("pts") or ()
    best = None
    for i in range(1, len(pts)):
        ax, ay = pts[i - 1]
        bx, by = pts[i]
        vx, vy = bx - ax, by - ay
        length2 = vx * vx + vy * vy
        if length2 <= 1e-12:
            continue
        t = ((point[0] - ax) * vx + (point[1] - ay) * vy) / length2
        t = max(0.0, min(1.0, t))
        fx, fy = ax + t * vx, ay + t * vy
        distance = math.hypot(point[0] - fx, point[1] - fy)
        if best is None or distance < best[0]:
            best = (distance, (fx, fy))
    return best


def _interior_candidate(point, lanes, tolerance):
    """Nearest V0 lane interior within tolerance, for diagnostics only."""
    best = None
    for lane in lanes:
        projected = _project_on_lane(point, lane)
        if projected is None:
            continue
        distance = projected[0]
        if distance <= tolerance and (best is None or distance < best[0]):
            best = (distance, lane, projected[1])
    if best is None:
        return None
    return {
        u"lane": best[1],
        u"laneID": _text(best[1].get("laneID")),
        u"side": u"",
        u"point": best[2],
        u"distance": best[0],
        u"interior": True,
    }


def _route_confidence(src_distance, dst_distance, src_side, dst_side,
                      status, max_turn_deg, ambiguous, interior,
                      src_heading_diff=None, dst_heading_diff=None):
    """A deliberately conservative score for one V1 line.

    1.0 is only for the ordinary case: both ends on V0 ends, source E ->
    target S, OPEN, no ambiguity, no abnormal turn.  Everything the map data
    cannot prove is moved into the disabled/review band.
    """
    worst = max(float(src_distance), float(dst_distance))
    score = 0.4
    if worst <= 0.5:
        score = 1.0
    elif worst <= 1.0:
        score = 0.9
    elif worst <= V1_MAX_JOIN_M:
        score = 0.6

    if status != _OPEN:
        score = min(score, 0.4)
    if src_side != SIDE_END or dst_side != SIDE_START:
        score = min(score, 0.6)
    if interior:
        score = min(score, 0.5)
    if ambiguous:
        score = min(score, 0.5)
    if max_turn_deg > V1_MAX_TURN_WARN_DEG:
        score = min(score, 0.6)
    for diff in (src_heading_diff, dst_heading_diff):
        if diff is not None and diff > V1_HEADING_WARN_DEG:
            score = min(score, 0.6)
    return round(score, 3)


def _route_enabled(route, min_confidence):
    return bool(
        route[u"status"] == _OPEN
        and route[u"src_side"] == SIDE_END
        and route[u"dst_side"] == SIDE_START
        and route[u"confidence"] >= float(min_confidence)
        and not route.get(u"ambiguous")
        and not route.get(u"interior")
        and route.get(u"max_turn", 0.0) <= V1_MAX_TURN_WARN_DEG
        and (route.get(u"src_heading_diff") is None
             or route.get(u"src_heading_diff") <= V1_HEADING_WARN_DEG)
        and (route.get(u"dst_heading_diff") is None
             or route.get(u"dst_heading_diff") <= V1_HEADING_WARN_DEG)
    )


def route_key(route):
    base = u"%s>%s#%s>%s" % (
        _text(route.get(u"src")), _text(route.get(u"dst")),
        _text(route.get(u"src_side")) or u"?",
        _text(route.get(u"dst_side")) or u"?")
    if len(base) <= 64:
        return base
    digest = hashlib.md5(base.encode("utf-8")).hexdigest()[:8]
    return u"%s:%s" % (base[:55], digest)


def chain_routes(routes, min_connector_m=20.0, max_depth=2):
    """Compose short connector edges into the manoeuvre they really are.

    M0022 has one V1 edge of 8.81 m to lane 3566...; that lane then has six
    left-turn edges to M0011..M0016.  Learned as separate pairs, the first edge
    becomes a standalone "lane change" push point.  The intended manoeuvre is
    M0022 -> 3566... -> M001x, so compose the connector with each outgoing edge
    and disable the connector itself when a composed route exists.

    Only direct edges are input; max_depth is kept for callers/reporting and
    this slice composes one intermediate lane.  Manual rules are not touched.
    """
    routes = [dict(route) for route in (routes or ())]
    by_src = {}
    for route in routes:
        by_src.setdefault(_text(route.get(u"src")), []).append(route)
    direct_keys = set(route_key(route) for route in routes)
    connectors = []
    for route in routes:
        if not route.get(u"enabled"):
            continue
        if float(route.get(u"path_len") or 0.0) >= float(min_connector_m):
            continue
        if not by_src.get(_text(route.get(u"dst"))):
            continue
        connectors.append(route)

    chains = []
    chain_keys = set()
    created_by = {}
    for first in connectors:
        middle = _text(first.get(u"dst"))
        for second in by_src.get(middle, ()):
            if not second.get(u"enabled"):
                continue
            if _text(second.get(u"dst")) == _text(first.get(u"src")):
                continue
            status = (u"OPEN" if first.get(u"status") == u"OPEN"
                      and second.get(u"status") == u"OPEN" else u"MIXED")
            chain = {
                u"src": _text(first.get(u"src")),
                u"dst": _text(second.get(u"dst")),
                u"src_side": _text(first.get(u"src_side")),
                u"dst_side": _text(second.get(u"dst_side")),
                u"v1_ids": (list(first.get(u"v1_ids") or ())
                            + list(second.get(u"v1_ids") or ())),
                u"v1_count": (int(first.get(u"v1_count") or 1)
                              + int(second.get(u"v1_count") or 1)),
                u"status": status,
                u"path_len": (float(first.get(u"path_len") or 0.0)
                              + float(second.get(u"path_len") or 0.0)),
                u"max_turn": max(float(first.get(u"max_turn") or 0.0),
                                 float(second.get(u"max_turn") or 0.0)),
                u"confidence": min(float(first.get(u"confidence") or 0.0),
                                   float(second.get(u"confidence") or 0.0)),
                u"src_distance": first.get(u"src_distance"),
                u"dst_distance": second.get(u"dst_distance"),
                u"src_heading_diff": first.get(u"src_heading_diff"),
                u"dst_heading_diff": second.get(u"dst_heading_diff"),
                u"ambiguous": bool(first.get(u"ambiguous"))
                             or bool(second.get(u"ambiguous")),
                u"interior": False,
                u"variants": 1,
                u"enabled": bool(first.get(u"enabled")) and bool(second.get(u"enabled")),
                u"note": u"chain via %s" % middle,
                u"chain": [first.get(u"route_id") or route_key(first),
                           second.get(u"route_id") or route_key(second)],
                u"guide": (list(first.get(u"guide") or ())
                            + list(second.get(u"guide") or ())),
            }
            key = route_key(chain)
            if key in direct_keys or key in chain_keys:
                continue
            chain[u"route_id"] = key
            chain_keys.add(key)
            chains.append(chain)
            created_by[id(first)] = created_by.get(id(first), 0) + 1

    disabled = 0
    for first in connectors:
        if created_by.get(id(first)):
            first[u"enabled"] = False
            first[u"note"] = (u"intermediate connector; chained to %d target(s)"
                              % created_by[id(first)])
            disabled += 1

    stats = {u"connectors": len(connectors), u"chains": len(chains),
             u"disabled_connectors": disabled, u"max_depth": max_depth}
    return routes + chains, stats


def _merge_variants(items):
    """Collapse the same V0 pair/sides into one route with evidence."""
    best = max(items, key=lambda item: float(item.get(u"confidence") or 0.0))
    v1_ids = []
    for item in items:
        for lane_id in item.get(u"v1_ids") or ():
            if lane_id not in v1_ids:
                v1_ids.append(lane_id)
    statuses = set(item[u"status"] for item in items)
    if statuses == set([_OPEN]):
        status = _OPEN
    elif statuses == set([_CLOSE]):
        status = _CLOSE
    else:
        status = u"MIXED"
    lengths = sorted(float(item.get(u"path_len") or 0.0) for item in items)
    turns = [float(item.get(u"max_turn") or 0.0) for item in items]
    merged = dict(best)
    merged[u"v1_ids"] = v1_ids
    merged[u"v1_count"] = len(v1_ids) or len(items)
    merged[u"path_len"] = lengths[len(lengths) // 2]
    merged[u"max_turn"] = max(turns) if turns else 0.0
    merged[u"status"] = status
    merged[u"variants"] = len(items)
    merged[u"guide"] = list(best.get(u"guide") or ())
    merged[u"confidence"] = max(float(item.get(u"confidence") or 0.0)
                                for item in items)
    merged[u"ambiguous"] = any(bool(item.get(u"ambiguous")) for item in items)
    merged[u"interior"] = any(bool(item.get(u"interior")) for item in items)
    merged[u"enabled"] = any(bool(item.get(u"enabled")) for item in items)
    return merged


def extract(lanes_raw, join_m=None, min_confidence=None,
            max_turn_warn_deg=None):
    """Extract direct V0->V0 routes from the map virtual=1 lines.

    lanes_raw is the list qgisio.read.read_mawan_lanes produces: the same
    fields as LC plus a plain pts list.  Returns a dict of routes,
    diagnostics and counts.  No file, no QGIS.

    Only V1 lines whose BOTH endpoints land on a V0 lane end are direct routes.
    A V1 line that ends on another V1 line (a chain) or in the middle of a V0
    line is reported, not guessed.  Those are the Phase-3 chain work.
    """
    join_m = V1_JOIN_M if join_m is None else float(join_m)
    min_confidence = (V1_MIN_CONFIDENCE if min_confidence is None
                      else float(min_confidence))
    turn_warn = (V1_MAX_TURN_WARN_DEG if max_turn_warn_deg is None
                 else float(max_turn_warn_deg))

    lanes = []
    for raw in lanes_raw or ():
        lane = dict(raw or {})
        lane[u"pts"] = _points(lane)
        if len(lane[u"pts"]) < 2:
            continue
        lane[u"laneID"] = _text(lane.get("laneID"))
        lane[u"virtual"] = _text(lane.get("virtual"))
        lane[u"status"] = _text(lane.get("status")).upper()
        lanes.append(lane)

    v0 = [lane for lane in lanes if lane[u"virtual"] == u"0"]
    v1 = [lane for lane in lanes if lane[u"virtual"] == u"1"]

    stats = {
        u"total": len(lanes), u"v0": len(v0), u"v1": len(v1),
        u"v1_endpoints": 0, u"endpoint_matches": 0, u"interior": 0,
        u"no_v0": 0, u"ambiguous_endpoints": 0, u"v1_short": 0,
        u"direct": 0, u"unique": 0, u"enabled": 0, u"disabled": 0,
        u"open": 0, u"close": 0, u"mixed": 0, u"duplicate_pairs": 0,
        u"side_counts": {}, u"confidence_counts": {}, u"abnormal_turn": 0,
    }
    side_counts = collections.Counter()
    confidence_counts = collections.Counter()
    direct = []
    diagnostics = []

    for lane in v1:
        pts = lane[u"pts"]
        if len(pts) < 2:
            stats[u"v1_short"] += 1
            diagnostics.append({u"kind": u"SHORT_V1", u"v1": lane[u"laneID"],
                                u"note": u"fewer than two points"})
            continue
        start, end = pts[0], pts[-1]
        stats[u"v1_endpoints"] += 2
        start_heading = _heading(pts, False)
        end_heading = _heading(pts, True)
        src_candidates = _endpoint_candidates(
            start, v0, join_m, desired_heading=start_heading,
            prefer_side=SIDE_END)
        dst_candidates = _endpoint_candidates(
            end, v0, join_m, desired_heading=end_heading,
            prefer_side=SIDE_START)

        interior = False
        if not src_candidates:
            found = _interior_candidate(start, v0, join_m)
            if found is not None:
                interior = True
                stats[u"interior"] += 1
                diagnostics.append({u"kind": u"INTERIOR_START",
                                    u"v1": lane[u"laneID"],
                                    u"lane": found[u"laneID"],
                                    u"distance": round(found[u"distance"], 3)})
        if not dst_candidates:
            found = _interior_candidate(end, v0, join_m)
            if found is not None:
                interior = True
                stats[u"interior"] += 1
                diagnostics.append({u"kind": u"INTERIOR_END",
                                    u"v1": lane[u"laneID"],
                                    u"lane": found[u"laneID"],
                                    u"distance": round(found[u"distance"], 3)})

        if interior or not src_candidates or not dst_candidates:
            stats[u"no_v0"] += 1
            if not interior:
                diagnostics.append({u"kind": u"NO_V0", u"v1": lane[u"laneID"],
                                    u"note": u"an endpoint is not within %s m "
                                             u"of a V0 lane end" % join_m})
            continue

        src = src_candidates[0]
        dst = dst_candidates[0]
        # A shared junction mouth always has several candidate lanes.  It is
        # only truly ambiguous when the runner-up is close in score; the
        # heading disambiguation is allowed to settle the ordinary case.
        src_ambiguous = False
        src_distinct = [item for item in src_candidates
                        if item[u"laneID"] != src[u"laneID"]]
        if src_distinct:
            src_ambiguous = (src_distinct[0][u"score"] - src[u"score"]) < 5.0
        dst_ambiguous = False
        dst_distinct = [item for item in dst_candidates
                        if item[u"laneID"] != dst[u"laneID"]]
        if dst_distinct:
            dst_ambiguous = (dst_distinct[0][u"score"] - dst[u"score"]) < 5.0
        ambiguous = src_ambiguous or dst_ambiguous
        if ambiguous:
            stats[u"ambiguous_endpoints"] += 1
            diagnostics.append({u"kind": u"AMBIGUOUS_ENDPOINT",
                                u"v1": lane[u"laneID"],
                                u"src_candidates": [item[u"laneID"]
                                                    for item in src_candidates],
                                u"dst_candidates": [item[u"laneID"]
                                                    for item in dst_candidates]})
        stats[u"endpoint_matches"] += 2
        max_turn = _max_turn_deg(pts)
        if max_turn > turn_warn:
            stats[u"abnormal_turn"] += 1
        status = lane[u"status"] or _OPEN
        src_heading_diff = src.get(u"heading_diff")
        dst_heading_diff = dst.get(u"heading_diff")
        start_h = _heading(pts, False)
        end_h = _heading(pts, True)
        uturn = (_angle_diff_deg(start_h, end_h) or 0.0) > 150.0
        confidence = _route_confidence(
            src[u"distance"], dst[u"distance"], src[u"side"], dst[u"side"],
            status, max_turn, ambiguous, interior, src_heading_diff,
            dst_heading_diff)
        route = {
            u"src": src[u"laneID"], u"dst": dst[u"laneID"],
            u"src_side": src[u"side"], u"dst_side": dst[u"side"],
            u"v1_ids": [lane[u"laneID"]], u"v1_count": 1, u"status": status,
            u"path_len": round(_length(pts), 3),
            u"max_turn": round(max_turn, 3), u"confidence": confidence,
            u"src_distance": round(src[u"distance"], 3),
            u"dst_distance": round(dst[u"distance"], 3),
            u"src_heading_diff": (None if src_heading_diff is None
                                  else round(src_heading_diff, 3)),
            u"dst_heading_diff": (None if dst_heading_diff is None
                                  else round(dst_heading_diff, 3)),
            u"ambiguous": ambiguous, u"interior": False, u"variants": 1,
            u"enabled": False, u"note": u"",
            u"guide": (list(pts) if uturn else []), u"uturn": uturn,
        }
        route[u"enabled"] = _route_enabled(route, min_confidence)
        direct.append(route)
        side_counts[u"%s>%s" % (src[u"side"], dst[u"side"])] += 1
        confidence_counts[u"%.1f" % confidence] += 1

    stats[u"direct"] = len(direct)

    by_key = collections.OrderedDict()
    for route in direct:
        by_key.setdefault(route_key(route), []).append(route)
    routes = []
    for key in sorted(by_key):
        variants = by_key[key]
        merged = _merge_variants(variants)
        merged[u"route_id"] = key
        if len(variants) > 1:
            stats[u"duplicate_pairs"] += 1
            merged[u"note"] = (u"%d virtual variants; kept the best confidence"
                               % len(variants))
        routes.append(merged)

    stats[u"unique"] = len(routes)
    stats[u"enabled"] = sum(1 for route in routes if route[u"enabled"])
    stats[u"disabled"] = len(routes) - stats[u"enabled"]
    for route in routes:
        key = route[u"status"].lower()
        stats[key] = stats.get(key, 0) + 1
    stats[u"side_counts"] = dict(sorted(side_counts.items()))
    stats[u"confidence_counts"] = dict(sorted(confidence_counts.items()))

    return {
        u"routes": routes, u"v0": v0, u"v1": v1, u"stats": stats,
        u"diagnostics": diagnostics, u"join_m": join_m,
        u"min_confidence": min_confidence,
    }


def route_pairs(routes, enabled_only=False):
    """set((src,dst)) for quick diffing; sides are intentionally ignored."""
    out = set()
    for route in routes or ():
        if enabled_only and not route.get(u"enabled"):
            continue
        out.add((_text(route.get(u"src")), _text(route.get(u"dst"))))
    return out


def diff_groups(routes, groups):
    """Compare the current MW group pairs with the virtual routes.

    This is evidence, not a verdict: a V0 pair may be absent from V1 and still
    be a real bay/edge manoeuvre, and a V1 pair may be an alternative or an
    obsolete drawing.  The report separates start/bay and keeps both sides of
    the difference so the operator reviews a short list instead of 593 rows.
    """
    route_map = {}
    for route in routes or ():
        pair = (_text(route.get(u"src")), _text(route.get(u"dst")))
        route_map.setdefault(pair, []).append(route)
    group_pairs = set()
    supported = []
    unsupported = []
    no_lane = []
    for group in groups or ():
        src = _text((group or {}).get(u"src"))
        dst = _text((group or {}).get(u"dst"))
        if not src or not dst:
            no_lane.append(group)
            continue
        pair = (src, dst)
        group_pairs.add(pair)
        matched = route_map.get(pair)
        if matched:
            best = sorted(matched, key=lambda item: (
                not item.get(u"enabled"), -float(item.get(u"confidence") or 0)))
            supported.append({u"group": group, u"route": best[0]})
        else:
            unsupported.append(group)
    missing = []
    for pair in sorted(route_map):
        if pair in group_pairs:
            continue
        matched = route_map[pair]
        best = sorted(matched, key=lambda item: (
            not item.get(u"enabled"), -float(item.get(u"confidence") or 0)))
        missing.append(best[0])

    def _kind(group):
        return _text((group or {}).get(u"kind"))

    def _has_bay(group):
        return bool((group or {}).get(u"target_has_bay"))

    stats = {
        u"groups": len(groups or ()), u"group_pairs": len(group_pairs),
        u"route_pairs": len(route_map), u"supported": len(supported),
        u"unsupported": len(unsupported), u"missing": len(missing),
        u"no_lane": len(no_lane),
        u"supported_bay": sum(1 for item in supported
                              if _has_bay(item[u"group"])),
        u"unsupported_bay": sum(1 for group in unsupported if _has_bay(group)),
        u"supported_start": sum(1 for item in supported
                                if _kind(item[u"group"]) == u"start"),
        u"unsupported_start": sum(1 for group in unsupported
                                  if _kind(group) == u"start"),
        u"disabled_routes": sum(1 for route in routes or ()
                                if not route.get(u"enabled")),
    }
    return {
        u"supported": supported, u"unsupported": unsupported,
        u"missing": missing, u"no_lane": no_lane, u"stats": stats,
    }


def enabled_route_map(routes):
    out = {}
    for route in routes or ():
        if not route.get(u"enabled"):
            continue
        out[(route.get(u"src"), route.get(u"dst"))] = route
    return out
