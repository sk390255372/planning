# -*- coding: utf-8 -*-
"""Infer bay-entry / bay-exit poses from the known bay goal or start.

This is the V16 rule the operator described:

  * ENTRY: the first/second bay pose is known.  On every upper TOP road, find
    one start pose that lies UPSTREAM on that one-way road, so the rig drives
    along the road and turns left (westbound lane) or right (eastbound lane)
    into the known bay goal.
  * EXIT: the last bay pose is known.  On every lower LOW road, find one goal
    pose DOWNSTREAM on that one-way road; the rig leaves the last bay and
    merges in the road's travel direction.

"Upstream"/"downstream" is what enforces the one-way rule.  A candidate is
not allowed on the wrong side of the bay.  The stand-off is the existing
Bay Planner preference (23 m); a later cost search can move the point inside
that upstream window, but it may never cross to the wrong side.

The module is pure Python 2.7 (no arcpy), so it can be tested on fixtures.
"""
from __future__ import division, print_function, unicode_literals

import math

from . import bay_core as C

#: V16 upper roads, in the operator's lane order 1..6.
TOP_WEST = ("TOP277", "TOP280", "TOP284")   # lanes 1-3, westbound
TOP_EAST = ("TOP287", "TOP291", "TOP294")   # lanes 4-6, eastbound
TOP_ORDER = TOP_WEST + TOP_EAST

#: V16 lower roads, all eastbound as confirmed by the operator.
LOW_EAST = ("LOW40", "LOW44", "LOW47", "LOW51", "LOW54")

#: Stand-off is a preference; the hard constraint is the trailer stays on the
#: lane (TRAILER_BEHIND_M).  The V16 roads are long enough for 23 m.
DEFAULT_STANDOFF_M = 23.0
DEFAULT_GOAL_INTO_M = 23.0


def _norm_deg(rad):
    return (math.degrees(rad) + 180.0) % 360.0 - 180.0


def turn_of(start, end):
    """Signed turn: positive = left, negative = right (degrees)."""
    try:
        d = (float(end[2]) - float(start[2]) + math.pi) % (2.0 * math.pi) - math.pi
        return _norm_deg(d)
    except (TypeError, ValueError, IndexError):
        return None


def turn_label(deg):
    if deg is None:
        return u"?"
    if deg > 15.0:
        return u"左转"
    if deg < -15.0:
        return u"右转"
    return u"直行"


def pose_upstream(lane, point, standoff=DEFAULT_STANDOFF_M):
    """A start pose on `lane`, before its nearest point to `point`.

    Because arc_length_of_projection() and pose_along() both honour the lane's
    DIR, `s - standoff` is always upstream in the DRIVE direction.  That is the
    one-way rule: a westbound lane gets its start EAST of the bay, an eastbound
    lane gets it WEST of the bay.
    """
    s = C.arc_length_of_projection(lane, point)
    if s is None:
        return None
    usable = s - C.TRAILER_BEHIND_M
    if usable <= 0.0:
        return None
    return C.pose_along(lane, s - min(float(standoff), usable))


def pose_downstream(lane, point, into=DEFAULT_GOAL_INTO_M):
    """A goal pose on `lane`, after its nearest point to `point`."""
    s = C.arc_length_of_projection(lane, point)
    if s is None:
        return None
    p = C.pose_along(lane, s + float(into))
    if p is None:
        p = C.pose_along(lane, s + C.GOAL_MIN_INTO_M)
    return p


def _bay_points_by_row(bays):
    out = {}
    for b in bays:
        row = (b.get("row") or u"").strip()
        if not row:
            continue
        out.setdefault(row, []).append(b)
    for row in out:
        out[row].sort(key=lambda b: (b.get("seq") is None,
                                     b.get("seq") if b.get("seq") is not None else 0))
    return out


def _lane_length(lane):
    pts = lane.get("pts") or []
    return sum(math.hypot(pts[i][0] - pts[i - 1][0],
                          pts[i][1] - pts[i - 1][1])
               for i in range(1, len(pts)))


def _seg_cross(a, b, c, d):
    def ori(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = ori(a, b, c), ori(a, b, d), ori(c, d, a), ori(c, d, b)
    if o1 == 0 or o2 == 0 or o3 == 0 or o4 == 0:
        return False
    return (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0)


def _bezier(start, end, samples=18):
    """Cheap smooth reference path; planner still does the real trajectory."""
    x0, y0, h0 = start
    x1, y1, h1 = end
    d = max(6.0, min(40.0, math.hypot(x1 - x0, y1 - y0) / 2.5))
    c1 = (x0 + d * math.cos(h0), y0 + d * math.sin(h0))
    c2 = (x1 - d * math.cos(h1), y1 - d * math.sin(h1))
    out = []
    for i in range(samples + 1):
        t = i / float(samples)
        u = 1.0 - t
        out.append((u ** 3 * x0 + 3 * u * u * t * c1[0] +
                    3 * u * t * t * c2[0] + t ** 3 * x1,
                    u ** 3 * y0 + 3 * u * u * t * c1[1] +
                    3 * u * t * t * c2[1] + t ** 3 * y1))
    return out


def _path_score(path, lanes, skip_codes):
    """(length, max_turn, borrowed_lane_count)."""
    if len(path) < 2:
        return 1.0e9, 9.9, 99
    length = 0.0
    max_turn = 0.0
    prev = None
    for i in range(1, len(path)):
        dx = path[i][0] - path[i - 1][0]
        dy = path[i][1] - path[i - 1][1]
        seg = math.hypot(dx, dy)
        length += seg
        if seg > 1e-9:
            h = math.atan2(dy, dx)
            if prev is not None:
                turn = abs((h - prev + math.pi) % (2.0 * math.pi) - math.pi)
                if turn > max_turn:
                    max_turn = turn
            prev = h
    borrowed = set()
    for i in range(1, len(path)):
        a, b = path[i - 1], path[i]
        for code, lane in lanes.items():
            if code in skip_codes:
                continue
            pts = lane.get("pts") or []
            for j in range(1, len(pts)):
                if _seg_cross(a, b, pts[j - 1], pts[j]):
                    borrowed.add(code)
                    break
    return length, max_turn, len(borrowed)


def _offsets(max_offset):
    out = [x for x in (18, 22, 26, 30, 34, 38, 44, 50, 58)
           if x <= max_offset - 0.5]
    if max_offset > 2.0:
        out.append(round(max_offset, 1))
    return sorted(set(out), reverse=True)


def _pick_start(lane, goal, lanes, standoff):
    s = C.arc_length_of_projection(lane, goal)
    if s is None:
        return None, None
    usable = s - C.TRAILER_BEHIND_M
    if usable <= 0.5:
        return None, None
    cands = _offsets(min(usable, 70.0))
    best = None
    for off in cands:
        start = C.pose_along(lane, s - off)
        if start is None:
            continue
        length, turn, borrow = _path_score(
            _bezier(start, goal), lanes, set([lane.get("code")]))
        # Borrowing is the primary objective; among equal-borrow candidates
        # prefer the human-like 23 m stand-off, then lower curvature, then
        # shorter path.  A pure length sum picked the 10 m candidate almost
        # everywhere, which is a tighter turn than a human would set up.
        cand = (borrow, abs(off - 23.0), turn, length, -off, start)
        if best is None or cand[:4] < best[:4]:
            best = cand
    if best is None:
        start = pose_upstream(lane, goal, standoff)
        return start, ({u"standoff": standoff, u"borrow": None,
                        u"curve": None, u"cost": None, u"candidates": 0}
                       if start else None)
    return best[5], {u"standoff": -best[4], u"borrow": best[0],
                     u"curve": best[2], u"cost": best[1],
                     u"candidates": len(cands)}


def _pick_goal(lane, start, lanes, goal_into):
    s = C.arc_length_of_projection(lane, (start[0], start[1]))
    if s is None:
        return None, None
    remaining = _lane_length(lane) - s
    if remaining <= 0.5:
        return None, None
    cands = _offsets(min(remaining, 70.0))
    best = None
    for off in cands:
        goal = C.pose_along(lane, s + off)
        if goal is None:
            continue
        length, turn, borrow = _path_score(
            _bezier(start, goal), lanes, set([lane.get("code")]))
        cand = (borrow, abs(off - 23.0), turn, length, -off, goal)
        if best is None or cand[:4] < best[:4]:
            best = cand
    if best is None:
        goal = pose_downstream(lane, (start[0], start[1]), goal_into)
        return goal, ({u"standoff": goal_into, u"borrow": None,
                       u"curve": None, u"cost": None, u"candidates": 0}
                      if goal else None)
    return best[5], {u"standoff": -best[4], u"borrow": best[0],
                     u"curve": best[2], u"cost": best[1],
                     u"candidates": len(cands)}


def infer_row(lanes, bays, row, standoff=DEFAULT_STANDOFF_M,
              goal_into=DEFAULT_GOAL_INTO_M):
    """Return (groups, skipped) for one bay row.

    group = {src, dst, case, start, end, bay_row, seq, turn, turn_label,
             kind, lane_order, cold_start}
    """
    groups, skipped = [], []
    pts = _bay_points_by_row(bays).get(row) or []
    if len(pts) < 2:
        skipped.append((u"-", u"-", u"-", u"row %s has <2 points" % row))
        return groups, skipped
    first, second, last = pts[0], pts[1], pts[-1]
    if not first.get("pt") or not second.get("pt") or not last.get("pt"):
        skipped.append((u"-", u"-", u"-", u"row %s missing point geometry" % row))
        return groups, skipped
    bay_lane = (first.get("lane_id") or u"").strip()
    if not bay_lane:
        skipped.append((u"-", u"-", u"-", u"row %s has no LANE_CODE" % row))
        return groups, skipped

    top_codes = [c for c in TOP_ORDER if c in lanes]
    if len(top_codes) != 6:
        skipped.append((u"-", u"-", u"-",
                        u"V16 expected 6 TOP lanes, found %d" % len(top_codes)))

    # --- ENTRY: known bay goal -> a start on each TOP road -----------------
    for order, code in enumerate(top_codes, 1):
        lane = lanes[code]
        # make the operator's one-way direction explicit
        lane["dir"] = C.DIR_REVERSE if code in TOP_WEST else C.DIR_FORWARD
        for case, b in ((u"head", first), (u"second", second)):
            if b.get("heading") is None:
                skipped.append((code, bay_lane, case,
                                u"%s SEQ %s has no HEADING"
                                % (row, b.get("seq"))))
                continue
            end = (float(b["pt"][0]), float(b["pt"][1]), float(b["heading"]))
            start, meta = _pick_start(lane, end, lanes, standoff)
            if start is None:
                skipped.append((code, bay_lane, case,
                                u"%s cannot hold a %.0f m stand-off"
                                % (code, standoff)))
                continue
            deg = turn_of(start, end)
            groups.append({
                "src": code, "dst": bay_lane, "case": case,
                "start": start, "end": end, "bay_row": row,
                "seq": b.get("seq"), "turn": deg,
                "turn_label": turn_label(deg), "kind": u"entry",
                "lane_order": order, "infer": True, "choose": meta,
            })

    # --- EXIT: known last bay start -> a goal on each LOW road ------------
    start = (float(last["pt"][0]), float(last["pt"][1]),
             float(last["heading"]))
    for order, code in enumerate([c for c in LOW_EAST if c in lanes], 1):
        lane = lanes[code]
        lane["dir"] = C.DIR_FORWARD             # all LOW are eastbound
        end, meta = _pick_goal(lane, start, lanes, goal_into)
        if end is None:
            skipped.append((bay_lane, code, u"exit",
                            u"%s cannot hold a %.0f m downstream goal"
                            % (code, goal_into)))
            continue
        deg = turn_of(start, end)
        groups.append({
            "src": bay_lane, "dst": code, "case": u"exit",
            "start": start, "end": end, "bay_row": row,
            "seq": last.get("seq"), "turn": deg,
            "turn_label": turn_label(deg), "kind": u"exit",
            "lane_order": order, "infer": True, "choose": meta,
        })
    return groups, skipped


def infer_rows(lanes, bays, rows, standoff=DEFAULT_STANDOFF_M,
               goal_into=DEFAULT_GOAL_INTO_M):
    groups, skipped = [], []
    for row in rows:
        g, s = infer_row(lanes, bays, row, standoff, goal_into)
        groups.extend(g)
        skipped.extend(s)
    for i, g in enumerate(groups, 1):
        g["group_no"] = i
    return groups, skipped
