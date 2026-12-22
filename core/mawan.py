# -*- coding: utf-8 -*-
"""mawan -- the MW bay-planner's input model, without QGIS.

THE RULES THIS MODULE ENCODES (confirmed with the operator)
-----------------------------------------------------------
    * only virtual=0 LC lines are lanes;
    * virtual=1 lines are ignored completely;
    * laneID starting with P is a berth lane and does not take part in the
      bay planner;
    * status CLOSE is not a lane the planner may use;
    * BP belongs to the line named by its own laneID -- NO nearest-lane repair;
      a BP whose laneID is virtual=1, on a P line, or absent from LC is ignored;
    * a BP may sit more than 2 m from its own line and is still kept; that is
      reported, not "fixed";
    * direction comes from the LC arrow (`direction` + digitised geometry),
      not from BP heading/seq.

What this module does NOT do yet: it only prepares and counts the model. The
push-point geometry (start at the line end, target search, first bay, FE OBB)
belongs to the next step; keeping the counting separate is what lets the
operator inspect the 477/464-vs-4426 scope before any group is written.
"""
from __future__ import print_function

import hashlib
import math

from . import convention as K

#: Target search defaults.  These are "nearby" proxies; the replica map has no
#: virtual=1 connector geometry left, so the next line's START must be found
#: geometrically.
TARGET_RADIUS_M = 60.0
TARGET_CONE_DEG = 60.0
TARGET_MAX_TURN_DEG = 135.0
#: A target 15-19 m to the side is not a lane continuation even when its
#: heading is parallel.  The operator's red examples (Y2623-1 -> Y2721,
#: Y2753 -> Y2751-1) were 12.6-12.7 m lateral; the acceptable near targets are
#: under one lane gap.  8 m admits the near parallel lanes and rejects the jump
#: across two/three lanes.
TARGET_MAX_LATERAL_M = 8.0

#: A BP farther than this from its own lane is kept but reported.  No repair.
BP_FAR_WARN_M = 2.0

#: A source end this close to the target line is already joined to it.  The
#: operator's three-line example (Y2721 -> Y2721-1 -> M0824) is exactly this:
#: the adjacent pairs share an endpoint and must not get a planned group.
CONNECTED_TOL_M = 1.0

#: Start-retraction and goal-retry defaults.  The actual values are configurable;
#: these are what the data check and the first generator run use.
RETRACT_STEP_M = 0.5
PREDECESSOR_JOIN_M = 2.0
PREDECESSOR_HEADING_DEG = 15.0
PREDECESSOR_MAX = 2
GOAL_BAY_RETRY = 2
GOAL_SHIFT_STEP_M = 1.0
GOAL_SHIFT_MAX_M = 5.0
RETRY_STEP_M = 2.0

#: A bay at the very start of the target is often a parallel lane change or a
#: 90-degree turn into the first slot.  The rig is 19 m long; it needs a lead
#: after the merge/turn before it can be straight in the bay.  When the source
#: is not a straight continuation, skip the first bays and take the first bay
#: at least this far along the target.  This is the operator's "终点设在更后面".
GOAL_LEAD_M = 25.0
STRAIGHT_LATERAL_M = 1.5
#: A real turn (not a slight merge) always needs the lead.  A parallel lane
#: change only needs it when the first bay is closer than the rig can straighten.
TURN_LEAD_DEG = 45.0

#: If the source end can already reach the target start through a SHORT chain
#: of real LC lines, the manoeuvre is not needed.  The operator's 6313 -> 344
#: example is exactly 6313 -> 7c644...2d -> 344: two LC lines, 27 m, no plan.
#: The limits keep a long way around the yard from suppressing a real group.
CONNECTED_JOIN_M = 20.0
CONNECTED_JOIN_ANGLE_DEG = 60.0
CONNECTED_PATH_MAX_M = 300.0
CONNECTED_PATH_HOPS = 3

#: The first batch is a spatial sweep, not "closest/bay first": top to bottom,
#: left to right, with y bands so one batch is one yard row rather than a
#: diagonal scatter across the whole map.
QUEUE_BAND_M = 50.0


def _num(value, default=None):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _angle_diff_deg(a, b):
    if a is None or b is None:
        return None
    return abs(math.degrees((b - a + math.pi) % (2.0 * math.pi) - math.pi))


def _heading(pts, at_end):
    """Direction of the first/last non-degenerate segment, radians."""
    if not pts or len(pts) < 2:
        return None
    pairs = ((pts[-2], pts[-1]) if at_end else (pts[0], pts[1]))
    a, b = pairs
    if abs(b[0] - a[0]) < 1e-12 and abs(b[1] - a[1]) < 1e-12:
        # Walk inward until a real segment is found; a duplicated vertex is a
        # survey artefact, not a zero-length lane.
        if at_end:
            for i in range(len(pts) - 2, 0, -1):
                a, b = pts[i - 1], pts[i]
                if abs(b[0] - a[0]) > 1e-12 or abs(b[1] - a[1]) > 1e-12:
                    break
        else:
            for i in range(2, len(pts)):
                a, b = pts[i - 1], pts[i]
                if abs(b[0] - a[0]) > 1e-12 or abs(b[1] - a[1]) > 1e-12:
                    break
    if abs(b[0] - a[0]) < 1e-12 and abs(b[1] - a[1]) < 1e-12:
        return None
    return math.atan2(b[1] - a[1], b[0] - a[0])


#: A lane's first/last segment can be a short survey kink (lane 217 starts at
#: -59.5 deg while the lane runs -71 deg).  A goal pose built from that segment
#: looks diagonally parked.  Use a several-metre chord at the endpoints instead.
HEADING_WINDOW_M = 5.0


def _heading_smoothed(pts, at_end, window=HEADING_WINDOW_M):
    """Direction over a chord at the lane end, ignoring a short first/last kink."""
    if not pts or len(pts) < 2:
        return None
    want = max(0.0, float(window or 0.0))
    if at_end:
        anchor = pts[-1]
        travelled = 0.0
        point = pts[-2]
        for i in range(len(pts) - 2, -1, -1):
            point = pts[i]
            if i == len(pts) - 2:
                travelled += math.hypot(anchor[0] - point[0],
                                        anchor[1] - point[1])
            else:
                travelled += math.hypot(pts[i + 1][0] - point[0],
                                        pts[i + 1][1] - point[1])
            if travelled >= want:
                break
        a, b = point, anchor
    else:
        anchor = pts[0]
        travelled = 0.0
        point = pts[1]
        for i in range(1, len(pts)):
            point = pts[i]
            travelled += math.hypot(point[0] - pts[i - 1][0],
                                    point[1] - pts[i - 1][1])
            if travelled >= want:
                break
        a, b = anchor, point
    if abs(b[0] - a[0]) < 1e-12 and abs(b[1] - a[1]) < 1e-12:
        return _heading(pts, at_end)
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _project(pts, point):
    """(distance, arc_length, foot) of the nearest point on a polyline."""
    best = None
    acc = 0.0
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx, vy = bx - ax, by - ay
        length2 = vx * vx + vy * vy
        if length2 <= 1e-12:
            continue
        t = ((point[0] - ax) * vx + (point[1] - ay) * vy) / length2
        t = max(0.0, min(1.0, t))
        fx, fy = ax + t * vx, ay + t * vy
        distance = math.hypot(point[0] - fx, point[1] - fy)
        if best is None or distance < best[0]:
            best = (distance, acc + t * math.sqrt(length2), (fx, fy))
        acc += math.sqrt(length2)
    return best


def _ring_bbox(ring):
    return (min(p[0] for p in ring), min(p[1] for p in ring),
            max(p[0] for p in ring), max(p[1] for p in ring))


def _boxes_overlap(a, b):
    return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])


def _point_in_ring(point, ring):
    inside = False
    count = len(ring)
    x, y = point
    for i in range(count):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % count]
        if (y1 > y) != (y2 > y):
            cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < cross:
                inside = not inside
    return inside


def _orientation(a, b, c):
    value = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    if abs(value) < 1e-12:
        return 0
    return 1 if value > 0 else -1


def _on_segment(a, b, c):
    return (min(a[0], c[0]) - 1e-12 <= b[0] <= max(a[0], c[0]) + 1e-12 and
            min(a[1], c[1]) - 1e-12 <= b[1] <= max(a[1], c[1]) + 1e-12)


def _segments_intersect(a, b, c, d):
    o1 = _orientation(a, b, c)
    o2 = _orientation(a, b, d)
    o3 = _orientation(c, d, a)
    o4 = _orientation(c, d, b)
    if o1 != o2 and o3 != o4:
        return True
    if o1 == 0 and _on_segment(a, c, b):
        return True
    if o2 == 0 and _on_segment(a, d, b):
        return True
    if o3 == 0 and _on_segment(c, a, d):
        return True
    if o4 == 0 and _on_segment(c, b, d):
        return True
    return False


def _line_hits_rings(pts, rings):
    """True when the polyline enters/touches one of the FE rings.

    The operator excludes a lane like 271 because it runs into the yard FE; a
    boundary touch is treated the same way (the vehicle would be on the fence).
    Bounding boxes keep this cheap: only the few rings near a lane are tested
    edge by edge.
    """
    if not pts or not rings:
        return False
    lane_box = (min(p[0] for p in pts), min(p[1] for p in pts),
                max(p[0] for p in pts), max(p[1] for p in pts))
    for ring in rings:
        if not ring or len(ring) < 3:
            continue
        if not _boxes_overlap(lane_box, _ring_bbox(ring)):
            continue
        for point in pts:
            if _point_in_ring(point, ring):
                return True
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            for j in range(len(ring)):
                c, d = ring[j], ring[(j + 1) % len(ring)]
                if _segments_intersect(a, b, c, d):
                    return True
    return False


def _parse_bp_name(name):
    """'ASCTP.23C.115' -> ('ASCTP.23C', 115); anything else -> ('', None)."""
    text = K.text(name)
    if u"." not in text:
        return u"", None
    row, tail = text.rsplit(u".", 1)
    try:
        return row, int(tail)
    except (TypeError, ValueError):
        return row, None


def _parse_lane(raw):
    lane_id = K.text(raw.get("laneID"))
    if not lane_id:
        return None
    pts = []
    for point in raw.get("pts") or ():
        try:
            pts.append((float(point[0]), float(point[1])))
        except (TypeError, ValueError, IndexError):
            continue
    if len(pts) < 2:
        return None
    # `dierect` is the column name in the Adani / Wanhai exports; `direction`
    # is what the in-memory dict uses from here on.
    direction = K.text(raw.get("dierect") or raw.get("direction")).upper()
    reverse_value = K.text(raw.get("reverse")).upper()
    reverse = (direction in (u"BACKWARD", u"REVERSE", u"R") or
               reverse_value in (u"1", u"TRUE", u"YES", u"R", u"REVERSE"))
    drive = list(reversed(pts)) if reverse else list(pts)
    total = 0.0
    for i in range(1, len(drive)):
        total += math.hypot(drive[i][0] - drive[i - 1][0],
                            drive[i][1] - drive[i - 1][1])
    lane = {
        "laneID": lane_id,
        "name": K.text(raw.get("name")),
        "roadID": K.text(raw.get("roadID") or raw.get("roadId")),
        "virtual": K.text(raw.get("virtual")),
        "status": K.text(raw.get("status")).upper(),
        "direction": direction,
        "reverse": reverse,
        "width": K.text(raw.get("width")),
        "type": K.text(raw.get("type")),
        "travelMode": K.text(raw.get("travelMode")),
        "priority": K.text(raw.get("priority")),
        "laneNo": K.text(raw.get("laneNo")),
        "maxSpeed": K.text(raw.get("maxSpeed")),
        "minSpeed": K.text(raw.get("minSpeed")),
        "laneKeep": K.text(raw.get("laneKeep")),
        "laneIDEx": K.text(raw.get("laneIDEx") or raw.get("laneIdEx")),
        "color": K.text(raw.get("color")),
        "raw_pts": pts,
        "pts": drive,
        "len": total,
        "h_start": _heading(drive, False),
        "h_end": _heading(drive, True),
        "start": drive[0],
        "end": drive[-1],
        "bays": [],
        "first_bay": None,
    }
    lane["is_p"] = lane_id.upper().startswith(u"P")
    lane["is_virtual1"] = lane["virtual"] == u"1"
    lane["is_closed"] = lane["status"] == u"CLOSE"
    # CLOSE is NOT an exclusion: the operator confirmed closed rows still take
    # part.  FE overlap is filled in by prepare(), which has the rings.
    lane["fe_overlap"] = False
    lane["usable"] = not (lane["is_p"] or lane["is_virtual1"])
    return lane


def _successors(lanes, join_m=None):
    """lane_id -> [(next_lane, ...)] for the existing LC forward connections."""
    join_m = CONNECTED_JOIN_M if join_m is None else float(join_m)
    out = dict((lane["laneID"], []) for lane in lanes)
    for source in lanes:
        sx, sy = source["end"]
        for target in lanes:
            if target["laneID"] == source["laneID"]:
                continue
            dx = target["start"][0] - sx
            dy = target["start"][1] - sy
            if math.hypot(dx, dy) > join_m:
                continue
            # A relaxed gap is only a real connection when the vehicle can
            # approach the next lane along its own direction.  Otherwise two
            # parallel lanes 19 m apart become a false "already connected".
            target_heading = target.get("h_start")
            if target_heading is not None and (dx or dy):
                approach = math.atan2(dy, dx)
                if _angle_diff_deg(target_heading, approach) > CONNECTED_JOIN_ANGLE_DEG:
                    continue
            out[source["laneID"]].append(target)
    return out


def _path_connected(source, target, successors, max_length_m=None,
                    max_hops=None):
    """True when real LC lines already lead from source end to target start."""
    max_length_m = (CONNECTED_PATH_MAX_M if max_length_m is None
                    else float(max_length_m))
    max_hops = (CONNECTED_PATH_HOPS if max_hops is None
                else int(max_hops))
    queue = []
    for nxt in successors.get(source["laneID"], ()):
        queue.append((nxt, 0.0, 0))
    seen = set()
    while queue:
        lane, length, hops = queue.pop(0)
        if lane["laneID"] == target["laneID"]:
            return True
        key = (lane["laneID"], hops)
        if key in seen:
            continue
        seen.add(key)
        if hops + 1 > max_hops or length + lane["len"] > max_length_m:
            continue
        for nxt in successors.get(lane["laneID"], ()):
            queue.append((nxt, length + lane["len"], hops + 1))
    return False


def _candidate_pairs(lanes, radius_m, cone_deg, max_turn_deg,
                     connected_tol_m, max_lateral_m=None, successors=None):
    """[(source, target, distance, turn)] after direction and connected rules.

    A pair whose source END already lies on the target line is not a manoeuvre
    to plan: the two are already joined.  The operator's example
    Y2721 -> Y2721-1 -> M0824 is three lines sharing two endpoints; both
    adjacent pairs are dropped here, so no group is invented inside the chain.
    """
    max_lateral_m = (TARGET_MAX_LATERAL_M if max_lateral_m is None
                     else float(max_lateral_m))
    out = []
    connected = 0
    path_connected = 0
    candidates = 0
    for source in lanes:
        sx, sy = source["end"]
        h0 = source["h_end"]
        if h0 is None:
            continue
        for target in lanes:
            if target["laneID"] == source["laneID"]:
                continue
            tx, ty = target["start"]
            distance = math.hypot(tx - sx, ty - sy)
            if distance > radius_m:
                continue
            if distance > 1e-9:
                to_target = math.atan2(ty - sy, tx - sx)
                if _angle_diff_deg(h0, to_target) > cone_deg:
                    continue
                dx, dy = tx - sx, ty - sy
                lateral = abs(-dx * math.sin(h0) + dy * math.cos(h0))
                if lateral > max_lateral_m:
                    continue
            target_heading = target["h_start"]
            if target_heading is None:
                continue
            turn = _angle_diff_deg(h0, target_heading)
            if turn > max_turn_deg:
                continue
            candidates += 1
            projected = _project(target["pts"], source["end"])
            if projected is not None and projected[0] <= connected_tol_m:
                connected += 1
                continue
            if (successors is not None and turn <= 150.0
                    and _path_connected(source, target, successors)):
                path_connected += 1
                continue
            out.append({
                "source": source, "target": target,
                "distance": distance, "turn": turn,
            })
    return out, connected, path_connected, candidates


def _pairs(lanes, radius_m, cone_deg, max_turn_deg, connected_tol_m,
           max_lateral_m=None, successors=None):
    """Counts-only view used by the data check."""
    out, connected, path_connected, candidates = _candidate_pairs(
        lanes, radius_m, cone_deg, max_turn_deg, connected_tol_m,
        max_lateral_m, successors)
    pairs = dict((lane["laneID"], 0) for lane in lanes)
    for item in out:
        pairs[item["source"]["laneID"]] += 1
    zero_sources = [lane_id for lane_id, count in pairs.items() if count == 0]
    return pairs, zero_sources, connected, path_connected, candidates


def prepare(lanes_raw, bays_raw, radius_m=None, cone_deg=None,
            max_turn_deg=None, max_lateral_m=None, far_warn_m=None,
            fe_rings=None, connected_tol_m=None):
    """Build the MW model and the counting facts the data check reports.

    `lanes_raw` / `bays_raw` are the plain dicts produced by qgisio.read; no
    QGIS object reaches here.  `fe_rings` is the FE polygon rings: a lane that
    enters/touches one is excluded (the operator's lane 271 rule).
    """
    radius_m = TARGET_RADIUS_M if radius_m is None else float(radius_m)
    cone_deg = TARGET_CONE_DEG if cone_deg is None else float(cone_deg)
    max_turn_deg = (TARGET_MAX_TURN_DEG if max_turn_deg is None
                    else float(max_turn_deg))
    max_lateral_m = (TARGET_MAX_LATERAL_M if max_lateral_m is None
                     else float(max_lateral_m))
    far_warn_m = (BP_FAR_WARN_M if far_warn_m is None else float(far_warn_m))
    connected_tol_m = (CONNECTED_TOL_M if connected_tol_m is None
                       else float(connected_tol_m))
    fe_rings = list(fe_rings or ())

    lanes = []
    all_lanes = {}
    duplicates = []
    for raw in lanes_raw or ():
        lane = _parse_lane(raw)
        if lane is None:
            continue
        if lane["laneID"] in all_lanes:
            duplicates.append(lane["laneID"])
            continue
        lanes.append(lane)
        all_lanes[lane["laneID"]] = lane

    for lane in lanes:
        if lane["usable"] and fe_rings and _line_hits_rings(lane["pts"],
                                                            fe_rings):
            lane["fe_overlap"] = True
            lane["usable"] = False

    lc_counts = {u"total": len(lanes), u"virtual1": 0, u"closed": 0,
                 u"closed_usable": 0, u"p": 0, u"fe_overlap": 0,
                 u"usable": 0, u"duplicates": duplicates}
    p_lanes = []
    closed_lanes = []
    closed_usable = []
    virtual1_lanes = []
    fe_overlap_lanes = []
    usable = []
    for lane in lanes:
        if lane["is_closed"]:
            lc_counts[u"closed"] += 1
            closed_lanes.append(lane["laneID"])
        if lane["is_virtual1"]:
            lc_counts[u"virtual1"] += 1
            virtual1_lanes.append(lane["laneID"])
        elif lane["is_p"]:
            lc_counts[u"p"] += 1
            p_lanes.append(lane["laneID"])
        elif lane["fe_overlap"]:
            lc_counts[u"fe_overlap"] += 1
            fe_overlap_lanes.append(lane["laneID"])
        else:
            lc_counts[u"usable"] += 1
            usable.append(lane)
            if lane["is_closed"]:
                lc_counts[u"closed_usable"] += 1
                closed_usable.append(lane["laneID"])

    bp_counts = {u"total": len(bays_raw or ()), u"usable": 0, u"v1": 0,
                 u"p": 0, u"fe_overlap": 0, u"missing": 0, u"far": 0,
                 u"far_list": [], u"lanes_with": 0, u"lanes_without": 0,
                 u"on_closed": 0}
    for raw in bays_raw or ():
        lane_id = K.text(raw.get("laneID"))
        name = K.text(raw.get("name"))
        row, seq = _parse_bp_name(name)
        try:
            point = (float(raw.get("x")), float(raw.get("y")))
        except (TypeError, ValueError):
            point = None
        if point is None:
            bp_counts[u"missing"] += 1
            continue
        lane = all_lanes.get(lane_id)
        if lane is None:
            bp_counts[u"missing"] += 1
            continue
        if lane["is_p"]:
            bp_counts[u"p"] += 1
            continue
        if lane["is_virtual1"]:
            bp_counts[u"v1"] += 1
            continue
        if lane["fe_overlap"]:
            bp_counts[u"fe_overlap"] += 1
            continue
        projected = _project(lane["pts"], point)
        if projected is None:
            bp_counts[u"missing"] += 1
            continue
        distance, along, foot = projected
        bp = {
            "name": name, "row": row, "seq": seq,
            "heading": _num(raw.get("heading")),
            "pt": point, "foot": foot, "s": along, "dist": distance,
            "laneID": lane_id,
        }
        lane["bays"].append(bp)
        bp_counts[u"usable"] += 1
        if lane["is_closed"]:
            bp_counts[u"on_closed"] += 1
        if distance > far_warn_m:
            bp_counts[u"far"] += 1
            if len(bp_counts[u"far_list"]) < 50:
                bp_counts[u"far_list"].append({
                    u"name": name, u"laneID": lane_id,
                    u"distance": round(distance, 2),
                })

    for lane in usable:
        lane["bays"].sort(key=lambda bay: bay["s"])
        for bay in lane["bays"]:
            if bay["s"] >= -0.5:
                lane["first_bay"] = bay
                break
    bp_counts[u"lanes_with"] = sum(1 for lane in usable if lane["bays"])
    bp_counts[u"lanes_without"] = len(usable) - bp_counts[u"lanes_with"]

    successors = _successors(usable)
    pairs, zero_sources, connected, path_connected, candidates = _pairs(
        usable, radius_m, cone_deg, max_turn_deg, connected_tol_m,
        max_lateral_m, successors)
    one = sum(1 for count in pairs.values() if count == 1)
    many = sum(1 for count in pairs.values() if count > 1)
    return {
        u"lc": lc_counts,
        u"bp": bp_counts,
        u"p_lanes": sorted(p_lanes),
        u"closed_lanes": sorted(closed_lanes),
        u"closed_usable": sorted(closed_usable),
        u"fe_overlap_lanes": sorted(fe_overlap_lanes),
        u"virtual1_lanes": sorted(virtual1_lanes),
        u"lanes": usable,
        u"successors": successors,
        u"target": {
            u"candidates": candidates,
            u"already_connected": connected,
            u"path_connected": path_connected,
            u"pairs": sum(pairs.values()),
            u"sources": len(usable),
            u"sources_zero": len(zero_sources),
            u"sources_one": one,
            u"sources_many": many,
            u"zero_ids": sorted(zero_sources),
            u"pairs_by_source": pairs,
            u"radius_m": radius_m,
            u"cone_deg": cone_deg,
            u"max_turn_deg": max_turn_deg,
            u"max_lateral_m": max_lateral_m,
            u"connected_tol_m": connected_tol_m,
        },
    }


# ---------------------------------------------------------------------------
# Push-point generation (geometry only; the Forward Planner Run does the search)
# ---------------------------------------------------------------------------
def _point_at(pts, distance_along):
    """(point, heading) at an arc length from the start of a polyline."""
    if not pts:
        return None, None
    if len(pts) < 2:
        return pts[0], None
    total = 0.0
    for i in range(1, len(pts)):
        total += math.hypot(pts[i][0] - pts[i - 1][0],
                            pts[i][1] - pts[i - 1][1])
    target = max(0.0, min(float(distance_along), total))
    acc = 0.0
    for i in range(1, len(pts)):
        ax, ay = pts[i - 1]
        bx, by = pts[i]
        seg = math.hypot(bx - ax, by - ay)
        if seg <= 1e-12:
            continue
        if acc + seg >= target - 1e-9:
            t = (target - acc) / seg
            return ((ax + t * (bx - ax), ay + t * (by - ay)),
                    math.atan2(by - ay, bx - ax))
        acc += seg
    return pts[-1], _heading(pts, True)


def retract_pose(lane, at, step_m):
    """(pose, new_at, moved) walking a lane backwards from ``at``.

    Used by "按失败回退": the failed group's start moves 2 m back along its
    start lane, while the goal stays untouched.
    """
    if lane is None or not lane.get("pts"):
        return None
    at = max(0.0, min(float(at), float(lane["len"])))
    new_at = max(0.0, at - float(step_m))
    point, heading = _point_at(lane["pts"], new_at)
    if point is None or heading is None:
        return None
    return ((point[0], point[1], heading), new_at, at - new_at)


def _corners(pose, front, rear, half_width):
    cos_p, sin_p = math.cos(pose[2]), math.sin(pose[2])
    forward = (front, front, -rear, -rear)
    side = (half_width, -half_width, -half_width, half_width)
    return [(pose[0] + forward[i] * cos_p - side[i] * sin_p,
             pose[1] + forward[i] * sin_p + side[i] * cos_p)
            for i in range(4)]


def _trailer_pose(pose, params):
    d1 = float(params.get("trailer_hinge_offset", 0.459))
    l1 = float(params.get("trailer_hinge_to_axle", 9.83))
    hinge_x = pose[0] + d1 * math.cos(pose[2])
    hinge_y = pose[1] + d1 * math.sin(pose[2])
    return (hinge_x - l1 * math.cos(pose[2]),
            hinge_y - l1 * math.sin(pose[2]), pose[2])


def _vehicle_boxes(pose, params):
    """The vehicle footprint(s) at a pose, mirroring services/pose_preview.py."""
    params = params or {}
    safety = float(params.get("safety", 0.20))
    model = params.get("model")
    if model == u"tractor_trailer":
        length = float(params.get("length", 6.369))
        width = float(params.get("width", 2.80))
        rear_axle = float(params.get("rear_axle_to_rear", 0.932))
        tractor = _corners(pose, length - rear_axle + safety,
                           rear_axle + safety, width * 0.5 + safety)
        trailer_length = float(params.get("trailer_length", 14.136))
        trailer_width = float(params.get("trailer_width", 2.72))
        trailer_rear = float(params.get("trailer_rear_axle_to_rear", 3.45))
        trailer = _corners(
            _trailer_pose(pose, params),
            trailer_length - trailer_rear + safety,
            trailer_rear + safety,
            trailer_width * 0.5 + safety)
        return [tractor, trailer]

    length = float(params.get("length", 7.88))
    width = float(params.get("width", 2.95))
    if params.get("envelope_length"):
        half_len = float(params["envelope_length"]) * 0.5
        half_width = float(params.get("half_width") or (width * 0.5))
        return [_corners(pose, half_len, half_len, half_width)]
    rear = float(params.get("rear_overhang", length * 0.5)) + safety
    front = max(length - rear, 0.1)
    return [_corners(pose, front, rear, width * 0.5 + safety)]


def _box_hits_rings(corners, rings):
    if not corners or not rings:
        return False
    closed = list(corners) + [corners[0]]
    if _line_hits_rings(closed, rings):
        return True
    # A ring wholly inside the box has no edge crossing and no box corner
    # inside the ring; checking the ring's vertices against the box closes it.
    for ring in rings:
        if not ring or len(ring) < 3:
            continue
        if not _boxes_overlap(_ring_bbox(corners), _ring_bbox(ring)):
            continue
        for point in ring:
            if _point_in_ring(point, corners):
                return True
    return False


def _pose_clear(pose, params, rings):
    if not rings:
        return True
    return not any(_box_hits_rings(box, rings)
                   for box in _vehicle_boxes(pose, params))


def _walk_back(lane, params, rings, step, start_at=None):
    """The first FE-clear pose walking backwards from the lane's drive end.

    start_at lets a caller force the start earlier (short target entry) while
    keeping the goal at the V1 target endpoint.
    """
    distance = lane["len"] if start_at is None else min(lane["len"],
                                                       max(0.0, float(start_at)))
    while distance >= -1e-9:
        point, heading = _point_at(lane["pts"], distance)
        if heading is not None and _pose_clear(
                (point[0], point[1], heading), params, rings):
            return (point[0], point[1], heading), distance
        distance -= step
    return None


def _predecessors(source, lanes, join_m, heading_deg):
    out = []
    sx, sy = source["start"]
    for lane in lanes:
        if lane["laneID"] == source["laneID"] or not lane["usable"]:
            continue
        ex, ey = lane["end"]
        distance = math.hypot(sx - ex, sy - ey)
        if distance > join_m:
            continue
        if _angle_diff_deg(lane["h_end"], source["h_start"]) > heading_deg:
            continue
        out.append((distance, lane))
    out.sort(key=lambda item: (item[0], item[1]["laneID"]))
    return [lane for _distance, lane in out]


def _start_pose(source, lanes, params, rings, step, predecessor_max,
                join_m, heading_deg, start_back_m=0.0):
    """(pose, retract_m, start_lane_id, start_s), or None.

    The start is the source's drive end.  If the rig does not fit there, walk
    back along the source; then, if needed, continue into a predecessor whose
    end joins the source's start with a compatible heading.
    """
    found = _walk_back(source, params, rings, step,
                       start_at=source["len"] - float(start_back_m or 0.0))
    if found is not None:
        pose, at = found
        return pose, source["len"] - at, source["laneID"], at

    for predecessor in _predecessors(source, lanes, join_m,
                                     heading_deg)[:int(predecessor_max)]:
        found = _walk_back(predecessor, params, rings, step)
        if found is not None:
            pose, at = found
            return (pose, source["len"] + (predecessor["len"] - at),
                    predecessor["laneID"], at)
    return None


def _lateral_offset(pts, point):
    """Perpendicular distance from a point to the nearest lane segment's line."""
    best = 1e9
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx, vy = bx - ax, by - ay
        length = math.hypot(vx, vy)
        if length <= 1e-12:
            continue
        distance = abs(vx * (point[1] - ay) - vy * (point[0] - ax)) / length
        if distance < best:
            best = distance
    return best


def _goal_pose(target, source, params, rings, bay_retry, shift_step,
               shift_max, lead_m, goal_lead_m=0.0, use_target_bays=True):
    """(pose, bay, reason).  bay is None for a no-bay target start.

    A straight continuation may take the first bay.  A parallel lane change or
    a turn needs ``lead_m`` along the target before the bay, or the rig has no
    room to straighten after the merge (the 80 m loops at M0766/M0765).
    """
    projected = _project(target["pts"], source["end"])
    entry_s = projected[1] if projected is not None else 0.0
    heading_diff = _angle_diff_deg(source["h_end"], target["h_start"])
    lateral = _lateral_offset(target["pts"], source["end"])
    all_bays = [bay for bay in target["bays"] if bay["s"] >= -0.5]
    first_distance = 1e9
    if all_bays:
        first_distance = math.hypot(
            all_bays[0]["foot"][0] - source["end"][0],
            all_bays[0]["foot"][1] - source["end"][1])
    needs_lead = (
        heading_diff > TURN_LEAD_DEG or
        (lateral > STRAIGHT_LATERAL_M and first_distance < float(lead_m)))
    min_s = max(0.0, entry_s)
    if needs_lead:
        min_s += float(lead_m)
    bays = [bay for bay in target["bays"] if bay["s"] >= min_s - 1e-9]
    if use_target_bays and target["bays"] and not bays:
        return None, None, u"NO_BAY_AHEAD"
    if use_target_bays and bays:
        for bay in bays[:max(1, int(bay_retry) + 1)]:
            point, heading = _point_at(target["pts"], bay["s"])
            if heading is None:
                continue
            pose = (bay["foot"][0], bay["foot"][1], heading)
            if _pose_clear(pose, params, rings):
                return pose, bay, None
        return None, None, u"FE_GOAL"
    # A rule learned from a short virtual connector can put the goal at the
    # target start, where a 90-degree turn has no room and the search answers
    # with a loop.  For tight no-bay rules the caller can ask for the goal to
    # be led into the target lane instead (the original map's lane_into idea).
    if float(goal_lead_m or 0.0) > 0.0:
        point, heading = _point_at(target["pts"], float(goal_lead_m))
        if heading is not None:
            pose = (point[0], point[1], heading)
            if _pose_clear(pose, params, rings):
                return pose, None, None
    heading = _heading_smoothed(target["pts"], False) or target["h_start"]
    pose = (target["start"][0], target["start"][1], heading)
    if pose[2] is not None and _pose_clear(pose, params, rings):
        return pose, None, None
    distance = 0.0
    while distance < float(shift_max):
        distance += float(shift_step)
        point, heading = _point_at(target["pts"], distance)
        if heading is None:
            continue
        pose = (point[0], point[1], heading)
        if _pose_clear(pose, params, rings):
            return pose, None, None
    return None, None, u"FE_GOAL"


def group_key(group):
    """A stable, <=64-char key for one MW manoeuvre.

    The full source/target ids live in the push-point layer; the ledger key has
    to fit PAIR_KEY (64 chars) and survive long UUID lane ids.  Truncated ids
    plus an 8-char digest of the full pair keep it readable and collision-safe.
    """
    source = K.text(group.get("src"))
    target = K.text(group.get("dst"))
    kind = u"bay" if group.get("target_has_bay") else u"start"
    base = u"MW:%s>%s#%s" % (source, target, kind)
    if len(base) > 60:
        digest = hashlib.md5(
            (u"%s>%s" % (source, target)).encode("utf-8")).hexdigest()[:8]
        base = u"MW:%s>%s#%s:%s" % (source[:12], target[:12], kind, digest)
    return base[:64]


def _queue_key(group, band_m):
    """Top band first, then left to right; midpoint represents the manoeuvre."""
    x = (float(group["start"][0]) + float(group["end"][0])) * 0.5
    y = (float(group["start"][1]) + float(group["end"][1])) * 0.5
    band = int(math.floor(y / float(band_m))) if band_m > 0 else 0
    return (-band, x, -y, group["src"], group["dst"])


def group_from_pair(item, lanes, params, rings=None,
                     retract_step=None, predecessor_max=None,
                     goal_bay_retry=None, goal_shift_max=None,
                     goal_lead_m=None, goal_mode=None):
    """Build one MW group from a candidate pair.

    Returns (group, reason, retract_m).  reason is None on success, or
    start_unplannable / no_bay_ahead / goal_fe.  retract_m is reported even
    when the goal later fails, so the caller counters stay faithful.

    This is the same code generate_groups used inline.  Extracting it lets the
    rule overlay build an added or overridden group through exactly the same
    start/goal/FE logic instead of a second implementation.
    """
    source = item["source"]
    target = item["target"]
    rings = list(rings or ())
    retract_step = (RETRACT_STEP_M if retract_step is None
                    else float(retract_step))
    predecessor_max = (PREDECESSOR_MAX if predecessor_max is None
                       else int(predecessor_max))
    goal_bay_retry = (GOAL_BAY_RETRY if goal_bay_retry is None
                      else int(goal_bay_retry))
    goal_shift_max = (GOAL_SHIFT_MAX_M if goal_shift_max is None
                      else float(goal_shift_max))
    goal_lead_m = (GOAL_LEAD_M if goal_lead_m is None
                   else float(goal_lead_m))

    start = _start_pose(source, lanes, params, rings, retract_step,
                        predecessor_max, PREDECESSOR_JOIN_M,
                        PREDECESSOR_HEADING_DEG,
                        start_back_m=float(item.get("start_back_m") or 0.0))
    if start is None:
        return None, u"start_unplannable", 0.0
    retract_m = float(start[1])
    mode = u"%s" % (item.get("goal_mode") or goal_mode or u"",)
    goal = _goal_pose(target, source, params, rings, goal_bay_retry,
                      GOAL_SHIFT_STEP_M, goal_shift_max, goal_lead_m,
                      goal_lead_m=float(item.get("goal_lead_m") or 0.0),
                      use_target_bays=(mode != u"v1_target_start"))
    pose, bay, reason = goal
    if pose is None:
        return None, reason, retract_m
    group = {
        "src": source["laneID"],
        "dst": target["laneID"],
        "kind": (u"bay" if bay is not None else u"start"),
        "target_has_bay": bay is not None,
        "first_bay": bay["name"] if bay is not None else u"",
        "start": [float(start[0][0]), float(start[0][1]),
                  float(start[0][2])],
        "end": [float(pose[0]), float(pose[1]), float(pose[2])],
        "start_lane": start[2],
        "start_s": float(start[3]),
        "retract_m": retract_m,
        "goal_s": float(bay["s"]) if bay is not None else 0.0,
        "distance": float(item["distance"]),
        "turn_deg": float(item["turn"]),
        "status": u"OK",
    }
    return group, None, retract_m


def groups_from_items(model, items, params, rings=None, limit=None,
                      goal_bay_retry=None, retract_step=None,
                      predecessor_max=None, goal_shift_max=None,
                      goal_lead_m=None, queue_band_m=None):
    """Build MW groups from an explicit candidate list.

    generate_groups() gets its items from _candidate_pairs(); the V1/rule
    modes get them from the virtual routes.  Both go through this one loop so
    the start/goal/FE/dedupe/queue logic cannot drift.
    """
    lanes = model["lanes"]
    rings = list(rings or ())
    goal_bay_retry = (GOAL_BAY_RETRY if goal_bay_retry is None
                      else int(goal_bay_retry))
    retract_step = (RETRACT_STEP_M if retract_step is None
                    else float(retract_step))
    predecessor_max = (PREDECESSOR_MAX if predecessor_max is None
                       else int(predecessor_max))
    goal_shift_max = (GOAL_SHIFT_MAX_M if goal_shift_max is None
                      else float(goal_shift_max))
    goal_lead_m = (GOAL_LEAD_M if goal_lead_m is None
                   else float(goal_lead_m))
    queue_band_m = (QUEUE_BAND_M if queue_band_m is None
                    else float(queue_band_m))
    stats = {
        u"start_unplannable": 0,
        u"retracted": 0,
        u"no_bay_ahead": 0,
        u"goal_fe": 0,
        u"duplicates": 0,
        u"derived": 0,
        u"queued": 0,
        u"limit": int(limit or 0),
        u"queue_band_m": queue_band_m,
    }
    groups = []
    seen = set()
    seen_poses = set()
    for item in items or ():
        group, reason, retract_m = group_from_pair(
            item, lanes, params, rings, retract_step, predecessor_max,
            goal_bay_retry, goal_shift_max, goal_lead_m)
        if group is None:
            if reason == u"start_unplannable":
                stats[u"start_unplannable"] += 1
            elif reason == u"NO_BAY_AHEAD":
                stats[u"no_bay_ahead"] += 1
            else:
                stats[u"goal_fe"] += 1
            continue
        if retract_m > 0.0:
            stats[u"retracted"] += 1
        key = group_key(group)
        pose_key = (round(group["start"][0], 1), round(group["start"][1], 1),
                    round(group["start"][2], 3),
                    round(group["end"][0], 1), round(group["end"][1], 1),
                    round(group["end"][2], 3))
        if key in seen or pose_key in seen_poses:
            stats[u"duplicates"] += 1
            continue
        seen.add(key)
        seen_poses.add(pose_key)
        groups.append(group)

    groups.sort(key=lambda g: _queue_key(g, queue_band_m))
    stats[u"derived"] = len(groups)
    limit = int(limit or 0)
    if limit > 0:
        queued = groups[:limit]
    else:
        queued = list(groups)
    stats[u"queued"] = len(queued)
    return groups, queued, stats


def generate_groups(model, params, rings=None, limit=None,
                    goal_bay_retry=None, retract_step=None,
                    predecessor_max=None, goal_shift_max=None,
                    goal_lead_m=None, queue_band_m=None):
    """(all_groups, queued_groups, stats) for the MW push-point layer.

    Geometry only: both poses are FE-clear.  The Forward Planner Run is what
    searches the path between them.
    """
    lanes = model["lanes"]
    target_data = model["target"]
    pairs, connected, path_connected, candidates = _candidate_pairs(
        lanes, target_data["radius_m"], target_data["cone_deg"],
        target_data["max_turn_deg"], target_data["connected_tol_m"],
        target_data.get("max_lateral_m"), model.get(u"successors"))
    groups, queued, stats = groups_from_items(
        model, pairs, params, rings, limit=limit,
        goal_bay_retry=goal_bay_retry, retract_step=retract_step,
        predecessor_max=predecessor_max, goal_shift_max=goal_shift_max,
        goal_lead_m=goal_lead_m, queue_band_m=queue_band_m)
    stats[u"candidates"] = len(pairs)
    stats[u"raw_candidates"] = candidates
    stats[u"already_connected"] = connected
    stats[u"path_connected"] = path_connected
    return groups, queued, stats
