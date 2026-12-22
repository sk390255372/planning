# -*- coding: utf-8 -*-
"""bay_candidates -- the action grid around one 入栏规划器（原版）group.

WHY THIS EXISTS
---------------
The original bay planner (services/bay.py + services/bay_manoeuvres.py) derives
groups straight from the Wanhai-schema LC + BP + link table:

    enter_1 / enter_2   approach on an incoming lane -> bay 1 / bay 2
    exit_last           tail bay -> an outgoing lane

Each group is just two poses (start / end) plus the lane and bay it came from.
For the simulation loop we want a few alternatives around each baseline group,
built with the SAME geometry helpers the derivation uses (_along, _project,
face_towards), never free coordinates:

    base          the derived group, untouched
    start_back    the start moved d metres further back along its own lane
    goal_fwd      the goal moved d metres further along its own lane
    next_bay      (enter_* only) the goal moved to the next bay of that lane

A candidate that cannot be built (no room on the lane, no next bay) is skipped
and reported, never clamped onto another pose.  Pure Python, no QGIS / ROS.
"""
from __future__ import print_function

import copy
import math

from . import bay_manoeuvres as BM

DEFAULT_ACTIONS = (
    (u"start_back", 2.0),
    (u"start_back", 4.0),
    (u"goal_fwd", 10.0),
    (u"next_bay", None),
)
MIN_MOVE_M = 0.5


def group_key(group):
    """Stable id for one derived group (no group_no: those are queue slots)."""
    kind = u"%s" % (group.get("kind") or u"group",)
    lane_id = u"%s" % (group.get("laneID") or u"",)
    bay = u"%s" % (group.get("bay") or u"",)
    if kind == u"exit_last":
        return u"BAY:%s>%s#%s:%s" % (lane_id, group.get("turn_to") or u"",
                                     kind, bay)
    return u"BAY:%s>%s#%s:%s" % (group.get("turn_from") or lane_id, lane_id,
                                 kind, bay)


def candidate_id(base_key, candidate):
    action = (candidate or {}).get("action") or {}
    kind = action.get("kind") or u"base"
    if kind in (u"base", u"next_bay"):
        return u"%s|%s" % (base_key, kind)
    return u"%s|%s%+g" % (base_key, kind, float(action.get("delta_m") or 0.0))


def _lanes_by_id(lanes):
    out = {}
    for lane in lanes or ():
        lane_id = u"%s" % (lane.get("laneID") or lane.get("name") or u"",)
        if lane_id and len(lane.get("points") or lane.get("coords") or ()) >= 2:
            out[lane_id] = lane
    return out


def _signed_step(lane_geom, along, heading, delta):
    """along after moving ``delta`` in the direction of ``heading`` on the lane."""
    start, end, _h = lane_geom
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy) or 1.0
    ux, uy = dx / length, dy / length
    dot = ux * math.cos(heading) + uy * math.sin(heading)
    sign = 1.0 if dot >= 0.0 else -1.0
    return along + sign * delta, sign


def _copy_group(group, action):
    out = copy.deepcopy(group)
    out["action"] = dict(action)
    return out


def _start_back(group, lanes, delta):
    lane_id = (group.get("turn_from") or group.get("laneID")
               if group.get("kind") != u"exit_last" else group.get("laneID"))
    geom = BM._lane_geometry([lanes.get(lane_id)]) if lanes.get(lane_id) else {}
    if lane_id not in geom:
        return None, u"start_lane_missing"
    lane_geom = geom[lane_id]
    start = group["start"]
    along = BM._project(lane_geom, (start[0], start[1]))
    target = (group["end"][0], group["end"][1])
    if group.get("kind") == u"exit_last":
        # start sits on the bay facing along its heading: back off opposite it
        new_along, _sign = _signed_step(lane_geom, along, start[2], -delta)
        heading = start[2]
    else:
        travel = math.atan2(target[1] - start[1], target[0] - start[0])
        new_along, _sign = _signed_step(lane_geom, along, travel, -delta)
        heading = None
    _start, _end, lane_heading = lane_geom
    length = math.hypot(_end[0] - _start[0], _end[1] - _start[1]) or 1.0
    clamped = max(0.0, min(length, new_along))
    if abs(clamped - new_along) > 1e-6 or abs(clamped - along) < float(delta) - 1e-6:
        return None, u"no_room"
    new_along = clamped
    if abs(new_along - along) < MIN_MOVE_M:
        return None, u"no_room"
    point, lane_h, _l = BM._along(lane_geom, new_along)
    if heading is None:
        heading = math.atan2(target[1] - point[1], target[0] - point[0])
    out = _copy_group(group, {"kind": u"start_back", "delta_m": float(delta)})
    out["start"] = [float(point[0]), float(point[1]), float(heading)]
    return out, u""


def _goal_fwd(group, lanes, delta):
    if group.get("kind") == u"exit_last":
        lane_id = group.get("turn_to") or group.get("laneID")
    else:
        lane_id = group.get("laneID")
    geom = BM._lane_geometry([lanes.get(lane_id)]) if lanes.get(lane_id) else {}
    if lane_id not in geom:
        return None, u"goal_lane_missing"
    lane_geom = geom[lane_id]
    end = group["end"]
    along = BM._project(lane_geom, (end[0], end[1]))
    new_along, _sign = _signed_step(lane_geom, along, end[2], delta)
    _start, _end, _lh = lane_geom
    length = math.hypot(_end[0] - _start[0], _end[1] - _start[1]) or 1.0
    clamped = max(0.0, min(length, new_along))
    if abs(clamped - new_along) > 1e-6 or abs(clamped - along) < float(delta) - 1e-6:
        return None, u"no_room"
    new_along = clamped
    if abs(new_along - along) < MIN_MOVE_M:
        return None, u"no_room"
    point, _lh2, _l = BM._along(lane_geom, new_along)
    out = _copy_group(group, {"kind": u"goal_fwd", "delta_m": float(delta)})
    out["end"] = [float(point[0]), float(point[1]), float(end[2])]
    return out, u""


def _next_bay(group, lanes_by_id, bays, delta=None):
    if group.get("kind") not in (u"enter_1", u"enter_2"):
        return None, u"not_enter"
    lane_id = u"%s" % (group.get("laneID") or u"",)
    rows = []
    for bay in bays or ():
        if u"%s" % (bay.get("laneID") or u"",) != lane_id:
            continue
        point = (BM._as_float(bay.get("x")), BM._as_float(bay.get("y")))
        rows.append((point, bay))
    if not rows:
        return None, u"no_bays"
    lane_row = lanes_by_id.get(lane_id)
    geom = BM._lane_geometry([lane_row]) if lane_row else {}
    if lane_id not in geom:
        return None, u"goal_lane_missing"
    lane_geom = geom[lane_id]
    rows.sort(key=lambda item: BM._project(lane_geom, item[0]))
    current = None
    for index, (point, bay) in enumerate(rows):
        if u"%s" % (bay.get("name") or u"",) == u"%s" % (group.get("bay") or u"",):
            current = index
            break
    if current is None or current + 1 >= len(rows):
        return None, u"no_next_bay"
    _point, bay = rows[current + 1]
    out = _copy_group(group, {"kind": u"next_bay"})
    out["end"] = [float(bay["x"]), float(bay["y"]),
                  BM._as_float(bay.get("heading"))]
    out["bay"] = u"%s" % (bay.get("name") or u"",)
    return out, u""


def snap_to_lane(pose, lane_points):
    """Project a pose onto a lane centre line, keeping its travel sense.

    The operator's rule: a start/end selection point is NEVER the raw BP point
    (BP precision is a few centimetres to metres off the line) -- it is snapped
    to the LC it belongs to, and its heading is that LC's heading.  The snapped
    heading is the lane tangent flipped if needed so it agrees with the pose's
    own heading (the direction of travel for this group).

    Returns ([x, y, heading], distance_moved_m).  The projection is CLAMPED to
    the lane's ends: a pose beyond the lane end lands on the end point, it is
    never extrapolated past the lane (the original bay_manoeuvres._pose_towards
    fallback did that on a lane shorter than the lead and put the pose inside
    the FE).
    """
    pts = [(float(p[0]), float(p[1])) for p in lane_points or ()]
    if len(pts) < 2:
        return list(pose), None
    best = None
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        if l2 <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((pose[0] - ax) * vx + (pose[1] - ay) * vy) / l2))
        px, py = ax + t * vx, ay + t * vy
        d = math.hypot(pose[0] - px, pose[1] - py)
        if best is None or d < best[0]:
            h = math.atan2(vy, vx)
            if math.cos(h - pose[2]) < 0.0:
                h = math.atan2(-vy, -vx)
            best = (d, px, py, h)
    if best is None:
        return list(pose), None
    d, px, py, h = best
    return [px, py, h], d


def _polyline_lengths(pts):
    """Cumulative arc length at each vertex and the total length."""
    lens = [0.0]
    for i in range(1, len(pts)):
        lens.append(lens[-1] + math.hypot(float(pts[i][0]) - float(pts[i - 1][0]),
                                          float(pts[i][1]) - float(pts[i - 1][1])))
    return lens


def _project_along(pts, point):
    """(along_m, distance_m) of ``point`` on the polyline ``pts``."""
    best = None
    lens = _polyline_lengths(pts)
    for i in range(len(pts) - 1):
        ax, ay = float(pts[i][0]), float(pts[i][1])
        bx, by = float(pts[i + 1][0]), float(pts[i + 1][1])
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        if l2 <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((point[0] - ax) * vx + (point[1] - ay) * vy) / l2))
        px, py = ax + t * vx, ay + t * vy
        d = math.hypot(point[0] - px, point[1] - py)
        if best is None or d < best[0]:
            best = (d, lens[i] + t * math.sqrt(l2))
    if best is None:
        return 0.0, 0.0
    return best[1], best[0]


def _pose_at_along(pts, along, direction):
    """Pose at arc length ``along`` heading in ``direction`` (+1 / -1 along)."""
    lens = _polyline_lengths(pts)
    total = lens[-1]
    along = max(0.0, min(total, float(along)))
    for i in range(len(pts) - 1):
        if lens[i + 1] >= along - 1e-9 or i == len(pts) - 2:
            ax, ay = float(pts[i][0]), float(pts[i][1])
            bx, by = float(pts[i + 1][0]), float(pts[i + 1][1])
            seg = lens[i + 1] - lens[i]
            t = 0.0 if seg <= 1e-12 else max(0.0, min(1.0, (along - lens[i]) / seg))
            px, py = ax + (bx - ax) * t, ay + (by - ay) * t
            h = math.atan2(by - ay, bx - ax)
            if direction < 0:
                h = ((h + math.pi + math.pi) % (2.0 * math.pi)) - math.pi
            return [px, py, h]
    return [float(pts[-1][0]), float(pts[-1][1]), 0.0]


def _closest_on_polyline(pts, point):
    """Closest point (x, y) on a polyline to ``point``."""
    best = None
    for i in range(len(pts) - 1):
        ax, ay = float(pts[i][0]), float(pts[i][1])
        bx, by = float(pts[i + 1][0]), float(pts[i + 1][1])
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        if l2 <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((point[0] - ax) * vx + (point[1] - ay) * vy) / l2))
        px, py = ax + t * vx, ay + t * vy
        d = math.hypot(point[0] - px, point[1] - py)
        if best is None or d < best[0]:
            best = (d, px, py)
    if best is None:
        return float(pts[0][0]), float(pts[0][1])
    return best[1], best[2]


def snap_group(group, lanes_by_id, lead_m=BM.LEAD_M):
    """The group with start and end snapped to their own lanes.

    Which lane each end belongs to follows the original derivation:
      enter_*    start on the incoming lane (turn_from, else the bay lane),
                 end on the bay lane (laneID)
      exit_last  start on the bay lane (laneID), end on the outgoing lane
                 (turn_to, else laneID)
    Returns (snapped_group, {"start_m": d, "end_m": d, "start_lane": id,
    "end_lane": id}).
    """
    out = copy.deepcopy(group)
    if group.get("kind") == u"exit_last":
        start_lane = group.get("laneID")
        end_lane = group.get("turn_to") or group.get("laneID")
    else:
        start_lane = group.get("turn_from") or group.get("laneID")
        end_lane = group.get("laneID")
    info = {"start_lane": start_lane, "end_lane": end_lane,
            "start_m": None, "end_m": None}
    for end, lane_id in (("start", start_lane), ("end", end_lane)):
        lane = lanes_by_id.get(lane_id)
        if lane is None:
            continue
        pose, moved = snap_to_lane(out[end],
                                   lane.get("points") or lane.get("coords") or [])
        out[end] = pose
        info[end + "_m"] = moved
    # exit_last END: on the outgoing LC, lead_m from the junction, heading
    # ALONG the lane AWAY from the junction.  derive_with_links' _pose_away
    # falls back to HALF the lane when the lane is shorter than the lead and
    # then face_towards(bay) flips the heading back towards the junction; both
    # were wrong.  Here the position is clamped to the FAR lane END instead
    # (never extrapolated past the lane, never left mid-curve).
    if group.get("kind") == u"exit_last":
        lane = lanes_by_id.get(end_lane)
        pts = ((lane or {}).get("points") or (lane or {}).get("coords") or ())
        if len(pts) >= 2 and out.get("start"):
            total = _polyline_lengths(pts)[-1]
            along_j, _d = _project_along(pts, (out["start"][0], out["start"][1]))
            if along_j <= total * 0.5:
                direction = 1.0
                along_goal = min(total, along_j + lead_m)
            else:
                direction = -1.0
                along_goal = max(0.0, along_j - lead_m)
            out["end"] = _pose_at_along(pts, along_goal, direction)
            info["end_heading_fixed"] = True
    # enter_* START: on the incoming LC, lead_m BEFORE the junction heading
    # towards it; clamped to the far lane END when the lane is shorter than the
    # lead (the original fallback extrapolated past the lane end onto the FE).
    if group.get("kind") in (u"enter_1", u"enter_2"):
        lane = lanes_by_id.get(start_lane)
        pts = ((lane or {}).get("points") or (lane or {}).get("coords") or ())
        if len(pts) >= 2 and out.get("end"):
            total = _polyline_lengths(pts)[-1]
            along_j, _d = _project_along(pts, (out["end"][0], out["end"][1]))
            if along_j >= total * 0.5:
                along_start = max(0.0, along_j - lead_m)
                direction = 1.0        # travelling +along towards the junction
            else:
                along_start = min(total, along_j + lead_m)
                direction = -1.0       # travelling -along towards the junction
            out["start"] = _pose_at_along(pts, along_start, direction)
    out["snap"] = info
    return out, info


def variants(group, lanes, bays, actions=DEFAULT_ACTIONS, lead_m=BM.LEAD_M):
    """(candidates, skipped) for one derived group; candidates[0] is base.

    Every candidate's start/end is first SNAPPED onto its own LC
    (snap_group) -- the base candidate is the snapped group, and the actions
    move from there.  ``snap`` on each candidate records how far the snap moved
    each end, so a pose that had to travel far is visible.
    """
    lanes_by_id = _lanes_by_id(lanes)
    key = group_key(group)
    snapped, snap_info = snap_group(group, lanes_by_id, lead_m=lead_m)
    base = _copy_group(snapped, {"kind": u"base"})
    base["candidate_id"] = candidate_id(key, base)
    base["group_key"] = key
    out = [base]
    skipped = []
    for kind, delta in actions or ():
        if kind == u"start_back":
            cand, why = _start_back(snapped, lanes_by_id, delta)
        elif kind == u"goal_fwd":
            cand, why = _goal_fwd(snapped, lanes_by_id, delta)
        elif kind == u"next_bay":
            cand, why = _next_bay(snapped, lanes_by_id, bays)
        else:
            cand, why = None, u"unknown_action"
        if cand is None:
            skipped.append(({"kind": kind, "delta_m": delta}, why))
            continue
        cand["candidate_id"] = candidate_id(key, cand)
        cand["group_key"] = key
        cand["snap"] = dict(snap_info)
        out.append(cand)
    return out, skipped


def variants_for(groups, lanes, bays, actions=DEFAULT_ACTIONS, lead_m=BM.LEAD_M):
    all_candidates = []
    all_skipped = []
    for group in groups or ():
        cands, skipped = variants(group, lanes, bays, actions, lead_m=lead_m)
        all_candidates.extend(cands)
        for action, why in skipped:
            all_skipped.append((group_key(group), action, why))
    return all_candidates, all_skipped
