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
    new_along = max(0.0, min(length, new_along))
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
    new_along = max(0.0, min(length, new_along))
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


def variants(group, lanes, bays, actions=DEFAULT_ACTIONS):
    """(candidates, skipped) for one derived group; candidates[0] is base."""
    lanes_by_id = _lanes_by_id(lanes)
    key = group_key(group)
    base = _copy_group(group, {"kind": u"base"})
    base["candidate_id"] = candidate_id(key, base)
    base["group_key"] = key
    out = [base]
    skipped = []
    for kind, delta in actions or ():
        if kind == u"start_back":
            cand, why = _start_back(group, lanes_by_id, delta)
        elif kind == u"goal_fwd":
            cand, why = _goal_fwd(group, lanes_by_id, delta)
        elif kind == u"next_bay":
            cand, why = _next_bay(group, lanes_by_id, bays)
        else:
            cand, why = None, u"unknown_action"
        if cand is None:
            skipped.append(({"kind": kind, "delta_m": delta}, why))
            continue
        cand["candidate_id"] = candidate_id(key, cand)
        cand["group_key"] = key
        out.append(cand)
    return out, skipped


def variants_for(groups, lanes, bays, actions=DEFAULT_ACTIONS):
    all_candidates = []
    all_skipped = []
    for group in groups or ():
        cands, skipped = variants(group, lanes, bays, actions)
        all_candidates.extend(cands)
        for action, why in skipped:
            all_skipped.append((group_key(group), action, why))
    return all_candidates, all_skipped
