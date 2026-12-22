# -*- coding: utf-8 -*-
"""push_candidates -- the small action grid around one baseline MW push point.

WHY THIS EXISTS
---------------
The baseline generator picks ONE start/goal per lane pair (retract only when the
start pose hits FE, lead only when the turn needs it, first bay after the lead).
The simulation loop needs alternatives to compare against that baseline without
letting anything invent free (x, y) coordinates.

So one push point becomes a short list of CANDIDATES.  Each candidate is the
same lane pair with exactly one action applied to one end:

    base          the baseline push point, untouched
    start_back    the start moved d metres further back along start_lane
    goal_fwd      the goal moved d metres further along the target lane
    next_bay      the goal moved to the next bay after the one the base used

Every candidate is built with the same core.mawan helpers the generator uses
(_walk_back / _point_at / _pose_clear / _project), so a candidate can never
place a pose the generator would have refused for an FE collision.  A candidate
that cannot be built (no room on the lane, pose hits FE, no next bay) is simply
not offered; it is never clamped into something else.

Pure Python on purpose: the module is testable without QGIS or the DLL and is
shared by tools/sim_loop and any future review dialog.
"""
from __future__ import print_function

import copy
import math

from ..core import mawan as C

#: Actions offered by default.  Kept as data so a caller (or a later dialog)
#: can change the grid without touching the builders below.
DEFAULT_ACTIONS = (
    (u"start_back", 2.0),
    (u"start_back", 4.0),
    (u"goal_fwd", 10.0),
    (u"next_bay", None),
)

#: Minimum movement for an action to count; below this it is the same pose.
MIN_MOVE_M = 0.5


def _lanes_by_id(model):
    return dict((lane["laneID"], lane) for lane in model.get("lanes") or ())


def candidate_id(base_key, candidate):
    """Stable id for one (push point, action) pair."""
    action = candidate.get("action") or {}
    kind = action.get("kind") or u"base"
    if kind == u"base":
        return u"%s|base" % (base_key,)
    if kind == u"next_bay":
        return u"%s|next_bay" % (base_key,)
    return u"%s|%s%+g" % (base_key, kind, float(action.get("delta_m") or 0.0))


def _copy_group(group, action):
    out = copy.deepcopy(group)
    out["action"] = dict(action)
    return out


def _start_back(group, lanes, params, rings, delta_m):
    """Start moved delta_m further back along the group's start lane."""
    lane = lanes.get(group.get("start_lane"))
    if lane is None:
        return None, u"start_lane_missing"
    step = float(C.RETRACT_STEP_M)
    at = float(group.get("start_s") or 0.0)
    target_at = at - float(delta_m)
    if target_at < -1e-9:
        return None, u"no_room"
    found = C._walk_back(lane, params, rings, step, start_at=target_at)
    if found is None:
        return None, u"no_clear_pose"
    pose, new_at = found
    moved = at - float(new_at)
    if moved < MIN_MOVE_M:
        return None, u"no_room"
    out = _copy_group(group, {"kind": u"start_back", "delta_m": float(delta_m)})
    out["start"] = [float(pose[0]), float(pose[1]), float(pose[2])]
    out["start_s"] = float(new_at)
    out["retract_m"] = float(group.get("retract_m") or 0.0) + moved
    return out, u""


def _goal_s(target, point):
    projected = C._project(target["pts"], point)
    return float(projected[1]) if projected is not None else 0.0


def _goal_fwd(group, lanes, params, rings, delta_m):
    """Goal moved delta_m further along the target lane."""
    target = lanes.get(group.get("dst"))
    if target is None or not target.get("pts"):
        return None, u"target_missing"
    s0 = _goal_s(target, (group["end"][0], group["end"][1]))
    s1 = min(float(target["len"]) - MIN_MOVE_M, s0 + float(delta_m))
    if s1 - s0 < MIN_MOVE_M:
        return None, u"no_room"
    point, heading = C._point_at(target["pts"], s1)
    if point is None or heading is None:
        return None, u"no_room"
    pose = (point[0], point[1], heading)
    if not C._pose_clear(pose, params, rings):
        return None, u"goal_fe"
    out = _copy_group(group, {"kind": u"goal_fwd", "delta_m": float(delta_m)})
    out["end"] = [float(pose[0]), float(pose[1]), float(pose[2])]
    out["goal_s"] = float(s1)
    return out, u""


def _next_bay(group, lanes, params, rings):
    """Goal moved to the next bay after the one the base goal is on."""
    target = lanes.get(group.get("dst"))
    if target is None or not target.get("bays"):
        return None, u"no_bays"
    bays = sorted(target["bays"], key=lambda bay: float(bay["s"]))
    s0 = _goal_s(target, (group["end"][0], group["end"][1]))
    for bay in bays:
        if float(bay["s"]) <= s0 + MIN_MOVE_M:
            continue
        point, heading = C._point_at(target["pts"], float(bay["s"]))
        if point is None or heading is None:
            continue
        pose = (bay["foot"][0], bay["foot"][1], heading)
        if not C._pose_clear(pose, params, rings):
            return None, u"goal_fe"
        out = _copy_group(group, {"kind": u"next_bay"})
        out["end"] = [float(pose[0]), float(pose[1]), float(pose[2])]
        out["goal_s"] = float(bay["s"])
        out["first_bay"] = bay.get("name") or out.get("first_bay") or u""
        return out, u""
    return None, u"no_next_bay"


def variants(group, model, params, rings=None, actions=DEFAULT_ACTIONS):
    """All candidates for one baseline push point.

    Returns (candidates, skipped).  ``candidates[0]`` is always the base
    candidate (the baseline push point as generated); every candidate carries
    ``candidate_id`` and ``action``.  ``skipped`` is [(action, reason)] for the
    actions that could not be built -- reported, never silently dropped.
    """
    rings = list(rings or ())
    lanes = _lanes_by_id(model)
    key = C.group_key(group)
    base = _copy_group(group, {"kind": u"base"})
    base["candidate_id"] = candidate_id(key, base)
    base["group_key"] = key
    out = [base]
    skipped = []
    for kind, delta in actions or ():
        if kind == u"start_back":
            cand, why = _start_back(group, lanes, params, rings, delta)
        elif kind == u"goal_fwd":
            cand, why = _goal_fwd(group, lanes, params, rings, delta)
        elif kind == u"next_bay":
            cand, why = _next_bay(group, lanes, params, rings)
        else:
            cand, why = None, u"unknown_action"
        if cand is None:
            skipped.append(({"kind": kind, "delta_m": delta}, why))
            continue
        cand["candidate_id"] = candidate_id(key, cand)
        cand["group_key"] = key
        out.append(cand)
    return out, skipped


def variants_for(groups, model, params, rings=None, actions=DEFAULT_ACTIONS):
    """Flatten ``variants`` over a list of baseline groups."""
    all_candidates = []
    all_skipped = []
    for group in groups or ():
        cands, skipped = variants(group, model, params, rings, actions)
        all_candidates.extend(cands)
        for action, why in skipped:
            all_skipped.append((C.group_key(group), action, why))
    return all_candidates, all_skipped


def apply_action(base_group, action, model, params, rings=None):
    """Rebuild one candidate from the BASELINE group plus an action dict.

    ``base_group`` must be the unmodified baseline push point; applying an
    action to an already-moved group is not supported (it would move the pose
    twice).  Returns (group, reason); reason is "" on success.
    """
    action = dict(action or {})
    kind = action.get("kind") or u"base"
    if kind == u"base":
        return _copy_group(base_group, action), u""
    lanes = _lanes_by_id(model)
    rings = list(rings or ())
    if kind == u"start_back":
        return _start_back(base_group, lanes, params, rings,
                           float(action.get("delta_m") or 0.0))
    if kind == u"goal_fwd":
        return _goal_fwd(base_group, lanes, params, rings,
                         float(action.get("delta_m") or 0.0))
    if kind == u"next_bay":
        return _next_bay(base_group, lanes, params, rings)
    return None, u"unknown_action"
