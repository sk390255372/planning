# -*- coding: utf-8 -*-
"""cache -- reuse a solved group instead of planning it again.

WHAT IT BUYS
------------
Re-planning is the whole cost of a Run: 4 groups measured 74.6 s through corridors
and 124 s free. An operator working through a yard changes ONE group at a time and
presses Run, so most of that work is repeated on groups whose inputs did not change.
A hit costs a file read.

WHAT IS IN THE KEY
------------------
Everything that can change the answer, and nothing that cannot:

    the two poses (rounded to 1 mm / 0.001 rad)
    the obstacle layer's identity -- path, size, mtime, layer name
    the shape constraints (start/goal straight, turn span/radius, budget, h_trailer)
    the corridor layer's identity and the guide mode
    WHICH MACHINE (profile and kinematic model): the same two poses answered for a
    truck, a stacker and a flatbed are three different paths, and the machine used to
    be missing from the key -- switching it silently returned the previous answer.
    For the flatbed the machine part also carries the mode-switch cost version
    (/crab2): that changed the answer without changing the file layout, and a
    file-wide version bump would have thrown away every truck group's cache.

Thread count and dual-pass are deliberately OUT: the planner is deterministic
across them (a test asserts identical expansions), so including them would throw
away good cache entries for no reason.

WHAT IS STORED
--------------
The whole record the writer needs, including the vehicle and trailer frames -- the
sweep layers are built from those, and a cache hit that lost them would silently
produce empty sweeps. Positions are rounded to 1 mm before storing: that is far
below the planner's own 0.25 m closed-set resolution and it keeps the file small.
"""
from __future__ import print_function

import hashlib
import json
import os

from ..core import convention as K

#: Bumped when the stored layout changes, so an old file is ignored rather than
#: misread. 2: the machine is part of the key.
#:
#: The flatbed's ANSWER changed with the mode-switch cost, but the stored layout
#: did not -- and bumping this file-wide would throw away every truck group's
#: cache (599 groups on the replica) for a change that cannot touch a truck path.
#: That change is therefore carried in the machine part of the key below
#: (``/crab2``); an old flatbed entry has no suffix and misses, a truck entry is
#: byte-identical and still hits.
CACHE_VERSION = 2

#: Tuning fields that change the ANSWER. Anything not in this list is either
#: deterministic-across-values (threads) or irrelevant to the path (dual_pass).
SHAPE_FIELDS = (u"start_straight", u"goal_straight", u"turn_span",
                u"turn_radius", u"max_expanded", u"h_trailer",
                # H3 changes which paths the guided pass may find, and the
                # corridor it uses is built in memory (not the guide layer the
                # corridor part of the key covers), so the flag must be here or
                # a pre-H3 entry would be served for a guided run.
                u"relax_guide", u"relax_guide_budget")


def cache_path(cfg):
    """``<output stem>_cache.json`` -- beside the layer it describes."""
    out = u"%s" % (cfg.get("out") or u"")
    if not out:
        return u""
    stem = os.path.splitext(os.path.abspath(out))[0]
    return u"%s_cache.json" % stem


def _file_identity(path, layer_name=u""):
    """(path, size, mtime) of a data source, or empty when it is missing.

    mtime+size is the cheap fingerprint: a re-export changes both, and a project
    that has not touched the fence keeps its cache.
    """
    path = u"%s" % (path or u"")
    path = path.split(u"|")[0]
    if not path or not os.path.exists(path):
        return u""
    try:
        stat = os.stat(path)
    except OSError:
        return u""
    return u"%s|%d|%d|%s" % (os.path.normcase(os.path.abspath(path)),
                             int(stat.st_size), int(stat.st_mtime),
                             layer_name)


def fingerprint(cfg):
    """The environment half of the key: FE, shape constraints, corridor, mode."""
    from . import plan as PLAN

    layer, problem = PLAN.fe_layer(cfg)
    fe = u"" if problem or layer is None else _file_identity(
        layer.source(), layer.name())
    # Numbers are normalised: the settings dialog writes floats (0.0) while the
    # defaults are ints (0), so the same setting produced two different keys and the
    # cache never hit again after the dialog had been opened once.
    def _norm(value):
        if value is None:
            return u"0"
        try:
            return u"%.6g" % float(value)
        except (TypeError, ValueError):
            return u"%s" % (value,)

    def _shape_value(name):
        # relax_guide is tri-state in the config (unset = the machine's default),
        # so the key must carry the EFFECTIVE value or an Adani project (unset,
        # ON) and an explicit-OFF one would share entries.
        if name == u"relax_guide":
            try:
                from ..core import vehicle as VEHICLE
                return 1 if VEHICLE.relax_guide_default(cfg) else 0
            except Exception:                              # noqa: BLE001
                return cfg.get(name)
        return cfg.get(name)

    shape = u",".join(u"%s=%s" % (name, _norm(_shape_value(name)))
                      for name in SHAPE_FIELDS)
    guide_mode = u"%s" % (cfg.get("guide_mode") or u"off")
    corridor = u""
    try:
        from . import guide as GUIDE
        corridor = _file_identity(GUIDE.guide_store_path(cfg), GUIDE.GUIDE_LAYER)
    except Exception:
        corridor = u""
    # The machine belongs in the environment half: the same poses answered for a
    # truck, a stacker and a flatbed are three different paths.
    try:
        from ..core import vehicle as VEHICLE
        model = u"%s" % (VEHICLE.get(cfg).get("model") or u"",)
        machine = u"%s/%s" % (VEHICLE.profile_of(cfg), model)
        if VEHICLE.profile_of(cfg) == VEHICLE.TRUCK:
            # 2026-12-22: the ordinary truck's geometry was synced to WH's
            # current VehicleParam.pb.txt (6.369 / 4.0 / ...).  The profile name
            # did not change, so entries planned with the old Wanhai geometry
            # must not be served as hits.  Keep the suffix to this profile so
            # Adani / stacker / flatbed entries remain valid.
            machine += u"/wh20261222"
        if model == u"flatbed":
            # Version the flatbed's ANSWER, not the whole cache file: /crab2 is
            # the mode-switch cost (arc/crab and crab-angle stops). A pre-fix
            # entry has no suffix and is a miss; truck/stacker entries are
            # unchanged and keep hitting.
            machine += u"/crab2"
            if cfg.flag("flatbed_full8"):
                # Same machine, different search space: a full8 answer must not
                # be served for a hybrid run, or vice versa.
                machine += u"/full8"
    except Exception:                                  # noqa: BLE001
        machine = u""
    return u"v%d|%s|%s|%s|%s|%s" % (CACHE_VERSION, fe, shape, guide_mode, corridor,
                                     machine)


def key_for(env, group):
    """One group's key, given the environment fingerprint."""
    try:
        start = group.get("start") or [0.0, 0.0, 0.0]
        end = group.get("end") or [0.0, 0.0, 0.0]
        trailer = group.get("trailer_phi")
    except AttributeError:
        return u""
    parts = [env,
             u"%.3f" % float(start[0]), u"%.3f" % float(start[1]),
             u"%.4f" % float(start[2]),
             u"%.3f" % float(end[0]), u"%.3f" % float(end[1]),
             u"%.4f" % float(end[2]),
             u"none" if trailer is None else u"%.4f" % float(trailer)]
    return hashlib.md5(u"|".join(parts).encode("utf-8")).hexdigest()


def load(cfg):
    path = cache_path(cfg)
    if not path or not os.path.exists(path):
        return {}
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except Exception:
        return {}
    if not isinstance(data, dict) or data.get("version") != CACHE_VERSION:
        return {}
    entries = data.get("entries")
    return entries if isinstance(entries, dict) else {}


def save(cfg, entries):
    path = cache_path(cfg)
    if not path:
        return False
    try:
        with open(path, "w", encoding="utf-8") as handle:
            json.dump({"version": CACHE_VERSION, "entries": entries}, handle,
                      ensure_ascii=False, sort_keys=True)
        return True
    except Exception:
        return False


def _round_points(points):
    out = []
    for point in points or ():
        try:
            out.append([round(float(point[0]), 3), round(float(point[1]), 3),
                        round(float(point[2]), 4)])
        except (TypeError, ValueError, IndexError):
            continue
    return out


def _round_frames(frames):
    out = []
    for frame in frames or ():
        try:
            out.append([[round(float(x), 3), round(float(y), 3)]
                        for x, y in frame])
        except (TypeError, ValueError):
            continue
    return out


def store(cfg, results, groups_by_qid, entries=None, env=None):
    """Add these successful results to the cache. Returns the number stored."""
    entries = load(cfg) if entries is None else dict(entries)
    env = fingerprint(cfg) if env is None else env
    added = 0
    for qid, record in (results or {}).items():
        if int(record.get("code") or 0) != 0:
            continue
        group = (groups_by_qid or {}).get(qid)
        if group is None:
            continue
        key = key_for(env, group)
        if not key:
            continue
        entries[key] = {
            "group_no": int(group.get("group_no") or 0),
            "expanded": int(record.get("expanded") or 0),
            "cost": float(record.get("cost") or 0.0),
            "path": _round_points(record.get("path")),
            "vehicle": _round_frames(record.get("vehicle")),
            "trailer": _round_frames(record.get("trailer")),
        }
        added += 1
    if added:
        save(cfg, entries)
    return added


def lookup(cfg, queries, entries=None, env=None):
    """({qid: result dict}, misses) -- hits are indistinguishable from a real run.

    The synthesised record carries the same fields the writer reads, so a cached
    group writes a byte-identical row (including the sweep layers) to a planned one.
    """
    entries = load(cfg) if entries is None else entries
    env = fingerprint(cfg) if env is None else env
    hits = {}
    misses = []
    for query in queries:
        group = query.get("group") or {}
        entry = entries.get(key_for(env, group)) if group else None
        if not entry or not entry.get("path"):
            misses.append(query)
            continue
        hits[query["qid"]] = {
            "qid": query["qid"],
            "code": 0,
            "expanded": int(entry.get("expanded") or 0),
            "cost": float(entry.get("cost") or 0.0),
            "path": [tuple(p) for p in entry.get("path") or ()],
            "vehicle": [[(x, y) for x, y in frame]
                        for frame in entry.get("vehicle") or ()],
            "trailer": [[(x, y) for x, y in frame]
                        for frame in entry.get("trailer") or ()],
            "cached": True,
        }
    return hits, misses


def prune(cfg, live_keys):
    """Drop entries that no live group can use any more."""
    entries = load(cfg)
    if not entries:
        return 0
    live = set(live_keys or ())
    kept = dict((key, value) for key, value in entries.items() if key in live)
    removed = len(entries) - len(kept)
    if removed:
        save(cfg, kept)
    return removed
