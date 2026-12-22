# -*- coding: utf-8 -*-
"""plan -- one Run: obstacles, queries, the DLL call, and the output layer.

The steps are separate functions on purpose. ``plan_groups`` never writes a layer
and ``write_results`` never calls the DLL, so each half can be tested on its own --
and the half that touches files is the half a failed run must not have reached.

WHAT THE ARCMAP BUILD DID HERE, AND WHAT CHANGED
------------------------------------------------
Old flow: Validate GP tool -> extract obstacles with arcpy cursors -> pickle a job
-> spawn N 32-bit workers -> read a custom binary back -> write the layer with
arcpy cursors. Six hops, five of them only there to cross a bitness boundary.

New flow: read the FE with QGIS -> pack -> call the DLL once (it is already a
thread pool) -> upsert the layer through its provider. The ladder pieces that
earned their keep (fast box, shape fallbacks, code-99 micro-adjust) are ported in
planner/ladder.py; the parts that existed to work around arcpy are gone.
"""
from __future__ import print_function

import math
import os
import time

from ..core import convention as K
from ..core import vehicle as VEHICLE
from ..core import goalsnap as SNAP
from ..planner import abi
from ..planner import bridge as BRIDGE
from ..planner import tuning as TUNING
from ..qgisio import layers as LAYERS
from ..qgisio import output as OUT
from ..qgisio import read as READ
from ..qgisio import write as WRITE
from . import report as REPORT
from . import store as STORE

#: A path longer than this many times the straight-line distance is refused as a
#: loop. The old code's own threshold; it exists because a planner that cannot
#: reach a goal will happily drive a circle and call it a solution.
ODD_PATH_RATIO = 2.0

#: How much extra path a full 180-degree turn may take, on top of ODD_PATH_RATIO.
#: A U-turn with a 14 m trailer sweeps a wide circle: 4-6x the straight distance is
#: normal, and rejecting it as "a loop" threw away two good groups on the real yard.
ODD_PATH_TURN_GAIN = 4.0

#: A real 180-degree U-turn can be ~10x the straight distance when the two poses
#: are close: B5022->Y2512 is 12.1 m straight and the V1 loop is 125.2 m (10.3x).
#: Keep 12x rejected as a loop, but accept this genuine U-turn sweep.
ODD_PATH_UTURN_RATIO = 11.0

#: Below this distance (metres) the loop allowance is raised: a 90-degree turn in a
#: tight gap cannot be short. ODD_PATH_SHORT_GAIN is how much extra ratio applies at
#: zero distance, tapering to none at ODD_PATH_SHORT_M.
#: A query is "tight" when the heading changes a lot in a short distance: the search
#: has to swing the trailer inside a small area and can take minutes. Those are solved
#: analytically first.
TIGHT_MAX_M = 30.0
TIGHT_MIN_TURN = 90.0

#: Search box margin (metres) for an all-tight batch. 30 m is twice the longest
#: displacement those queries have and still leaves room to swing a 14 m trailer.
TIGHT_BOX_M = 30.0

#: A U-turn is not a tight two-leg manoeuvre: the target is close and the heading
#: flips, but the actual path is a 100 m loop.  The tight-pose box strategy would
#: clamp that loop to ±30 m and make it impossible.
UTURN_MIN_TURN = 150.0

ODD_PATH_SHORT_M = 25.0
ODD_PATH_SHORT_GAIN = 4.0

#: Codes that mean "the search says nothing useful" and are worth another pass
#: with a looser box. 3 is a proof, 5 is an admission of exhaustion.
CODES_UNCERTAIN = (3, 5)


# ---------------------------------------------------------------------------
# Obstacles
# ---------------------------------------------------------------------------
#: Names that mean "this is the obstacle layer". Discovery uses them to break a
#: tie, because taking the first polygon in the tree is exactly how a project with
#: both OB and FE ends up planning against OB: OB sits higher in the legend.
FE_NAME_HINTS = (u"FE", u"FENCE", u"围栏", u"障碍", u"OBSTACLE", u"OB_")


def _looks_like_fe(name):
    upper = (u"%s" % (name or u"")).upper()
    return any(hint in upper for hint in FE_NAME_HINTS)


def _discover_fe():
    """The obstacle layer to use when nothing is configured.

    Prefer a layer whose name says FE; only fall back to "first polygon" if none
    does. Silently taking the first polygon is how the constraint layer got built
    from OB while the operator had FE selected somewhere else.
    """
    candidates = [layer for layer in LAYERS.project_layers()
                  if READ.is_polygon(layer) and READ.count(layer) > 0]
    hinted = [layer for layer in candidates if _looks_like_fe(layer.name())]
    if hinted:
        return hinted[0], u"自动发现（设置里没指定 FE，按名字挑的）"
    if candidates:
        return candidates[0], u"自动发现（设置里没指定 FE，用了第一个多边形图层）"
    return None, u"自动发现失败（工程里没有多边形图层）"


def fe_origin(cfg, layer):
    """Where the FE came from, for the report.

    "生成了 OB 为基地的约束图层" was impossible to answer from the output because
    nothing said which layer had been read, let alone why.
    """
    if layer is None:
        return u"（无）"
    configured = u"%s" % (cfg.get("fe") or u"")
    if not configured:
        return _discover_fe()[1]
    source = u"%s" % (layer.source() or u"")
    if os.path.normcase(os.path.abspath(configured.split(u"|")[0])) == \
            os.path.normcase(os.path.abspath(source.split(u"|")[0])):
        return u"设置里指定"
    return u"设置里的路径打不开，退回自动发现"


def fe_layer(cfg):
    """(layer, problem) for the configured or discovered obstacle layer."""
    configured = u"%s" % (cfg.get("fe") or u"")
    # The settings store layer.source(), and for a GeoPackage that is
    # "file.gpkg|layername=xxx" -- which os.path.exists() rejects. The configured
    # layer was therefore silently ignored and discovery took over, which is how a
    # project with OB above FE produced an OB-based constraint layer while the
    # operator had FE selected. Strip the suffix before touching the filesystem.
    path = configured.split(u"|")[0]
    layer = None
    if path and os.path.exists(path):
        # Look in the project FIRST. A shapefile without a .prj has no CRS of its
        # own, and the operator has already assigned one to the layer in the
        # legend ("修复工程坐标系"); opening the path standalone would throw that
        # away and the tool would refuse to plan in "degrees".
        layer = OUT._existing(path, OUT.default_layer_name(path))
        if layer is None:
            # name it after its own file: labelling every fallback "FE" is how the
            # report ended up saying FE while it was reading OB
            layer = WRITE.open_layer(path, OUT.default_layer_name(path),
                                     OUT.default_layer_name(path))
    if layer is None or not layer.isValid():
        layer, _why = _discover_fe()
    if layer is None:
        return None, (u"没有找到障碍多边形（FE）。规划器只认多边形：给点或线它会"
                      u"当成没有障碍，而且不会报错。")
    if not READ.is_polygon(layer):
        return None, (u"「%s」不是多边形图层，不能当 FE。" % layer.name())
    return layer, None


#: Values an obstacle layer's type field may carry that are NOT physical
#: obstacles. A layer exported from the map production pipeline usually mixes
#: them in: 限速区 and 空隙 are DRIVABLE, and treating them as walls makes every
#: pose inside them come back as "终点位姿撞障碍" (code 2) with nothing to explain
#: it. Measured on the Wanhai export: OB has 3 speed_limit_area + 2 gap + 2 blank
#: on top of its 95 real obstacles.
NON_OBSTACLE_TYPES = (u"speed_limit_area", u"gap", u"lane", u"lane_area",
                      u"driving", u"road", u"parking_space", u"guide_area")

#: Field names these exports use for the area classification.
TYPE_FIELDS = (u"area_type", u"type", u"typc", u"kind", u"TYPE")


def fe_warnings(layer):
    """Report obstacle-type values that are really drivable areas."""
    if layer is None:
        return []
    names = [u"%s" % (f.name(),) for f in layer.fields()]
    upper = dict((n.upper(), n) for n in names)
    field = None
    for candidate in TYPE_FIELDS:
        if candidate.upper() in upper:
            field = upper[candidate.upper()]
            break
    if field is None:
        return []

    counts = {}
    index = layer.fields().lookupField(field)
    if index < 0:
        return []
    for feature in layer.getFeatures():
        value = (u"%s" % (feature[index],)).strip()
        if value in (u"", u"NULL", u"None"):
            value = u"(空)"
        counts[value] = counts.get(value, 0) + 1

    drivable = [(value, n) for value, n in sorted(counts.items())
                if value.lower() in NON_OBSTACLE_TYPES or value == u"(空)"]
    if not drivable:
        return []
    detail = u"、".join(u"%s ×%d" % (value, n) for value, n in drivable)
    return [(u"warn",
             u"FE「%s」里有 %d 类不是实体障碍的面（%s）。限速区、空隙这类是"
             u"可行驶面：位姿落在里面会直接回 code 2「终点位姿撞障碍」。"
             u"确认这个图层是不是你要的 FE。"
             % (layer.name(), len(drivable), detail))]


def obstacles(cfg):
    """(rings, layer, problem). Rings are metres, raw, one per polygon ring."""
    layer, problem = fe_layer(cfg)
    if problem:
        return [], None, problem
    rings = READ.read_rings(layer)
    if not rings:
        return [], layer, (u"FE 图层「%s」里没有多边形，规划器会以为没有障碍。"
                           % layer.name())
    return rings, layer, None


# ---------------------------------------------------------------------------
# Groups -> queries
# ---------------------------------------------------------------------------
def groups_to_queries(groups, rings=None, snap=True):
    """[{qid, sx, sy, sphi, stphi, ex, ey, ephi, group}] from ledger groups.

    The goal heading is snapped to the nearest fence edge first: a drawn end line
    is a sketch, and a couple of degrees off comes back as "no path" on a goal
    that is perfectly reachable. The start heading is never snapped -- the rig is
    already standing there.

    Groups whose pose is unusable (missing, non-finite, trailer folded too far)
    are kept out of the query list and reported by the caller.
    """
    queries = []
    skipped = []
    for index, group in enumerate(groups or []):
        try:
            start = group["start"]
            end = group["end"]
            sx, sy, sphi = float(start[0]), float(start[1]), float(start[2])
            ex, ey, ephi = float(end[0]), float(end[1]), float(end[2])
        except (KeyError, TypeError, ValueError, IndexError):
            skipped.append((group, u"位姿缺失或不是数字"))
            continue
        if not all(map(math.isfinite, (sx, sy, sphi, ex, ey, ephi))):
            skipped.append((group, u"位姿里有非有限值"))
            continue

        note = u""
        if snap and rings:
            ephi2, dist, snapped, shift = SNAP.snap_goal_heading(ex, ey, ephi, rings)
            if snapped:
                note = (u"终点朝向摆正 %.2f°（离围栏 %.1f m）"
                        % (math.degrees(shift), dist))
                ephi = ephi2
        stphi = group.get("trailer_phi")
        stphi = None if stphi is None else float(stphi)
        queries.append({
            "qid": index,
            "sx": sx, "sy": sy, "sphi": sphi, "stphi": stphi,
            "ex": ex, "ey": ey, "ephi": ephi,
            "group": group,
            "note": note,
        })
    return queries, skipped


# ---------------------------------------------------------------------------
# Planning (no writing)
# ---------------------------------------------------------------------------
#: H3: budget for the RELAXED (obstacle-free) pass that seeds a corridor.
#:
#: Measured on the Adani bay-head groups (9 groups, 1.5M budget, 1 thread):
#:   plain search                       1/9 in 306 s
#:   the relaxation (no obstacles)      9/9 in  20 s
#:   guided search with its corridor    4/9 in  46 s  (+1 more from the fallback)
#: The relaxation keeps the whole rig -- kinematics, the 72 deg articulation
#: limit, the 0.3 deg trailer-at-goal rule -- and drops only the FE. So its
#: path is a manoeuvre the machine could drive in open space. For these tight
#: poses the corridor around THAT path prunes the real search to a band that
#: still contains the answer, where the lane-routed corridors measured useless.
RELAX_GUIDE_BUDGET = 1500000


def _relax_corridors(cfg, queries, tuning, core, rep):
    """Run the obstacle-free relaxation; return {qid: [(x, y), ...]}.

    The budget is its own setting: there is nothing to avoid, so the relaxation
    needs just enough expansions to find a manoeuvre, not the cheapest one.
    Failing to find one simply means that query keeps its ordinary search.
    """
    try:
        budget = int(cfg.get("relax_guide_budget") or 0)
    except (TypeError, ValueError):
        budget = 0
    budget = budget or RELAX_GUIDE_BUDGET
    relax_tuning = TUNING.build(cfg, dual_pass=False,
                                overrides={"max_expanded": budget},
                                queries=len(queries))
    relaxed = core.plan(queries, [], relax_tuning)
    corridors = {}
    for qid, record in relaxed.items():
        if record.get("code") != 0:
            continue
        path = record.get("path") or []
        if len(path) >= 2:
            corridors[qid] = [(p[0], p[1]) for p in path]
    rep.info(u"松弛解（不带障碍、其余规矩不变）：%d/%d 成功，预算 %d 次展开；"
             u"用它的路径当走廊。" % (len(corridors), len(queries), budget))
    return corridors


def _tight_corridor(start, end, radius, half_width=None):
    """A band for a tight manoeuvre, built from the two HEADINGS.

    A tight pose (>= 90 deg of heading change within 30 m) cannot be solved by the
    analytic two-leg arc: the two legs are about 9 m each and a 6.9-8.0 m radius needs
    most of that just for the tangent, so the fitted line turns into a jack-knife (a
    179 deg articulation was measured). The corridor does not need to BE the path -- it
    only has to contain it -- so the same two-headings corner is used as a generous
    band, which prunes the search without dictating the trajectory.
    """
    from . import smooth as SMOOTH
    from . import route as ROUTE
    if not start or not end or len(start) < 3 or len(end) < 3:
        return None
    corner = SMOOTH._line_meet((start[0], start[1]), start[2],
                               (end[0], end[1]), end[2])
    if corner is None:
        return [(start[0], start[1]), (end[0], end[1])]
    if ((corner[0] - start[0]) * math.cos(start[2]) +
            (corner[1] - start[1]) * math.sin(start[2])) < 0.0:
        return [(start[0], start[1]), (end[0], end[1])]
    leg_a = math.hypot(corner[0] - start[0], corner[1] - start[1])
    leg_b = math.hypot(end[0] - corner[0], end[1] - corner[1])
    if leg_a < 1e-6 or leg_b < 1e-6:
        return [(start[0], start[1]), (end[0], end[1])]
    return ROUTE.fillet_corner([(start[0], start[1]), corner, (end[0], end[1])],
                              radius=max(float(radius or 0.0), 1.0), steps=24)


def _tight_counts(queries):
    """(tight, uturn) counts; a U-turn is deliberately never "tight".

    The tight-pose heuristic was measured on 90-degree two-leg turns.  A
    180-degree U-turn can share the same short start-goal distance, but its path
    is a large loop, so putting it in the ±30 m tight box is wrong.
    """
    tight = uturn = 0
    for query in queries or ():
        group = query.get(u"group") or {}
        start_p = group.get(u"start") or []
        end_p = group.get(u"end") or []
        if len(start_p) < 3 or len(end_p) < 3:
            continue
        straight = float(BRIDGE.straight_distance(start_p, end_p))
        turn = abs((((end_p[2] or 0.0) - (start_p[2] or 0.0) + math.pi)
                    % (2 * math.pi)) - math.pi)
        degrees = math.degrees(turn)
        if degrees >= UTURN_MIN_TURN:
            uturn += 1
            continue
        if straight <= TIGHT_MAX_M and degrees >= TIGHT_MIN_TURN:
            tight += 1
    return tight, uturn


#: A flatbed goal behind the start heading needs a loop the machine cannot do on
#: the spot: no reverse, minimum turning circle 50.2 m. Measured on the replica FE,
#: one such group spent 260 s through two 6M passes and still returned code 5 --
#: and every pass was exploring the same narrow slot it started in. Behind goals
#: are now a single 120k pass: enough for a real detour (open-space ones solve in a
#: few thousand expansions), bounded enough that a bad selection fails in seconds
#: instead of minutes. The report says why and what to change.
BEHIND_FLATBED_MAX_EXPANDED = 120000


def _forward_of(query):
    """Signed distance of the goal along the start heading (negative = behind)."""
    group = query.get("group") or {}
    start = group.get("start") or []
    end = group.get("end") or []
    if len(start) < 3 or len(end) < 3:
        return 0.0
    sphi = float(start[2])
    return ((float(end[0]) - float(start[0])) * math.cos(sphi) +
            (float(end[1]) - float(start[1])) * math.sin(sphi))


def _flatbed_behind(queries):
    """qids of flatbed queries whose goal sits behind the start heading."""
    return set(query["qid"] for query in queries
               if _forward_of(query) < -1.0)


def _behind_cap(cfg):
    """Configured budget, but never more than the fast behind-goal pass allows."""
    try:
        configured = int(cfg.get("max_expanded") or 0)
    except (TypeError, ValueError):
        configured = 0
    if configured > 0:
        return min(configured, BEHIND_FLATBED_MAX_EXPANDED)
    return BEHIND_FLATBED_MAX_EXPANDED


def _heading_gap(query):
    """(bearing_to_goal_deg, start_heading_deg, signed_gap_deg)."""
    group = query.get("group") or {}
    start = group.get("start") or []
    end = group.get("end") or []
    if len(start) < 3 or len(end) < 3:
        return 0.0, 0.0, 0.0
    bearing = math.degrees(math.atan2(float(end[1]) - float(start[1]),
                                      float(end[0]) - float(start[0])))
    heading = math.degrees(float(start[2]))
    gap = bearing - heading
    while gap > 180.0:
        gap -= 360.0
    while gap < -180.0:
        gap += 360.0
    return bearing, heading, gap


def _free_turn_deg(query, rings, params, limit_deg=90.0):
    """How many degrees the flatbed can turn at the start before its body hits.

    This is the number that explains a failed behind goal: a 15.5 m body on a
    7.99 m arc can only use the part of the turn its corners have room for. It
    is a diagnostic only; the planner itself uses the DLL's collision.
    """
    from . import smooth as SMOOTH

    group = query.get("group") or {}
    start = group.get("start") or []
    if len(start) < 3:
        return 0.0
    length = float(params.get("length") or 15.30) + 2 * float(
        params.get("safety") or 0.0)
    width = float(params.get("width") or 2.95) + 2 * float(
        params.get("safety") or 0.0)
    radius = float(params.get("turn_radius") or 7.99)
    best = 0.0
    step = 0.25
    for direction in (1.0, -1.0):
        x, y, th = float(start[0]), float(start[1]), float(start[2])
        turned = 0.0
        n = max(1, int(math.ceil(math.radians(limit_deg) / (step / radius))))
        dth = direction * math.radians(limit_deg) / n
        for _ in range(n):
            x += step * math.cos(th + dth * 0.5)
            y += step * math.sin(th + dth * 0.5)
            th += dth
            if SMOOTH._box_hits_rings(
                    SMOOTH._body_corners(x, y, th, length, width, 0.0),
                    rings):
                break
            turned += abs(dth)
        best = max(best, math.degrees(turned))
    return best


def plan_groups(cfg, groups, progress=None, cancel=None, core=None,
                chunk=None, guides=None):
    """Plan every group. Returns (results_by_qid, report).

    Does NOT touch a layer: a run that fails half way must leave the output as it
    was, and the caller decides what to write.

    When ``guide_mode`` is auto/force, corridors are attached and a group that
    fails WITH a corridor (code 3 or 5) is re-planned without one. That fallback
    is the reason a corridor can never make a plannable group unplannable -- it
    can only cost the time of the first pass.
    """
    from ..core import vehicle as VEHICLE
    from . import guide as GUIDE

    rep = REPORT.Report(u"Forward Planner：规划")
    rings, fe, problem = obstacles(cfg)
    if problem:
        rep.error(problem)
        return {}, rep

    queries, skipped = groups_to_queries(groups, rings, snap=True)
    for group, why in skipped:
        rep.error(u"组 %s：%s，跳过" % (K.text(group.get("group_no")), why))
    if not queries:
        rep.error(u"没有可规划的组（%d 个在位姿检查阶段被跳过）。" % len(skipped))
        return {}, rep

    for level, message in fe_warnings(fe):
        rep.add(level, message)

    tuning = TUNING.build(cfg, queries=len(queries))
    rep.info(u"FE「%s」%d 个环（来源：%s）；%d 个查询；%s"
             % (fe.name(), len(rings), fe_origin(cfg, fe), len(queries),
                TUNING.describe(cfg, tuning).splitlines()[0]))

    # TIGHT POSES: NO BAND, TIGHTER BOX.
    #
    # Three approaches were measured on two real 18 m / 90 deg queries:
    #   analytic two-leg arc    -> 179 deg articulation (a jack-knife, not a path)
    #   band, half width 5 m    -> guided pass failed 2/2, fell back
    #   band, half width 12 m   -> guided pass failed 2/2, fell back
    # The band is a guess around a curve the search must discover, and the guided
    # pass also prunes the Dubins shot, which is exactly the analytic piece a tight
    # turn needs. So a band is NOT built for these; instead the search BOX is
    # tightened, which cuts space rather than guessing a shape.
    if cfg.flag("analytic_tight"):
        try:
            tight, uturns = _tight_counts(queries)
            if tight == len(queries) and tight:
                tuning.box_mode = 1
                tuning.bound_margin = TIGHT_BOX_M
                rep.info(u"%d 组都是紧位姿（≥90° 转向且 <30 m）："
                         u"搜索框收紧到 ±%.0f m，不建走廊（实测走廊对此无益）。"
                         % (tight, TIGHT_BOX_M))
            elif uturns and not tight:
                rep.info(u"%d 组是 U 型掉头（≥150°）：保留走廊/默认搜索框，"
                         u"不套用紧位姿 ±%.0f m 收缩。"
                         % (uturns, TIGHT_BOX_M))
            elif tight or uturns:
                rep.info(u"紧位姿 %d 组 / U 型掉头 %d 组；本批混合，"
                         u"保持默认搜索框。" % (tight, uturns))
        except Exception as exc:                   # noqa: BLE001
            STORE.log_error(u"tight_box", u"%s" % (exc,))
    mode = u"%s" % (cfg.get("guide_mode") or u"off")
    corridors = {}
    band_widths = {}
    packed = None
    if guides is not False and mode in (u"auto", u"force"):
        corridors, greport = GUIDE.corridors_for(cfg, queries, mode)
        rep.extend(greport.items)
        if mode == u"force" and not corridors:
            rep.error(u"引导模式是「强制」，但没有可用走廊。"
                      u"先点「建走廊」，或把模式改成「自动」。")
            return {}, rep
        if corridors:
            packed = GUIDE.pack(corridors, queries, cfg, tuning,
                                width_overrides=band_widths)

    # H3 (relax_guide): a relaxed, obstacle-free plan seeds a corridor for any
    # query that has none. Off by default: it changes which paths the search is
    # allowed to find, so it is the operator's call (see RELAX_GUIDE_BUDGET).
    if VEHICLE.relax_guide_default(cfg) and queries:
        try:
            if core is None:
                core = BRIDGE.Core()
            relaxed = _relax_corridors(cfg, queries, tuning, core, rep)
            added = 0
            for qid, pts in relaxed.items():
                if qid not in corridors:
                    corridors[qid] = pts
                    added += 1
            if added:
                packed = GUIDE.pack(corridors, queries, cfg, tuning,
                                    width_overrides=band_widths)
        except Exception as exc:                       # noqa: BLE001
            STORE.log_error(u"relax_guide", u"%s" % (exc,))
            rep.warn(u"松弛解引导失败（不影响本次搜索）：%s" % (exc,))

    started = time.time()
    from . import cache as CACHE
    groups_by_qid = dict((q["qid"], q.get("group") or {}) for q in queries)
    if cfg.flag("cache"):
        hits, misses = CACHE.lookup(cfg, queries)
    else:
        hits, misses = {}, list(queries)
    try:
        stored = len(CACHE.load(cfg)) if cfg.flag("cache") else 0
    except Exception as exc:                       # noqa: BLE001
        stored = -1
        rep.warn(u"缓存文件读不出来：%s" % (exc,))
    rep.info(u"缓存：%s；文件里 %d 条；本次命中 %d 组"
             % (u"开" if cfg.flag("cache") else u"关", stored, len(hits)))

    if hits:
        # Name the groups, not just the count: "3 组命中缓存" leaves the operator
        # unable to tell WHICH results were reused, and a reused row looks exactly
        # like a freshly planned one in the output layer.
        by_qid_group = dict((q["qid"], int((q.get("group") or {}).get("group_no") or 0))
                            for q in queries)
        numbers = sorted(by_qid_group.get(qid, 0) for qid in hits)
        shown = u"、".join(u"%d" % n for n in numbers[:12])
        extra = u"" if len(numbers) <= 12 else u" 等 %d 组" % len(numbers)
        rep.info(u"命中缓存 %d 组：%s%s（坐标 + FE + 形状参数都没变，直接复用，未重算）"
                 % (len(hits), shown, extra))

    # NOTE: the analytic two-leg fit was tried here first and REMOVED. For an 18 m
    # displacement with 90 deg of heading change the two legs are ~9 m each, a 6.9-8.0 m
    # radius needs almost all of that for the tangent, and the fitted line ends in a
    # 179 deg articulation -- a jack-knife, not a trajectory. Tight poses are handled
    # with a CORRIDOR instead (see below), which prunes the search without pretending
    # to know the path.
    results = dict(hits)
    if misses:
        try:
            if core is None:
                core = BRIDGE.Core()
            behind_ids = set()
            if VEHICLE.is_flatbed(cfg):
                try:
                    behind_ids = _flatbed_behind(misses)
                except Exception as exc:               # noqa: BLE001
                    STORE.log_error(u"flatbed_behind", u"%s" % (exc,))
            behind = [q for q in misses if q["qid"] in behind_ids]
            rest = [q for q in misses if q["qid"] not in behind_ids]
            if behind:
                cap = _behind_cap(cfg)
                for query in behind:
                    query["behind"] = True
                behind_tuning = TUNING.build(
                    cfg, dual_pass=False,
                    overrides={"max_expanded": cap},
                    queries=len(behind))
                rep.warn(u"平板车：%d 组终点在车头后方（不能倒车），已按 %d 次展开、"
                         u"单趟快速判定；找到绕行会正常输出，找不到会在秒级结束。"
                         % (len(behind), cap))
                results.update(core.plan(
                    behind, rings, behind_tuning,
                    chunk=chunk or BRIDGE.default_chunk(
                        len(behind), behind_tuning.batch_threads),
                    progress=progress, cancel=cancel, guides=None))
            if rest:
                rest_packed = packed
                if packed is not None and len(rest) != len(misses):
                    # The guide arrays are indexed per query in the call; a split
                    # batch needs its own packing or every corridor shifts.
                    rest_packed = GUIDE.pack(corridors, rest, cfg, tuning,
                                             width_overrides=band_widths)
                results.update(core.plan(
                    rest, rings, tuning,
                    chunk=chunk or BRIDGE.default_chunk(len(rest),
                                                        tuning.batch_threads),
                    progress=progress, cancel=cancel, guides=rest_packed))
                if rest_packed is not None:
                    results, fallback = _unguided_retry(core, rest, rings, tuning,
                                                        results, corridors)
                    if fallback:
                        rep.warn(u"%d 组走廊引导失败（code 3/5），已用自由搜索回退成功。"
                                 % fallback)
                        failed_groups = [int((q.get("group") or {}).get("group_no") or 0)
                                         for q in rest
                                         if (results.get(q["qid"]) or {}).get("fallback")]
                        try:
                            rep.extend(GUIDE.mark_failed(cfg, failed_groups).items)
                        except Exception as exc:             # noqa: BLE001
                            STORE.log_error(u"mark_failed", u"%s" % (exc,))
        except FileNotFoundError as exc:
            rep.error(u"%s" % (exc,))
            return {}, rep
        except Exception as exc:
            STORE.log_error(u"plan_groups", u"%s" % (exc,))
            rep.error(u"规划失败：%s" % (exc,))
            return {}, rep

        if cfg.flag("cache"):
            stored = CACHE.store(cfg, results, groups_by_qid)
            if stored:
                rep.info(u"%d 组结果已存入缓存（位姿、FE、形状参数不变时下次直接复用）。"
                         % stored)
    elapsed = time.time() - started

    results = _postprocess(queries, results, rep, cfg=cfg)
    _collision_notes(queries, results, rings, rep, fe, core=core,
                     tuning=tuning, cfg=cfg)
    behind_qids = set(q["qid"] for q in queries if q.get("behind"))
    behind_failed = [q for q in queries if q.get("behind") and
                     (results.get(q["qid"]) or {}).get("code") != 0]
    if behind_failed:
        rep.warn(u"平板车：%d 组终点在车头后方，已按快速预算 %d 次展开单趟判定，"
                 u"没有找到可行绕行。目标在后方又不能倒车，通常需要绕到通道口/"
                 u"掉头区；请把起点或终点移到有转弯余地的位置，或让起点朝向"
                 u"直接指向目标（现场允许的话）。"
                 % (len(behind_failed), _behind_cap(cfg)))
        for query in behind_failed[:4]:
            bearing, heading, gap = _heading_gap(query)
            turn = _free_turn_deg(query, rings, VEHICLE.get(cfg))
            need = abs(gap)
            text = (u"组 %s：起点朝向 %.0f°、目标方位 %.0f°（差 %.0f°）；"
                    u"起点处 15.5 m 车身最多只能转 %.0f°"
                    % (K.text((query.get("group") or {}).get("group_no")),
                       heading, bearing, gap, turn))
            if turn + 1.0 < need:
                text += (u"，不够本组所需的 %.0f°。这个通道里平板车转不过来；"
                         u"同两个点只要把起点朝向转向目标就能规划。" % need)
            rep.warn(text)
    planned = sum(1 for r in results.values() if r["code"] == 0)
    with_corridor = 0
    guided = 0
    fell_back = 0
    if packed is not None:
        for qid, record in results.items():
            if qid not in corridors or qid in behind_qids:
                continue
            with_corridor += 1
            if record.get("code") != 0:
                continue
            if record.get("fallback"):
                fell_back += 1
            else:
                guided += 1
                record["guided"] = True
    if packed is None:
        tail = u""
    elif with_corridor == 0:
        tail = u"，没有组匹配到走廊"
    else:
        tail = u"，%d 组带走廊（%d 组由引导直接求出" % (with_corridor, guided)
        tail += u"，%d 组回退自由搜索）" % fell_back if fell_back else u"）"
    rep.info(VEHICLE.describe(cfg))
    # Say what the collision box actually is. The flatbed's envelope is padded here
    # (2.95 + 0.10 per side, 15.30 + 0.10 per end) and NOT in the core, and a run that
    # does not print it leaves the operator to guess which width the answer assumed.
    try:
        if VEHICLE.is_flatbed(cfg):
            eff_len, eff_wid, half = VEHICLE.envelope(cfg)
            params = VEHICLE.get(cfg)
            rep.info(u"包络：宽 %.2f + %.2f/侧 = %.2f（半宽 %.3f）；"
                     u"长 %.2f + %.2f/端 = %.2f"
                     % (params["width"], params.get("safety") or 0.0, eff_wid, half,
                        params["length"], params.get("safety") or 0.0, eff_len))
    except Exception as exc:                       # noqa: BLE001
        STORE.log_error(u"envelope_report", u"%s" % (exc,))
    note = VEHICLE.approximation(cfg)
    if note:
        rep.warn(u"车型「%s」：%s" % (VEHICLE.label(cfg), note))
    if cfg.flag("cache"):
        # ALWAYS show the key's ingredients and what is stored. "没有命中" on its own
        # cannot be acted on: the operator needs to see WHICH part of the key changed
        # (the fence's fingerprint, the shape parameters, the corridor) and how many
        # records the file holds.
        try:
            import hashlib as _hash
            env = CACHE.fingerprint(cfg)
            stored = CACHE.load(cfg)
            parts = env.split(u"|")
            rep.info(u"缓存键：FE=%s 形状=%s 走廊=%s；文件里 %d 条；本次命中 %d 组"
                     % (_hash.md5(parts[1].encode()).hexdigest()[:8] if len(parts) > 1 else u"-",
                        _hash.md5(parts[2].encode()).hexdigest()[:8] if len(parts) > 2 else u"-",
                        _hash.md5(parts[4].encode()).hexdigest()[:8] if len(parts) > 4 else u"-",
                        len(stored), len(hits)))
        except Exception:                          # noqa: BLE001
            pass
    if hits:
        rep.info(u"其中 %d 组是缓存复用（0 秒），真正新规划 %d 组。"
                 % (len(hits), len(misses)))
    rep.info(u"规划完成：%d/%d 成功，墙钟 %.1f s（%d 线程%s）。"
             % (planned, len(queries), elapsed, max(1, tuning.batch_threads),
                tail))
    for note in [q["note"] for q in queries if q.get("note")][:6]:
        rep.info(note)
    return results, rep


def _unguided_retry(core, queries, rings, tuning, results, corridors):
    """Re-plan the corridor failures without a corridor. Returns (results, n)."""
    retry = [q for q in queries
             if results.get(q["qid"], {}).get("code") in CODES_UNCERTAIN]
    if not retry:
        # Nothing failed. Returning HERE used to mean the "guided" flag was never
        # set -- so a run where every group succeeded through its corridor reported
        # "0 组用了走廊", the one case where the corridor plainly did its job.
        return results, 0
    try:
        again = core.plan(retry, rings, tuning,
                          chunk=BRIDGE.default_chunk(len(retry), tuning.batch_threads),
                          guides=None)
    except Exception as exc:
        STORE.log_error(u"unguided_retry", u"%s" % (exc,))
        return results, 0
    merged = dict(results)
    fixed = 0
    for qid, record in again.items():
        previous = merged.get(qid) or {}
        if previous.get("code") == 0:
            continue
        record["fallback"] = True
        merged[qid] = record
        if record.get("code") == 0:
            fixed += 1
    return merged, fixed


# ---------------------------------------------------------------------------
# Why a pose collides
# ---------------------------------------------------------------------------
def _point_in_ring(point, ring):
    """Ray casting. Only used to EXPLAIN a collision, never to decide one -- the
    DLL owns that answer and uses the vehicle box, not a point."""
    x, y = point
    inside = False
    n = len(ring)
    j = n - 1
    for i in range(n):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > y) != (yj > y)) and \
                (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def explain_collision(pose, rings):
    """(rings containing the point, nearest edge distance) -- for the report."""
    point = (float(pose[0]), float(pose[1]))
    inside = [ring for ring in rings if _point_in_ring(point, ring)]
    nearest = None
    for ring in rings:
        _phi, dist = SNAP.nearest_edge_heading(point[0], point[1], [ring])
        if dist is not None and (nearest is None or dist < nearest):
            nearest = dist
    return len(inside), nearest


#: Vehicle geometry fallback for a collision explanation when no config is known.
#: Kept as the truck's line; the real text comes from VEHICLE.collision_text(cfg).
RIG_TEXT = u"车头 6.369 m、挂车 14.136 m、宽 2.80/2.72 m（各加 0.20 m 安全余量）"


def _pose_probe(core, rings, tuning, pose, trailer_phi):
    """Does the WHOLE RIG fit at this pose? Ask the DLL.

    A zero-length query makes the search trivial: the DLL checks the start pose
    (code 1) and the goal pose and returns immediately. Using the DLL keeps this
    diagnostic honest -- it is the same poseCollides the planner uses, not a Python
    re-implementation that could disagree with it about an inflated 7x3 m box.
    """
    if core is None:
        return None
    query = {"qid": 0, "sx": pose[0], "sy": pose[1], "sphi": pose[2],
             "stphi": trailer_phi, "ex": pose[0], "ey": pose[1],
             "ephi": pose[2]}
    try:
        results = core.plan([query], rings, tuning, chunk=None)
    except Exception:
        return None
    code = int((results.get(0) or {}).get("code") or 0)
    return code == 1


def _is_constraint_layer(layer):
    names = set((u"%s" % (f.name(),)).upper() for f in layer.fields())
    if u"SOURCE" not in names:
        return False
    index = layer.fields().lookupField(u"SOURCE")
    for feature in layer.getFeatures():
        value = (u"%s" % (feature[index],)).strip().lower()
        if value in (u"constraint", u"cushion"):
            return True
    return False


def _collision_notes(queries, results, rings, rep, fe, core=None, tuning=None,
                     cfg=None):
    """Say WHY code 1/2 happened, in terms the operator can act on.

    "终点位姿撞障碍" with no more detail is unactionable: is the goal inside a
    stack, or is the 7x3 m vehicle only clipping an edge two metres away? The
    operator comparing against ArcMap needs to know which of the two it is.
    """
    for query in queries:
        record = results.get(query["qid"]) or {}
        code = record.get("code")
        if code not in (1, 2):
            continue
        # The query holds sx/sy/sphi and ex/ey/ephi -- NOT "start"/"end". Reading
        # the group's poses here raised KeyError('end') the first time a group came
        # back as code 2, and the whole Run reported "规划失败：'end'" instead of
        # explaining the collision. A diagnostic must never be able to break the
        # run it is diagnosing.
        if code == 1:
            pose = (query["sx"], query["sy"], query["sphi"])
        else:
            pose = (query["ex"], query["ey"], query["ephi"])
        group = query.get("group") or {}
        count, nearest = explain_collision(pose, rings)
        label = u"起点" if code == 1 else u"终点"
        text = (u"组 %s 的%s (%.2f, %.2f) 撞障碍"
                % (K.text(group.get("group_no")), label, pose[0], pose[1]))
        if count:
            text += u"：落在 %d 个障碍环内部" % count
        if nearest is not None:
            text += u"，点位离最近的环边 %.2f m" % nearest
        text += u"。FE 用的是「%s」" % fe.name()
        rep.warn(text)

        if count:
            rep.warn(u"  点位落在环内部，多半是点在了堆场/轨道面上；"
                     u"或者这个 FE 把可行驶区也算成了障碍。")
            continue

        # The point is clear, so the RIG is what collides. Prove it with the DLL.
        collides = _pose_probe(core, rings, tuning, pose,
                               query.get("stphi"))
        if collides is True:
            from ..core import vehicle as VEHICLE
            rig_text = (VEHICLE.collision_text(cfg) if cfg is not None
                        else RIG_TEXT)
            rep.warn(u"  点位本身在障碍外（%.2f m），但整车摆在这个位姿上就压线了："
                     u"%s。"
                     % (nearest if nearest is not None else 0.0, rig_text))
            rep.warn(u"  也就是说问题不在点位，而在这个朝向/位置下整车放不下。"
                     u"可以试着把终点往路中间挪，或换个朝向再画一次。")
        elif collides is False:
            from ..core import vehicle as VEHICLE
            if cfg is not None and VEHICLE.is_single_body(cfg):
                rep.warn(u"  整车在这个位姿上是空的（已用 DLL 验证），所以是终点"
                         u"朝向/位姿判定的问题；单机车没有挂车折角。")
            else:
                rep.warn(u"  整车在这个位姿上是空的（已用 DLL 验证），所以是终点判定里"
                         u"挂车折角/朝向的问题，不是位置问题。")
        if _is_constraint_layer(fe):
            rep.warn(u"  当前 FE 是「约束层」：角上加了圆角，比原始 FE 更严。"
                     u"想和 ArcMap 对比，把 FE 换成原始围栏再跑同一组。")


def _postprocess(queries, results, rep, cfg=None):
    """Attach the group, measure the path, classify its modes, refuse a loop."""
    from ..core import pathmodes as PATHMODES
    from ..core import vehicle as VEHICLE

    # A full-eight flatbed cannot reverse, and its minimum turning circle is
    # 2*pi*R = 50.2 m. A legitimate detour for a goal beside or behind it is
    # therefore several times the straight distance, and the truck's ratio guard
    # rejected the only legal answer (measured: 15 m pure lateral -> 65.25 m,
    # 5 m/180 deg U-turn -> 60.43 m). The floor is TWO full turning circles: a
    # manoeuvre that needs more than that to reach a nearby goal is a loop, but
    # the cases above are not.
    flatbed = cfg is not None and VEHICLE.is_flatbed(cfg)
    flatbed_floor = 0.0
    if flatbed:
        radius = float(VEHICLE.get(cfg).get("turn_radius") or 0.0)
        if radius > 0.0:
            flatbed_floor = 4.0 * math.pi * radius

    by_qid = {}
    for query in queries:
        qid = query["qid"]
        record = results.get(qid)
        if record is None:
            record = {"qid": qid, "code": abi.CODE_INTERNAL, "path": [],
                      "vehicle": [], "trailer": [], "expanded": 0,
                      "anytime_stop": 0, "cost": 0.0, "best_dist": 0.0}
        record["group"] = query["group"]
        record["group_no"] = int(query["group"].get("group_no") or 0)
        if record["code"] == 0 and record["path"]:
            length = BRIDGE.straight_length(record["path"])
            straight = BRIDGE.straight_distance(query["group"]["start"],
                                               query["group"]["end"])
            # A U-TURN IS NOT A LOOP. When the goal heading is ~180 degrees from the
            # start, the truck has to swing round, and the path is legitimately several
            # times the straight distance -- the trailer sweeps a circle. Judging that
            # with the straight-path ratio rejected two perfectly good 掉头 groups
            # (127 -> -52 degrees) on the real yard. The ratio is relaxed by the turn
            # angle instead.
            turn = abs((((query["group"]["end"][2] or 0.0)
                         - (query["group"]["start"][2] or 0.0) + math.pi)
                        % (2 * math.pi)) - math.pi)
            ratio = ODD_PATH_RATIO + ODD_PATH_TURN_GAIN * (turn / math.pi)
            # SHORT manoeuvres legitimately wander. Turning a 14 m trailer through 90
            # degrees inside a 20 m gap needs room to swing, so the same ratio that
            # makes sense over 100 m calls a 30 m path a loop. Below
            # ODD_PATH_SHORT_M the allowance is raised.
            if straight < ODD_PATH_SHORT_M:
                ratio += ODD_PATH_SHORT_GAIN * (1.0 - straight / ODD_PATH_SHORT_M)
            if math.degrees(turn) >= UTURN_MIN_TURN:
                ratio = max(ratio, ODD_PATH_UTURN_RATIO)
            limit = max(straight * ratio, 1.0)
            if flatbed_floor > 1.0:
                limit = max(limit, flatbed_floor)
            if straight > 1e-6 and length > limit:
                record["code"] = abi.CODE_ODD_PATH
                record["loop_ratio"] = length / straight
                # SAY WHY when the answer is a loop because the machine cannot reverse.
                # The flatbed has no reverse in the Maywan travel task, so a goal that
                # sits beside or behind the machine can ONLY be reached by driving round.
                # The old message called every one of those "侧方后方" and blamed reverse
                # even for a U-turn; name the geometry instead.
                if flatbed:
                    try:
                        sx, sy, sphi = (query["group"]["start"] + [0.0, 0.0, 0.0])[:3]
                        ex, ey = query["group"]["end"][0], query["group"]["end"][1]
                        forward = ((ex - sx) * math.cos(sphi) +
                                   (ey - sy) * math.sin(sphi))
                        lateral = (-(ex - sx) * math.sin(sphi) +
                                   (ey - sy) * math.cos(sphi))
                        if forward < -2.0:
                            where = u"车头后方 %.1f m" % (-forward)
                        elif abs(forward) <= 2.0 and abs(lateral) >= 2.0:
                            where = u"正侧方 %.1f m" % abs(lateral)
                        else:
                            where = u"侧前方（前 %.1f m、横 %.1f m）" % (forward, lateral)
                        if math.degrees(turn) >= UTURN_MIN_TURN:
                            where += u"、且要掉头 %.0f°" % math.degrees(turn)
                        rep.warn(u"组 %s：终点在%s，平板车不能倒车，只能绕行；"
                                 u"本次 %.1f m 超过判据 %.1f m，已拒收。"
                                 % (K.text(record["group_no"]), where, length, limit))
                    except Exception:              # noqa: BLE001
                        pass
            record["length"] = length

            # WHAT THE LINE ASKS THE MACHINE TO DO. The flatbed's crab sections are
            # a different mode, not a different curvature, and they are the poses
            # where it must stop. Classify before smoothing; the metrics travel to
            # the path row and the sidecar layers (see write_results). For the truck
            # and the stacker the fields are zero: they have no crab mode, and a
            # few degrees of travel/heading difference on their paths is noise, not
            # a manoeuvre.
            if flatbed:
                modes = PATHMODES.analyse(record["path"])
            else:
                modes = {"crab_m": 0.0, "crab_n": 0, "stops_n": 0,
                         "crab_runs": [], "stops": []}
            record["mode_analysis"] = modes
            record["crab_m"] = modes["crab_m"]
            record["crab_n"] = modes["crab_n"]
            record["stops"] = modes["stops_n"]

            # Single-body machines get the staircase smoothed into a driving line.
            # The search proves the corridor free; the smoothing must not leave it,
            # so it is re-checked against the obstacles and dropped if it does.
            if cfg is not None:
                try:
                    from . import smooth as SMOOTH
                    params = VEHICLE.get(cfg)
                    # ONLY the rear-steered stacker gets the two-leg arc fit and the
                    # smoothing. A flatbed is a bicycle + crab machine: a two-leg arc
                    # would replace a legal crab manoeuvre with a turn it may not be
                    # able to make, and the truck has its own trailer to re-check.
                    if params.get("model") == u"rear_steer":
                        rings, _fe, _p = obstacles(cfg)
                        # FIRST try the driver's shape: leave on the start heading,
                        # arc once with the machine's radius, arrive on the goal
                        # heading. Only the obstacle layer is checked; if it does not
                        # clear, fall through to smoothing the search's own path.
                        fitted = SMOOTH.fit_two_legs(
                            query["group"]["start"], query["group"]["end"],
                            float(params.get("turn_radius") or 0.0),
                            rings=rings, length=params["length"],
                            width=params["width"],
                            safety=params.get("safety") or 0.0)
                        if fitted:
                            record["path"] = fitted
                            record["vehicle"] = SMOOTH.frames_for(
                                fitted, params["length"], params["width"],
                                params.get("safety") or 0.0)
                            record["length"] = BRIDGE.straight_length(fitted)
                            record["fitted"] = True
                            by_qid[qid] = record
                            continue
                        picked, ok = SMOOTH.smooth_path(
                            record["path"], rings=rings,
                            length=params["length"], width=params["width"],
                            safety=params.get("safety") or 0.0)
                        if ok:
                            record["path"] = picked
                            record["vehicle"] = SMOOTH.frames_for(
                                picked, params["length"], params["width"],
                                params.get("safety") or 0.0)
                            record["smoothed"] = True
                            record["length"] = BRIDGE.straight_length(picked)
                    elif params.get("model") == u"flatbed" and \
                            record["code"] == 0 and not modes["crab_n"]:
                        # ARC-ONLY flatbed paths are smoothed like a driving line.
                        # A path with crab is left alone: smooth_path rebuilds the
                        # headings from the line, which would silently turn every
                        # crab section into an arc the machine cannot drive.
                        rings, _fe, _p = obstacles(cfg)
                        eff_len, eff_wid, _half = VEHICLE.envelope(cfg)
                        picked, ok = SMOOTH.smooth_path(
                            record["path"], rings=rings,
                            length=eff_len, width=eff_wid, safety=0.0,
                            passes=3, min_spacing=0.25,
                            max_curvature=1.0 / max(
                                float(params.get("turn_radius") or 1.0), 1e-6))
                        if ok:
                            record["path"] = picked
                            record["vehicle"] = SMOOTH.frames_for(
                                picked, eff_len, eff_wid, 0.0)
                            record["smoothed"] = True
                            record["length"] = BRIDGE.straight_length(picked)
                            modes = PATHMODES.analyse(picked)
                            record["mode_analysis"] = modes
                            record["crab_m"] = modes["crab_m"]
                            record["crab_n"] = modes["crab_n"]
                            record["stops"] = modes["stops_n"]
                except Exception:                      # noqa: BLE001
                    pass
        by_qid[qid] = record

    bad = [(r["group_no"], r["code"]) for r in by_qid.values() if r["code"] != 0]
    if bad:
        hist = {}
        for _no, code in bad:
            hist[code] = hist.get(code, 0) + 1
        rep.warn(u"未成功的组：%s（%s）"
                 % (u", ".join(u"%s=%d" % (abi.CODE_MEANING.get(code, code), n)
                               for code, n in sorted(hist.items())), len(bad)))
    return by_qid


# ---------------------------------------------------------------------------
# Writing
# ---------------------------------------------------------------------------
def describe_output(cfg=None):
    """A readable list of what is in the output layer right now.

    WHY THIS EXISTS. To read one path's attributes in QGIS the operator has to know
    that the canvas menu only offers 复制坐标 / 选择要素, that the select tool acts on
    the CURRENT layer, and that the attribute table has a "show selected only"
    switch. That is a lot of QGIS for the question "how long is this line", and it
    is the question they asked while staring at a selected path.
    """
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"路径属性")
    path = u"%s" % (cfg.get("out") or STORE.default_output_path())
    try:
        layer, _created = OUT.ensure_output(path)
    except Exception as exc:                         # noqa: BLE001
        rep.error(u"打不开输出图层：%s" % (exc,))
        return rep, []
    rows = OUT.read_rows(layer)
    if not rows:
        rep.info(u"输出图层还是空的：%s" % os.path.basename(path))
        return rep, rows
    rep.info(u"%s：%d 条路径" % (os.path.basename(path), len(rows)))
    for row in rows:
        rep.info(u"组 %-4s PATH_ID %-4s 长 %8.2f m  点 %-5s 状态 %-2s %s"
                 % (K.text(row.get("GROUP_NO")), K.text(row.get("PATH_ID")),
                    float(row.get("LEN_M") or 0.0), K.text(row.get("POINTS")),
                    K.text(row.get("CODE_NO")), K.text(row.get("RUN_ID"))))
    return rep, rows


def write_results(cfg, results, run_id=None, sweep=False):
    """Upsert the planned paths (and footprints) into the output layer."""
    rep = REPORT.Report(u"Forward Planner：写输出")
    path = u"%s" % (cfg.get("out") or u"") or STORE.default_output_path()
    if not path:
        rep.error(u"没有设置输出图层。")
        return rep, {}

    try:
        layer, created = OUT.ensure_output(path)
    except Exception as exc:
        STORE.log_error(u"write_results.ensure", u"%s" % (exc,))
        rep.error(u"输出图层创建失败：%s" % (exc,))
        return rep, {}
    if created:
        OUT.add_to_project(layer)
        rep.info(u"新建输出图层：%s" % path)

    run_id = run_id or time.strftime("run_%Y%m%d_%H%M%S")
    records = []
    for record in results.values():
        if record.get("code") != 0 or not record.get("path"):
            continue
        group = record.get("group") or {}
        records.append({
            u"GROUP_NO": record.get("group_no") or int(group.get("group_no") or 0),
            u"SRC_OID": record.get("qid") or 0,
            u"PAIR_KEY": K.text(group.get(K.BAY_TAG)),
            u"CODE_NO": int(record["code"]),
            u"COST": float(record.get("cost") or 0.0),
            u"LEN_M": float(record.get("length") or 0.0),
            u"POINTS": len(record.get("path") or []),
            u"NODES": int(record.get("expanded") or 0),
            u"ANYTIME": int(record.get("anytime_stop") or 0),
            u"CRAB_M": float(record.get("crab_m") or 0.0),
            u"CRAB_N": int(record.get("crab_n") or 0),
            u"STOPS": int(record.get("stops") or 0),
            "path": record["path"],
        })
        records[-1]["cached"] = bool(record.get("cached"))
        # Every row carries the lane table's fixed columns; unset ones stay empty/0.
        for key, value in K.PATH_DEFAULTS.items():
            records[-1][key] = value
        if VEHICLE.is_flatbed(cfg):
            mode = u"full8" if cfg.flag("flatbed_full8") else u"hybrid"
        else:
            mode = u""
        records[-1][u"DRIVE_MODE"] = mode

    if not records:
        rep.warn(u"没有成功的组可写（全部 code ≠ 0）。输出图层未改动。")
        return rep, {}

    written, path_ids, deleted = OUT.upsert_paths(layer, records, run_id=run_id)
    # Say WHERE the replaced rows came from. "替换 10 行" alone cannot be read: it is
    # either the same coordinates re-planned against a different FE (real work) or the
    # same coordinates served from the cache (no work at all), and the operator has to
    # be able to tell those apart from the report alone.
    cached_rows = sum(1 for r in (records or ()) if r.get("cached"))
    extra = (u"，其中 %d 行来自缓存（未重算）" % cached_rows) if cached_rows else u""
    rep.info(u"写入 %s：新增 %d 行，替换 %d 行%s（RUN_ID=%s）"
             % (os.path.basename(path), written, deleted, extra, run_id))

    if sweep:
        _write_sweeps(cfg, path, results, rep)
    path_id_by_group = {}
    for record in records:
        path_id_by_group[int(record[u"GROUP_NO"])] = int(record.get(u"PATH_ID") or 0)
    wrote_marks = _write_mode_marks(cfg, path, results, path_id_by_group,
                                    [int(r[u"GROUP_NO"]) for r in records], rep)
    return rep, {"written": written, "deleted": deleted, "path_ids": path_ids,
                 "layer": layer, "run_id": run_id, "marks": wrote_marks}


def _write_sweeps(cfg, out_path, results, rep):
    """Write the vehicle/trailer footprint layers, one row per planned group."""
    wrote = 0
    # A rear-steered single body has no trailer. Writing that layer anyway produced a
    # file with one empty-ish row on every stacker run -- a layer that CANNOT have a
    # meaning, sitting next to the real one.
    single_body = VEHICLE.is_single_body(cfg)
    suffixes = ((K.SWEEP_VEHICLE_SUFFIX, "vehicle"),)
    if not single_body:
        suffixes += ((K.SWEEP_TRAILER_SUFFIX, "trailer"),)
    for suffix, key in suffixes:
        rows = []
        for record in results.values():
            if record.get("code") != 0:
                continue
            frames = record.get(key) or []
            if not frames:
                continue
            rows.append({"GROUP_NO": record.get("group_no") or 0,
                         "QUERY_ID": record.get("qid") or 0,
                         "frames": frames})
        if not rows:
            continue
        try:
            layer, sweep_path = OUT.ensure_sweep(out_path, suffix)
        except Exception as exc:
            STORE.log_error(u"write_sweeps.%s" % suffix, u"%s" % (exc,))
            rep.warn(u"%s 扫掠层写不了：%s" % (suffix, exc))
            continue
        n = OUT.upsert_sweeps(layer, rows)
        OUT.add_to_project(layer)
        wrote += n
        rep.info(u"扫掠层 %s：%d 行"
                 % (os.path.basename(sweep_path), n))
    return wrote


def _write_mode_marks(cfg, out_path, results, path_id_by_group, groups, rep):
    """Write the flatbed's crab runs and stop poses next to the output.

    A crab section and an arc are the same polyline in the path layer; the two
    sidecars are what tells the machine where it travels sideways (and at which
    body heading) and where it must halt and re-steer. They are written for the
    flatbed only -- for a truck or a stacker they would be empty layers with no
    meaning, which is the same mistake the empty trailer-sweep layer used to be.
    """
    if not VEHICLE.is_flatbed(cfg):
        return 0
    crab_rows, stop_rows = [], []
    for record in results.values():
        if record.get("code") != 0 or not record.get("path"):
            continue
        analysis = record.get("mode_analysis")
        if not analysis:
            continue
        path = record["path"]
        group_no = int(record.get("group_no") or 0)
        path_id = int(path_id_by_group.get(group_no) or 0)
        for run in analysis.get("crab_runs") or ():
            i0, i1 = int(run["i0"]), int(run["i1"])
            if i1 <= i0 or i1 > len(path) - 1:
                continue
            crab_rows.append({
                "GROUP_NO": group_no,
                "PATH_ID": path_id,
                "path": path[i0:i1 + 1],
                "CRAB_DEG": float(run["crab_deg"]),
                "LEN_M": float(run["length_m"]),
                "HEAD_DEG": float(run["heading_deg"]),
                "S0_M": float(run["start_s"]),
                "S1_M": float(run["end_s"]),
            })
        for stop in analysis.get("stops") or ():
            index = int(stop["i"])
            if index < 0 or index >= len(path):
                continue
            stop_rows.append({
                "GROUP_NO": group_no,
                "PATH_ID": path_id,
                "x": float(path[index][0]),
                "y": float(path[index][1]),
                "MODE_FROM": stop.get("mode_from") or "",
                "MODE_TO": stop.get("mode_to") or "",
                "ANGLE_DEG": float(stop.get("angle_to") or 0.0),
                "HEAD_DEG": float(stop["heading_deg"]),
                "S_M": float(stop["s_m"]),
            })

    wrote = 0
    stem, ext = os.path.splitext(out_path)
    jobs = ((K.CRAB_SUFFIX, u"line", K.CRAB_FIELDS, crab_rows,
             OUT.upsert_crab_runs, u"蟹行段"),
            (K.STOPS_SUFFIX, u"point", K.STOP_FIELDS, stop_rows,
             OUT.upsert_stop_points, u"停车点"))
    for suffix, kind, fields, rows, upsert, label in jobs:
        mark_path = stem + suffix + ext
        if not rows and not os.path.exists(mark_path):
            continue
        try:
            layer, mark_path = OUT.ensure_marks(out_path, suffix, kind, fields)
            n = upsert(layer, rows, groups=groups)
            OUT.add_to_project(layer)
            wrote += n
            rep.info(u"%s层 %s：%d 行" % (label, os.path.basename(mark_path), n))
            if n == 0 and not rows:
                try:
                    from qgis.core import QgsProject
                    QgsProject.instance().removeMapLayer(layer.id())
                except Exception:                  # noqa: BLE001
                    pass
        except Exception as exc:                       # noqa: BLE001
            STORE.log_error(u"write_mode_marks.%s" % suffix, u"%s" % (exc,))
            rep.warn(u"%s层写不了：%s" % (label, exc))
    return wrote


# ---------------------------------------------------------------------------
# One call for the button
# ---------------------------------------------------------------------------
def run(cfg, groups=None, progress=None, cancel=None, sweep=None, core=None):
    """Plan the pending groups and write the layer. Returns (report, summary).

    ONE load, one save. The dicts that get stamped are the dicts that get saved:
    stamping a fresh load and saving the original leaves the store saying "not
    written", so the next Run plans the same group again and the output gets a
    second row for one manoeuvre (the 7-manoeuvres-13-rows bug).
    """
    ledger = STORE.ledger(cfg)
    all_groups = ledger.load()
    pending = list(groups) if groups is not None else \
        [g for g in all_groups if not g.get("written")]
    if not pending:
        rep = REPORT.Report(u"Forward Planner：Run")
        rep.warn(u"没有待规划的组。先画组，或用「入栏规划器」生成入栏组。")
        return rep, {}

    # A never-written group whose number is already in the output layer must be
    # renumbered first, or planning it would overwrite somebody else's row.
    ledger.renumber_pending(pending, all_groups)

    results, rep = plan_groups(cfg, pending, progress=progress,
                               cancel=cancel, core=core)
    if not results:
        return rep, {}
    return finish(cfg, ledger, all_groups, pending, results, rep, sweep)


def finish(cfg, ledger, all_groups, pending, results, rep=None, sweep=None):
    """Write the layer and stamp the queue. MAIN THREAD ONLY.

    Split from the planning half so the GUI can plan inside a QgsTask and still
    write the layer where QGIS requires it -- layer providers are not safe to
    edit from a worker thread.
    """
    rep = rep or REPORT.Report(u"Forward Planner：写输出")
    sweep = cfg.flag("sweep") if sweep is None else bool(sweep)
    write_rep, summary = write_results(cfg, results, sweep=sweep)
    layer = OUT.ensure_output(cfg.get("out") or STORE.default_output_path())[0] \
        if summary.get("written") else None
    if layer is not None:
        summary["layer"] = layer
        summary["out_path"] = u"%s" % (layer.source().split(u"|")[0],)
    rep.extend(write_rep.items)

    stamped = ledger.mark_written(pending, list(results.values()))
    ledger.save(all_groups)
    if stamped:
        rep.info(u"已把 %d 组标记为已生成（下一次 Run 不再重复规划）。" % stamped)
    return rep, summary
