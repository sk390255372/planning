# -*- coding: utf-8 -*-
"""guide -- the corridor that used to be a separate toolbar.

WHAT A GUIDE IS
---------------
A polyline the search is not allowed to wander far from. That is all: the DLL
prunes grid expansions (and optionally Dubins samples) outside a half-width of it.
It adds no cost term, does not move the goal, and does not change collision
checking -- which is why a guided run and an unguided run produce the same answer
whenever the corridor contains the unguided path.

WHY IT IS A MODE HERE
---------------------
In ArcMap the corridor lived in a second add-in with its own config, its own
output layer and its own store. But a guided run needs the same FE, the same
groups, the same tuning and the same output schema -- the corridor is one more
input, not another workflow. So it is ``guide_mode`` on the one Run.

THREE QUALITIES, AND WHY WEAK IS NOT FREE
-----------------------------------------
    authored  a person drew or edited it            -> always used
    good      derived from a lane / a bay tag       -> always used
    learned   copied from a previous成功 path        -> always used
    weak      a straight line between the poses     -> only with guide_mode=force

A straight line between start and goal is almost never drivable (there is usually
a container in the middle), so using it by default makes runs SLOWER: the guided
pass fails, and the fallback pass then does the same work again. The ArcMap build
measured exactly this (5/6 succeeded but the batch got slower) and demoted weak to
opt-in. Same default here.
"""
from __future__ import print_function

import ctypes
import math
import os
import time

from ..core import convention as K
from ..qgisio import layers as LAYERS
from ..qgisio import output as OUT
from ..qgisio import read as READ
from ..qgisio import write as WRITE
from ..planner import abi
from . import report as REPORT
from . import store as STORE

GUIDE_LAYER = u"guide_lines"

#: A corridor longer than this, or whose ends are far from the group poses, is
#: stale/bogus (the 31fe>Y2033 group once produced a 3478 m guide).  Never write
#: or use it: a 19 m rig cannot need kilometres inside this yard.
GUIDE_MAX_LEN_M = 2000.0
GUIDE_MAX_ENDPOINT_M = 100.0

GUIDE_FIELDS = ((u"GROUP_NO", u"INT", 0),
                (u"PAIR_KEY", u"TEXT", 64),
                (u"QUALITY", u"TEXT", 16),
                (u"MAX_LEN_M", u"DOUBLE", 0),
                (u"POINTS", u"INT", 0))

AUTHORED, GOOD, LEARNED, WEAK = u"authored", u"good", u"learned", u"weak"
ALWAYS_USED = (AUTHORED, GOOD, LEARNED)


def guide_store_path(cfg):
    """``<output dir>/guide_lines.gpkg`` -- beside the thing it guides."""
    out = u"%s" % (cfg.get("out") or u"") or STORE.default_output_path()
    if not out:
        return os.path.join(os.getcwd(), u"%s.gpkg" % GUIDE_LAYER)
    # One guide file PER OUTPUT, named after it. A single guide_lines.gpkg beside
    # several outputs silently shares corridors between projects that happen to
    # live in the same folder -- and a corridor is only valid for the poses it was
    # built from.
    stem = os.path.splitext(os.path.abspath(out))[0]
    return u"%s_%s.gpkg" % (stem, GUIDE_LAYER)


def guide_layer(cfg, create=False):
    path = guide_store_path(cfg)
    if not os.path.exists(path):
        if not create:
            return None
        OUT.ensure_layer(path, GUIDE_LAYER, u"line", GUIDE_FIELDS)
        layer = WRITE.open_layer(path, GUIDE_LAYER, GUIDE_LAYER)
    else:
        layer = OUT._existing(path, GUIDE_LAYER)
    if layer is None and create:
        OUT.ensure_layer(path, GUIDE_LAYER, u"line", GUIDE_FIELDS)
        layer = WRITE.open_layer(path, GUIDE_LAYER, GUIDE_LAYER)
    return layer if (layer is not None and layer.isValid()) else None


# ---------------------------------------------------------------------------
# Building
# ---------------------------------------------------------------------------
def _blocked_samples(points, rings, step=1.0):
    """How many 1 m samples of this polyline fall INSIDE the FE.

    A corridor that crosses a fence is worse than no corridor: it prunes the search
    to a band the vehicle cannot use, the guided pass fails, and Run spends the time
    anyway on the fallback. The lane network especially must be checked -- LC
    geometry is surveyed separately from the fences and does not have to agree with
    them, which is exactly what the operator saw: a lane-routed corridor cutting
    across a stack.
    """
    if not rings or not points:
        return 0
    from . import route as ROUTE
    # The two ENDS are the operator's poses. A pose may legitimately sit hard against
    # a block (the planner decides whether it fits); counting those samples would
    # reject every corridor for such a group, which is the opposite of what this
    # check is for.
    guard = 2.0
    hits = 0
    for i in range(1, len(points)):
        ax, ay = points[i - 1]
        bx, by = points[i]
        length = math.hypot(bx - ax, by - ay)
        steps = max(1, int(length / step))
        for k in range(steps + 1):
            u = float(k) / steps
            point = (ax + (bx - ax) * u, ay + (by - ay) * u)
            if (math.hypot(point[0] - points[0][0], point[1] - points[0][1])
                    <= guard or
                    math.hypot(point[0] - points[-1][0],
                               point[1] - points[-1][1]) <= guard):
                continue
            for ring in rings:
                if ROUTE._inside(point, ring):
                    hits += 1
                    break
    return hits


def _length(points):
    total = 0.0
    for i in range(1, len(points)):
        total += math.hypot(points[i][0] - points[i - 1][0],
                            points[i][1] - points[i - 1][1])
    return total


def _simplify(points, tolerance=0.5):
    """Drop points that sit on the line through their neighbours.

    A routed corridor arrives with every lane junction in it (94 points for a 295 m
    path here), and a grid corridor arrives as a staircase. Neither helps the
    planner -- the band only cares about the shape -- and both look like several
    overlapping lines on the map, which is what the operator reported.
    """
    if len(points) <= 2:
        return list(points)
    out = [points[0]]
    for i in range(1, len(points) - 1):
        ax, ay = out[-1]
        bx, by = points[i]
        cx, cy = points[i + 1]
        cross = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
        base = math.hypot(cx - ax, cy - ay)
        if base <= 0.0 or cross / base > tolerance:
            out.append(points[i])
    out.append(points[-1])
    return out


def _straight(start, end):
    return [(float(start[0]), float(start[1])), (float(end[0]), float(end[1]))]


def _from_output_paths(cfg):
    """{GROUP_NO: [(x, y), ...]} from the last successful计划."""
    path = u"%s" % (cfg.get("out") or u"")
    if not path or not os.path.exists(path):
        return {}
    layer = OUT._existing(path, OUT.default_layer_name(path))
    if layer is None:
        return {}
    out = {}
    for feature in layer.getFeatures():
        try:
            group_no = int(feature[u"GROUP_NO"])
            status = int(feature[u"CODE_NO"])
        except (KeyError, TypeError, ValueError):
            continue
        if status != 0:
            continue
        geom = feature.geometry()
        if geom is None or geom.isEmpty():
            continue
        try:
            pts = [(p.x(), p.y()) for p in geom.asPolyline()]
        except Exception:
            continue
        if len(pts) >= 2:
            out[group_no] = pts
    return out


def build(cfg=None, groups=None, quality=None):
    """Write a corridor for every pending group. Never overwrites an authored one.

    Sources, best first:

        authored  a person drew it                       -> never touched
        learned   the path a previous Run produced       -> copied
        good      ROUTED ALONG THE LANE NETWORK          -> new default for a group
                                                            that has nothing better
        weak      start -> end straight line             -> only with 引导：强制

    The routed one is the point: a straight line through a yard goes through
    containers, and the measurement showed what that does -- nodes pruned 97 % AND
    the solution cut away (code 0 -> 3). Routing along the LC centre lines gives a
    corridor that a vehicle could actually drive, so it prunes without killing the
    answer.
    """
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"Forward Planner：建走廊")
    ledger = STORE.ledger(cfg)
    pending = groups if groups is not None else \
        [g for g in ledger.load() if not g.get("written")]
    if not pending:
        rep.warn(u"没有待规划的组，走廊没什么可建的。先画组或先生成入栏组。")
        return rep

    learned = _from_output_paths(cfg)
    layer = guide_layer(cfg, create=True)
    if layer is None:
        rep.error(u"建不了走廊图层：%s" % guide_store_path(cfg))
        return rep

    # A corridor is PROTECTED when a person drew it. That means QUALITY is
    # "authored" -- or BLANK, because nothing fills the column in when you draw with
    # QGIS's own tools. The first version only protected rows whose PAIR_KEY was set
    # AND whose QUALITY was exactly "authored", so a hand-drawn corridor was neither
    # recognised nor kept: pressing 建走廊 silently replaced it with a weak straight
    # line, and the operator watched their corridor disappear.
    existing = {}
    protected_keys = set()
    protected_groups = set()
    for feature in layer.getFeatures():
        try:
            key = u"%s" % (feature[u"PAIR_KEY"] or u"",)
            quality = (u"%s" % (feature[u"QUALITY"] or u"",)).strip().lower()
            group_no = int(feature[u"GROUP_NO"] or 0)
        except (KeyError, TypeError, ValueError):
            continue
        if key:
            existing[key] = quality
        if quality in (u"", AUTHORED):
            if key:
                protected_keys.add(key)
            protected_groups.add(group_no)

    from . import route as ROUTE
    from . import plan as PLAN
    rings = []
    _fe = None
    if cfg.flag("guide_route_lanes"):
        rings, _fe, _problem = PLAN.obstacles(cfg)
    lanes, lane_name = (ROUTE.lanes_for_routing(cfg)
                        if cfg.flag("guide_route_lanes") else ({}, u""))
    if rings and _fe is not None:
        rep.info(u"FE「%s」%d 个环（来源：%s）—— 走廊必须避开它。"
                 % (_fe.name(), len(rings), PLAN.fe_origin(cfg, _fe)))
    if not lanes:
        rep.warn(u"没有找到 LC 车道网络，走廊只能连两点直线（很可能不是条能走的路）。"
                 u"把 LC 图层加进工程即可；LC_LEFT / LC_RIGHT / LC_*Boundary 会被忽略，"
                 u"因为它们不是中心线。")
    else:
        rep.info(u"车道网络：%s（%d 条），走廊沿它路由。" % (lane_name, len(lanes)))

    rows = []
    authored_kept = 0
    routed = 0
    route_failed = []
    for group in pending:
        key = K.text(group.get(K.BAY_TAG)) or \
            u"%s>%s#%s" % (u"g", group.get("group_no"), u"hand")
        group_no = int(group.get("group_no") or 0)
        if existing.get(key) == AUTHORED or key in protected_keys:
            authored_kept += 1
            continue
        if group_no in protected_groups:
            authored_kept += 1
            continue
        if 0 in protected_groups and len(pending) == 1:
            # one hand-drawn corridor with no GROUP_NO and one group to plan: it can
            # only be for that group
            authored_kept += 1
            continue
        pts = learned.get(group_no)
        used_quality = LEARNED if pts else WEAK
        if not pts and lanes:
            # FIRST the two-leg shape along the two lanes: that is how the rig is
            # driven in a yard of perpendicular aisles, and it is the shape the
            # operator drew by hand. Only if it is impossible do the generic routes
            # get a turn.
            axial = ROUTE.axial_corridor(lanes, group["start"], group["end"])
            if axial and _blocked_samples(axial, rings) == 0:
                pts = _simplify(axial)
                used_quality = u"good"
                routed += 1
                rows.append((group_no, key, used_quality, 0.0, len(pts), pts))
                continue
        if not pts and lanes:
            routed_path, why = ROUTE.corridor_for_ex(lanes, group["start"],
                                                     group["end"])
            free = ROUTE.free_space_corridor(rings, group["start"],
                                             group["end"])
            if routed_path and free:
                lane_hits = _blocked_samples(routed_path, rings)
                free_hits = _blocked_samples(free, rings)
                # A corridor may not cross the fence. LC geometry is surveyed apart
                # from the FE and does not have to agree with it, so the lane route
                # is checked, not trusted.
                if lane_hits > 0 and free_hits == 0:
                    pts = free
                    why = (u"车道路由穿过围栏 %d 处，改用自由空间走廊"
                           % lane_hits)
                elif lane_hits > 0 and free_hits > 0:
                    pts = free if free_hits < lane_hits else routed_path
                    why = u"两种走廊都压到围栏（%d / %d 处）" % (lane_hits,
                                                                free_hits)
                # the lane graph's virtual junctions can make a lane route wander
                # far from a direct one (295 m for a 100 m gap, drawn as a fan of
                # crossing lines). Keep whichever is shorter when both are clean.
                elif _length(routed_path) <= 1.5 * _length(free):
                    pts = routed_path
                else:
                    pts = free
                    why = u"车道路由绕远 %.0f m，改用自由空间 %.0f m" % (
                        _length(routed_path), _length(free))
            elif routed_path:
                lane_hits = _blocked_samples(routed_path, rings)
                if lane_hits:
                    why = u"车道路由穿过围栏 %d 处" % lane_hits
                else:
                    pts = routed_path
            elif free:
                pts = free
                if why:
                    why += u"（已改用自由空间走廊）"
            if pts:
                used_quality = u"good"
                routed += 1
            elif why:
                route_failed.append((group_no, why))
        if quality:
            used_quality = quality
        if not pts:
            pts = _straight(group["start"], group["end"])
        pts = _simplify(pts)
        length = 0.0
        for i in range(1, len(pts)):
            length += math.hypot(pts[i][0] - pts[i - 1][0],
                                 pts[i][1] - pts[i - 1][1])
        start = group.get("start") or []
        end = group.get("end") or []
        bad = length > GUIDE_MAX_LEN_M
        if len(start) >= 2 and pts:
            if math.hypot(pts[0][0] - start[0], pts[0][1] - start[1]) > GUIDE_MAX_ENDPOINT_M:
                bad = True
        if len(end) >= 2 and pts:
            if math.hypot(pts[-1][0] - end[0], pts[-1][1] - end[1]) > GUIDE_MAX_ENDPOINT_M:
                bad = True
        if bad:
            try:
                WRITE.delete_by_value(layer, u"PAIR_KEY", [key])
            except Exception:                         # noqa: BLE001
                pass
            rep.warn(u"组 %s：走廊长 %.1f m，端点离位姿太远，已丢弃。"
                     % (K.text(group_no), length))
            continue
        rows.append((group_no, key, used_quality, 0.0, len(pts), pts))

    if authored_kept:
        rep.info(u"保留了 %d 条手画走廊（不覆盖；QUALITY 为空也算手画）。"
                 % authored_kept)
    if not rows:
        OUT.add_to_project(layer)
        rep.info(u"所有组的走廊都是 authored，未改动。")
        return rep

    live = set(int(g.get("group_no") or 0) for g in ledger.load())
    stale = []
    for feature in layer.getFeatures():
        try:
            group_no = int(feature[u"GROUP_NO"] or 0)
        except (TypeError, ValueError):
            continue
        if group_no and group_no not in live:
            stale.append(group_no)
    if stale:
        WRITE.delete_by_value(layer, u"GROUP_NO", stale)
        rep.info(u"清掉 %d 条过期走廊（对应的组已经不在队列里了）。"
                 % len(stale))

    written = _upsert(layer, rows)
    OUT.add_to_project(layer)
    rep.info(u"写入 %d 条走廊 -> %s" % (written, guide_store_path(cfg)))
    for group_no, key, quality, _max_len, n_points, pts in rows:
        length = 0.0
        for i in range(1, len(pts)):
            length += math.hypot(pts[i][0] - pts[i - 1][0],
                                 pts[i][1] - pts[i - 1][1])
        label = {GOOD: u"沿网/自由空间路由", LEARNED: u"沿用上次路径",
                 WEAK: u"两点直线（路由失败）", AUTHORED: u"手画"}.get(
                     quality, quality)
        rep.info(u"组 %s：%s，%d 个点，长 %.1f m"
                 % (K.text(group_no), label, n_points, length))
    for group_no, why in route_failed:
        rep.warn(u"组 %s 没能沿 LC 路由（%s），退回了两点直线。"
                 % (K.text(group_no), why))
    weak = sum(1 for row in rows if row[2] == WEAK)
    if weak:
        rep.warn(u"其中 %d 条是 start→end 的直线（weak），默认 Run 不会用它；"
                 u"要用就在设置里把引导模式设成「强制」，或者把 QUALITY 改成 authored。"
                 % weak)
    rep.info(u"下一步：Run 会用这些走廊裁剪搜索；走廊失败会自动回退并记 FALLBACK。")
    return rep


def _upsert(layer, rows):
    """Replace the rows of these groups, keep the rest."""
    doomed = []
    for group_no, _key, _quality, _max_len, _n, _pts in rows:
        doomed.append(group_no)
    WRITE.delete_by_value(layer, u"GROUP_NO", doomed)

    names = layer.fields().names()
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    features = []
    for group_no, key, quality, max_len, n_points, pts in rows:
        if len(pts) < 2:
            continue
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(float(x), float(y)) for x, y in pts]))
        values = {u"GROUP_NO": group_no, u"PAIR_KEY": key,
                  u"QUALITY": quality, u"MAX_LEN_M": float(max_len),
                  u"POINTS": int(n_points)}
        for name, value in values.items():
            if name in names:
                feature[name] = value
        features.append(feature)
    if not features:
        return 0
    ok, _n = layer.dataProvider().addFeatures(features)
    if ok:
        layer.updateExtents()
        return len(features)
    return 0


# ---------------------------------------------------------------------------
# Loading + packing for the DLL
# ---------------------------------------------------------------------------
def _number(value, fallback):
    try:
        return float(value)
    except (TypeError, ValueError):
        return fallback


def compare(cfg=None, groups=None, progress=None, cancel=None, core=None):
    """Run the same groups twice -- free search, then through the corridor.

    WHY: "the corridor was used" is not the same as "the corridor helped", and the
    only honest way to say the second thing is to measure it. The report compares
    EXPANSIONS, not just seconds: expansions are deterministic (no thread noise, no
    disk cache), so a drop there proves the pruning worked even when the wall clock
    is dominated by one hard query.

    A corridor that prunes nothing is not a failure -- if the free path already lies
    inside the band, the guided run explores the same nodes and returns the same
    answer. It just is not faster, and the operator deserves to see that number
    instead of being told to believe.
    """
    from . import plan as PLAN

    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"引导诊断")
    rings, fe, problem = PLAN.obstacles(cfg)
    if problem:
        rep.error(problem)
        return rep, []

    ledger = STORE.ledger(cfg)
    pending = groups if groups is not None else \
        [g for g in ledger.load() if not g.get("written")]
    if not pending:
        rep.warn(u"没有待规划的组：先画组。")
        return rep, []

    queries, skipped = PLAN.groups_to_queries(pending, rings=rings)
    for group, why in skipped:
        rep.warn(u"组 %s：%s，跳过" % (K.text(group.get("group_no")), why))
    if not queries:
        rep.warn(u"这些组的位姿不完整，没法测。")
        return rep, []

    # The diagnostic's question is "does THIS line prune the search", so it takes
    # the corridor at face value -- including a weak straight one, which 建走廊
    # writes when it has nothing better. Filtering weak out here is why it used to
    # answer "没有可用的走廊（weak 未启用）" right after 建走廊 had written one.
    corridors, greport = corridors_for(cfg, queries, u"force")
    for level, message in greport.items:
        rep.add(level, message)
    if not corridors:
        rep.warn(u"没有匹配到走廊，只能测自由搜索这一遍。")
        return rep, []

    from ..planner import bridge as BRIDGE
    from ..planner import tuning as TUNING
    tuning = TUNING.build(cfg)
    if core is None:
        core = BRIDGE.Core()
    packed = pack(corridors, queries, cfg, tuning)

    rows = []
    pass_seconds = {}
    for pass_index, (label, guides) in enumerate(((u"自由搜索", None),
                                                  (u"引导", packed))):
        started = time.time()
        # Two full planning passes: without progress and a cancel flag this is a
        # frozen window with a spinner, which is how it "一直转圈不动".
        def _progress(done, total, _base=50.0 * pass_index):
            if progress is None:
                return
            try:
                progress(_base + 50.0 * (float(done) / max(1, total)), 100.0)
            except Exception:
                pass

        results = core.plan(queries, rings, tuning,
                            chunk=BRIDGE.default_chunk(len(queries),
                                                       tuning.batch_threads),
                            progress=_progress, cancel=cancel, guides=guides)
        elapsed = time.time() - started
        pass_seconds[label] = elapsed
        for query in queries:
            record = results.get(query["qid"]) or {}
            rows.append({"group_no": (query.get("group") or {}).get("group_no"),
                         "which": label,
                         "code": record.get("code"),
                         "expanded": int(record.get("expanded") or 0),
                         "seconds": elapsed})

    by_group = {}
    for row in rows:
        by_group.setdefault(row["group_no"], {})[row["which"]] = row

    free_total = pass_seconds.get(u"自由搜索") or 0.0
    guided_total = pass_seconds.get(u"引导") or 0.0
    if free_total and guided_total:
        rep.info(u"整批耗时：自由搜索 %.1f s -> 引导 %.1f s（%.2fx，%d 组同时跑）"
                 % (free_total, guided_total, free_total / guided_total,
                    len(queries)))
    rep.info(u"同一批查询跑两遍，比展开节点（节点数不受线程和缓存影响）：")
    for group_no, pair in sorted(by_group.items()):
        free = pair.get(u"自由搜索") or {}
        guided = pair.get(u"引导") or {}
        free_n = int(free.get("expanded") or 0)
        guided_n = int(guided.get("expanded") or 0)
        if free_n and guided_n:
            change = 100.0 * (guided_n - free_n) / free_n
            verdict = (u"走廊把搜索压掉 %.0f%%" % -change) if change < -1.0 else (
                u"几乎没变（%.0f%%）" % change)
        else:
            change, verdict = 0.0, u"有一侧没算出结果"
        rep.info(u"组 %-4s code %s→%s   节点 %d → %d（%s）"
                 % (K.text(group_no), K.text(free.get("code")),
                    K.text(guided.get("code")), free_n, guided_n, verdict))
        if free.get("code") != guided.get("code"):
            rep.warn(u"组 %s 两种跑法结果不同（%s vs %s）—— 走廊把解裁掉了，"
                     u"这不是加速，是更严的限制。"
                     % (K.text(group_no), K.text(free.get("code")),
                        K.text(guided.get("code"))))
    # Two outcomes matter, and they call for opposite actions.
    lost = [g for g, pair in by_group.items()
            if (pair.get(u"自由搜索") or {}).get("code") == 0
            and (pair.get(u"引导") or {}).get("code") != 0]
    saved = [g for g, pair in by_group.items()
             if ((pair.get(u"引导") or {}).get("expanded") or 0)
             < 0.9 * ((pair.get(u"自由搜索") or {}).get("expanded") or 0)]
    if lost:
        rep.warn(u"走廊把解裁掉了（组 %s）：带子太窄或没盖住真实走法。"
                 u"把设置里的「走廊半宽」调大（现在 %.1f m），或把这条走廊重画到实际"
                 u"走的那条线上。" % (u"、".join(K.text(g) for g in lost),
                                      _number(cfg.get("guide_half_width"), 8.0)))
    elif not saved:
        rep.warn(u"走廊没裁掉任何搜索（节点几乎没变）：带子太宽（现在 %.1f m），"
                 u"或者是自由解本来就在带子里。要真的加速就把半宽调到 3~4 m。"
                 % _number(cfg.get("guide_half_width"), 8.0))
    else:
        rep.info(u"走廊裁掉了搜索，节点数下降的就是收益；Run 会继续自动回退，"
                 u"所以答错的风险只是变慢，不会变成无解。")
    return rep, rows


def mark_failed(cfg=None, group_nos=None):
    """Demote the corridors whose guided pass failed, so auto mode stops using them.

    A corridor that cuts the solution costs a WHOLE guided attempt before the
    fallback: the operator measured 177 s for a 140 s query, i.e. 35 s burned. If the
    same corridor is retried on the next Run it burns the same 35 s again for a known
    failure, so its QUALITY drops to weak -- still on the map, still usable in
    force mode, but no longer attempted automatically.
    """
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"走廊降级")
    wanted = [int(n) for n in (group_nos or [])]
    if not wanted:
        return rep
    layer = guide_layer(cfg)
    if layer is None:
        return rep
    index = layer.fields().lookupField(u"QUALITY")
    if index < 0:
        return rep
    demoted = []
    layer.startEditing()
    for feature in layer.getFeatures():
        try:
            group_no = int(feature[u"GROUP_NO"] or 0)
        except (TypeError, ValueError):
            continue
        quality = (u"%s" % (feature[index] or u"",)).strip().lower()
        if group_no in wanted and quality == GOOD:
            layer.changeAttributeValue(feature.id(), index, WEAK)
            demoted.append(group_no)
    layer.commitChanges()
    if demoted:
        rep.info(u"%d 条走廊引导失败，已降级为 weak：下次「引导：自动」不再尝试它们"
                 u"（想再用就重新画，或把 QUALITY 改回 authored/强制模式）。"
                 % len(demoted))
    return rep


def open_layer(cfg=None):
    """Make the corridor layer visible and ready to draw on.

    WHY THIS EXISTS. "Can I draw the corridor myself?" was the operator's question,
    and the honest answer used to be "yes, but you have to find a GeoPackage next to
    your output, remember it is called guide_lines, add it manually, draw a line and
    hope the fields line up". The corridor IS a drawn thing -- that is what
    ``authored`` means -- so handing them the layer is the feature.
    """
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"走廊图层")
    layer = guide_layer(cfg, create=True)
    if layer is None:
        rep.error(u"创建不了走廊图层：%s" % guide_store_path(cfg))
        return rep, None
    OUT.add_to_project(layer)
    try:
        from qgis.core import (QgsCategorizedSymbolRenderer, QgsRendererCategory,
                               QgsSymbol)
        from qgis.PyQt.QtGui import QColor

        def _symbol(color):
            # A FRESH symbol per category. QgsRendererCategory takes ownership of
            # the symbol it is given, so putting the same instance in two categories
            # makes Qt free it twice -- and that is not an exception, it takes the
            # whole QGIS process down ("点了走廊图层直接闪退").
            symbol = QgsSymbol.defaultSymbol(layer.geometryType())
            symbol.setColor(QColor(*color))
            return symbol

        # A feature whose QUALITY is NULL -- i.e. every line the operator draws by
        # hand -- matches no category and is drawn with the renderer's fallback
        # symbol. Without one it renders as nothing: the line is in the layer, the
        # attribute form pops up, and the canvas shows an empty map.
        renderer = QgsCategorizedSymbolRenderer(
            u"QUALITY",
            [QgsRendererCategory(u"authored", _symbol((0, 120, 220, 200)), u"手画"),
             QgsRendererCategory(u"", _symbol((0, 120, 220, 200)),
                                 u"手画（未填品质）"),
             QgsRendererCategory(u"good", _symbol((0, 170, 90, 200)),
                                 u"沿网路由"),
             QgsRendererCategory(u"learned", _symbol((0, 200, 200, 200)),
                                 u"沿用上次"),
             QgsRendererCategory(u"weak", _symbol((160, 160, 160, 160)), u"直线（自动）")])
        # PyQGIS takes only TWO arguments here (a third raises "too many
        # arguments"), and the fallback symbol has to be set separately. It is not
        # optional: a NULL QUALITY matches no category, so without it a line the
        # operator drew renders as nothing at all.
        renderer.setSourceSymbol(_symbol((0, 120, 220, 200)))
        layer.setRenderer(renderer)
        layer.setLayerVisible(True)
        layer.triggerRepaint()
    except Exception:
        # Never swallow this silently: an unstyled layer used to look like a layer
        # whose lines did not appear at all.
        import traceback as _tb
        STORE.log_error(u"guide.open_layer/style", _tb.format_exc())
        rep.warn(u"图层样式没设上（不影响功能，线条会用默认样式画出来）。")
    rep.info(u"走廊图层：%s（图层名 %s）" % (guide_store_path(cfg), GUIDE_LAYER))
    rep.info(u"用 QGIS 的「添加线要素」在图上画一条，然后填 GROUP_NO（要引导哪一组）。"
             u"GROUP_NO 不填也行——只有一个待规划组时会自动用上。")
    rep.info(u"手画的线不需要填 QUALITY：没有值就当作 authored，自动模式一定会用。")
    rep.info(u"还需要打开引导：「引导：关 → 自动」。")
    return rep, layer


def corridors_for(cfg, queries, mode=None):
    """{qid: [(x, y), ...]} of usable corridors, and a report of what was skipped."""
    rep = REPORT.Report(u"引导")
    layer = guide_layer(cfg)
    if layer is None:
        return {}, rep

    mode = u"%s" % (mode or cfg.get("guide_mode") or u"off")
    allow_weak = (mode == u"force")

    by_key, by_group = {}, {}
    for feature in layer.getFeatures():
        try:
            quality = u"%s" % (feature[u"QUALITY"] or u"",)
            key = u"%s" % (feature[u"PAIR_KEY"] or u"",)
            group_no = int(feature[u"GROUP_NO"] or 0)
        except (KeyError, TypeError, ValueError):
            continue
        if not quality:
            # No QUALITY column value means a PERSON drew it: our build always
            # writes one. Treating a hand-drawn corridor as "weak" is the sort of
            # thing that makes a feature look broken -- you draw a corridor, Run,
            # and nothing uses it.
            quality = AUTHORED
        if quality == WEAK and not allow_weak:
            continue
        geom = feature.geometry()
        if geom is None or geom.isEmpty():
            continue
        try:
            pts = [(p.x(), p.y()) for p in geom.asPolyline()]
        except Exception:
            continue
        if len(pts) < 2:
            continue
        if key:
            by_key[key] = pts
        by_group[group_no] = pts

    anonymous = by_group.pop(0, None)          # a corridor with no GROUP_NO
    corridors = {}
    for query in queries:
        group = query.get("group") or {}
        key = K.text(group.get(K.BAY_TAG))
        pts = by_key.get(key) if key else None
        if pts is None:
            pts = by_group.get(int(group.get("group_no") or 0))
        if pts is None and anonymous is not None and len(queries) == 1:
            # exactly one group to plan and exactly one unlabelled corridor: it can
            # only be for that group
            pts = anonymous
        if pts is None:
            continue
        length = 0.0
        for i in range(1, len(pts)):
            length += math.hypot(pts[i][0] - pts[i - 1][0],
                                 pts[i][1] - pts[i - 1][1])
        start = group.get("start") or []
        end = group.get("end") or []
        bad = length > GUIDE_MAX_LEN_M
        if len(start) >= 2 and math.hypot(pts[0][0] - start[0],
                                          pts[0][1] - start[1]) > GUIDE_MAX_ENDPOINT_M:
            bad = True
        if len(end) >= 2 and math.hypot(pts[-1][0] - end[0],
                                        pts[-1][1] - end[1]) > GUIDE_MAX_ENDPOINT_M:
            bad = True
        if bad:
            rep.warn(u"组 %s：走廊长 %.1f m 或端点离位姿太远，已忽略。"
                     % (K.text(group.get("group_no")), length))
            continue
        corridors[query["qid"]] = _translate(pts, query)
    if not corridors:
        rep.warn(u"没有可用走廊（%s），本次按自由搜索跑。"
                 % (u"weak 未启用" if not allow_weak else u"图层为空"))
    return corridors, rep


def _translate(pts, query):
    """Move a learned corridor so its ends meet this query's poses.

    A corridor is remembered by its shape, not by its absolute position: the same
    manoeuvre drawn 3 m away should reuse it. Translating rigidly keeps the turns
    and only shifts the picture -- which is exactly what the original did.
    """
    try:
        dx = float(query["sx"]) - float(pts[0][0])
        dy = float(query["sy"]) - float(pts[0][1])
    except (KeyError, IndexError, TypeError, ValueError):
        return list(pts)
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return list(pts)
    return [(x + dx, y + dy) for x, y in pts]


def pack(corridors, queries, cfg, tuning, mode=2, width_overrides=None):
    """Build the three arrays PlanForwardPathsGuided wants.

    ``guide_offsets`` has one entry per query plus a terminating one, counted in
    POINTS (not doubles) -- getting that wrong shifts every corridor by a factor
    of two and the planner then prunes against a corridor that is off the map.
    """
    qids = [q["qid"] for q in queries]
    flat = []
    offsets = [0]
    params = (abi.PlanGuideParams * max(len(qids), 1))()

    half_width = float(cfg.get("guide_half_width") or 8.0)
    # A tight manoeuvre needs a WIDE band: the rig swings a 14 m trailer, so a 5-8 m
    # band cannot contain the turn and the guided pass fails (measured: 2/2 fell back).
    # The width is per query in PlanGuideParams, so the caller can widen just those.
    overrides = width_overrides or {}
    start_free = float(cfg.get("guide_start_free") or 8.0)
    goal_free = float(cfg.get("guide_goal_free") or 8.0)

    for index, qid in enumerate(qids):
        pts = corridors.get(qid) or []
        if pts:
            for x, y in pts:
                flat.append(float(x))
                flat.append(float(y))
        offsets.append(offsets[-1] + len(pts))

        p = params[index]
        p.mode = 0 if not pts else int(mode)
        if qid in overrides:
            p.half_width = float(overrides[qid])
        p._pad = 0
        p.half_width = half_width
        p.start_free = start_free
        p.goal_free = goal_free
        # <0 means "use the batch tuning", which keeps the two calls identical
        # apart from the corridor.
        p.start_straight = -1.0
        p.goal_straight = -1.0
        p.turn_span = -1.0
        p.turn_radius = -1.0
        # 1 = use the wide analytic gate as the ONLY pass. The narrow 10 m pass
        # exists to keep the unguided answer bit-identical; with a corridor the
        # band is the gate, so the second pass can be pure extra work.
        p.single_pass = 1 if cfg.flag("guide_single_pass") else 0
        p.dual_pass = int(tuning.dual_pass == 1)

    xy = (ctypes.c_double * max(len(flat), 2))()
    for i, value in enumerate(flat):
        xy[i] = value
    off = (ctypes.c_int * len(offsets))()
    for i, value in enumerate(offsets):
        off[i] = value
    return xy, off, params


def summary(cfg=None):
    """One line for the settings dialog and the Run report."""
    cfg = cfg or STORE.config()
    mode = u"%s" % (cfg.get("guide_mode") or u"off")
    layer = guide_layer(cfg)
    count = READ.count(layer) if layer is not None else 0
    return u"引导模式 %s，走廊 %d 条（%s）" % (
        mode, count, guide_store_path(cfg) if count else u"还没建")
