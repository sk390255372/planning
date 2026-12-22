# -*- coding: utf-8 -*-
"""mawan -- the MW bay planner's data check, discovery and settings.

This is deliberately a SEPARATE service from ``services.bay``: the original
入栏规划器 toolbar and its behaviour stay exactly as they were.  The MW toolbar
uses the same Forward Planner queue later, but it never calls the old bay
functions and the old toolbar never calls this one.

The first slice implemented here is read-only: it answers "what will the MW
planner actually use?" before any group is queued.
"""
from __future__ import print_function

import json
import math
import os
import shutil

from qgis.core import QgsGeometry, QgsPointXY, QgsProject

from ..core import convention as K
from ..core import ledger as LEDGER
from ..core import mawan as C
from ..core import mawan_rules as RULES
from ..core import vehicle as VEHICLE
from ..qgisio import crs as CRS
from ..qgisio import layers as LAYERS
from ..qgisio import read as READ
from ..qgisio import write as WRITE
from . import report as REPORT
from . import store as STORE

TITLE = u"入栏规划器 MW版"

PUSH_FIELDS = (
    (u"KEY", u"TEXT", 64),
    (u"SRC_ID", u"TEXT", 64),
    (u"DST_ID", u"TEXT", 64),
    (u"KIND", u"TEXT", 12),
    (u"WHICH", u"TEXT", 8),
    (u"HDG_DEG", u"DOUBLE", 0),
    (u"TARGET_HAS_BAY", u"INT", 0),
    (u"FIRST_BAY", u"TEXT", 64),
    (u"TURN_DEG", u"DOUBLE", 0),
    (u"RETRACT_M", u"DOUBLE", 0),
    (u"GOAL_S", u"DOUBLE", 0),
    (u"FE_CLEAR_M", u"DOUBLE", 0),
    (u"CLEAR", u"INT", 0),
    (u"QUEUED", u"INT", 0),
    (u"GROUP_NO", u"INT", 0),
    (u"STATUS", u"TEXT", 16),
    (u"NOTE", u"TEXT", 128),
    (u"RULE_ID", u"TEXT", 64),
    (u"RULE_SRC", u"TEXT", 16),
    (u"VIRTUAL", u"TEXT", 12),
)

#: Per-group fields the MW generator keeps in the ledger for the later
#: "retract the start after a failed Run" step.  The planner ignores them.
LEDGER_EXTRA_FIELDS = (
    u"src", u"dst", u"kind", u"start_lane", u"start_s", u"retract_m",
    u"goal_s", u"distance", u"turn_deg", u"target_has_bay", u"first_bay",
    u"status", u"rule_id", u"rule_src", u"virtual",
)


def _output_dir(cfg):
    configured = u"%s" % (cfg.get(u"mawan_out_dir") or u"",)
    if configured:
        return configured
    project = STORE.project_path()
    root = os.path.dirname(os.path.abspath(project)) if project else os.getcwd()
    return os.path.join(root, u"mawan_out")


def _add_push_layer(path):
    """Add/replace the MW push-point layer in the project, once."""
    target = os.path.normcase(os.path.abspath(path))
    project = QgsProject.instance()
    for layer in list(project.mapLayers().values()):
        try:
            source = u"%s" % (layer.source() or u"",)
        except Exception:
            continue
        source_path = source.split(u"|")[0]
        if not source_path:
            continue
        if os.path.normcase(os.path.abspath(source_path)) == target:
            project.removeMapLayer(layer.id())
    layer = WRITE.open_layer(path, u"push_points", u"入栏 MW 推点")
    if layer is not None and layer.isValid():
        project.addMapLayer(layer)
        return layer
    return None

#: Names that look like LC but are not the centreline network.
_NOT_CENTRELINE = (u"LEFT", u"RIGHT", u"BOUNDARY", u"SIWEI", u"OFFSET",
                   u"EDGE", u"BOUND_")


def _layer_source(layer):
    try:
        return u"%s" % (layer.source() or u"",)
    except Exception:
        return u""


def _score_lc(layer):
    names = LAYERS.field_names(layer)
    if LAYERS.geom_kind(layer) != u"line":
        return None
    if u"LANEID" not in names or u"VIRTUAL" not in names:
        return None
    name = (u"%s" % (layer.name() or u"")).upper()
    if any(bad in name for bad in _NOT_CENTRELINE):
        return None
    if name == u"LC":
        return 50
    if u"LC" in name:
        return 30
    return 10


def _score_bp(layer):
    names = LAYERS.field_names(layer)
    if LAYERS.geom_kind(layer) != u"point":
        return None
    if u"LANEID" not in names or u"HEADING" not in names:
        return None
    name = (u"%s" % (layer.name() or u"")).upper()
    if name == u"BP":
        return 50
    if u"BP" in name:
        return 30
    return 10


def _score_fe(layer):
    names = LAYERS.field_names(layer)
    if LAYERS.geom_kind(layer) != u"polygon":
        return None
    name = (u"%s" % (layer.name() or u"")).upper()
    if name == u"OB":
        return None
    if name == u"FE":
        return 50
    if u"FE" in name or u"FENCE" in name or u"围栏" in name:
        return 40
    if u"AREA_TYPE" in names:
        return 20
    return None


def _best(layers, scorer):
    best = None
    for layer in layers:
        try:
            score = scorer(layer)
        except Exception:
            score = None
        if score is None:
            continue
        count = 0
        try:
            count = int(layer.featureCount())
        except Exception:
            pass
        key = (score, count)
        if best is None or key > best[0]:
            best = (key, layer)
    return best[1] if best else None


def _explicit(cfg, key):
    path = u"%s" % (cfg.get(key) or u"",)
    if not path or not os.path.exists(path):
        return None
    try:
        layer = LAYERS.load(path)
    except Exception:
        return None
    return layer if layer is not None and layer.isValid() else None


def find_layers(cfg=None):
    """(layers, why) for LC / BP / FE in this project.

    The explicit per-project paths win, then the project's own layers.  A layer
    is identified by geometry + fields first; the display name only breaks the
    tie.  That is what keeps LC_LEFT/LC_RIGHT and OB out even when every layer
    was copied under the same names.
    """
    cfg = cfg or STORE.config()
    project_layers = LAYERS.project_layers()
    layers = {}
    why = {}
    for role, key, scorer, label in (
            (u"lc", u"mawan_lc", _score_lc, u"LC"),
            (u"bp", u"mawan_bp", _score_bp, u"BP"),
            (u"fe", u"mawan_fe", _score_fe, u"FE")):
        explicit = _explicit(cfg, key)
        if explicit is not None:
            layers[role] = explicit
            why[role] = u"配置路径"
            continue
        layer = _best(project_layers, scorer)
        layers[role] = layer
        why[role] = u"工程图层" if layer is not None else u"未找到"
    return layers, why


def _threshold(cfg, key, default):
    try:
        value = float(cfg.get(key))
    except (TypeError, ValueError):
        return float(default)
    return value if value > 0.0 else float(default)


def analyze(cfg=None):
    """(model, report) for the read-only MW data check."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"%s：数据检查" % TITLE)
    layers, why = find_layers(cfg)
    problems = []
    for role, label in ((u"lc", u"LC"), (u"bp", u"BP"), (u"fe", u"FE")):
        if layers.get(role) is None:
            problems.append(u"找不到%s图层（%s）" % (label, why.get(role)))
    if problems:
        for message in problems:
            rep.error(message)
        return None, rep

    lc_layer = layers[u"lc"]
    bp_layer = layers[u"bp"]
    fe_layer = layers[u"fe"]
    rep.info(u"输入：LC「%s」· BP「%s」· FE「%s」"
             % (lc_layer.name(), bp_layer.name(), fe_layer.name()))
    for role, layer, label in ((u"lc", lc_layer, u"LC"),
                               (u"bp", bp_layer, u"BP"),
                               (u"fe", fe_layer, u"FE")):
        rep.info(u"%s 来源：%s（%s）" % (label, why.get(role),
                                        _layer_source(layer)))

    project_problem = CRS.project_crs_problem()
    if project_problem:
        rep.warn(u"工程 CRS：%s" % project_problem)
    for layer, label in ((lc_layer, u"LC"), (bp_layer, u"BP"),
                         (fe_layer, u"FE")):
        problem = CRS.crs_problem(LAYERS.crs_of(layer), label)
        if problem:
            rep.warn(problem)

    lanes_raw = READ.read_mawan_lanes(lc_layer)
    bays_raw = READ.read_mawan_bays(bp_layer)
    rings = READ.read_rings(fe_layer)
    if not lanes_raw:
        rep.error(u"LC 里没有读到线（laneID/virtual 字段是否正确？）")
        return None, rep
    if not bays_raw:
        rep.warn(u"BP 里没有读到点。")

    model = C.prepare(
        lanes_raw, bays_raw,
        radius_m=_threshold(cfg, u"mawan_target_radius_m", C.TARGET_RADIUS_M),
        cone_deg=_threshold(cfg, u"mawan_target_cone_deg", C.TARGET_CONE_DEG),
        max_turn_deg=_threshold(cfg, u"mawan_target_max_turn_deg",
                                C.TARGET_MAX_TURN_DEG),
        max_lateral_m=_threshold(cfg, u"mawan_target_max_lateral_m",
                                 C.TARGET_MAX_LATERAL_M),
        far_warn_m=_threshold(cfg, u"mawan_bp_far_warn_m",
                              C.BP_FAR_WARN_M),
        connected_tol_m=_threshold(cfg, u"mawan_connected_tol_m",
                                   C.CONNECTED_TOL_M),
        fe_rings=rings)
    # Keep the runtime context on the model so generate() does not re-read or
    # re-discover anything the data check already proved.
    model[u"rings"] = rings
    model[u"sources"] = {
        u"lanes": _layer_source(lc_layer),
        u"bays": _layer_source(bp_layer),
        u"fe": _layer_source(fe_layer),
    }

    lc = model[u"lc"]
    rep.info(u"LC：%d 条 = virtual=1 %d（忽略）+ P* %d（排除）+ FE 重叠 %d（排除）"
             u" + 可用 %d；其中 CLOSE %d 条现在参与"
             % (lc[u"total"], lc[u"virtual1"], lc[u"p"], lc[u"fe_overlap"],
                lc[u"usable"], lc[u"closed"]))
    if lc[u"duplicates"]:
        rep.warn(u"LC 有重复 laneID：%s" % u"、".join(lc[u"duplicates"][:20]))
    if model[u"p_lanes"]:
        rep.info(u"P* 线 %d 条（不参与入栏规划）：%s"
                 % (len(model[u"p_lanes"]),
                    u"、".join(model[u"p_lanes"])))
    if model[u"closed_lanes"]:
        rep.info(u"CLOSE 线 %d 条（现在参与规划）：%s"
                 % (len(model[u"closed_lanes"]),
                    u"、".join(model[u"closed_lanes"][:30])))
    if model[u"fe_overlap_lanes"]:
        rep.warn(u"与堆场 FE 有重叠的线 %d 条（排除，不参与规划）：%s"
                 % (len(model[u"fe_overlap_lanes"]),
                    u"、".join(model[u"fe_overlap_lanes"])))

    bp = model[u"bp"]
    rep.info(u"BP：%d 个 = 可用 %d + virtual=1 %d + 不在 LC %d + P %d + FE 重叠 %d"
             % (bp[u"total"], bp[u"usable"], bp[u"v1"], bp[u"missing"],
                bp[u"p"], bp[u"fe_overlap"]))
    if lc[u"virtual1"] == 0 and bp[u"missing"]:
        rep.info(u"复刻图里 virtual=1 已删除，所以原本属于 v1 的 BP 会落入"
                 u"「不在 LC」；按不修复一并忽略。")
    if bp.get(u"on_closed"):
        rep.info(u"其中 %d 个 BP 在 CLOSE 线上；CLOSE 现在参与，所以保留。"
                 % bp[u"on_closed"])
    if bp[u"far"]:
        rep.warn(u"其中 %d 个 BP 距离自己的 laneID 线 >%.1f m；按“不修复”保留使用，"
                 u"仅在报告里标注（前 10 个：%s）"
                 % (bp[u"far"], C.BP_FAR_WARN_M,
                    u"；".join(u"%s@%s %.2fm" % (item[u"name"], item[u"laneID"],
                                                  item[u"distance"])
                              for item in bp[u"far_list"][:10])))
    rep.info(u"可用 BP 分布在 %d 条非 P 线；%d 条非 P 线没有可用 BP。"
             % (bp[u"lanes_with"], bp[u"lanes_without"]))
    if bp[u"usable"] and not bp[u"lanes_with"]:
        rep.error(u"可用 BP 没有落到任何非 P 线上。")

    target = model[u"target"]
    rep.info(u"目标候选：%d 对（半径 %.0f m / 前向锥 %.0f° / 最大转角 %.0f° / "
             u"最大横向偏移 %.1f m）；直接已连通跳过 %d 对（source 末端落在 "
             u"target 线上 ≤%.1f m），LC 路径已连通跳过 %d 对；待规划 %d 对。"
             % (target[u"candidates"], target[u"radius_m"],
                target[u"cone_deg"], target[u"max_turn_deg"],
                target[u"max_lateral_m"], target[u"already_connected"],
                target[u"connected_tol_m"], target[u"path_connected"],
                target[u"pairs"]))
    rep.info(u"待规划源线：0 个候选 %d 条，1 个 %d 条，多个 %d 条。"
             % (target[u"sources_zero"], target[u"sources_one"],
                target[u"sources_many"]))
    if target[u"zero_ids"]:
        rep.info(u"没有候选的源线（前 20）：%s"
                 % u"、".join(target[u"zero_ids"][:20]))

    rep.info(u"FE：%d 个要素 / %d 个环（本步只读数，尚未参与推点）。"
             % (READ.count(fe_layer), len(rings)))
    rep.info(u"本步是只读检查；「生成推点」才会写推点图层和 Forward Planner 组队列。")
    return model, rep


def check(cfg=None):
    """The 数据检查 button: a report, never a file write."""
    _model, rep = analyze(cfg)
    return rep


def _int_setting(cfg, key, default):
    try:
        return int(float(cfg.get(key)))
    except (TypeError, ValueError):
        return int(default)


_RULE_MODES = (u"legacy", u"hybrid", u"rules")

#: The batch cursor lives beside the group queue, per project.  The ledger is
#: replaced by every batch (a queue is a queue), so it cannot remember which
#: keys the operator already went through before Run.
_BATCH_FILE = u"mawan_batches.json"


def _batch_path(cfg):
    project = STORE.project_path()
    if not project:
        return u""
    root = os.path.join(STORE.data_dir(), u"ledgers", _BATCH_FILE)
    return LEDGER.store_path(root, project)


def _load_batch(path):
    if not path or not os.path.exists(path):
        return {u"batch": 0, u"keys": []}
    try:
        with open(path, "rb") as handle:
            data = json.loads(handle.read().decode("utf-8"))
    except Exception:                                # noqa: BLE001
        return {u"batch": 0, u"keys": []}
    if not isinstance(data, dict):
        return {u"batch": 0, u"keys": []}
    keys = data.get(u"keys")
    return {u"batch": int(data.get(u"batch") or 0),
            u"keys": [K.text(key) for key in (keys or []) if K.text(key)]}


def _save_batch(path, batch, keys):
    if not path:
        return
    try:
        root = os.path.dirname(os.path.abspath(path))
        if root and not os.path.isdir(root):
            os.makedirs(root)
        payload = {u"batch": int(batch),
                   u"keys": sorted(set(K.text(key) for key in (keys or [])
                                       if K.text(key)))}
        with open(path, "wb") as handle:
            handle.write(json.dumps(payload, ensure_ascii=False,
                                    indent=2).encode("utf-8"))
    except Exception as exc:                             # noqa: BLE001
        STORE.log_error(u"mawan.batch_save", u"%s" % (exc,))


def _output_keys(cfg):
    keys = set()
    layer = STORE.output_layer(cfg)
    if layer is None:
        return keys
    index = layer.fields().lookupField(u"PAIR_KEY")
    if index < 0:
        return keys
    for feature in layer.getFeatures():
        key = K.text(feature[index])
        if key:
            keys.add(key)
    return keys


def _ledger_keys(cfg):
    keys = set()
    project = STORE.project_path()
    if not project:
        return keys
    try:
        rows = STORE.ledger(cfg, project).load()
    except Exception:                                    # noqa: BLE001
        return keys
    for row in rows:
        if not isinstance(row, dict):
            continue
        key = K.text(row.get(K.BAY_TAG))
        if key.startswith(u"MW:"):
            keys.add(key)
    return keys


def _rule_mode(cfg):
    text = (u"%s" % (cfg.get(u"mawan_rule_mode") or u"rules",)).strip().lower()
    return text if text in _RULE_MODES else u"rules"


def _rule_context(cfg):
    from . import mawan_virtual as MAWAN_VIRTUAL
    return MAWAN_VIRTUAL.load_rules(cfg)


def _rule_items(model, rules, params=None, min_target_m=5.0,
                tight_turn_deg=60.0, goal_lead_m=25.0, min_move_m=25.0):
    """(items, stats) for the enabled pair rules that match this map.

    THIS IS THE BLACK-BOX HALF.  It reads only jct_rules and the target map's
    V0 lanes -- never the learning map's virtual=1 lines.  The learned rules
    are the whole interface; a rule whose lane ID is absent from the target
    map is reported as a missing lane, not silently mapped to a nearby one.

    Two geometric pre-filters keep a short virtual connector from becoming a
    bad push point:

      * a target lane shorter than min_target_m is a stub, not a stop;
      * a turn over tight_turn_deg with less than two vehicle turn radii of
        free distance gets a goal lead (lane_into) so the planner has room;
      * a V1 target-start move shorter than min_move_m also gets a goal lead,
        because an 8 m lane change cannot straighten a 19 m rig.
    """
    lanes = dict((lane[u"laneID"], lane) for lane in model[u"lanes"])
    params = params or {}
    radius = float(params.get(u"turn_radius") or 8.0)
    stats = {u"rules": 0, u"pairs": 0, u"items": 0, u"missing_lanes": 0,
             u"unsupported_scope": 0, u"invalid": 0, u"problem": u"",
             u"target_too_short": 0, u"tight_turn": 0, u"goal_lead": 0,
             u"short_move_lead": 0, u"move_too_short": 0, u"start_back": 0}
    items = []
    for rule in rules or ():
        if not rule.get(u"enabled"):
            continue
        if rule.get(u"action") not in (RULES.ACTION_ALLOW, RULES.ACTION_PREFER):
            continue
        stats[u"rules"] += 1
        if rule.get(u"scope") != RULES.SCOPE_PAIR:
            stats[u"unsupported_scope"] += 1
            continue
        key = u"%s" % (rule.get(u"key") or u"",)
        if u">" not in key:
            stats[u"invalid"] += 1
            continue
        src, dst = key.split(u">", 1)
        source = lanes.get(src)
        target = lanes.get(dst)
        if source is None or target is None:
            stats[u"missing_lanes"] += 1
            continue
        target_len = float(target.get(u"len") or 0.0)
        if target_len < float(min_target_m):
            stats[u"target_too_short"] += 1
            continue
        stats[u"pairs"] += 1
        distance = math.hypot(target[u"start"][0] - source[u"end"][0],
                              target[u"start"][1] - source[u"end"][1])
        turn = 0.0
        if source.get(u"h_end") is not None and target.get(u"h_start") is not None:
            turn = abs(math.degrees(
                (target[u"h_start"] - source[u"h_end"] + math.pi)
                % (2.0 * math.pi) - math.pi))
        rule_params = rule.get(u"params") or {}
        goal_mode = ((rule_params.get(u"goal") or {}).get(u"mode") or u"")
        lead = 0.0
        start_back = 0.0
        # A 180-degree U-turn is not a lane change: keep the V1 target start and
        # let the U-turn guide describe the loop.  The planner now also exempts
        # these queries from its ±30 m tight-pose box.
        uturn = turn > 150.0
        if (not uturn and goal_mode == u"v1_target_start"
                and distance < float(min_move_m)):
            if turn <= float(tight_turn_deg):
                # Gentle parallel entry: keep the goal at the V1 target
                # endpoint and move the START earlier instead.  The long
                # source lane gives the rig room to line up.
                source_len = float(source.get(u"len") or 0.0)
                start_back = min(max(0.0, source_len - 1.0),
                                 float(min_move_m) - distance + 1.0)
                if start_back > 0.01:
                    stats[u"start_back"] += 1
                else:
                    start_back = 0.0
            if start_back <= 0.0 or distance + start_back < float(min_move_m):
                if target_len - 1.0 < float(min_move_m):
                    stats[u"move_too_short"] += 1
                    continue
                lead = min(float(goal_lead_m), target_len - 1.0)
                stats[u"short_move_lead"] += 1
        elif (not uturn and turn > float(tight_turn_deg)
              and distance < 2.0 * radius):
            stats[u"tight_turn"] += 1
            lead = min(float(goal_lead_m), max(0.0, target_len - 1.0))
            if lead > 0.0:
                stats[u"goal_lead"] += 1
        items.append({
            u"source": source, u"target": target,
            u"distance": distance, u"turn": turn, u"rule": rule,
            u"goal_lead_m": lead, u"goal_mode": goal_mode,
            u"start_back_m": start_back,
        })
    stats[u"items"] = len(items)
    return items, stats


def _tag_groups(groups, items):
    by_pair = {}
    for item in items or ():
        key = u"%s>%s" % (item[u"source"][u"laneID"],
                          item[u"target"][u"laneID"])
        by_pair[key] = item
    for group in groups or ():
        item = by_pair.get(u"%s>%s" % (group.get(u"src"), group.get(u"dst")))
        if item is None:
            group[u"virtual"] = u"BASE"
            continue
        rule = item.get(u"rule") or {}
        group[u"rule_id"] = rule.get(u"rule_id", u"")
        group[u"rule_src"] = rule.get(u"source", u"")
        group[u"virtual"] = (u"MANUAL" if rule.get(u"source") == RULES.SOURCE_MANUAL
                             else u"SUPPORTED")
    return groups


def _write_uturn_guides(cfg, rows, rules):
    """Replace straight U-turn corridors with the learned V1 loop.

    A 180-degree turn is where a free search is weakest.  The V1 path already
    contains the loop, so store it as the guide (corridor only, never as the
    output path).  Only groups whose ledger row is a U-turn are touched.
    """
    from . import guide as GUIDE
    from . import mawan_virtual as MAWAN_VIRTUAL
    from ..qgisio import ruleio as RULEIO
    if not rows:
        return 0
    path = MAWAN_VIRTUAL.rules_path(cfg)
    routes = RULEIO.load_virtual_routes(path)
    wkt = {}
    for route in routes:
        key = K.text(route.get(u"ROUTE_ID"))
        value = K.text(route.get(u"GUIDE_PATH"))
        if key and value:
            wkt[key] = value
    by_id = {rule.get(u"rule_id"): rule for rule in (rules or ())}
    guide_rows = []
    for row in rows:
        turn = abs(float(row.get(u"turn_deg") or 0.0))
        if turn < 150.0:
            continue
        rule = by_id.get(row.get(u"rule_id")) or {}
        params = rule.get(u"params") or {}
        route_id = (K.text(rule.get(u"evidence"))
                    or K.text((params.get(u"route") or {}).get(u"route_id"))
                    or K.text(params.get(u"route_id")))
        text = wkt.get(route_id)
        if not text:
            continue
        geom = QgsGeometry.fromWkt(text)
        if geom is None or geom.isEmpty():
            continue
        points = [(point.x(), point.y()) for point in geom.asPolyline()]
        if len(points) < 2:
            continue
        end = row.get(u"end") or ()
        if len(end) >= 2:
            last = (float(end[0]), float(end[1]))
            if math.hypot(points[-1][0] - last[0],
                          points[-1][1] - last[1]) > 0.5:
                points.append(last)
        guide_rows.append((row.get(u"group_no"), row.get(K.BAY_TAG),
                           GUIDE.LEARNED, 0.0, len(points), points))
    if not guide_rows:
        return 0
    layer = GUIDE.guide_layer(cfg, create=True)
    if layer is None:
        return 0
    # GROUP_NO changes when the queue is regenerated; delete by PAIR_KEY too,
    # otherwise an old straight guide with the same key survives beside the
    # new loop and the planner keeps using the straight one.
    try:
        WRITE.delete_by_value(layer, u"PAIR_KEY",
                              [row[1] for row in guide_rows])
    except Exception:                                # noqa: BLE001
        pass
    return GUIDE._upsert(layer, guide_rows)


def generate(cfg=None, batch=u"first"):
    """Generate MW push points and queue a batch for Forward Planner.

    batch="first" resets the per-project cursor and queues the first limit
    groups (the original behaviour).  batch="next" skips every key already
    queued or written and queues the next limit groups.  The cursor is in a
    sidecar file because every batch replaces the ledger rows; without it the
    third batch would loop back to the first once the first rows were gone.
    """
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"%s：生成推点" % TITLE)
    model, data_report = analyze(cfg)
    if model is None:
        for level, message in data_report.items:
            if level in (REPORT.ERROR, REPORT.WARN):
                rep.items.append((level, message))
        return rep

    lc = model[u"lc"]
    bp = model[u"bp"]
    target = model[u"target"]
    rep.info(u"LC 可用 %d；BP 可用 %d；候选 %d 对（直接已连通 %d，"
             u"路径已连通 %d）。"
             % (lc[u"usable"], bp[u"usable"], target[u"candidates"],
                target[u"already_connected"], target[u"path_connected"]))
    params = VEHICLE.get(cfg)
    rep.info(u"车型：%s（FE 包络按该车型）" % params.get(u"label", u""))

    limit = _int_setting(cfg, u"mawan_group_limit",
                         _int_setting(cfg, u"bay_group_limit", 40))
    requested_mode = _rule_mode(cfg)
    mode = requested_mode
    rules = _rule_context(cfg) if mode != u"legacy" else []
    rule_path = u""
    if mode != u"legacy":
        try:
            from . import mawan_virtual as MAWAN_VIRTUAL
            rule_path = MAWAN_VIRTUAL.rules_path(cfg)
        except Exception:
            rule_path = u""
    group_args = dict(
        goal_bay_retry=_int_setting(cfg, u"mawan_goal_bay_retry",
                                    C.GOAL_BAY_RETRY),
        retract_step=_threshold(cfg, u"mawan_retract_step_m",
                                C.RETRACT_STEP_M),
        predecessor_max=_int_setting(cfg, u"mawan_predecessor_max",
                                     C.PREDECESSOR_MAX),
        goal_shift_max=_threshold(cfg, u"mawan_goal_shift_max_m",
                                  C.GOAL_SHIFT_MAX_M),
        goal_lead_m=_threshold(cfg, u"mawan_goal_lead_m",
                               C.GOAL_LEAD_M),
        queue_band_m=_threshold(cfg, u"mawan_queue_band_m",
                                C.QUEUE_BAND_M))
    band_m = group_args[u"queue_band_m"]
    rings = model.get(u"rings")

    base_groups, _base_queued, base_stats = C.generate_groups(
        model, params, rings, limit=0, **group_args)
    rule_stats = {u"rules": 0, u"pairs": 0, u"items": 0,
                  u"missing_lanes": 0, u"unsupported_scope": 0,
                  u"invalid": 0, u"problem": u""}
    items = []
    if mode != u"legacy" and rules:
        items, rule_stats = _rule_items(
            model, rules, params,
            min_target_m=_threshold(cfg, u"mawan_rule_min_target_m", 5.0),
            tight_turn_deg=_threshold(cfg, u"mawan_rule_tight_turn_deg", 60.0),
            goal_lead_m=_threshold(cfg, u"mawan_rule_goal_lead_m", 25.0),
            min_move_m=_threshold(cfg, u"mawan_rule_min_move_m", 25.0))

    if mode == u"rules" and not items:
        reason = (rule_stats.get(u"problem")
                  or u"没有启用的 pair allow 规则")
        rep.warn(u"rules 模式没有可用的规则（%s）；本次回退 legacy。"
                 % reason)
        mode = u"legacy"

    if mode == u"legacy":
        groups = list(base_groups)
        stats = dict(base_stats)
        stats[u"mode"] = u"legacy"
        stats[u"rule_items"] = 0
    elif mode == u"rules":
        groups, _rules_queued, stats = C.groups_from_items(
            model, items, params, rings, limit=0, **group_args)
        _tag_groups(groups, items)
        stats[u"mode"] = u"rules"
        stats[u"rule_items"] = len(items)
        stats[u"rule_added"] = len(groups)
        stats[u"path_connected"] = 0
        stats[u"raw_candidates"] = len(items)
        stats[u"candidates"] = len(items)
    else:
        # hybrid: legacy base plus the rule groups it does not already have.
        groups = list(base_groups)
        _tag_groups(groups, [])
        stats = dict(base_stats)
        stats[u"mode"] = u"hybrid"
        stats[u"rule_items"] = len(items)
        stats[u"rule_added"] = 0
        if items:
            extra, _extra_queued, extra_stats = C.groups_from_items(
                model, items, params, rings, limit=0, **group_args)
            _tag_groups(extra, items)
            seen = set(C.group_key(group) for group in groups)
            added = 0
            for group in extra:
                key = C.group_key(group)
                if key in seen:
                    continue
                seen.add(key)
                groups.append(group)
                added += 1
            groups.sort(key=lambda group: C._queue_key(group, band_m))
            stats[u"rule_added"] = added
            stats[u"rule_created"] = len(extra)
            stats[u"goal_fe"] = (stats.get(u"goal_fe", 0)
                                 + extra_stats.get(u"goal_fe", 0))
            stats[u"start_unplannable"] = (
                stats.get(u"start_unplannable", 0)
                + extra_stats.get(u"start_unplannable", 0))
            stats[u"no_bay_ahead"] = (stats.get(u"no_bay_ahead", 0)
                                      + extra_stats.get(u"no_bay_ahead", 0))
            stats[u"duplicates"] = (stats.get(u"duplicates", 0)
                                    + extra_stats.get(u"duplicates", 0))
    if not groups:
        rep.error(u"没有生成任何推点：检查 LC/FE 是否重叠过多、起点是否都不可行。")
        return rep

    groups.sort(key=lambda group: C._queue_key(group, band_m))
    batch = (u"%s" % (batch or u"first",)).strip().lower()
    if batch not in (u"first", u"next"):
        batch = u"first"
    state_path = _batch_path(cfg)
    state = _load_batch(state_path)
    total_candidates = len(groups)
    skipped_generated = 0
    if batch == u"next":
        if not state_path:
            rep.error(u"工程还没保存成 .qgz，无法记录/读取批次游标。")
            return rep
        seen = set(state.get(u"keys") or [])
        seen.update(_output_keys(cfg))
        seen.update(_ledger_keys(cfg))
        remaining = [group for group in groups
                     if C.group_key(group) not in seen]
        skipped_generated = total_candidates - len(remaining)
        groups = remaining
        if not groups:
            rep.warn(u"没有下一批了：%d 组都已生成/入队；点「生成推点」可重置到第 1 批。"
                     % (total_candidates,))
            return rep
        batch_no = int(state.get(u"batch") or 0) + 1
    else:
        batch_no = 1

    stats[u"derived"] = len(groups)
    stats[u"candidates_total"] = total_candidates
    stats[u"skipped_generated"] = skipped_generated
    stats[u"batch"] = batch_no
    if limit > 0:
        queued = groups[:limit]
    else:
        queued = list(groups)
    stats[u"queued"] = len(queued)
    stats[u"limit"] = limit
    if batch == u"first":
        _save_batch(state_path, batch_no,
                    [C.group_key(group) for group in queued])
    else:
        _save_batch(state_path, batch_no,
                    list(state.get(u"keys") or [])
                    + [C.group_key(group) for group in queued])

    if mode != u"legacy":
        rep.info(u"模式：%s（请求 %s）；规则 %d 条（可用 pair %d）；"
                 u"可用机动 %d；新增规则组 %d；缺失车道 %d；非 pair scope %d；"
                 u"目标过短 %d；紧转角 %d（加前导 %d）；短移动加前导 %d。"
                 % (mode, requested_mode, rule_stats.get(u"rules", 0),
                    rule_stats.get(u"pairs", 0),
                    rule_stats.get(u"items", 0), stats.get(u"rule_added", 0),
                    rule_stats.get(u"missing_lanes", 0),
                    rule_stats.get(u"unsupported_scope", 0),
                    rule_stats.get(u"target_too_short", 0),
                    rule_stats.get(u"tight_turn", 0),
                    rule_stats.get(u"goal_lead", 0),
                    rule_stats.get(u"short_move_lead", 0)))
        if rule_path:
            rep.info(u"规则文件：%s" % rule_path)
        elif requested_mode != u"legacy":
            rep.warn(u"还没有规则文件；先点「路口规则」从 learning map 导入。")

    project = STORE.project_path()
    if not project:
        rep.error(u"工程还没保存成 .qgz，无法定位 Forward Planner 组队列。")
        return rep
    if limit <= 0:
        rep.warn(u"组上限为 0：全部 %d 组都会入队，Forward Planner 可能跑很久。"
                 % len(queued))

    path = STORE.ledger(cfg, project).path
    added, mine, kept = LEDGER.merge_bay_groups(
        path, project, queued,
        sources=model.get(u"sources"),
        group_key=C.group_key,
        family=K.MW_FAMILY,
        extra_fields=LEDGER_EXTRA_FIELDS)
    if len(added) != len(queued):
        rep.warn(u"组队列新增/更新 %d 组，预期 %d 组；检查组键是否重复。"
                 % (len(added), len(queued)))
    group_no = dict((row.get(K.BAY_TAG), row.get(u"group_no"))
                    for row in added)
    queued_keys = set(C.group_key(g) for g in queued)

    # Old MW corridors are not automatically removed by replacing the ledger
    # rows.  Drop them by PAIR_KEY so a regenerated batch cannot leave the red
    # corridor of a now-rejected pair on screen.
    old_keys = [row.get(K.BAY_TAG) for row in mine if row.get(K.BAY_TAG)]
    if old_keys:
        try:
            from . import guide as GUIDE
            guide_layer = GUIDE.guide_layer(cfg)
            if guide_layer is not None:
                removed = WRITE.delete_by_value(guide_layer, u"PAIR_KEY",
                                                old_keys)
                if removed:
                    rep.info(u"清理旧 MW 走廊 %d 条。" % removed)
        except Exception as exc:                     # noqa: BLE001
            STORE.log_error(u"mawan.generate.clean_guide", u"%s" % (exc,))

    try:
        uturn_guides = _write_uturn_guides(cfg, added, rules)
        if uturn_guides:
            rep.info(u"U 型掉头走廊：用 V1 环路替换了 %d 组直线走廊。"
                     % (uturn_guides,))
    except Exception as exc:                         # noqa: BLE001
        STORE.log_error(u"mawan.generate.uturn_guide", u"%s" % (exc,))

    out_dir = _output_dir(cfg)
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    out_path = os.path.join(out_dir, u"mawan_push_points.gpkg")
    features = []
    for group in groups:
        key = C.group_key(group)
        number = group_no.get(key, 0)
        is_queued = 1 if key in queued_keys else 0
        note = u""
        if group[u"retract_m"] > 0:
            note = u"起点回退 %.2f m" % group[u"retract_m"]
        if group[u"start_lane"] != group[u"src"]:
            note = (note + u"；起点在前一条线 %s" % group[u"start_lane"]).strip(u"；")
        for which, pose in ((u"START", group[u"start"]),
                            (u"END", group[u"end"])):
            values = [
                key, group[u"src"], group[u"dst"], group[u"kind"], which,
                round(math.degrees(float(pose[2])), 6),
                int(group[u"target_has_bay"]), group[u"first_bay"],
                round(float(group[u"turn_deg"]), 6),
                round(float(group[u"retract_m"]), 6),
                round(float(group[u"goal_s"]), 6),
                -1.0, 1, is_queued, number, u"OK", note,
                group.get(u"rule_id", u""), group.get(u"rule_src", u""),
                group.get(u"virtual", u""),
            ]
            features.append((u"POINT (%.6f %.6f)" % (pose[0], pose[1]),
                             values))
    try:
        WRITE.create_feature_layer(
            out_path, u"push_points", u"point", PUSH_FIELDS,
            CRS.layer_crs(), features)
    except Exception as exc:                         # noqa: BLE001
        rep.error(u"写推点图层失败：%s" % (exc,))
        return rep
    _add_push_layer(out_path)

    rep.info(u"批次：第 %d 批；候选 %d；本批 %d / %d；跳过已生成 %d。"
             % (stats.get(u"batch", 1), stats.get(u"candidates_total",
                                                stats.get(u"derived", 0)),
                len(queued), stats.get(u"derived", 0),
                stats.get(u"skipped_generated", 0)))
    rep.info(u"生成 %d 组：路径已连通跳过 %d、起点不可行 %d、起点回退 %d、"
             u"无首贝位 %d、终点 FE 拒 %d、重复 %d。"
             % (stats[u"derived"], stats[u"path_connected"],
                stats[u"start_unplannable"], stats[u"retracted"],
                stats[u"no_bay_ahead"], stats[u"goal_fe"],
                stats[u"duplicates"]))
    rep.info(u"推点图层：%s（%d 行）" % (out_path, len(features)))
    rep.info(u"入队 %d / %d 组（上限 %s）；顺序：从上到下、从左到右"
             u"（y 分带 %.0f m，按组中点）。"
             % (len(queued), len(groups), limit if limit > 0 else u"不限",
                stats[u"queue_band_m"]))
    rep.info(u"组队列：新增/更新 %d 组（替换旧 MW 组 %d，保留其他组 %d）"
             % (len(added), len(mine), len(kept)))
    rep.info(u"队列文件：%s" % path)
    rep.info(u"接着用 Forward Planner 的「Run」规划入队的组；未入队的组仍在推点图层里。")
    return rep


def generate_next(cfg=None):
    """「下一批」：skip every key already queued/written, queue the next limit."""
    return generate(cfg, batch=u"next")


def _written(row):
    value = row.get(u"written")
    if isinstance(value, str):
        return value.strip().lower() in (u"true", u"1", u"yes")
    return bool(value)


def _is_mw_row(row):
    if not isinstance(row, dict):
        return False
    if K.text(row.get(K.FAMILY_FIELD)) == K.MW_FAMILY:
        return True
    return K.text(row.get(K.BAY_TAG)).startswith(u"MW:")


def _update_push_start(cfg, key, pose, retract_m):
    """Move the START row of the MW point layer, so the layer matches the queue."""
    path = os.path.join(_output_dir(cfg), u"mawan_push_points.gpkg")
    if not os.path.exists(path):
        return False
    layer = WRITE.open_layer(path, u"push_points", u"入栏 MW 推点")
    if layer is None:
        return False
    fields = layer.fields()
    idx_key = fields.indexOf(u"KEY")
    idx_which = fields.indexOf(u"WHICH")
    idx_heading = fields.indexOf(u"HDG_DEG")
    idx_retract = fields.indexOf(u"RETRACT_M")
    idx_note = fields.indexOf(u"NOTE")
    if idx_key < 0 or idx_which < 0:
        return False
    changed = False
    layer.startEditing()
    for feature in layer.getFeatures():
        if feature[idx_key] != key or feature[idx_which] != u"START":
            continue
        layer.changeGeometry(
            feature.id(),
            QgsGeometry.fromPointXY(QgsPointXY(pose[0], pose[1])))
        if idx_heading >= 0:
            layer.changeAttributeValue(
                feature.id(), idx_heading,
                round(math.degrees(float(pose[2])), 6))
        if idx_retract >= 0:
            layer.changeAttributeValue(feature.id(), idx_retract,
                                       round(float(retract_m), 6))
        if idx_note >= 0:
            layer.changeAttributeValue(feature.id(), idx_note, u"失败回退")
        changed = True
    layer.commitChanges()
    return changed


def retry_failed(cfg=None):
    """Retract the start of every MW group the last Run did not finish."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"%s：按失败回退" % TITLE)
    project = STORE.project_path()
    if not project:
        rep.error(u"工程还没保存成 .qgz，无法定位组队列。")
        return rep
    ledger_path = STORE.ledger(cfg, project).path
    try:
        with open(ledger_path, "rb") as handle:
            data = json.loads(handle.read().decode("utf-8"))
    except Exception as exc:                         # noqa: BLE001
        rep.error(u"读组队列失败：%s" % (exc,))
        return rep
    rows = data.get(u"groups") if isinstance(data, dict) else None
    rows = rows if isinstance(rows, list) else []
    failed = [row for row in rows if _is_mw_row(row) and not _written(row)]
    if not failed:
        rep.info(u"没有未生成的 MW 组；不用回退。")
        return rep

    model, _data_report = analyze(cfg)
    if model is None:
        rep.error(u"读不到 LC，无法沿源线回退。")
        return rep
    lanes = dict((lane[u"laneID"], lane) for lane in model[u"lanes"])
    step = _threshold(cfg, u"mawan_retry_step_m", C.RETRY_STEP_M)
    rep.info(u"未生成的 MW 组 %d 个；每个起点沿 start_lane 回退 %.1f m。"
             % (len(failed), step))

    guide_layer = None
    try:
        from . import guide as GUIDE
        guide_layer = GUIDE.guide_layer(cfg)
    except Exception:                                # noqa: BLE001
        guide_layer = None
    doomed_guides = []
    updated = 0
    for row in failed:
        key = K.text(row.get(K.BAY_TAG))
        lane_id = K.text(row.get(u"start_lane")) or K.text(row.get(u"src"))
        lane = lanes.get(lane_id)
        if lane is None:
            rep.warn(u"%s：start_lane %s 不在可用 LC 里，跳过。" % (key, lane_id))
            continue
        try:
            at = float(row.get(u"start_s"))
        except (TypeError, ValueError):
            at = float(lane[u"len"])
        result = C.retract_pose(lane, at, step)
        if result is None:
            rep.warn(u"%s：算不出回退位姿，跳过。" % key)
            continue
        pose, new_at, moved = result
        if moved <= 1e-9:
            rep.warn(u"%s：起点已经在 %s 的起点，不能再回退。" % (key, lane_id))
            continue
        old_retract = 0.0
        try:
            old_retract = float(row.get(u"retract_m") or 0.0)
        except (TypeError, ValueError):
            pass
        row[u"start"] = [float(pose[0]), float(pose[1]), float(pose[2])]
        row[u"start_s"] = float(new_at)
        row[u"retract_m"] = float(old_retract + moved)
        row[u"written"] = False
        updated += 1
        doomed_guides.append(key)
        _update_push_start(cfg, key, pose, old_retract + moved)
        rep.info(u"%s：%s s %.2f -> %.2f，回退 %.1f m。"
                 % (key, lane_id, at, new_at, moved))

    if not updated:
        rep.warn(u"没有组能继续回退；检查 start_lane / start_s 元数据。")
        return rep
    if guide_layer is not None and doomed_guides:
        try:
            removed = WRITE.delete_by_value(guide_layer, u"PAIR_KEY",
                                            doomed_guides)
            if removed:
                rep.info(u"清掉这些组的旧走廊 %d 条；Run 会重新规划。" % removed)
        except Exception as exc:                     # noqa: BLE001
            rep.warn(u"清旧走廊失败（不影响 Run）：%s" % (exc,))

    backup = ledger_path + u".bak"
    try:
        shutil.copy2(ledger_path, backup)
        tmp = ledger_path + u".tmp"
        with open(tmp, "wb") as handle:
            handle.write(json.dumps(data, ensure_ascii=False,
                                    indent=2).encode("utf-8"))
        os.replace(tmp, ledger_path)
    except Exception as exc:                         # noqa: BLE001
        rep.error(u"写回组队列失败：%s（备份：%s）" % (exc, backup))
        return rep
    rep.info(u"已回退 %d 组；组队列已保存（备份 %s）。"
             % (updated, os.path.basename(backup)))
    rep.info(u"接着直接点 Forward Planner 的「Run」，只会规划这些未生成的组。")
    return rep


def settings_summary(cfg=None):
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"%s：设置" % TITLE)
    layers, why = find_layers(cfg)
    for role, key, label in ((u"lc", u"mawan_lc", u"LC"),
                             (u"bp", u"mawan_bp", u"BP"),
                             (u"fe", u"mawan_fe", u"FE")):
        layer = layers.get(role)
        if layer is None:
            rep.warn(u"%s：未找到（%s）" % (label, why.get(role)))
        else:
            rep.info(u"%s：%s（%s）" % (label, layer.name(), why.get(role)))
    rep.info(u"目标搜索：半径 %s m / 前向锥 %s° / 最大转角 %s° / "
             u"最大横向偏移 %s m"
             % (cfg.get(u"mawan_target_radius_m"),
                cfg.get(u"mawan_target_cone_deg"),
                cfg.get(u"mawan_target_max_turn_deg"),
                cfg.get(u"mawan_target_max_lateral_m")))
    rep.info(u"BP 远距提示：%s m（> 该值保留使用，只报告）"
             % (cfg.get(u"mawan_bp_far_warn_m")))
    rep.info(u"已连通判定：source 末端到 target 线 ≤%.1f m 直接跳过"
             % (C.CONNECTED_TOL_M,))
    rep.info(u"生成：组上限 %s（0 = 全部）；非顺直 goal 前导 %s m；"
             u"入队按 y 分带 %s m（从上到下、从左到右）；首贝位重试 %s；"
             u"起点回退步长 %s m；前一条线上限 %s；推点输出 %s"
             % (cfg.get(u"mawan_group_limit"),
                cfg.get(u"mawan_goal_lead_m"),
                cfg.get(u"mawan_queue_band_m"),
                cfg.get(u"mawan_goal_bay_retry"),
                cfg.get(u"mawan_retract_step_m"),
                cfg.get(u"mawan_predecessor_max"),
                _output_dir(cfg)))
    rep.info(u"车型：%s（与 Forward Planner 共用）"
             % (cfg.get(u"vehicle_profile")))
    try:
        from . import mawan_virtual as MAWAN_VIRTUAL
        rep.info(u"规则：mode=%s；文件=%s；学习 LC=%s（仅导入用，生成/审计不读）"
                 % (cfg.get(u"mawan_rule_mode") or u"rules",
                    MAWAN_VIRTUAL.rules_path(cfg),
                    cfg.get(u"mawan_virtual_lc") or u"（工程 LC）"))
    except Exception as exc:                             # noqa: BLE001
        rep.warn(u"规则设置读取失败：%s" % (exc,))
    project_problem = CRS.project_crs_problem()
    if project_problem:
        rep.warn(project_problem)
    rep.info(u"原「入栏规划器」和 Forward Planner 的工具条/配置未被修改。")
    return rep


def repair_crs(cfg=None):
    """Set the project and its CRS-less layers to the local metric CRS."""
    rep = REPORT.Report(u"%s：修复坐标系" % TITLE)
    changed = CRS.ensure_project_crs()
    if changed:
        for line in changed:
            rep.info(line)
        rep.info(u"改完请重新保存工程（.qgz），否则下次打开仍是旧坐标系。")
    else:
        rep.info(u"工程坐标系已经是米制，未改动。")
    return rep


HELP_TEXT = u"""入栏规划器 MW版 —— 数据检查 / 推点审计 / 路口规则 / 生成推点 / 按失败回退

一、它和原版的关系
    原链路：车道线连接器 -> 入栏规划器 -> Forward Planner
    MW 链路：入栏规划器 MW版 -> Forward Planner
    原「入栏规划器」的按钮、服务、配置完全不动；MW 版是独立工具条。
    MW 组会进入同一个 Forward Planner 组队列，由现有 Run 规划。

二、MW 版的输入口径
    LC：可行驶线只认 virtual=0；virtual=1 不当作可行驶线，
        但它保留了原图的“选点/行驶路径”，给「推点审计」和
        「路口规则」学习车道对接用（不把它的折线喂给 Forward Planner）。
        status=CLOSE 现在参与；laneID 以 P 开头的泊位线排除；
        与堆场 FE 有重叠/进入 FE 的线排除（例如 271、B0015）。
    BP：只认 BP 自己的 laneID；不做最近车道修复；
        laneID 是 virtual=1、P 线、FE 重叠线或 LC 里不存在 -> 忽略；
        离自己的 laneID 线 >2 m 的 BP 保留使用，只在报告里标注。
    方向：以 LC 箭头（direction + 数字化方向）为准，不看 BP 的 heading/seq。
    已连通：source 末端已经落在 target 线上（≤1 m）的对直接跳过；
        如果 source 末端能通过 ≤3 条、≤60 m 的现有 LC 线走到 target 起点，
        也跳过（例如 6313… -> 7c644…2d -> 344）。

三、数据检查看到什么
    LC 总数、被忽略的 virtual=1/CLOSE/P 数量、可用 LC；
    BP 可用/忽略/远距数量，以及有 BP 的非 P 线数量；
    按半径/前向锥/最大转角/最大横向偏移统计目标候选对，再分别报告
    直接已连通/LC 路径已连通跳过多少，以及没有候选的源线。
    检查是只读的，不写任何文件。

四、生成推点
    每条可用 LC 的箭头末端作为起点；按 60 m / 60° / 135° / 横向 ≤8 m
    找所有方向不相悖的 target；source 末端落在 target 线上 ≤1 m，或能通过
    ≤3 条、≤60 m 的现有 LC 线走到 target 起点的，都跳过；
    target 无贝位 -> 起始端；有贝位时一般取入口后第一个贝位。只有真转弯
    （转角>45°）或平行变道且第一个贝位离 source 末端 <25 m 时，才至少
    沿 target 再走 25 m 取第一个贝位，避免在 target 起点就摆不正、绕大圈。
    起点/终点整车 OBB
    撞 FE 时，起点沿源线/前一条线回退，终点换下一个贝位或沿 target
    前移。推点写入 MW 推点图层；前 N 组按“从上到下、从左到右”的
    y 分带顺序进入 Forward Planner 队列（family=mawan，原入栏组不受影响）。

五、学习与应用分离（黑盒）
    学习阶段（只在 mw.qgz / learning map）：
      「路口规则」读 virtual=1，每个直接 V0->V0 路线生成一条 pair/allow 规则，
      写 mawan_rules.gpkg（virtual_routes + jct_rules）；E->S、OPEN、高置信
      默认启用，非 E->S/CLOSE/歧义/内部端点默认禁用。manual 规则永远优先，
      导入不覆盖；规则只禁用（ENABLED=0），不删除。
      短连接段会和下一段做一层链式组合，不再单独生成假变道。
      V1 收敛点不在 V0 车道上时（如三条右道进 Y2021..Y2024），用 manual
      allow 收敛规则 + manual deny 错误目标，避免再生成右道之间的变道。
    应用阶段（mawan_replica / 生产）：
      「推点审计」只读 mawan_rules.gpkg + 当前地图 V0 车道，不读 virtual=1；
      报告规则覆盖 / 当前 MW 无规则 / 规则未生成。
      「生成推点」的 hybrid/rules 也只读规则；learning map 可以不存在。
      legacy 模式仍按当前几何生成，用于对比/回退。

六、生成模式
    legacy：当前几何生成，原样；
    hybrid：legacy 基线 + 规则新增组（过渡；坏基线仍在）；
    rules ：只用启用规则生成（目标模式；不再生成无规则支持的组）。
    导入规则后会问一次用 hybrid 还是 rules；也可在工程配置里改
    mawan_rule_mode。rules 模式没有可用规则时会明确回退 legacy。
    生成前还有几何预筛：target 车道 <5 m 视为 stub 跳过；转角 >60° 且
    空间不足、或 target-start 距离 <25 m 时，目标沿 target 前导 25 m，
    避免把目标压在 lane 起点导致回环或 8 m 内强行变道。
    V1 规则带 goal.mode=v1_target_start：目标用 target 起点，不自动选 bay；
    只有显式 bay 规则/手动组才在 target 上选贝位。
    Forward Planner 代码/输出/引导不改；virtual=1 的中间折线不参与规划，
    只把车道对/端点侧别学成规则。

    分批验证：
      「生成推点」重置到第 1 批，按 mawan_group_limit 入队前 N 组；
      「下一批」跳过已入队/已生成的组，继续入队下一批 N 组。
      批量游标按工程保存在 <profile>/port_planner/ledgers/mawan_batches_<hash>.json，
      即使组队列被下一批替换，也不会回到第一批。

七、按失败回退
    Run 后未生成的 MW 组，起点沿 start_lane 回退（默认 2 m），终点不变，
    清掉该组旧走廊，再点 Run 只规划这些未生成的组。组队列升级前会备份
    为 .bak，推点图层的 START 行同步移动。
"""


#: Name used by the plugin's help button.
HELP_TITLE = u"%s：帮助" % TITLE
