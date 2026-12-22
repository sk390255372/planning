# -*- coding: utf-8 -*-
"""mawan_virtual service -- audit the MW push points against the map V1 routes.

This is the first MW-facing slice: it reads LC/BP/FE, learns the direct
V0->V0 routes from virtual=1, diffs them against the current 593 MW groups and
(only when the button is pressed) imports the evidence/rules into the sidecar
GeoPackage.  It does not change the group queue or the generation mode yet.
"""
from __future__ import print_function

import math
import os

from ..core import convention as K
from ..core import mawan as C
from ..core import mawan_rules as R
from ..core import mawan_virtual as V
from ..core import vehicle as VEHICLE
from ..qgisio import layers as LAYERS
from ..qgisio import read as READ
from ..qgisio import ruleio as RULEIO
from . import mawan as MAWAN
from . import report as REPORT
from . import store as STORE

TITLE = u"入栏规划器 MW版：虚拟线审计"


def _number(cfg, key, default):
    try:
        return float(cfg.get(key))
    except (TypeError, ValueError):
        return float(default)


def virtual_model(cfg=None):
    cfg = cfg or STORE.config()
    return _virtual(cfg)


def rules_path(cfg=None):
    cfg = cfg or STORE.config()
    configured = u"%s" % (cfg.get(u"mawan_rules_path") or u"",)
    if configured.strip():
        return configured.strip()
    return RULEIO.default_path(MAWAN._output_dir(cfg))


def load_rules(cfg=None):
    return RULEIO.load_rules(rules_path(cfg))


def _virtual(cfg):
    configured = u"%s" % (cfg.get(u"mawan_virtual_lc") or u"",)
    if configured.strip():
        lc_layer = LAYERS.load(configured.strip(), u"LC_V1")
        if lc_layer is None or not lc_layer.isValid():
            return None, u"读不到虚拟线 LC：%s" % configured
    else:
        layers, why = MAWAN.find_layers(cfg)
        lc_layer = layers.get(u"lc")
        if lc_layer is None:
            return None, u"找不到 LC：%s" % (why.get(u"lc"),)
    rows = READ.read_mawan_lanes(lc_layer)
    if not rows:
        return None, u"LC 里没有读到线"
    if not any(K.text(row.get(u"virtual")) == u"1" for row in rows):
        return None, (u"这份 LC 没有 virtual=1 线；把 mawan_virtual_lc 指向 "
                      u"mw.qgz 使用的 mawan/LC.shp，或直接在 mw.qgz 里运行。")
    model = V.extract(
        rows, join_m=_number(cfg, u"mawan_virtual_join_m", V.V1_JOIN_M),
        min_confidence=_number(cfg, u"mawan_virtual_min_confidence",
                               V.V1_MIN_CONFIDENCE))
    model[u"layer"] = lc_layer
    return model, u""


def current_groups(cfg):
    model, data_report = MAWAN.analyze(cfg)
    if model is None:
        return None, data_report
    params = VEHICLE.get(cfg)
    groups, _queued, stats = C.generate_groups(
        model, params, rings=model.get(u"rings"), limit=0)
    return groups, stats


def _samples(groups, limit=10):
    out = []
    for group in groups[:limit]:
        out.append(u"%s>%s %s" % (group.get(u"src"), group.get(u"dst"),
                                 group.get(u"kind") or u""))
    return u"、".join(out)


def audit(cfg=None):
    cfg = cfg or STORE.config()
    rep = REPORT.Report(TITLE)
    virtual, problem = _virtual(cfg)
    if virtual is None:
        rep.error(problem)
        return rep
    groups, stats = current_groups(cfg)
    if groups is None:
        for level, message in stats.items:
            if level in (REPORT.ERROR, REPORT.WARN):
                rep.items.append((level, message))
        return rep
    diff = V.diff_groups(virtual[u"routes"], groups)
    v = virtual[u"stats"]
    d = diff[u"stats"]
    rep.info(u"LC：%d 条 = V0 %d + V1 %d；当前 MW 组 %d 组。"
             % (v[u"total"], v[u"v0"], v[u"v1"], len(groups)))
    rep.info(u"V1 直接路线：%d 条；去重 %d 对；启用 %d / 禁用 %d；"u"侧别 %s。"
             % (v[u"direct"], v[u"unique"], v[u"enabled"],
                v[u"disabled"], v[u"side_counts"]))
    rep.info(u"端点：匹配 %d / 内部 %d / 无 V0 %d / 歧义 %d；重复变体 %d；CLOSE %d。"
             % (v[u"endpoint_matches"], v[u"interior"], v[u"no_v0"],
                v[u"ambiguous_endpoints"], v[u"duplicate_pairs"],
                v[u"close"]))
    rep.info(u"差异：支持 %d / 无 V1 支持 %d / V1 未生成 %d；"u"start %d/%d，bay %d/%d。"
             % (d[u"supported"], d[u"unsupported"], d[u"missing"],
                d[u"supported_start"], d[u"unsupported_start"],
                d[u"supported_bay"], d[u"unsupported_bay"]))
    if d[u"unsupported"]:
        rep.warn(u"当前 MW 有 %d 组不在 V1 直接对里（先按疑似错点复核，不是自动判错）；前 10：%s"
                 % (d[u"unsupported"], _samples(diff[u"unsupported"])))
    if d[u"missing"]:
        rep.info(u"V1 有、当前 MW 没生成：%d 对（可能是漏点/多车道分支）；前 10：%s"
                 % (d[u"missing"], _samples(diff[u"missing"])))
    if v[u"ambiguous_endpoints"]:
        rep.info(u"有 %d 个 V1 端点在共享路口无法唯一判向；已按歧义降置信/禁用，需复核。"
                 % (v[u"ambiguous_endpoints"],))
    path = rules_path(cfg)
    if os.path.exists(path):
        rules = RULEIO.load_rules(path)
        summary = R.summarize(rules)
        rep.info(u"规则文件：%s（%d 条，启用 %d，禁用 %d）。"
                 % (path, summary[u"total"], summary[u"enabled"],
                    summary[u"disabled"]))
    else:
        rep.info(u"规则文件尚未导入：点「导入虚拟线规则」生成 %s。" % path)
    return rep


def audit_rules(cfg=None):
    """Black-box audit: only the learned rules + the target map's V0 lanes.

    No virtual=1 line is read here.  This is the audit that belongs on the
    replica/production map: the learning map is already gone; the rule file is
    the whole interface.
    """
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"%s：规则审计" % TITLE)
    path = rules_path(cfg)
    if not os.path.exists(path):
        rep.error(u"没有规则文件：%s；先在 learning map 上用「路口规则」导入。"
                  % path)
        return rep
    rules = RULEIO.load_rules(path)
    if not rules:
        rep.error(u"规则文件里没有有效规则：%s" % path)
        return rep
    groups, stats = current_groups(cfg)
    if groups is None:
        for level, message in stats.items:
            if level in (REPORT.ERROR, REPORT.WARN):
                rep.items.append((level, message))
        return rep

    rule_map = {}
    unsupported_scope = 0
    for rule in rules:
        if not rule.get(u"enabled"):
            continue
        if rule.get(u"action") not in (R.ACTION_ALLOW, R.ACTION_PREFER):
            continue
        if rule.get(u"scope") != R.SCOPE_PAIR:
            unsupported_scope += 1
            continue
        rule_map[rule.get(u"key")] = rule

    supported = []
    unsupported = []
    group_pairs = set()
    for group in groups:
        src = K.text(group.get(u"src"))
        dst = K.text(group.get(u"dst"))
        pair = u"%s>%s" % (src, dst)
        group_pairs.add(pair)
        if pair in rule_map:
            supported.append(group)
        else:
            unsupported.append(group)
    missing = [rule_map[key] for key in sorted(rule_map)
               if key not in group_pairs]
    summary = R.summarize(rules)
    # The same geometric pre-filter generation applies: a target shorter than
    # min_target_m is a stub, and a tight turn gets a goal lead.  Report it here
    # so the rule count and the eventual group count do not look contradictory.
    model, _model_report = MAWAN.analyze(cfg)
    lanes = {}
    if model is not None:
        lanes = dict((lane.get(u"laneID"), lane) for lane in model[u"lanes"])
    params = VEHICLE.get(cfg)
    radius = float(params.get(u"turn_radius") or 8.0)
    min_target = _number(cfg, u"mawan_rule_min_target_m", 5.0)
    tight_deg = _number(cfg, u"mawan_rule_tight_turn_deg", 60.0)
    geom_short = 0
    geom_tight = 0
    for rule in rule_map.values():
        try:
            src, dst = K.text(rule.get(u"key")).split(u">", 1)
        except ValueError:
            continue
        source = lanes.get(src)
        target = lanes.get(dst)
        if source is None or target is None:
            continue
        if float(target.get(u"len") or 0.0) < min_target:
            geom_short += 1
            continue
        turn = 0.0
        if source.get(u"h_end") is not None and target.get(u"h_start") is not None:
            turn = abs(math.degrees(
                (target[u"h_start"] - source[u"h_end"] + math.pi)
                % (2.0 * math.pi) - math.pi))
        distance = math.hypot(target[u"start"][0] - source[u"end"][0],
                              target[u"start"][1] - source[u"end"][1])
        if turn > tight_deg and distance < 2.0 * radius:
            geom_tight += 1
    supported_bay = sum(1 for group in supported
                        if group.get(u"target_has_bay"))
    unsupported_bay = sum(1 for group in unsupported
                          if group.get(u"target_has_bay"))
    rep.info(u"规则文件：%s；规则 %d 条，启用 %d / 禁用 %d。"
             % (path, summary[u"total"], summary[u"enabled"],
                summary[u"disabled"]))
    rep.info(u"当前 MW base：%d 组；可用 pair 规则 %d 条；非 pair scope %d；"
             u"规则覆盖 %d / 无规则 %d / 规则未生成 %d。"
             % (len(groups), len(rule_map), unsupported_scope,
                len(supported), len(unsupported), len(missing)))
    rep.info(u"start 类覆盖 %d；bay 类覆盖 %d / 无规则 %d。"
             % (len(supported) - supported_bay, supported_bay,
                unsupported_bay))
    rep.info(u"几何预筛：目标过短 %d（生成时跳过）；紧转角 %d（生成时加前导 %s m）。"
             % (geom_short, geom_tight, cfg.get(u"mawan_rule_goal_lead_m")))
    if unsupported:
        rep.warn(u"当前 MW 有 %d 组不在已启用规则里（可能是待复核的旧点，"
                 u"不自动删除）；前 10：%s"
                 % (len(unsupported), _samples(unsupported)))
    if missing:
        rep.info(u"规则有、当前 MW base 没生成：%d 对；前 10：%s"
                 % (len(missing), _samples([{
                     u"src": K.text(rule.get(u"key")).split(u">", 1)[0],
                     u"dst": K.text(rule.get(u"key")).split(u">", 1)[-1],
                     u"kind": u"rule"} for rule in missing])))
    rep.info(u"这是黑盒审计：只读规则文件和当前地图的 V0 车道，不读取 learning map 的 virtual=1。")
    return rep


def import_rules(cfg=None):
    cfg = cfg or STORE.config()
    rep = REPORT.Report(TITLE)
    virtual, problem = _virtual(cfg)
    if virtual is None:
        rep.error(problem)
        return rep
    path = rules_path(cfg)
    root = os.path.dirname(os.path.abspath(path))
    if root and not os.path.isdir(root):
        try:
            os.makedirs(root)
        except Exception as exc:                         # noqa: BLE001
            rep.error(u"建规则目录失败：%s" % (exc,))
            return rep

    routes, chain_stats = V.chain_routes(
        virtual[u"routes"],
        min_connector_m=_number(cfg, u"mawan_virtual_chain_m", 20.0))
    virtual[u"routes"] = routes
    virtual[u"stats"].update(chain_stats)
    existing = RULEIO.load_rules(path)
    incoming = R.rules_from_virtual(virtual[u"routes"])
    incoming_keys = set((rule.get(u"scope"), rule.get(u"key"))
                        for rule in incoming)
    # A V1 route that disappeared from the map must stop being an allow rule.
    # It is disabled, never deleted, so the evidence stays visible.
    stale = []
    for rule in existing:
        if rule.get(u"source") != R.SOURCE_MAP_VIRTUAL:
            continue
        if (rule.get(u"scope"), rule.get(u"key")) in incoming_keys:
            continue
        disabled = dict(rule)
        disabled[u"enabled"] = 0
        disabled[u"note"] = (rule.get(u"note") or u"") + u"；V1 中已消失，禁用"
        stale.append(disabled)
    merged, added, updated, skipped = R.merge_rules(
        existing, incoming + stale)

    try:
        r_add, r_upd = RULEIO.save_virtual_routes(
            path, virtual[u"routes"], make_backup=True)
        rule_add, rule_upd = RULEIO.save_rules(path, merged)
    except Exception as exc:                             # noqa: BLE001
        rep.error(u"写规则文件失败：%s" % (exc,))
        STORE.log_error(u"mawan_virtual.import_rules", u"%s" % (exc,))
        return rep

    summary = R.summarize(merged)
    rep.info(u"规则文件：%s" % path)
    rep.info(u"V1 路线：新增 %d / 更新 %d；规则：新增 %d / 更新 %d / 跳过 manual %d。"
             % (r_add, r_upd, rule_add, rule_upd, skipped))
    rep.info(u"规则总数 %d：启用 %d / 禁用 %d；来源 %s。"
             % (summary[u"total"], summary[u"enabled"],
                summary[u"disabled"], summary[u"by_source"]))
    rep.info(u"本次生成的 map_virtual 规则 %d 条；非 E→S/CLOSE/歧义/异常已禁用，等复核。"
             % (len(incoming),))
    rep.info(u"V1 链式组合：连接段 %d；组合 %d；禁用中间段 %d。"
             % (chain_stats.get(u"connectors", 0),
                chain_stats.get(u"chains", 0),
                chain_stats.get(u"disabled_connectors", 0)))
    if stale:
        rep.info(u"V1 中消失而禁用的旧规则：%d 条（保留，不删除）。" % len(stale))
    rep.info(u"下一步：先「推点审计」看差异；生成模式当前 %s，可在导入后的对话框切换 rules/hybrid。"
             % (cfg.get(u"mawan_rule_mode") or u"rules"))
    return rep
