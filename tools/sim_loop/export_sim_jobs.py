#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""export_sim_jobs -- baseline push points + action-grid candidates -> sim bundle.

STEP 1 OF THE SIMULATION LOOP (plugin side, runs under the QGIS Python):

    LC/BP/FE shapefiles
      -> baseline MW push points (flatbed profile by default, same generator as
         the "生成推点" button)
      -> action-grid candidates around each baseline point
         (services/push_candidates: base / start_back / goal_fwd / next_bay)
      -> plan every candidate with the plugin Forward Planner (plan_groups -- the
         same call the Run button makes, including the loop guard and the
         flatbed "goal behind" quick pass)
      -> one job per candidate with a path (CloudPathTask JSON built by
         services/push_sim) -> sim_bundle.json

There is NO LLM and NO QGIS project file needed.  The script builds a throwaway
in-memory QGIS project that holds LC/BP/FE as layers, points the plugin settings
at the chosen vehicle profile, and writes everything under --out.

Usage (from a cmd.exe shell):

    "C:\\Program Files\\QGIS 3.44.15\\bin\\python-qgis-ltr.bat" ^
        export_sim_jobs.py --map-dir d:\\地图插件开发\\mawan ^
        --sim-map d:\\地图插件开发\\mawan_out\\sim_map\\mawan ^
        --profile flatbed --limit 20 --out d:\\地图插件开发\\mawan_out\\sim_loop

Then copy sim_bundle.json + the prepared sim map to the simulation machine and
run tools/sim_loop/sim_run_bundle.py there (see docs/SIM_LOOP.md).
"""
from __future__ import print_function

import argparse
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(os.path.dirname(HERE))
PARENT = os.path.dirname(PLUGIN)
if PARENT not in sys.path:
    sys.path.insert(0, PARENT)


_APP = None


def _ensure_qgis():
    """Create the QGIS application and KEEP a reference (it is a singleton that
    dies with its Python wrapper -- a local-only reference segfaults)."""
    global _APP
    from qgis.core import QgsApplication
    if QgsApplication.instance() is not None:
        _APP = QgsApplication.instance()
        return _APP
    QgsApplication.setPrefixPath(os.environ.get("QGIS_PREFIX_PATH", ""), True)
    _APP = QgsApplication([], True)
    _APP.initQgis()
    return _APP


def _parse_actions(text):
    """'start_back:2,goal_fwd:10,next_bay' -> PC.DEFAULT_ACTIONS-shaped tuple."""
    out = []
    for chunk in (text or u"").split(u","):
        chunk = chunk.strip()
        if not chunk:
            continue
        kind, _sep, delta = chunk.partition(u":")
        kind = kind.strip()
        if kind == u"next_bay":
            out.append((u"next_bay", None))
        else:
            out.append((kind, float(delta)))
    return tuple(out)


def _load_project(map_dir, out_dir):
    """Throwaway QGIS project holding LC/BP/FE from map_dir."""
    from qgis.core import QgsProject, QgsVectorLayer
    from port_planner.qgisio import crs as CRS
    from port_planner.services import store as STORE

    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(out_dir, u"_scratch.qgz"))
    STORE.reset_settings()
    for name in (u"LC", u"BP", u"FE"):
        path = os.path.join(map_dir, name + u".shp")
        if not os.path.isfile(path):
            raise SystemExit(u"缺少图层：%s" % path)
        layer = QgsVectorLayer(path, name, u"ogr")
        if not layer.isValid():
            raise SystemExit(u"图层打不开：%s" % path)
        project.addMapLayer(layer)
    try:
        CRS.ensure_project_crs()
    except Exception:
        pass
    return STORE.config()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--qgz", default=u"",
                    help=u"直接打开 QGIS 工程（如 wanhai.qgz）：使用工程里的图层、"
                         u"插件设置（车型/FE/规则模式/引导等）—— 与在 QGIS 里点按钮一致")
    ap.add_argument("--map-dir", default=u"",
                    help=u"含 LC.shp / BP.shp / FE.shp 的目录（未给 --qgz 时使用）")
    ap.add_argument("--map-name", default=u"mawan")
    ap.add_argument("--sim-map", default=u"",
                    help=u"仿真机 map/<project>/ 的 JSON 目录（算地图指纹用；"
                         u"应与仿真实际加载的地图同一份）")
    ap.add_argument("--data-dir", default=u"",
                    help=u"QGIS 插件数据目录（含 ledgers/，默认 profile 的 "
                         u"port_planner）。--queue-only 时要指到 QGIS GUI 用的那个，"
                         u"例如 <AppData>/QGIS/QGIS3/profiles/default/port_planner")
    ap.add_argument("--queue-only", action="store_true",
                    help=u"只推点：把候选推点写入 Forward Planner 组队列（工程 ledger，"
                         u"原队列先备份），不规划不写 bundle；等人工看「位姿预检」确认")
    ap.add_argument("--planner", default=u"",
                    help=u"推点来源：mw（入栏规划器 MW 版，妈湾）/ bay（入栏规划器"
                         u"原版：LC+BP+连接表推导 enter_1/enter_2/exit_last，"
                         u"万海）。空=给了 --qgz 用 bay，否则 mw")
    ap.add_argument("--profile", default=u"flatbed",
                    help=u"vehicle_profile：flatbed / truck / truck_adani / "
                         u"reach_stacker（给了 --qgz 时用工程里的设置）")
    ap.add_argument("--limit", type=int, default=20,
                    help=u"基线推点取前 N 组（队列顺序；0=全部）")
    ap.add_argument("--indices", default=u"",
                    help=u"原版派生组的序号（逗号分隔，1 起，见派生顺序），只取这些组作基准；"
                         u"空=按顺序取 --limit 组")
    ap.add_argument("--kind", default=u"",
                    help=u"只取指定类型的目标：bay / start（逗号分隔；空=全部）。"
                         u"next_bay 动作只对有 bay 的组生效")
    ap.add_argument("--actions",
                    default=u"start_back:2,start_back:4,goal_fwd:10,next_bay",
                    help=u"动作网格；空串=只导出基线")
    ap.add_argument("--speed", type=float, default=1.0,
                    help=u"下发给仿真的 advised_speed (m/s)")
    ap.add_argument("--max-expanded", type=int, default=0,
                    help=u"可选：覆盖 Forward Planner 展开预算（0=默认）")
    ap.add_argument("--out", default=u"",
                    help=u"输出目录（默认 <workspace>/mawan_out/sim_loop）")
    ap.add_argument("--path-id0", type=int, default=1)
    args = ap.parse_args(argv)

    workspace = os.path.dirname(PARENT)
    out_dir = args.out or os.path.join(workspace, u"mawan_out", u"sim_loop")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    # keep the plugin's settings mirror out of the operator's profile -- unless
    # we are writing the project's Forward Planner queue (--queue-only), which
    # must land in the SAME ledger the QGIS plugin reads.
    if args.queue_only and args.data_dir:
        if not os.path.isdir(args.data_dir):
            raise SystemExit(u"--data-dir 不存在：%s" % args.data_dir)
        os.environ["PORT_PLANNER_DATA_DIR"] = args.data_dir
    elif not args.queue_only:
        os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(out_dir, u"_store")

    _ensure_qgis()
    from port_planner.core import mawan as C
    from port_planner.core import vehicle as VEHICLE
    from port_planner.planner import bridge as BRIDGE
    from port_planner.services import mawan as MAWAN
    from port_planner.services import plan as PLAN
    from port_planner.services import push_candidates as PC
    from port_planner.services import push_sim as PS

    if args.qgz:
        if not os.path.isfile(args.qgz):
            raise SystemExit(u"工程文件不存在：%s" % args.qgz)
        from qgis.core import QgsProject
        from port_planner.services import store as STORE
        project = QgsProject.instance()
        if not project.read(os.path.abspath(args.qgz)):
            raise SystemExit(u"打不开工程：%s" % args.qgz)
        cfg = STORE.config()
        print(u"工程：%s（图层 %d 个；车型 %s）"
              % (os.path.abspath(args.qgz), len(project.mapLayers()),
                 cfg.get(u"vehicle_profile")))
    else:
        if not args.map_dir:
            raise SystemExit(u"需要 --qgz 或 --map-dir 之一")
        cfg = _load_project(args.map_dir, out_dir)
        cfg.set(u"vehicle_profile", args.profile)
    if args.max_expanded and args.max_expanded > 0:
        cfg.set(u"max_expanded", int(args.max_expanded))

    model, report = MAWAN.analyze(cfg)
    if model is None:
        for level, message in report.items:
            print(u"[%s] %s" % (level, message))
        return 2
    params = VEHICLE.get(cfg)
    rings = model.get(u"rings") or []
    lanes = dict((lane[u"laneID"], lane) for lane in model.get(u"lanes") or ())
    print(u"profile=%s (%s)" % (VEHICLE.profile_of(cfg), params.get(u"label", u"")))

    planner = (args.planner or (u"bay" if args.qgz else u"mw")).strip().lower()
    if planner not in (u"bay", u"mw"):
        raise SystemExit(u"未知 --planner：%s" % planner)
    print(u"推点来源：%s" % (u"入栏规划器原版 (bay)" if planner == u"bay"
                          else u"入栏规划器 MW 版 (mw)"))

    if planner == u"bay":
        from port_planner.services import bay as BAY
        from port_planner.services import bay_candidates as BC
        from port_planner.services import bay_manoeuvres as MANOEUVRES
        lanes_layer, bays_layer = BAY.find_lane_id_layers()
        if lanes_layer is None or bays_layer is None:
            raise SystemExit(u"工程里找不到万海 schema 的 LC（laneID/laneNo/dierect）"
                             u"与 BP（laneID/heading/length）图层")
        bay_lanes = []
        lane_widths = {}
        idx_lid = lanes_layer.fields().lookupField(u"laneID")
        idx_name = lanes_layer.fields().lookupField(u"name")
        idx_w = lanes_layer.fields().lookupField(u"width")
        for feature in lanes_layer.getFeatures():
            points = BAY._geometry_points(feature.geometry())
            if len(points) < 2:
                continue
            lane_id = u"%s" % (feature[idx_lid] if idx_lid >= 0 else u"",)
            # NOTE: the original planner's lane rows are {laneID, name, points}
            # only -- derive_with_links then reads width=None and does NOT
            # filter by lane width.  Keeping the row identical is what makes
            # this export the same derivation the 原版 button runs.
            bay_lanes.append({
                "laneID": lane_id,
                "name": u"%s" % (feature[idx_name] if idx_name >= 0 else u"",),
                "points": points})
            if idx_w >= 0:
                try:
                    lane_widths[lane_id] = float(feature[idx_w])
                except (TypeError, ValueError):
                    pass
        bay_bays = []
        idx_lane = bays_layer.fields().lookupField(u"laneID")
        idx_bname = bays_layer.fields().lookupField(u"name")
        idx_head = bays_layer.fields().lookupField(u"heading")
        for feature in bays_layer.getFeatures():
            point = BAY._geometry_point(feature.geometry())
            if point is None:
                continue
            bay_bays.append({
                "name": u"%s" % (feature[idx_bname] if idx_bname >= 0 else u"",),
                "laneID": u"%s" % (feature[idx_lane] if idx_lane >= 0 else u"",),
                "heading": float(feature[idx_head] or 0.0) if idx_head >= 0 else 0.0,
                "x": point[0], "y": point[1]})
        link_src, link_why = BAY._link_source(cfg)
        links = MANOEUVRES.read_links(link_src)
        if not links:
            links = MANOEUVRES.geometric_links(bay_lanes)
            print(u"连接表：%s；按车道几何自动补全 %d 条" % (link_why, len(links)))
        else:
            print(u"连接表：%s（%d 条车道）" % (link_why, len(links)))
        rings_plan, _fe_layer, _problem = PLAN.obstacles(cfg)
        if _problem:
            raise SystemExit(u"FE 不可用：%s" % _problem)
        derived = MANOEUVRES.derive_with_links(
            bay_lanes, bay_bays, links, lead_m=None, vehicle=params,
            rings=rings_plan)
        skipped_derived = getattr(MANOEUVRES.derive_with_links, u"skipped", None) or []
        print(u"LC %d 条、BP %d 个：派生 %d 组（几何上跳过 %d 组）"
              % (len(bay_lanes), len(bay_bays), len(derived),
                 len(skipped_derived)))
        groups = derived
        if args.kind:
            kinds = set(k.strip() for k in args.kind.split(u",") if k.strip())
            groups = [g for g in groups if g.get(u"kind") in kinds]
            print(u"按类型过滤 %s：剩 %d 组"
                  % (u",".join(sorted(kinds)), len(groups)))
        if args.indices:
            picked = []
            for token in args.indices.split(u","):
                token = token.strip()
                if not token:
                    continue
                try:
                    idx = int(token)
                except ValueError:
                    continue
                if 1 <= idx <= len(derived):
                    picked.append(derived[idx - 1])
            groups = picked
            print(u"按序号取基准组 %s：%d 组" % (args.indices, len(groups)))
            queued = list(groups)
        else:
            queued = (groups[:args.limit] if args.limit > 0 else list(groups))
        print(u"本批 %d 组" % len(queued))
        actions = _parse_actions(args.actions)
        candidates, skipped_actions = BC.variants_for(
            queued, bay_lanes, bay_bays, actions,
            lead_m=MANOEUVRES.lead_for(params))
        # 位姿预检口径：起点/终点整车（含 0.20 m 余量）碰到约束层的候选不进队列
        kept = []
        for cand in candidates:
            hit = []
            if not C._pose_clear(cand["start"], params, rings_plan):
                hit.append(u"起点")
            if not C._pose_clear(cand["end"], params, rings_plan):
                hit.append(u"终点")
            if hit:
                skipped_actions.append(
                    (cand.get(u"group_key"), cand.get(u"action"),
                     u"位姿撞障碍(%s)" % u"/".join(hit)))
            else:
                kept.append(cand)
        candidates = kept
        print(u"候选动作：%d 个（动作网格 %s；未能生成/被过滤的动作 %d 个）"
              % (len(candidates), actions or u"无", len(skipped_actions)))
        for key, action, why in skipped_actions[:12]:
            print(u"  跳过 %s %s：%s" % (key, action, why))
        lanes = dict((lane[u"laneID"], {
            u"laneID": lane[u"laneID"], u"pts": lane[u"points"],
            u"width": lane_widths.get(lane[u"laneID"])}) for lane in bay_lanes)

    # -- baseline push points: the same decision the 生成推点 button makes ----
    if planner == u"mw":
        from port_planner.services import mawan_virtual as MV
        group_args = dict(
            limit=args.limit,
            goal_bay_retry=C.GOAL_BAY_RETRY, retract_step=C.RETRACT_STEP_M,
            predecessor_max=C.PREDECESSOR_MAX,
            goal_shift_max=C.GOAL_SHIFT_MAX_M, goal_lead_m=C.GOAL_LEAD_M,
            queue_band_m=C.QUEUE_BAND_M)
        rule_mode = (u"%s" % (cfg.get(u"mawan_rule_mode") or u"rules",)).strip().lower()
        rules = MV.load_rules(cfg) if rule_mode != u"legacy" else []
        items = []
        if rule_mode != u"legacy" and rules:
            items, rule_stats = MAWAN._rule_items(
                model, rules, params,
                min_target_m=float(cfg.get(u"mawan_rule_min_target_m") or 5.0),
                tight_turn_deg=float(cfg.get(u"mawan_rule_tight_turn_deg") or 60.0),
                goal_lead_m=float(cfg.get(u"mawan_rule_goal_lead_m") or 25.0),
                min_move_m=float(cfg.get(u"mawan_rule_min_move_m") or 25.0))
            print(u"规则模式 %s：规则 %d 条，命中 %d 对（缺失车道 %s）"
                  % (rule_mode, len(rules), rule_stats.get(u"items", 0),
                     rule_stats.get(u"missing_lanes", 0)))
        if rule_mode == u"rules" and items:
            groups, queued, stats = C.groups_from_items(
                model, items, params, rings, **group_args)
            MAWAN._tag_groups(groups, items)
            print(u"基线推点（rules）：生成 %d 组，本批 %d 组"
                  % (len(groups), len(queued)))
        else:
            groups, queued, stats = C.generate_groups(
                model, params, rings, **group_args)
            print(u"基线推点（legacy%s）：生成 %d 组，本批 %d 组"
                  % (u"，rules 无可用规则回退" if rule_mode != u"legacy" else u"",
                     stats[u"derived"], len(queued)))
        if args.kind:
            kinds = set(k.strip() for k in args.kind.split(u",") if k.strip())
            groups = [g for g in groups if g.get(u"kind") in kinds]
            queued = (groups[:args.limit] if args.limit > 0 else list(groups))
            print(u"按类型过滤 %s：剩 %d 组，本批 %d 组"
                  % (u",".join(sorted(kinds)), len(groups), len(queued)))

        # -- action grid --------------------------------------------------------
        actions = _parse_actions(args.actions)
        candidates, skipped_actions = PC.variants_for(queued, model, params,
                                                      rings, actions)
        print(u"候选动作：%d 个（动作网格 %s；未能生成的动作 %d 个）"
              % (len(candidates), actions or u"无", len(skipped_actions)))
        for key, action, why in skipped_actions[:10]:
            print(u"  跳过 %s %s：%s" % (key, action, why))

    if args.queue_only:
        # Push the candidates into the project's Forward Planner group queue so
        # the operator can look at 「位姿预检」 first; planning/sim only runs
        # after a human confirms the poses are feasible.
        import shutil
        from port_planner.services import pose_preview as PREVIEW
        from port_planner.services import store as STORE
        project_path = STORE.project_path()
        ledger = STORE.ledger(cfg)
        print(u"工程路径：%s；组队列：%s" % (project_path, ledger.path))
        if os.path.isfile(ledger.path):
            backup = ledger.path + u".bak_" + time.strftime(u"%Y%m%d_%H%M%S")
            shutil.copy2(ledger.path, backup)
            print(u"已备份原组队列：%s" % backup)
        rows = []
        mapping = []
        for index, cand in enumerate(candidates):
            action = cand.get(u"action") or {}
            label = action.get(u"kind") or u"base"
            if u"delta_m" in action:
                label = u"%s%+g" % (label, float(action[u"delta_m"]))
            row = {
                u"group_no": index + 1,
                u"start": [float(v) for v in cand[u"start"]],
                u"end": [float(v) for v in cand[u"end"]],
                u"trailer_phi": None,
                u"written": False,
                u"ever_written": False,
                u"bay": u"%s" % (cand.get(u"candidate_id")
                                 or cand.get(u"group_key") or u""),
                u"kind": u"%s" % (cand.get(u"kind") or u""),
                u"action": label,
            }
            if planner == u"bay":
                row[u"src"] = cand.get(u"turn_from") or cand.get(u"laneID")
                row[u"dst"] = cand.get(u"turn_to") or cand.get(u"laneID")
                row[u"bay_name"] = cand.get(u"bay") or u""
            else:
                row[u"src"] = cand.get(u"src")
                row[u"dst"] = cand.get(u"dst")
            rows.append(row)
            mapping.append({
                u"group_no": index + 1,
                u"job_id": cand.get(u"candidate_id"),
                u"group_key": cand.get(u"group_key"),
                u"kind": cand.get(u"kind"),
                u"action": label,
                u"start_pose": row[u"start"],
                u"goal_pose": row[u"end"],
                u"snap": cand.get(u"snap"),
            })
        ledger.save(rows)
        print(u"已写入 Forward Planner 组队列：%d 组" % len(rows))
        for item in mapping:
            print(u"  组 %-2d  %s" % (item[u"group_no"], item[u"job_id"]))
        PS.write_json(os.path.join(out_dir, u"queued_candidates.json"), {
            u"created_at": time.strftime(u"%Y-%m-%d %H:%M:%S"),
            u"ledger": ledger.path,
            u"project": project_path,
            u"candidates": mapping,
        })
        # same pose-preview functions the QGIS button uses (headless pre-run)
        try:
            rep, layer = PREVIEW.check(cfg)
            boxes = collides = 0
            if layer is not None:
                for feature in layer.getFeatures():
                    boxes += 1
                    if int(feature[u"COLLIDES"]) == 1:
                        collides += 1
            print(u"位姿预检（预跑）：%d 个车体框，%d 个撞障碍%s"
                  % (boxes, collides,
                     u"（全部放得下）" if collides == 0 else u"——见红框"))
            for level, message in rep.items:
                if u"%s" % level in (u"warn", u"error", u"WARN", u"ERROR"):
                    print(u"  [%s] %s" % (level, message))
        except Exception as exc:                     # noqa: BLE001
            print(u"位姿预检预跑失败：%s" % (exc,))
        print(u"下一步：在 QGIS 打开 %s →「Forward Planner → 位姿预检」确认；"
              u"可行后再跑规划/仿真。" % (os.path.basename(args.qgz) or u"工程"))
        return 0

    # -- plan every candidate with the production planning path -------------
    core = BRIDGE.Core()
    started = time.time()
    results, plan_report = PLAN.plan_groups(cfg, candidates, core=core)
    elapsed = time.time() - started
    planned = sum(1 for r in results.values()
                  if int(r.get(u"code") or 0) == 0 and r.get(u"path"))
    print(u"规划：%d/%d 成功，用时 %.1f s" % (planned, len(candidates), elapsed))

    # -- bundle -------------------------------------------------------------
    sim_map_dir = args.sim_map or u""
    fingerprint = (PS.map_fingerprint(sim_map_dir) if sim_map_dir and
                   os.path.isdir(sim_map_dir) else None)
    jobs = []
    path_id = int(args.path_id0)
    for qid, candidate in enumerate(candidates):
        record = results.get(qid) or {}
        code = int(record.get(u"code") if record.get(u"code") is not None
                   else 99)
        path = record.get(u"path") or []
        action = candidate.get(u"action") or {}
        if planner == u"bay":
            bkind = candidate.get(u"kind")
            blane = candidate.get(u"laneID") or u""
            if bkind == u"exit_last":
                jsrc, jdst = blane, (candidate.get(u"turn_to") or blane)
            else:
                jsrc = candidate.get(u"turn_from") or blane
                jdst = blane
            jkind = bkind
            jbay = candidate.get(u"bay") or u""
        else:
            jsrc = candidate.get(u"src")
            jdst = candidate.get(u"dst")
            jkind = candidate.get(u"kind")
            jbay = candidate.get(u"first_bay") or u""
        job = {
            u"job_id": candidate[u"candidate_id"],
            u"group_key": candidate[u"group_key"],
            u"src": jsrc,
            u"dst": jdst,
            u"kind": jkind,
            u"first_bay": jbay,
            u"action": action,
            u"start_pose": [float(v) for v in candidate[u"start"]],
            u"goal_pose": [float(v) for v in candidate[u"end"]],
            u"plugin": {
                u"code": code,
                u"expanded": int(record.get(u"expanded") or 0),
                u"anytime_stop": int(record.get(u"anytime_stop") or 0),
                u"best_dist": float(record.get(u"best_dist") or 0.0),
                u"length_m": float(record.get(u"length") or 0.0),
                u"loop_ratio": record.get(u"loop_ratio"),
                u"drive_mode": (
                    (u"full8" if cfg.flag(u"flatbed_full8") else u"hybrid")
                    if VEHICLE.is_flatbed(cfg) else u""),
                u"crab_m": float(record.get(u"crab_m") or 0.0),
                u"crab_n": int(record.get(u"crab_n") or 0),
                u"stops_n": int(record.get(u"stops") or 0),
                u"metrics": PS.path_metrics(path) if path else {},
            },
            u"cloud_task": None,
        }
        if code == 0 and len(path) >= 2:
            if planner == u"bay":
                src_lane = lanes.get(jsrc)
                dst_lane = lanes.get(jdst)
            else:
                src_lane = lanes.get(candidate.get(u"src"))
                dst_lane = lanes.get(candidate.get(u"dst"))
            width = PS.DEFAULT_LANE_WIDTH
            try:
                width = float((src_lane or {}).get(u"width") or width)
            except (TypeError, ValueError):
                pass
            job[u"cloud_task"] = PS.build_cloud_task(
                job, path, path_id, speed=args.speed, width=width,
                src_lane=src_lane, dst_lane=dst_lane)
            job[u"path"] = [[round(float(p[0]), 4), round(float(p[1]), 4),
                             round(float(p[2]), 5)] for p in path]
            path_id += 1
        jobs.append(job)

    bundle = {
        u"schema": PS.SIM_BUNDLE_SCHEMA,
        u"created_at": time.strftime(u"%Y-%m-%d %H:%M:%S"),
        u"map": {
            u"name": args.map_name,
            u"source_dir": os.path.abspath(args.map_dir or
                                           os.path.dirname(os.path.abspath(args.qgz))
                                           if args.qgz else u""),
            u"fe": u"%s" % (cfg.get(u"fe") or u""),
            u"sim_map_dir": os.path.abspath(sim_map_dir) if sim_map_dir else u"",
            u"fingerprint": fingerprint,
        },
        u"vehicle": {
            u"profile": VEHICLE.profile_of(cfg),
            u"label": params.get(u"label", u""),
            u"model": params.get(u"model", u""),
            u"length": params.get(u"length"),
            u"width": params.get(u"width"),
            u"wheelbase": params.get(u"wheelbase"),
            u"turn_radius": params.get(u"turn_radius"),
            u"safety": params.get(u"safety"),
        },
        u"options": {
            u"planner": planner,
            u"qgz": os.path.abspath(args.qgz) if args.qgz else u"",
            u"limit": args.limit,
            u"actions": [list(a) for a in actions],
            u"advised_speed": args.speed,
        },
        u"jobs": jobs,
    }
    bundle_path = os.path.join(out_dir, u"sim_bundle.json")
    PS.write_json(bundle_path, bundle)

    runnable = sum(1 for j in jobs if j[u"cloud_task"])
    print(u"已写 %s：%d 个任务（可下发仿真 %d 个）"
          % (bundle_path, len(jobs), runnable))
    if fingerprint is None:
        print(u"提示：没有给 --sim-map，bundle 里没有地图指纹；"
              u"仿真结果将无法核对地图版本。")
    elif fingerprint.get(u"missing"):
        print(u"提示：--sim-map 缺少 %s" % u"、".join(fingerprint[u"missing"]))
    try:
        for level, message in plan_report.items:
            if level in (u"ERROR", u"WARN"):
                print(u"[%s] %s" % (level, message))
    except Exception:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
