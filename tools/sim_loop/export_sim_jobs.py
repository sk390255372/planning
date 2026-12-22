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
    ap.add_argument("--map-dir", required=True,
                    help=u"含 LC.shp / BP.shp / FE.shp 的目录（插件当前地图）")
    ap.add_argument("--map-name", default=u"mawan")
    ap.add_argument("--sim-map", default=u"",
                    help=u"仿真机 map/<project>/ 的 JSON 目录（算地图指纹用；"
                         u"应与仿真实际加载的地图同一份）")
    ap.add_argument("--profile", default=u"flatbed",
                    help=u"vehicle_profile：flatbed / truck / truck_adani / "
                         u"reach_stacker")
    ap.add_argument("--limit", type=int, default=20,
                    help=u"基线推点取前 N 组（队列顺序；0=全部）")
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
    # keep the plugin's settings mirror out of the operator's profile
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(out_dir, u"_store")

    _ensure_qgis()
    from port_planner.core import mawan as C
    from port_planner.core import vehicle as VEHICLE
    from port_planner.planner import bridge as BRIDGE
    from port_planner.services import mawan as MAWAN
    from port_planner.services import plan as PLAN
    from port_planner.services import push_candidates as PC
    from port_planner.services import push_sim as PS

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

    # -- baseline push points: the same call the 生成推点 button makes --------
    groups, queued, stats = C.generate_groups(
        model, params, rings, limit=args.limit,
        goal_bay_retry=C.GOAL_BAY_RETRY, retract_step=C.RETRACT_STEP_M,
        predecessor_max=C.PREDECESSOR_MAX, goal_shift_max=C.GOAL_SHIFT_MAX_M,
        goal_lead_m=C.GOAL_LEAD_M, queue_band_m=C.QUEUE_BAND_M)
    print(u"基线推点：生成 %d 组，本批 %d 组" % (stats[u"derived"],
                                            len(queued)))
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
        job = {
            u"job_id": candidate[u"candidate_id"],
            u"group_key": candidate[u"group_key"],
            u"src": candidate.get(u"src"),
            u"dst": candidate.get(u"dst"),
            u"kind": candidate.get(u"kind"),
            u"first_bay": candidate.get(u"first_bay") or u"",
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
            u"source_dir": os.path.abspath(args.map_dir),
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
