#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""import_sim_results -- simulation results -> QGIS layers + comparison table.

LAST STEP OF THE SIMULATION LOOP (plugin side, runs under the QGIS Python):

    <out>/sim_results.json + traj_*.csv (from sim_run_bundle.py, copied back)
      + sim_bundle.json (the job list the simulation ran)
      -> sim_push_review.gpkg with three layers:
           sim_path    the trajectory the simulated vehicle actually drove
           sim_sweep   the vehicle envelope swept along that trajectory
                       (same profile / safety margin as the plugin's sweep)
           plan_path   the plugin Forward Planner path that was sent
      -> compare.csv: one row per candidate (plugin code, path shape, sim
         result, tracking error, minimum clearance to FE, blank human_verdict)

Open the gpkg in QGIS and overlay it on the project (LC/FE).  The sweep is the
envelope the generator and the planner check (services/push_sim.sweep_frames ->
core.mawan._vehicle_boxes), so "sweep vs FE" in QGIS is the same clearance the
plugin enforces; min_clearance_m in the table is that distance numbers, so a
thin margin does not have to be judged by eye.

Usage (cmd.exe):

    "C:\\Program Files\\QGIS 3.44.15\\bin\\python-qgis-ltr.bat" ^
        import_sim_results.py --bundle d:\\地图插件开发\\mawan_out\\sim_loop\\sim_bundle.json ^
        --sim-results d:\\地图插件开发\\mawan_out\\sim_loop\\run1 ^
        --out d:\\地图插件开发\\mawan_out\\sim_loop\\run1
"""
from __future__ import print_function

import argparse
import csv
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(os.path.dirname(HERE))
PARENT = os.path.dirname(PLUGIN)
if PARENT not in sys.path:
    sys.path.insert(0, PARENT)

_APP = None


def _ensure_qgis():
    global _APP
    from qgis.core import QgsApplication
    if QgsApplication.instance() is not None:
        _APP = QgsApplication.instance()
        return _APP
    QgsApplication.setPrefixPath(os.environ.get("QGIS_PREFIX_PATH", ""), True)
    _APP = QgsApplication([], True)
    _APP.initQgis()
    return _APP


def _candidate_label(action):
    action = action or {}
    kind = action.get("kind") or u"base"
    if kind in (u"base", u"next_bay"):
        return kind
    return u"%s%+g" % (kind, float(action.get("delta_m") or 0.0))


def _fe_geometries(fe_path):
    """[(bbox, QgsGeometry)] of the FE polygons, or [] when unavailable."""
    from qgis.core import QgsVectorLayer
    # the configured FE is a QGIS layer source: "file.gpkg|layername=xxx" or
    # "file.shx|layername=xxx" -- the |suffix is not part of the file path
    if not fe_path or not os.path.isfile(fe_path.split(u"|")[0]):
        return []
    layer = QgsVectorLayer(fe_path, u"FE", u"ogr")
    if not layer.isValid():
        return []
    out = []
    for feature in layer.getFeatures():
        geom = feature.geometry()
        if geom is None or geom.isNull() or geom.isEmpty():
            continue
        out.append((geom.boundingBox(), geom))
    return out


class _GridIndex(object):
    """Tiny bbox index over FE polygons (cell size 100 m)."""

    def __init__(self, geoms, cell=100.0):
        self.cell = float(cell)
        self.cells = {}
        for gi, (bbox, _geom) in enumerate(geoms):
            x0 = int(math.floor(bbox.xMinimum() / cell))
            x1 = int(math.floor(bbox.xMaximum() / cell))
            y0 = int(math.floor(bbox.yMinimum() / cell))
            y1 = int(math.floor(bbox.yMaximum() / cell))
            for ix in range(x0, x1 + 1):
                for iy in range(y0, y1 + 1):
                    self.cells.setdefault((ix, iy), set()).add(gi)

    def query_near(self, bbox, margin=30.0):
        c = self.cell
        x0 = int(math.floor((bbox.xMinimum() - margin) / c))
        x1 = int(math.floor((bbox.xMaximum() + margin) / c))
        y0 = int(math.floor((bbox.yMinimum() - margin) / c))
        y1 = int(math.floor((bbox.yMaximum() + margin) / c))
        found = set()
        for ix in range(x0, x1 + 1):
            for iy in range(y0, y1 + 1):
                found.update(self.cells.get((ix, iy), ()))
        return sorted(found)


def _write_layer(gpkg, name, kind, fields, rows, crs=None):
    """Create one GPKG layer through the plugin's own layer helper.

    fields: [(name, "INT" | "DOUBLE" | "TEXT")]; rows: [(QgsGeometry|None, values)].
    """
    from port_planner.qgisio import crs as CRS
    from port_planner.qgisio import write as WRITE
    spec = [(fname, fkind, 0) for fname, fkind in fields]
    features = [(geom.asWkt() if geom is not None else None, values)
                for geom, values in rows]
    return WRITE.create_feature_layer(gpkg, name, kind, spec,
                                      crs or CRS.local_metric_crs(), features)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bundle", required=True)
    ap.add_argument("--sim-results", required=True,
                    help=u"含 sim_results.json 与 traj_*.csv 的目录")
    ap.add_argument("--fe", default=u"",
                    help=u"FE shapefile（默认取 bundle map.source_dir/FE.shp）")
    ap.add_argument("--out", default=u"",
                    help=u"输出目录（默认 = --sim-results）")
    ap.add_argument("--name", default=u"sim_push_review.gpkg")
    args = ap.parse_args(argv)

    out_dir = args.out or args.sim_results
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    _ensure_qgis()
    from qgis.core import QgsGeometry, QgsPointXY
    from port_planner.core import vehicle as VEHICLE
    from port_planner.services import push_sim as PS

    bundle = PS.read_json(args.bundle)
    sim_path = os.path.join(args.sim_results, u"sim_results.json")
    sim_results = PS.read_json(sim_path) if os.path.isfile(sim_path) else {}
    sim_by_id = dict((e.get(u"job_id"), e)
                     for e in sim_results.get(u"jobs") or ())

    fe_path = (args.fe or (bundle.get(u"map") or {}).get(u"fe")
               or os.path.join((bundle.get(u"map") or {}).get(u"source_dir") or u"",
                               u"FE.shp"))
    fe_geoms = _fe_geometries(fe_path)
    fe_index = _GridIndex(fe_geoms) if fe_geoms else None
    print(u"FE：%d 个多边形（%s）" % (len(fe_geoms), fe_path))
    bundle_fp = ((bundle.get(u"map") or {}).get(u"fingerprint") or {}).get(u"digest")
    sim_fp = sim_results.get(u"sim_map_fingerprint")
    if bundle_fp and sim_fp and bundle_fp != sim_fp:
        print(u"警告：仿真实际地图指纹 %s 与 bundle %s 不一致——结果对应的是"
              u"另一版仿真地图。" % (sim_fp[:12], bundle_fp[:12]))
    elif bundle_fp and not sim_fp:
        print(u"提示：sim_results.json 未记录仿真地图指纹，无法核对地图版本。")

    params = dict(VEHICLE.get(bundle.get(u"vehicle", {}).get(u"profile")
                              or VEHICLE.TRUCK))
    jobs = bundle.get(u"jobs") or []
    sim_rows, sweep_rows, plan_rows, table = [], [], [], []
    for job in jobs:
        job_id = job.get(u"job_id") or u""
        group_key = job.get(u"group_key") or u""
        label = _candidate_label(job.get(u"action"))
        plugin = job.get(u"plugin") or {}
        metrics = plugin.get(u"metrics") or {}
        entry = sim_by_id.get(job_id)
        status = u"not_planned"
        if job.get(u"cloud_task"):
            status = u"not_run"
        if entry is not None:
            if entry.get(u"reset_ok") is False:
                status = u"reset_failed"
            elif entry.get(u"completed"):
                status = u"done"
            elif entry.get(u"timeout"):
                status = u"timeout"
            else:
                status = u"error"
        row = {
            u"job_id": job_id, u"group_key": group_key, u"candidate": label,
            u"src": job.get(u"src") or u"", u"dst": job.get(u"dst") or u"",
            u"plugin_code": plugin.get(u"code"),
            u"plugin_len_m": round(float(plugin.get(u"length_m") or 0.0), 2),
            u"plugin_straight_m": round(float(metrics.get(u"straight_m") or 0.0), 2),
            u"plugin_ratio": round(float(metrics.get(u"ratio") or 0.0), 3),
            u"plugin_crab_m": round(float(plugin.get(u"crab_m") or 0.0), 2),
            u"plugin_stops": plugin.get(u"stops_n"),
            u"sim_status": status,
            u"sim_elapsed_s": u"", u"sim_traveled_m": u"",
            u"sim_final_d2t": u"",
            u"sim_lat_max_m": u"", u"sim_lat_mean_m": u"",
            u"sim_head_max_deg": u"", u"sim_head_mean_deg": u"",
            u"min_clearance_m": u"",
            u"human_verdict": u"", u"note": (entry or {}).get(u"error") or u"",
        }
        if entry is not None:
            row[u"sim_elapsed_s"] = entry.get(u"elapsed_s")
            row[u"sim_traveled_m"] = entry.get(u"traveled_m")
            row[u"sim_final_d2t"] = entry.get(u"final_d2t")
            row[u"sim_lat_max_m"] = entry.get(u"lat_max")
            row[u"sim_lat_mean_m"] = entry.get(u"lat_mean")
            row[u"sim_head_max_deg"] = entry.get(u"head_max")
            row[u"sim_head_mean_deg"] = entry.get(u"head_mean")
        table.append(row)

        # plugin path as sent to the simulation
        if len(job.get(u"path") or ()) >= 2:
            geom = QgsGeometry.fromPolylineXY(
                [QgsPointXY(float(p[0]), float(p[1])) for p in job[u"path"]])
            plan_rows.append((geom, [job_id, group_key, label,
                                     int(plugin.get(u"code") or 0),
                                     float(plugin.get(u"length_m") or 0.0)]))

        # the simulation's own trajectory + sweep + clearance
        csv_name = (entry or {}).get(u"csv")
        if not csv_name:
            continue
        csv_path = os.path.join(args.sim_results, csv_name)
        if not os.path.isfile(csv_path):
            continue
        data = PS.parse_loop_csv(csv_path)
        traj = PS.trajectory_from_loc(data.get(u"loc") or ())
        if len(traj) < 2:
            continue
        geom = QgsGeometry.fromPolylineXY(
            [QgsPointXY(float(x), float(y)) for x, y, _yaw in traj])
        frames = PS.sweep_frames(traj, params)
        sweep_geom = None
        if frames:
            rings = [[QgsPointXY(float(x), float(y)) for x, y in box]
                     for box in frames if len(box) >= 4]
            if len(rings) == 1:
                sweep_geom = QgsGeometry.fromPolygonXY([rings[0]])
            elif rings:
                sweep_geom = QgsGeometry.fromMultiPolygonXY(
                    [[ring] for ring in rings])
        clearance = None
        if fe_index is not None and sweep_geom is not None:
            # clearance box-by-box against nearby FE polygons only
            best = None
            for box in frames:
                box_geom = QgsGeometry.fromPolygonXY(
                    [[QgsPointXY(float(x), float(y)) for x, y in box]])
                for gi in fe_index.query_near(box_geom.boundingBox(), 30.0):
                    dist = box_geom.distance(fe_geoms[gi][1])
                    if best is None or dist < best:
                        best = dist
                    if best <= 1e-9:
                        break
                if best is not None and best <= 1e-9:
                    break
            clearance = best
        row[u"min_clearance_m"] = (round(clearance, 3)
                                   if clearance is not None else u"")
        sim_rows.append((geom, [
            job_id, group_key, label, job.get(u"src") or u"",
            job.get(u"dst") or u"", int(plugin.get(u"code") or 0),
            float(plugin.get(u"length_m") or 0.0),
            float(metrics.get(u"ratio") or 0.0),
            status, entry.get(u"elapsed_s") or 0.0,
            entry.get(u"traveled_m") or 0.0,
            entry.get(u"lat_max") if entry.get(u"lat_max") is not None else -1.0,
            entry.get(u"head_max") if entry.get(u"head_max") is not None else -1.0,
            round(clearance, 3) if clearance is not None else -1.0,
            u"",
        ]))
        if sweep_geom is not None:
            sweep_rows.append((sweep_geom, [job_id, group_key, label]))

    gpkg = os.path.join(out_dir, args.name)
    if os.path.exists(gpkg):
        os.remove(gpkg)
    n_plan = _write_layer(gpkg, u"plan_path", u"line",
                          [(u"job_id", u"TEXT"), (u"group_key", u"TEXT"),
                           (u"candidate", u"TEXT"), (u"plugin_code", u"INT"),
                           (u"plugin_len_m", u"DOUBLE")], plan_rows)
    n_sim = _write_layer(gpkg, u"sim_path", u"line", [
        (u"job_id", u"TEXT"), (u"group_key", u"TEXT"), (u"candidate", u"TEXT"),
        (u"src", u"TEXT"), (u"dst", u"TEXT"), (u"plugin_code", u"INT"),
        (u"plugin_len_m", u"DOUBLE"), (u"plugin_ratio", u"DOUBLE"),
        (u"sim_status", u"TEXT"), (u"sim_elapsed_s", u"DOUBLE"),
        (u"sim_traveled_m", u"DOUBLE"), (u"sim_lat_max", u"DOUBLE"),
        (u"sim_head_max", u"DOUBLE"), (u"min_clear_m", u"DOUBLE"),
        (u"human_verdict", u"TEXT")], sim_rows)
    n_sweep = _write_layer(gpkg, u"sim_sweep", u"multipolygon",
                           [(u"job_id", u"TEXT"), (u"group_key", u"TEXT"),
                            (u"candidate", u"TEXT")], sweep_rows)

    csv_path = os.path.join(out_dir, u"compare.csv")
    columns = [u"job_id", u"group_key", u"candidate", u"src", u"dst",
               u"plugin_code", u"plugin_len_m", u"plugin_straight_m",
               u"plugin_ratio", u"plugin_crab_m", u"plugin_stops",
               u"sim_status", u"sim_elapsed_s", u"sim_traveled_m",
               u"sim_final_d2t", u"sim_lat_max_m", u"sim_lat_mean_m",
               u"sim_head_max_deg", u"sim_head_mean_deg",
               u"min_clearance_m", u"human_verdict", u"note"]
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        for row in table:
            writer.writerow(row)

    counts = {}
    for row in table:
        counts[row[u"sim_status"]] = counts.get(row[u"sim_status"], 0) + 1
    print(u"已写 %s：plan_path %d / sim_path %d / sim_sweep %d"
          % (gpkg, n_plan, n_sim, n_sweep))
    print(u"已写 %s：%d 行；仿真状态 %s" % (csv_path, len(table), counts))
    for row in table:
        print(u"%-52s %-10s code=%-3s len=%6.1f ratio=%5.2f sim=%-9s "
              u"t=%6s lat=%5s clr=%5s"
              % (row[u"job_id"][:52], row[u"candidate"],
                 row[u"plugin_code"], row[u"plugin_len_m"],
                 row[u"plugin_ratio"], row[u"sim_status"],
                 row[u"sim_elapsed_s"], row[u"sim_lat_max_m"],
                 row[u"min_clearance_m"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
