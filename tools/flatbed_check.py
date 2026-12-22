# -*- coding: utf-8 -*-
"""Headless acceptance run for the flatbed IGV (model 2).

WHAT IS MEASURED, AND WHY THESE AND NOT "CURVATURE"
---------------------------------------------------
A crab machine changes travel DIRECTION without changing heading: it stops, re-steers
all wheels, and drives on. So a corner in the drawn line is legal at a mode switch
(the operator's model is "translate, stop, re-steer, translate"), while a corner in the
BODY HEADING is not -- that would need a 90 degree wheel angle.

Therefore the acceptance tests are:
    heading curvature   <= 1 / 7.99  (the full-eight limit)
    crab offset         <= 28 deg    (the crab limit)
    heading step        <= a few degrees per 0.5 m step
and not the travel-direction curvature, which is the wrong quantity for this model.
"""
import glob
import math
import os
import sys
import tempfile
import time

from qgis.core import QgsApplication, QgsProject, QgsVectorLayer

app = QgsApplication([], True)
app.initQgis()

sys.path.insert(0, r"D:\地图插件开发\qgis")

from port_planner.qgisio import crs as CRS
from port_planner.services import store as STORE, plan as PLAN

tmp = tempfile.mkdtemp(prefix="flat-")
QgsProject.instance().setFileName(os.path.join(tmp, "t.qgz"))
CRS.ensure_project_crs()
FE = r"D:/地图插件开发/output/FE.shp"
QgsProject.instance().addMapLayer(QgsVectorLayer(FE, "FE", "ogr"))

cfg = STORE.config()
cfg.set("fe", FE)
cfg.set("out", os.path.join(tmp, "forward_paths.shp"))
cfg.set("vehicle_profile", "flatbed")
cfg.set("guide_mode", "off")
cfg.set("threads", 2)
cfg.set("sweep", True)
cfg.set("cache", True)

ledger = STORE.ledger(cfg)
# 1) 纯蟹行：同位姿朝向，横向偏一点
ledger.add_group([120.0, 500.0, 0.0], [140.0, 505.0, 0.0])
# 2) 90 度全八弯
ledger.add_group([120.0, 500.0, 0.0], [150.0, 530.0, math.radians(90)])
# 3) 原地朝向不变、纯横向位移（无倒车，只能绕行；判据按平板车放宽到两圈）
ledger.add_group([170.0, 500.0, 0.0], [170.0, 515.0, 0.0])

t0 = time.time()
rep, summary = PLAN.run(cfg)
wall = time.time() - t0
for level, message in rep.items:
    print("%-4s | %s" % (level.upper()[:4], message[:130]))
print("wall %.1f s" % wall)


def wrap(a):
    return ((a + math.pi) % (2 * math.pi)) - math.pi


def frame_heading(poly, forward):
    best = None
    n = len(poly) - 1 if poly[0] == poly[-1] else len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        d = math.hypot(bx - ax, by - ay)
        if best is None or d > best[0]:
            best = (d, math.atan2(by - ay, bx - ax))
    ang = best[1]
    if abs(wrap(ang - forward)) > math.pi / 2:
        ang = wrap(ang + math.pi)
    return ang


base = tmp + "/"
path_layer = QgsVectorLayer(base + "forward_paths.shp", "p", "ogr")
sweep_layer = QgsVectorLayer(base + "forward_paths_vehicle_sweep.shp", "s", "ogr")
frames = {}
for feature in sweep_layer.getFeatures():
    geom = feature.geometry()
    parts = geom.asMultiPolygon() if geom.isMultipart() else [geom.asPolygon()]
    frames[feature["GROUP_NO"]] = [[(q.x(), q.y()) for q in part[0]] for part in parts]

limit = 1.0 / 7.99
for feature in path_layer.getFeatures():
    group = feature["GROUP_NO"]
    geom = feature.geometry()
    pts = [(q.x(), q.y()) for q in (geom.asMultiPolyline()[0] if geom.isMultipart()
                                    else geom.asPolyline())]
    seq = frames.get(group, [])
    heads = []
    crabs = []
    for i in range(1, len(pts)):
        travel = math.atan2(pts[i][1] - pts[i - 1][1], pts[i][0] - pts[i - 1][0])
        head = frame_heading(seq[i], travel) if i < len(seq) else heads[-1]
        heads.append((i, head))
        crabs.append(abs(math.degrees(wrap(travel - head))))
    worst_k = 0.0
    worst_step = 0.0
    for j in range(1, len(heads)):
        i0, h0 = heads[j - 1]
        i1, h1 = heads[j]
        dth = abs(wrap(h1 - h0))
        worst_step = max(worst_step, math.degrees(dth))
        ds = math.hypot(pts[i1][0] - pts[i1 - 1][0], pts[i1][1] - pts[i1 - 1][1])
        if ds > 1e-9:
            worst_k = max(worst_k, dth / ds)
    print("group %s: %d pts, len %.2f m, heading curvature %.4f (limit %.4f), "
          "max heading step %.1f deg, max crab %.1f deg"
          % (group, len(pts), feature["LEN_M"], worst_k, limit,
             worst_step, max(crabs) if crabs else 0.0))
