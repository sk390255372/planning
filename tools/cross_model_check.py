# -*- coding: utf-8 -*-
"""Cross-model smoke test: one query per machine, same geometry, all measured.

Printed per machine:
    code / expansions / path length / wall clock
    the clearance from the DLL's own sweep to the FE  (the padded envelope)
which is the only number that can be compared across models, because each machine
pads differently (truck 0.20 per body, stacker 0.08, flatbed 0.10 inside its envelope).
"""
import math
import os
import tempfile
import time

from qgis.core import QgsApplication, QgsProject, QgsVectorLayer

app = QgsApplication([], True)
app.initQgis()

from port_planner.qgisio import crs as CRS
from port_planner.services import store as STORE, plan as PLAN
from port_planner.core import vehicle as V

FE = r"D:/地图插件开发/output/FE.shp"
QUERY = ([120.0, 500.0, 0.0], [150.0, 530.0, math.radians(90)])

fe_layer = QgsVectorLayer(FE, "fe", "ogr")
obstacles = [f.geometry() for f in fe_layer.getFeatures()]

for profile in (V.TRUCK, V.REACH_STACKER, V.FLATBED):
    tmp = tempfile.mkdtemp(prefix=profile[:4] + "-")
    QgsProject.instance().setFileName(os.path.join(tmp, "t.qgz"))
    CRS.ensure_project_crs()
    QgsProject.instance().addMapLayer(QgsVectorLayer(FE, "FE", "ogr"))
    cfg = STORE.config()
    cfg.set("fe", FE)
    cfg.set("out", os.path.join(tmp, "p.shp"))
    cfg.set("vehicle_profile", profile)
    cfg.set("guide_mode", "off")
    cfg.set("threads", 1)
    cfg.set("sweep", True)
    ledger = STORE.ledger(cfg)
    ledger.add_group(QUERY[0], QUERY[1])
    t0 = time.time()
    rep, summary = PLAN.run(cfg)
    wall = time.time() - t0
    layer = QgsVectorLayer(os.path.join(tmp, "p.shp"), "p", "ogr")
    length = expanded = 0
    for feature in layer.getFeatures():
        length = float(feature["LEN_M"])
        expanded = int(feature["NODES"])
    clear = None
    for suffix in ("_vehicle_sweep", "_trailer_sweep"):
        sweep = QgsVectorLayer(os.path.join(tmp, "p%s.shp" % suffix), "s", "ogr")
        if not sweep.isValid():
            continue
        for feature in sweep.getFeatures():
            d = min(feature.geometry().distance(o) for o in obstacles)
            clear = d if clear is None else min(clear, d)
    params = V.get(profile)
    print("%-14s code=%s  len=%7.2f m  nodes=%-8s wall=%5.2f s  "
          "sweep-to-FE=%s  safety=%.2f  envelope=%s"
          % (profile, "ok" if length else "FAIL", length, expanded, wall,
             ("%.3f m" % clear) if clear is not None else "n/a",
             float(params.get("safety") or 0.0),
             V.envelope(profile)[:2] if V.is_flatbed(profile) else "-"))
