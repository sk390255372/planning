# -*- coding: utf-8 -*-
"""End-to-end: a forced-crab flatbed path marks its crab runs and stops.

The path layer alone cannot say where a 15.5 m body travels sideways; these two
sidecars are the operator's answer, and this test is the only one that exercises
the writer, the field names and the delete path together.
"""
import os
import tempfile

from qgis.core import QgsProject, QgsVectorLayer

import qgis_app

from port_planner.core import convention as K
from port_planner.qgisio import crs as CRS
from port_planner.qgisio import output as OUT
from port_planner.qgisio import write as WRITE
from port_planner.services import groups as GROUPS
from port_planner.services import plan as PLAN
from port_planner.services import store as STORE


def _setup():
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-fbmark-")
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "t.qgz"))
    STORE.reset_settings()
    CRS.ensure_project_crs()
    fe_path = os.path.join(tmp, "FE.shp")
    walls = [
        "POLYGON ((-5 -1.75, 20 -1.75, 20 -1.60, -5 -1.60, -5 -1.75))",
        "POLYGON ((-5 2.60, 20 2.60, 20 2.75, -5 2.75, -5 2.60))",
    ]
    WRITE.create_feature_layer(fe_path, "FE", "polygon", [("id", "INT", 0)],
                               CRS.local_metric_crs(),
                               [(walls[0], [1]), (walls[1], [2])])
    project.addMapLayer(QgsVectorLayer(fe_path, "FE", "ogr"))
    cfg = STORE.config()
    cfg.set("fe", fe_path)
    cfg.set("out", os.path.join(tmp, "paths.shp"))
    cfg.set("vehicle_profile", "flatbed")
    cfg.set("guide_mode", "off")
    cfg.set("threads", 1)
    cfg.set("sweep", False)
    cfg.set("cache", False)
    return tmp, cfg


def _layer(path):
    return QgsVectorLayer(path, os.path.basename(path), "ogr")


def test_a_forced_crab_path_is_written_with_its_runs_and_stops():
    tmp, cfg = _setup()
    ledger = STORE.ledger(cfg)
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.8, 0.0])
    rep, summary = PLAN.run(cfg)
    assert not rep.errors, rep.errors
    assert summary.get("written") == 1, summary
    assert summary.get("marks", 0) >= 2, summary

    layer = _layer(os.path.join(tmp, "paths.shp"))
    rows = OUT.read_rows(layer)
    assert len(rows) == 1, rows
    row = rows[0]
    assert int(row["CRAB_N"]) >= 1, row
    assert int(row["STOPS"]) >= 1, row
    assert float(row["CRAB_M"]) > 0.0, row

    crab_path = os.path.join(tmp, "paths" + K.CRAB_SUFFIX + ".shp")
    stop_path = os.path.join(tmp, "paths" + K.STOPS_SUFFIX + ".shp")
    assert os.path.exists(crab_path) and os.path.exists(stop_path)
    crab = _layer(crab_path)
    stops = _layer(stop_path)
    assert crab.featureCount() == int(row["CRAB_N"]), crab.featureCount()
    assert stops.featureCount() == int(row["STOPS"]), stops.featureCount()
    for mark in OUT.read_rows(crab):
        assert mark["GROUP_NO"] == 1
        assert abs(float(mark["CRAB_DEG"])) >= 3.0, mark
        assert float(mark["LEN_M"]) > 0.0, mark
    for mark in OUT.read_rows(stops):
        assert mark["MODE_FROM"] and mark["MODE_TO"], mark
        assert float(mark["S_M"]) >= 0.0, mark

    # Deleting the group must take its marks with it: a stop point left behind
    # marks a manoeuvre that no longer exists, at exactly the pose being judged.
    GROUPS.delete(cfg, [1])
    assert _layer(crab_path).featureCount() == 0
    assert _layer(stop_path).featureCount() == 0
