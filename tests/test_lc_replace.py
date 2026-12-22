# -*- coding: utf-8 -*-
"""换入 LC: the selected path's geometry replaces the selected LC line in place."""
from __future__ import print_function

import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.dirname(HERE) not in sys.path:
    sys.path.insert(0, os.path.dirname(HERE))

import qgis_app                                              # noqa: E402

try:
    from qgis.core import (QgsFeature, QgsGeometry, QgsPointXY,
                           QgsProject, QgsVectorLayer)
except ImportError as exc:                                    # pragma: no cover
    from port_planner.core._skip import SkipTest
    raise SkipTest(u"需要 QGIS Python：%s" % (exc,))

from port_planner.qgisio import crs as CRS                  # noqa: E402
from port_planner.qgisio import output as OUT               # noqa: E402
from port_planner.services import lc_replace as REPLACE     # noqa: E402
from port_planner.services import store as STORE            # noqa: E402


def _line(points):
    return QgsGeometry.fromPolylineXY([QgsPointXY(x, y) for x, y in points])


def _setup():
    qgis_app.ensure_app()
    QgsProject.instance().clear()
    tmp = tempfile.mkdtemp(prefix="pp-lc-")
    out_path = os.path.join(tmp, "forward_paths.shp")
    out_layer, _created = OUT.ensure_output(out_path)
    QgsProject.instance().addMapLayer(out_layer) if out_layer.id() not in \
        QgsProject.instance().mapLayers() else None
    out_layer.startEditing()
    feature = QgsFeature(out_layer.fields())
    feature.setGeometry(_line([(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)]))
    feature[u"GROUP_NO"] = 7
    feature[u"CODE_NO"] = 0
    out_layer.addFeature(feature)
    out_layer.commitChanges()

    lc = QgsVectorLayer(
        u"LineString?crs=%s&field=laneID:string(16)&field=laneNo:integer"
        % CRS.local_metric_crs().authid(), u"lc", u"memory")
    QgsProject.instance().addMapLayer(lc)
    lc.startEditing()
    lc_feature = QgsFeature(lc.fields())
    lc_feature.setGeometry(_line([(0.0, 1.0), (4.0, 1.0)]))
    lc_feature[u"laneID"] = u"L-01"
    lc_feature[u"laneNo"] = 3
    lc.addFeature(lc_feature)
    lc.commitChanges()
    lc.updateExtents()

    out_fid = next(out_layer.getFeatures()).id()
    lc_fid = next(lc.getFeatures()).id()
    out_layer.select(out_fid)
    lc.select(lc_fid)

    cfg = STORE.config()
    cfg.set("out", out_path)
    return tmp, out_layer, lc, lc_fid, cfg


def test_replace_moves_the_path_geometry_into_lc_and_keeps_attrs():
    tmp, out_layer, lc, lc_fid, cfg = _setup()
    try:
        rep = REPLACE.replace_selected(cfg=cfg, iface=None)
        assert not rep.errors, rep.items
        assert lc.featureCount() == 1, lc.featureCount()
        feature = next(lc.getFeatures())
        assert feature.id() == lc_fid, (feature.id(), lc_fid)
        assert feature[u"laneID"] == u"L-01", feature[u"laneID"]
        assert int(feature[u"laneNo"]) == 3, feature[u"laneNo"]
        assert abs(feature.geometry().length() - 15.0) < 0.01, \
            feature.geometry().length()
        assert out_layer.featureCount() == 1, out_layer.featureCount()
    finally:
        QgsProject.instance().clear()
        shutil.rmtree(tmp, ignore_errors=True)


def test_requires_exactly_one_path_and_one_lc():
    tmp, out_layer, lc, lc_fid, cfg = _setup()
    try:
        lc.removeSelection()
        rep = REPLACE.replace_selected(cfg=cfg, iface=None)
        assert rep.errors, rep.items
        assert u"选中" in u"\n".join(m for _l, m in rep.items)
    finally:
        QgsProject.instance().clear()
        shutil.rmtree(tmp, ignore_errors=True)
