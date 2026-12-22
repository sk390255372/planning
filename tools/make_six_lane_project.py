# -*- coding: utf-8 -*-
"""Build the six-lane fixture AND a ready-to-open QGIS project for it."""
from __future__ import print_function

import importlib.util
import os

FIXTURE_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    u"fixtures", u"SIX_LANE")


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _fixture_module():
    return _load(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              u"make_six_lane_fixture.py"), "six_lane")


def derive(paths):
    """Run the connector's derivation and write LC + boundaries for the fixture."""
    from qgis.core import QgsVectorLayer

    from port_planner.services import boundary as BOUNDARY

    layer = QgsVectorLayer(paths["boundary_points"] + u"|layername=boundary_points",
                           "boundary_points", "ogr")
    rows = []
    for feature in layer.getFeatures():
        point = feature.geometry().asPoint()
        rows.append({"NODE_ID": feature["NODE_ID"],
                     "PARENT_ID": feature["PARENT_ID"],
                     "CHILD_ID": feature["CHILD_ID"],
                     "BOUND_ID": feature["BOUND_ID"],
                     "SIDE": feature["SIDE"],
                     "LANE_NAME": feature["LANE_NAME"],
                     "x": point.x(), "y": point.y()})
    target = os.path.join(FIXTURE_DIR, u"lane_lines.gpkg")
    lanes, issues = BOUNDARY.write_lc(rows, target)
    return lanes, issues, target, BOUNDARY.write_lc.last_boundaries[1]


def build_project():
    from qgis.core import (QgsCategorizedSymbolRenderer, QgsFillSymbol,
                           QgsLineSymbol, QgsMarkerSymbol, QgsProject,
                           QgsRectangle, QgsReferencedRectangle,
                           QgsRendererCategory, QgsSingleSymbolRenderer,
                           QgsVectorLayer)
    from qgis.PyQt.QtGui import QColor

    paths = _fixture_module().build(FIXTURE_DIR)
    _lanes, _issues, lc_path, bound_path = derive(paths)

    def _open(path, name):
        layer = QgsVectorLayer(path + u"|layername=" + name, name, "ogr")
        assert layer.isValid(), path
        return layer

    yard = _open(paths["yard"], "yard")
    points = _open(paths["boundary_points"], "boundary_points")
    bays = _open(paths["bays"], "bays")
    lc = _open(lc_path, "lane_lines")
    bounds = _open(bound_path, os.path.splitext(os.path.basename(bound_path))[0])

    yard.setRenderer(QgsSingleSymbolRenderer(QgsFillSymbol.createSimple(
        {"color": "225,225,225", "outline_color": "110,110,110"})))
    bounds.setRenderer(QgsSingleSymbolRenderer(QgsLineSymbol.createSimple(
        {"color": "120,120,200", "width": "0.5"})))
    lc.setRenderer(QgsSingleSymbolRenderer(QgsLineSymbol.createSimple(
        {"color": "20,140,40", "width": "1.0"})))
    bays.setRenderer(QgsSingleSymbolRenderer(QgsMarkerSymbol.createSimple(
        {"size": "4.0", "color": "120,40,140"})))

    colours = [QColor(214, 39, 40), QColor(31, 119, 180), QColor(44, 160, 44),
               QColor(255, 127, 14), QColor(148, 103, 189), QColor(140, 86, 75)]
    categories = []
    for index, colour in enumerate(colours, start=1):
        symbol = QgsMarkerSymbol.createSimple({"size": "2.6"})
        symbol.setColor(colour)
        categories.append(QgsRendererCategory(u"L%d" % index, symbol,
                                              u"L%d" % index))
    points.setRenderer(QgsCategorizedSymbolRenderer(u"LANE_NAME", categories))

    project = QgsProject.instance()
    project.clear()
    for layer in (yard, bounds, lc, bays, points):
        project.addMapLayer(layer)
    crs = points.crs()
    project.setCrs(crs)
    project.viewSettings().setDefaultViewExtent(
        QgsReferencedRectangle(QgsRectangle(-30.0, -30.0, 60.0, 230.0), crs))
    path = os.path.join(FIXTURE_DIR, u"six_lane.qgz")
    project.setFileName(path)
    if not project.write():
        raise RuntimeError(u"工程保存失败：%s" % path)
    print(u"图层: yard %d / 边界 %d / 中心线 %d / 贝位 %d / 采点 %d"
          % (yard.featureCount(), bounds.featureCount(), lc.featureCount(),
             bays.featureCount(), points.featureCount()))
    print(u"工程: %s" % path)
    return path


if __name__ == "__main__":
    from qgis.core import QgsApplication

    app = QgsApplication([], True)
    app.initQgis()
    try:
        build_project()
    finally:
        app.exitQgis()
