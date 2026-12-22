# -*- coding: utf-8 -*-
"""Build INPUT-ONLY fixture projects: survey points, stacks, bays -- no lines.

WHY
---
The verification is "press the lane connector and watch the lines appear". That only
works if the project starts without any lines in it. The earlier projects shipped the
generated boundaries and centre lines, so opening them showed a map that was already
connected -- which proves nothing about the connector, and looked as if the lines came
with the survey.

So: `*_input.qgz` contains the raw survey and nothing else. The generated layers live
in separate files (lane_lines.gpkg, lane_lines_boundaries.gpkg) and the operator adds
them by pressing the button.
"""
from __future__ import print_function

import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def build(fixture, out_name, extent, title=None):
    from qgis.core import (QgsFillSymbol, QgsMarkerSymbol, QgsProject,
                           QgsRectangle, QgsReferencedRectangle,
                           QgsSingleSymbolRenderer, QgsVectorLayer)

    folder = os.path.join(ROOT, u"fixtures", fixture)

    def _open(name):
        path = os.path.join(folder, u"%s.gpkg" % name)
        if not os.path.exists(path):
            return None
        layer = QgsVectorLayer(path + u"|layername=" + name, name, "ogr")
        return layer if layer.isValid() else None

    yard = _open(u"yard")
    points = _open(u"boundary_points")
    bays = _open(u"bays")
    if points is None:
        raise RuntimeError(u"夹具 %s 缺 boundary_points" % fixture)

    if yard is not None:
        yard.setRenderer(QgsSingleSymbolRenderer(QgsFillSymbol.createSimple(
            {"color": "225,225,225", "outline_color": "110,110,110"})))
    # survey points large and outlined: they are the ONLY geometry in this project,
    # because connecting them is the thing being verified
    symbol = QgsMarkerSymbol.createSimple(
        {"size": "3.2", "color": "200,30,30", "outline_color": "255,255,255",
         "outline_width": "0.4"})
    points.setRenderer(QgsSingleSymbolRenderer(symbol))
    if bays is not None:
        bays.setRenderer(QgsSingleSymbolRenderer(QgsMarkerSymbol.createSimple(
            {"size": "4.0", "color": "40,60,200", "outline_color": "255,255,255"})))

    project = QgsProject.instance()
    project.clear()
    for layer in (yard, points, bays):
        if layer is not None:
            project.addMapLayer(layer)
    crs = points.crs()
    project.setCrs(crs)
    project.viewSettings().setDefaultViewExtent(
        QgsReferencedRectangle(QgsRectangle(*extent), crs))
    if title:
        project.setTitle(title)
    path = os.path.join(folder, out_name)
    project.setFileName(path)
    if not project.write():
        raise RuntimeError(u"工程保存失败：%s" % path)
    print(u"%-14s 图层 %s  工程 %s"
          % (fixture, [l.name() for l in project.mapLayers().values()], path))
    return path


def main():
    from qgis.core import QgsApplication

    app = QgsApplication([], True)
    app.initQgis()
    try:
        build(u"SIX_LANE", u"six_lane_input.qgz", (-35.0, -10.0, 65.0, 215.0),
              u"六车道：只有采点，线由连接器生成")
        build(u"YARD", u"yard_input.qgz", (-50.0, -60.0, 230.0, 160.0),
              u"多样通道：只有采点，线由连接器生成")
    finally:
        app.exitQgis()


if __name__ == "__main__":
    main()
