# -*- coding: utf-8 -*-
"""make_fixture_project -- build the fixture and save a ready-to-open QGIS project.

WHY A PROJECT FILE, NOT JUST THE DATA
-------------------------------------
The fixture is four layers with a specific styling (stacks grey so the aisles read as
the gaps, boundary chains coloured by BOUND_ID, bays as purple dots). Hand-styling
them every time to check a change is busywork, and an unstyled view hides exactly the
mistakes the fixture exists to catch: two boundary chains drawn the same colour look
like one chain.

So this writes `qgis/fixtures/YARD/yard_fixture.qgz`: open it in QGIS and the picture
is the reference picture.
"""
from __future__ import print_function

import os


def build_project(out_dir=None):
    from qgis.core import (QgsApplication, QgsCategorizedSymbolRenderer,
                           QgsCoordinateReferenceSystem, QgsFillSymbol,
                           QgsMarkerSymbol, QgsProject, QgsRectangle,
                           QgsRendererCategory, QgsSingleSymbolRenderer,
                           QgsVectorLayer)
    from qgis.PyQt.QtGui import QColor

    import importlib.util

    fixture_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                u"make_yard_fixture.py")
    spec = importlib.util.spec_from_file_location("make_yard_fixture",
                                                  fixture_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    if out_dir is None:
        # qgis/fixtures/YARD: three levels up (tools/ -> port_planner/ -> qgis/)
        out_dir = os.path.join(
            os.path.dirname(os.path.dirname(os.path.dirname(
                os.path.abspath(__file__)))), u"fixtures", u"YARD")
    module.build(out_dir)

    def _open(name):
        layer = QgsVectorLayer(
            os.path.join(out_dir, u"%s.gpkg|layername=%s" % (name, name)),
            name, "ogr")
        if not layer.isValid():
            raise RuntimeError(u"打不开夹具图层：%s" % name)
        return layer

    yard = _open(u"yard")
    bounds = _open(u"boundary_points")
    bays = _open(u"bays")

    # stacks: pale grey, so the aisles read as the white gaps between them
    yard.setRenderer(QgsSingleSymbolRenderer(QgsFillSymbol.createSimple(
        {"color": "215,215,215", "outline_color": "110,110,110"})))

    colours = {u"A-L": QColor(214, 39, 40), u"A-R": QColor(31, 119, 180),
               u"B-L": QColor(44, 160, 44), u"B-R": QColor(255, 127, 14),
               u"C-L": QColor(148, 103, 189), u"C-R": QColor(140, 86, 75),
               u"D-L": QColor(227, 119, 194), u"D-R": QColor(188, 189, 34)}
    categories = []
    for bound_id, colour in sorted(colours.items()):
        symbol = QgsMarkerSymbol.createSimple({"size": "3.0"})
        symbol.setColor(colour)
        categories.append(QgsRendererCategory(bound_id, symbol, bound_id))
    bounds.setRenderer(QgsCategorizedSymbolRenderer(u"BOUND_ID", categories))

    bay_symbol = QgsMarkerSymbol.createSimple({"size": "4.2",
                                               "color": "106,61,154",
                                               "outline_color": "40,10,70"})
    bays.setRenderer(QgsSingleSymbolRenderer(bay_symbol))

    project = QgsProject.instance()
    project.clear()
    for layer in (yard, bounds, bays):
        project.addMapLayer(layer)

    # A saved project carries NO view extent and NO CRS unless it is told: QGIS then
    # opens it in EPSG:4326 centred on the whole world, the layers (metres, no EPSG
    # code) fall outside the view, and the operator sees an empty canvas. Both have
    # to be written explicitly, which is why the first version of this file looked
    # blank when opened.
    fixture_crs = bounds.crs()
    if not fixture_crs.isValid():                 # pragma: no cover
        raise RuntimeError(u"夹具图层的 CRS 无效，工程无法定位视图")
    project.setCrs(fixture_crs)
    from qgis.core import QgsRectangle, QgsReferencedRectangle
    view = QgsRectangle(-50.0, -60.0, 230.0, 160.0)
    project.viewSettings().setDefaultViewExtent(
        QgsReferencedRectangle(view, fixture_crs))

    path = os.path.join(out_dir, u"yard_fixture.qgz")
    project.setFileName(path)
    if not project.write():
        raise RuntimeError(u"工程保存失败：%s" % path)

    print(u"图层:")
    for layer in (yard, bounds, bays):
        print(u"  %-16s %-5d 要素  %s" % (layer.name(), layer.featureCount(),
                                          layer.source()))
    print(u"工程 CRS: %s | 视图: %s" % (fixture_crs.description() or u"本地米制",
                                      view.toString()))
    print(u"工程: %s" % path)
    return path


def main():
    from qgis.core import QgsApplication

    app = QgsApplication([], True)
    app.initQgis()
    try:
        build_project()
    finally:
        app.exitQgis()


if __name__ == "__main__":
    main()
