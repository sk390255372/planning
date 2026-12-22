# -*- coding: utf-8 -*-
"""make_fixture_preview -- render the yard fixture to a PNG so a human can check it.

WHY: a fixture that is wrong by construction is worse than no fixture -- every later
test would assert against the wrong answer. Geometrically it is verified by
tests/test_yard_fixture.py; this is the eyeball check: are the aisles where they
should be, do the boundary chains run along both sides, do the bays sit inside.

Renders with QgsMapSettings + QgsMapRendererParallelJob, so it works headless (no
canvas, no window) and produces the same picture every time.
"""
from __future__ import print_function

import os


def render(out_path, fixture_dir=None, size=(1000, 800)):
    from qgis.core import (QgsCoordinateReferenceSystem, QgsMapRendererParallelJob,
                           QgsMapSettings, QgsRectangle, QgsVectorLayer)
    from qgis.PyQt.QtCore import QSize
    from qgis.PyQt.QtGui import QColor

    fixture_dir = fixture_dir or os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__)))), u"fixtures", u"YARD")

    def _layer(name, kind):
        layer = QgsVectorLayer(
            os.path.join(fixture_dir, u"%s.gpkg|layername=%s" % (name, name)),
            name, "ogr")
        if layer.isValid():
            layer.setGeometryType(kind) if hasattr(layer, "setGeometryType") else None
        return layer

    yard = _layer(u"yard", None)
    bounds = _layer(u"boundary_points", None)
    bays = _layer(u"bays", None)
    for layer in (yard, bounds, bays):
        if layer is None or not layer.isValid():
            raise RuntimeError(u"夹具图层打不开：%s" % fixture_dir)

    from qgis.core import (QgsCategorizedSymbolRenderer, QgsMarkerSymbol,
                           QgsRendererCategory, QgsSimpleFillSymbolLayer,
                           QgsFillSymbol, QgsMarkerSymbolLayer)
    # stacks: pale grey fill, so the aisles read as the white gaps between them
    fill = QgsFillSymbol.createSimple({"color": "215,215,215",
                                       "outline_color": "120,120,120"})
    yard.setRenderer(__import__("qgis.core", fromlist=["QgsSingleSymbolRenderer"])
                     .QgsSingleSymbolRenderer(fill))

    colours = {u"A-L": QColor(214, 39, 40), u"A-R": QColor(31, 119, 180),
               u"B-L": QColor(44, 160, 44), u"B-R": QColor(255, 127, 14)}
    categories = []
    for bound_id, colour in colours.items():
        symbol = QgsMarkerSymbol.createSimple({"size": "3.2"})
        symbol.setColor(colour)
        categories.append(QgsRendererCategory(bound_id, symbol, bound_id))
    bounds.setRenderer(QgsCategorizedSymbolRenderer(u"BOUND_ID", categories))

    bay_symbol = QgsMarkerSymbol.createSimple({"size": "4.5",
                                               "color": "106,61,154",
                                               "outline_color": "50,20,80"})
    bays.setRenderer(__import__("qgis.core", fromlist=["QgsSingleSymbolRenderer"])
                     .QgsSingleSymbolRenderer(bay_symbol))

    settings = QgsMapSettings()
    settings.setLayers([yard, bounds, bays])
    settings.setOutputSize(QSize(*size))
    settings.setDestinationCrs(yard.crs())
    box = QgsRectangle(-10.0, -10.0, 130.0, 130.0)
    settings.setExtent(box)
    settings.setBackgroundColor(QColor(255, 255, 255))
    settings.setOutputDpi(96)

    job = QgsMapRendererParallelJob(settings)
    job.start()
    job.waitForFinished()
    image = job.renderedImage()
    if not image.save(out_path):
        raise RuntimeError(u"图片保存失败：%s" % out_path)
    return out_path


def main():
    from qgis.core import QgsApplication
    app = QgsApplication([], True)
    app.initQgis()
    try:
        path = os.path.join(os.path.dirname(os.path.dirname(
            os.path.dirname(os.path.abspath(__file__)))),
            u"fixtures", u"YARD", u"fixture_preview.png")
        print(render(path))
    finally:
        app.exitQgis()


if __name__ == "__main__":
    main()
