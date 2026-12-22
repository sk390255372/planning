# -*- coding: utf-8 -*-
"""Bay points must sit in the MIDDLE of their aisle, not merely inside it.

WHY: the fixture's job is to make the derived centre line checkable. A bay 2 m from
one wall and 7 m from the other is inside the aisle and still wrong -- a correct
centre line would then look wrong, and a wrong one could look right. The operator
spotted exactly that by eye before any test did, which is why this file exists.
"""
from __future__ import print_function

import math
import os

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsPointXY, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

FIXTURE_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    u"fixtures", u"YARD")


def _ensure_fixture():
    """Build the fixture if it is missing -- this module must not depend on another
    module having run first (it did, and the result was two failures that were really
    "file not found")."""
    if os.path.exists(os.path.join(FIXTURE_DIR, u"bays.gpkg")):
        return
    import importlib.util
    path = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        u"tools", u"make_yard_fixture.py")
    spec = importlib.util.spec_from_file_location("make_yard_fixture", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.build(FIXTURE_DIR)


def _layer(name):
    qgis_app.ensure_app()
    _ensure_fixture()
    path = os.path.join(FIXTURE_DIR, u"%s.gpkg" % name)
    layer = QgsVectorLayer(path + u"|layername=" + name, name, "ogr")
    assert layer.isValid(), path
    return layer


def _chains():
    """{(lane, side): [(x, y), ...]} for every boundary chain."""
    out = {}
    for feature in _layer("boundary_points").getFeatures():
        point = feature.geometry().asPoint()
        key = (u"%s" % (feature["LANE_NAME"],), u"%s" % (feature["SIDE"],))
        out.setdefault(key, []).append((point.x(), point.y()))
    return out


def _distance_to_polyline(point, points):
    best = None
    for index in range(1, len(points)):
        ax, ay = points[index - 1]
        bx, by = points[index]
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        if length2 <= 0.0:
            continue
        t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2
        t = max(0.0, min(1.0, t))
        px, py = ax + t * dx, ay + t * dy
        dist = math.hypot(point[0] - px, point[1] - py)
        if best is None or dist < best:
            best = dist
    return best


def test_every_bay_is_centred_between_its_two_boundaries():
    chains = _chains()
    checked = 0
    for feature in _layer("bays").getFeatures():
        lane = u"%s" % (feature["LANE_CODE"],)
        point = feature.geometry().asPoint()
        here = (point.x(), point.y())
        left = _distance_to_polyline(here, chains[(lane, u"L")])
        right = _distance_to_polyline(here, chains[(lane, u"R")])
        assert abs(left - right) < 1.0, (
            u"组 %s 的贝位 %s 偏离中线：左 %.2f m，右 %.2f m"
            % (lane, feature["SEQ"], left, right))
        checked += 1
    assert checked == 12, checked


def test_no_point_touches_a_block():
    """`contains()` is not the right question: a point exactly ON the outline is not
    inside it, and yet it is drawn on top of the stack -- which is what the operator
    saw. Every survey point and bay must stand clear of the block faces."""
    from qgis.core import QgsGeometry, QgsPointXY

    blocks = [(u"%s" % (feature["NAME"],), feature.geometry())
              for feature in _layer("yard").getFeatures()]
    worst = None
    for name in (u"boundary_points", u"bays"):
        for feature in _layer(name).getFeatures():
            point = feature.geometry().asPoint()
            probe = QgsGeometry.fromPointXY(QgsPointXY(point.x(), point.y()))
            for block_name, block in blocks:
                gap = block.distance(probe)
                if worst is None or gap < worst[0]:
                    worst = (gap, name, block_name, point.x(), point.y())
                assert gap > 0.05, (
                    u"%s 的点 (%.2f, %.2f) 贴在堆场 %s 上（距离 %.3f m）"
                    % (name, point.x(), point.y(), block_name, gap))
    assert worst[0] > 0.05, worst
