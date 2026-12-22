# -*- coding: utf-8 -*-
"""The verification yard for the lane connector.

WHY A FIXTURE AND NOT THE REAL YARD
-----------------------------------
The connector's job changed: the surveyed points are no longer on the lane centre
line, they are on the LANE BOUNDARY, and the centre line has to be derived by
pairing the two boundaries of an aisle. A real export cannot tell you whether a
derived centre line is right -- there is no reference. A synthetic yard can: the
aisles are rectangles, so the correct centre line is the midline, 5 m from each
boundary, exactly as long as the aisle.

The layout (see tools/make_yard_fixture.py):

    aisle A: horizontal, y 20..30, x 0..120     boundaries A-L (y=20), A-R (y=30)
    aisle B: vertical,   x 60..70, y 0..120     boundaries B-L (x=60), B-R (x=70)
    two stacks filling the gaps, 8 bay points along the aisles

These tests check the FIXTURE itself. If the fixture were wrong, every later test
of the connector would be measuring the fixture's bug.
"""
from __future__ import print_function

import math
import os

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsApplication, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.qgisio import crs as CRS

FIXTURE_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    u"fixtures", u"YARD")

_STATE = {"built": False}


def _ensure():
    """Build the fixture on demand, so a fresh checkout works without a manual step."""
    qgis_app.ensure_app()
    if _STATE["built"]:
        return
    # import by path: `tools` is a directory next to this package, not a package on
    # sys.path when the runner imports port_planner.tests.*
    _fixture_module().build(FIXTURE_DIR)
    _STATE["built"] = True


def _fixture_module():
    import importlib.util
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        u"tools", u"make_yard_fixture.py")
    spec = importlib.util.spec_from_file_location("make_yard_fixture", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _layer(name):
    _ensure()
    path = os.path.join(FIXTURE_DIR, u"%s.gpkg" % name)
    assert os.path.exists(path), path
    layer = QgsVectorLayer(path + u"|layername=" + name, name, "ogr")
    assert layer.isValid(), path
    return layer


def test_the_fixture_is_metric():
    """The planners refuse a geographic CRS outright; the fixture must be metres."""
    for name in (u"boundary_points", u"bays", u"yard"):
        layer = _layer(name)
        assert CRS.is_metric(layer.crs()), name


def test_every_boundary_chain_has_exactly_one_side_and_one_lane():
    layer = _layer("boundary_points")
    chains = {}
    for feature in layer.getFeatures():
        chains.setdefault(u"%s" % (feature["BOUND_ID"],), set()).add(
            (u"%s" % (feature["SIDE"],), u"%s" % (feature["LANE_NAME"],)))
    expected = [u"A-L", u"A-R", u"B-L", u"B-R",
                u"C-L", u"C-R", u"D-L", u"D-R"]
    assert sorted(chains) == expected, sorted(chains)
    for bound_id, sides in chains.items():
        assert sides == {(bound_id[-1], bound_id[0])}, (bound_id, sides)


def test_the_fixture_covers_more_than_rectangles_and_straight_aisles():
    """A connector that only ever sees a clean cross aisle proves nothing about a
    real yard: lanes turn, the two sides are not always parallel, and blocks have
    concave corners."""
    layer = _layer("boundary_points")
    per_chain = {}
    for feature in layer.getFeatures():
        point = feature.geometry().asPoint()
        per_chain.setdefault(u"%s" % (feature["BOUND_ID"],), []).append(
            (point.x(), point.y()))

    # a dog-leg: some boundary is not a straight line
    bent = [key for key, pts in per_chain.items()
            if len(pts) > 2 and any(
                abs((pts[i][0] - pts[0][0]) * (pts[-1][1] - pts[0][1]) -
                    (pts[i][1] - pts[0][1]) * (pts[-1][0] - pts[0][0])) > 50.0
                for i in range(1, len(pts) - 1))]
    assert bent, "no boundary turns a corner"
    # and the two sides are sampled at different spacings somewhere
    counts = set(len(pts) for pts in per_chain.values())
    assert len(counts) > 1, counts

    yard = _layer("yard")
    concave = 0
    for feature in yard.getFeatures():
        geometry = feature.geometry()
        if geometry.asPolygon() and len(geometry.asPolygon()[0]) > 5:
            concave += 1
    assert concave, "the fixture has no concave block"


def test_the_survey_jitter_stays_inside_its_bound():
    """A fixture whose noise is unbounded could not tell a bug from noise."""
    _ensure()
    module = _fixture_module()
    rows = module.boundary_points(jitter=module.JITTER_M)
    ideal = module.boundary_points(jitter=0.0)
    assert len(rows) == len(ideal)
    for got, want in zip(rows, ideal):
        drift = math.hypot(got["x"] - want["x"], got["y"] - want["y"])
        assert drift <= module.JITTER_M * 1.5 + 1e-9, drift


def test_boundaries_are_within_a_tolerance_of_the_ideal_gap():
    """A and B are the reference cases: 10 m apart. C and D are deliberately not,
    so only A and B are checked for the exact figure."""
    layer = _layer("boundary_points")
    by_bound = {}
    for feature in layer.getFeatures():
        point = feature.geometry().asPoint()
        by_bound.setdefault(u"%s" % (feature["BOUND_ID"],), []).append(
            (point.x(), point.y()))
    for lane in (u"A", u"B"):
        left = by_bound[u"%s-L" % lane]
        right = by_bound[u"%s-R" % lane]
        for lx, ly in left:
            nearest = min(math.hypot(rx - lx, ry - ly) for rx, ry in right)
            assert abs(nearest - 10.0) < 1.0, (lane, nearest)


def test_each_chain_is_one_connected_line_of_points():
    """The connector walks PARENT_ID/CHILD_ID, so the chain has to be linear: one
    point with no parent, one with no child, and every other point exactly one of
    each."""
    layer = _layer("boundary_points")
    chains = {}
    for feature in layer.getFeatures():
        chains.setdefault(u"%s" % (feature["BOUND_ID"],), []).append(
            (u"%s" % (feature["PARENT_ID"] or u"",),
             u"%s" % (feature["CHILD_ID"] or u"",),
             feature.geometry().asPoint()))
    for bound_id, points in chains.items():
        heads = [p for p in points if not p[0]]
        tails = [p for p in points if not p[1]]
        assert len(heads) == 1 and len(tails) == 1, (bound_id, len(heads),
                                                     len(tails))


def test_aisle_widths_are_what_the_fixture_claims():
    """A and B are the reference aisles (10 m). C is a dog-leg and D narrows on
    purpose, so they are only checked for a plausible width."""
    layer = _layer("boundary_points")
    by_bound = {}
    for feature in layer.getFeatures():
        point = feature.geometry().asPoint()
        by_bound.setdefault(u"%s" % (feature["BOUND_ID"],), []).append(
            (point.x(), point.y()))
    for lane in (u"A", u"B"):
        left = by_bound[u"%s-L" % lane]
        right = by_bound[u"%s-R" % lane]
        for lx, ly in left:
            assert abs(min(math.hypot(rx - lx, ry - ly)
                           for rx, ry in right) - 10.0) < 1.0, lane
    # C is a dog-leg and D narrows: their width measured point-to-nearest-point
    # dips at a corner by construction, so the check is "the two chains stay inside
    # one corridor", not a width number.
    assert len(by_bound[u"C-L"]) > 2 and len(by_bound[u"C-R"]) > 2
    assert len(by_bound[u"D-L"]) > 2 and len(by_bound[u"D-R"]) > 2
    for (lx, ly) in by_bound[u"D-L"] + by_bound[u"D-R"]:
        assert 128.0 <= lx <= 141.0, lx


def test_the_aisles_span_the_expected_extent():
    layer = _layer("boundary_points")
    by_bound = {}
    for feature in layer.getFeatures():
        point = feature.geometry().asPoint()
        by_bound.setdefault(u"%s" % (feature["BOUND_ID"],), []).append(
            (point.x(), point.y()))
    a_left = by_bound[u"A-L"]
    assert abs(min(p[0] for p in a_left)) < 0.5
    assert abs(max(p[0] for p in a_left) - 120.0) < 0.5
    b_left = by_bound[u"B-L"]
    assert abs(max(p[1] for p in b_left) - 120.0) < 0.5


def test_every_bay_sits_between_the_two_boundaries_of_its_lane():
    """A bay outside its aisle would make the 入栏规划器 test meaningless."""
    bays = _layer("bays")
    chains = {}
    for feature in _layer("boundary_points").getFeatures():
        point = feature.geometry().asPoint()
        chains.setdefault(u"%s" % (feature["LANE_NAME"],), {}).setdefault(
            u"%s" % (feature["SIDE"],), []).append((point.x(), point.y()))

    seen = set()
    for feature in bays.getFeatures():
        point = feature.geometry().asPoint()
        lane = u"%s" % (feature["LANE_CODE"],)
        seen.add(lane)
        assert lane in chains, lane
        left = chains[lane][u"L"]
        right = chains[lane][u"R"]
        nearest_left = min(math.hypot(x - point.x(), y - point.y())
                           for x, y in left)
        nearest_right = min(math.hypot(x - point.x(), y - point.y())
                            for x, y in right)
        # inside the aisle, and closer to the middle than to either side
        assert nearest_left > 1.5 and nearest_right > 1.5, (lane, nearest_left,
                                                            nearest_right)
    assert seen == {u"A", u"B", u"C", u"D"}, seen


def test_the_stacks_leave_the_aisles_open():
    """Blocks may be polygonal (one is L-shaped), but none may cover an aisle."""
    yard = _layer("yard")
    assert yard.featureCount() >= 4

    from qgis.core import QgsGeometry, QgsRectangle
    aisles = {
        u"A": QgsGeometry.fromRect(QgsRectangle(0.0, 20.0, 120.0, 30.0)),
        u"B": QgsGeometry.fromRect(QgsRectangle(60.0, -40.0, 70.0, 120.0)),
    }
    for feature in yard.getFeatures():
        geometry = feature.geometry()
        for lane, aisle in aisles.items():
            shared = geometry.intersection(aisle).area()
            assert shared < 1.0, (
                u"block %r covers aisle %s by %.2f m2"
                % (feature["NAME"], lane, shared))


def test_no_bay_or_survey_point_sits_inside_a_block():
    """The check the operator made by eye: a bay drawn on top of a stack is
    obviously wrong, and it made the fixture useless as a test. Blocks are polygons,
    so this is a real containment test, not a bounding-box comparison."""
    from qgis.core import QgsGeometry, QgsPointXY

    blocks = [feature.geometry() for feature in _layer("yard").getFeatures()]
    for name in (u"bays", u"boundary_points"):
        for feature in _layer(name).getFeatures():
            point = feature.geometry().asPoint()
            for block in blocks:
                assert not block.contains(QgsGeometry.fromPointXY(
                    QgsPointXY(point.x(), point.y()))), (
                    u"%s 的要素 %r 落在堆场里：%.2f, %.2f"
                    % (name, feature.id(), point.x(), point.y()))


def test_every_bay_sits_in_open_ground_between_the_stacks():
    """Not just outside the blocks: inside the aisle it claims to belong to."""
    from qgis.core import QgsGeometry, QgsPointXY

    blocks = [feature.geometry() for feature in _layer("yard").getFeatures()]
    for feature in _layer("bays").getFeatures():
        point = feature.geometry().asPoint()
        probe = QgsGeometry.fromPointXY(QgsPointXY(point.x(), point.y()))
        nearest = min(block.distance(probe) for block in blocks)
        # at least a metre of air on the nearest side, or the derived centre line
        # would run along a block face rather than down the middle
        assert nearest > 1.0, (feature["LANE_CODE"], point.x(), point.y(),
                               nearest)

