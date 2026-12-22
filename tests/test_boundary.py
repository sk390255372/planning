# -*- coding: utf-8 -*-
"""The derivation survey-points -> boundary-lines -> centre-line, on the fixture.

The fixture's reference aisle (A) has a KNOWN answer: two straight boundaries 10 m
apart, so the centre line is the line 5 m from each, 120 m long. Aisles C and D are
there because that answer is not generally available: C turns a corner and D narrows.
"""
from __future__ import print_function

import math
import os

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.services import boundary as B

FIXTURE_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    u"fixtures", u"YARD")


def _points():
    qgis_app.ensure_app()
    path = os.path.join(FIXTURE_DIR, u"boundary_points.gpkg")
    if not os.path.exists(path):
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "make_yard_fixture",
            os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         u"tools", u"make_yard_fixture.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.build(FIXTURE_DIR)
    layer = QgsVectorLayer(path + u"|layername=boundary_points", "p", "ogr")
    assert layer.isValid(), path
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
    return rows


def test_the_boundaries_connect_into_four_chains_per_lane():
    chains, issues = B.connect(_points())
    assert not [i for i in issues if u"断开" in i or u"成环" in i], issues
    assert sorted(chains) == [u"A-L", u"A-R", u"B-L", u"B-R",
                              u"C-L", u"C-R", u"D-L", u"D-R"], sorted(chains)
    # every chain must be walked end to end: 211 points in, 211 out
    assert sum(len(c) for c in chains.values()) == 211


def test_the_reference_aisle_gives_its_exact_midline():
    """Aisle A is straight and 10 m wide: the centre line must be y = 25 +/- 0.3 m
    (the survey jitter is bounded by 0.15 m) and 120 m long."""
    lines, issues = B.centre_lines(_points())
    assert not issues, issues
    assert sorted(lines) == [u"A", u"B", u"C", u"D"], sorted(lines)
    for x, y in lines[u"A"]:
        assert abs(y - 25.0) < 0.3, (x, y)
    assert abs(B.length(lines[u"A"]) - 120.0) < 1.0, B.length(lines[u"A"])


def test_the_turning_aisle_midline_turns_instead_of_cutting_the_corner():
    """The first version paired the two chains by fraction of length. Aisle C's
    boundaries are both 160 m long but turn at 50% and 56%, so that pairing produced a
    diagonal across the corridor -- which the operator saw and rejected."""
    lines, _issues = B.centre_lines(_points())
    line = lines[u"C"]
    assert len(line) <= 8, line            # straight legs + one turn, not a staircase
    xs = [p[0] for p in line]
    ys = [p[1] for p in line]
    assert max(xs) - min(xs) > 70.0, (min(xs), max(xs))    # it does run round
    assert max(ys) - min(ys) > 60.0, (min(ys), max(ys))
    # every point must sit on one of the two legs, not on a diagonal between them
    for x, y in line:
        on_horizontal = abs(y - 65.0) < 1.5
        on_vertical = abs(x - 45.0) < 1.5
        assert on_horizontal or on_vertical, (x, y)


def test_a_straight_aisle_midline_is_exactly_centred():
    """The reference: 10 m apart, so the midline is 5.00 m from each side."""
    lines, _issues = B.centre_lines(_points())
    chains, _i = B.connect(_points())
    for x, y in lines[u"A"]:
        left = min(math.hypot(x - px, y - py) for px, py in chains[u"A-L"])
        right = min(math.hypot(x - px, y - py) for px, py in chains[u"A-R"])
        assert abs(left - right) < 0.3, (x, y, left, right)


def test_the_turning_aisle_stays_between_its_boundaries():
    """Aisle C is the dog-leg. Whatever the construction, every point of the centre
    line must lie strictly between the two boundaries -- that is what makes it usable
    as a lane."""
    points = _points()
    chains, _issues = B.connect(points)
    lines, _issues = B.centre_lines(points)
    for x, y in lines[u"C"]:
        left = min(math.hypot(x - px, y - py) for px, py in chains[u"C-L"])
        right = min(math.hypot(x - px, y - py) for px, py in chains[u"C-R"])
        assert left < 6.0 and right < 6.0, (x, y, left, right)


def test_the_narrowing_aisle_gives_a_line_that_narrows_with_it():
    """Aisle D runs 130..139.17 at its south end and 130..136.67 at its north end.
    Averaging by length must follow that, not hold a constant width."""
    lines, _issues = B.centre_lines(_points())
    line = lines[u"D"]
    south = min(line, key=lambda p: abs(p[1] - 5.0))
    north = min(line, key=lambda p: abs(p[1] - 55.0))
    assert south[0] > north[0] + 0.5, (south, north)


def test_a_forked_chain_is_reported_not_silently_accepted():
    rows = [{"NODE_ID": "a", "PARENT_ID": "", "CHILD_ID": "b",
             "BOUND_ID": "x-L", "SIDE": "L", "LANE_NAME": "x", "x": 0.0, "y": 0.0},
            {"NODE_ID": "b", "PARENT_ID": "a", "CHILD_ID": "c",
             "BOUND_ID": "x-L", "SIDE": "L", "LANE_NAME": "x", "x": 1.0, "y": 0.0},
            {"NODE_ID": "c", "PARENT_ID": "b", "CHILD_ID": "",
             "BOUND_ID": "x-L", "SIDE": "L", "LANE_NAME": "x", "x": 2.0, "y": 0.0},
            {"NODE_ID": "d", "PARENT_ID": "", "CHILD_ID": "",
             "BOUND_ID": "x-L", "SIDE": "L", "LANE_NAME": "x", "x": 3.0, "y": 0.0}]
    _chains, issues = B.connect(rows)
    assert any(u"起点" in i or u"只走到" in i for i in issues), issues


def test_a_lane_with_one_side_cannot_produce_a_centre_line():
    rows = [{"NODE_ID": "a", "PARENT_ID": "", "CHILD_ID": "b",
             "BOUND_ID": "y-L", "SIDE": "L", "LANE_NAME": "y", "x": 0.0, "y": 0.0},
            {"NODE_ID": "b", "PARENT_ID": "a", "CHILD_ID": "",
             "BOUND_ID": "y-L", "SIDE": "L", "LANE_NAME": "y", "x": 1.0, "y": 0.0}]
    lines, issues = B.centre_lines(rows)
    assert not lines, lines
    assert any(u"只有一侧" in i for i in issues), issues


def test_the_derived_lines_are_written_as_the_lc_layer():
    """The contract that matters downstream: a layer the Bay Planner and the pose
    snap can read, one feature per aisle, with the connector's own field layout."""
    import tempfile

    from qgis.core import QgsVectorLayer

    from port_planner.core import convention as K

    qgis_app.ensure_app()
    target = os.path.join(tempfile.mkdtemp(prefix="lc-"), K.LANE_BASENAME + u".gpkg")
    lanes, issues = B.write_lc(_points(), target)
    assert not issues, issues
    layer = QgsVectorLayer(target + u"|layername=" +
                           os.path.splitext(os.path.basename(target))[0],
                           "LC", "ogr")
    assert layer.isValid(), target
    assert layer.featureCount() == 4, layer.featureCount()
    names = [f["LANE_NAME"] for f in layer.getFeatures()]
    assert sorted(names) == [u"A", u"B", u"C", u"D"], names
    for feature in layer.getFeatures():
        assert feature.geometry().isMultipart() is False
        assert len(feature.geometry().asPolyline()) >= 2
        assert feature["LEN_M"] > 0.0


def test_the_connector_button_takes_the_boundary_path_when_the_flag_is_on():
    """End to end through services.lane.connect: the same button, a different source
    for the geometry. The report must say the lines were DERIVED, or the operator has
    no way to tell which flow ran."""
    import tempfile

    from port_planner.core import convention as K
    from port_planner.services import lane as LANE
    from port_planner.services import store as STORE

    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="lane-")
    cfg = STORE.config()
    cfg.set("points_are_boundary", True)
    cfg.set("lanes", os.path.join(tmp, K.LANE_BASENAME + u".gpkg"))
    cfg.set("points", os.path.join(FIXTURE_DIR, u"boundary_points.gpkg"))
    rep = LANE.connect(cfg)
    assert not rep.errors, rep.errors
    text = u"\n".join(m for _l, m in rep.items)
    assert u"根据两侧边界推出来" in text, text
    assert u"通道 A" in text, text


def test_the_connected_boundaries_are_written_as_a_layer():
    """The survey's own product: the boundary lines, not just the midline derived
    from them. They are what a surveyor checks and what a corridor limit would use."""
    import tempfile

    from qgis.core import QgsVectorLayer

    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="bound-")
    target = os.path.join(tmp, u"lane_lines.gpkg")
    B.write_lc(_points(), target)
    count, path = B.write_lc.last_boundaries
    assert count == 8, count
    layer = QgsVectorLayer(path + u"|layername=" +
                           os.path.splitext(os.path.basename(path))[0],
                           "bounds", "ogr")
    assert layer.isValid(), path
    assert layer.featureCount() == 8
    ids = sorted(u"%s" % (f["BOUND_ID"],) for f in layer.getFeatures())
    assert ids == [u"A-L", u"A-R", u"B-L", u"B-R", u"C-L", u"C-R",
                   u"D-L", u"D-R"], ids
    for feature in layer.getFeatures():
        assert feature["LEN_M"] > 10.0
        assert feature["SIDE"] in (u"L", u"R")


def _six_lane_points():
    import importlib.util
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        u"tools", u"make_six_lane_fixture.py")
    spec = importlib.util.spec_from_file_location("make_six_lane_fixture", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, module.boundary_points()


def test_six_lanes_between_two_stacks_derive_on_the_3_5_m_grid():
    """A six-lane road shares its painted lines: the line between lane 2 and lane 3 is
    R of one and L of the other, so the survey tags it twice. The answer is known by
    construction -- six centre lines 3.5 m apart at x = 1.75 + 3.5k -- and that is
    what makes this case worth checking: get the pairing wrong and the lanes collapse
    or double up."""
    module, rows = _six_lane_points()
    lines, issues = B.centre_lines(rows)
    assert not issues, issues
    assert len(lines) == module.LANES, sorted(lines)
    for index in range(1, module.LANES + 1):
        line = lines[u"L%d" % index]
        expected = (index - 0.5) * module.LANE_W
        assert abs(line[0][0] - expected) < 0.2, (index, line[0], expected)
        assert abs(line[-1][0] - expected) < 0.2, (index, line[-1], expected)
        assert len(line) == 2, line            # straight: two points, no staircase
        assert abs(B.length(line) - module.LENGTH) < 1.0, B.length(line)
