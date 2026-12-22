# -*- coding: utf-8 -*-
"""约束层: the FE with its sharp convex corners REPLACED by arcs.

THE THING THIS FILE PINS DOWN, ABOVE ALL
----------------------------------------
"把圆里的直角给删了". The first version copied the FE and dropped a separate circle
on each corner: collision-wise that is the same union, but the layer still
contained the sharp right angle (inside the copied polygon) with a circle drawn on
top of it. The operator sees it immediately and is right: the corner was decorated,
not removed.

So the default output is ONE polygon per FE polygon, with each sharp convex corner
cut out and an arc put in its place. These tests check the geometry, not the count:
no vertex may remain at an original corner, every arc point sits one radius away,
and the area grows by the discs that were merged in.

Fixtures are built on disk: ``build`` opens the FE by PATH, the way the operator's
project does.
"""
from __future__ import print_function

import math
import os
import shutil
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.qgisio import crs as CRS
from port_planner.qgisio import output as OUT
from port_planner.qgisio import write as WRITE
from port_planner.services import constraint as CONSTRAINT
from port_planner.services import store as STORE

_STATE = {"tmp": None}


def _setup():
    if _STATE["tmp"] is not None:
        return _STATE["tmp"]
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-con-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")

    here = os.path.dirname(os.path.abspath(__file__))
    baseline = os.path.join(os.path.dirname(os.path.dirname(here)), "baseline")
    if not os.path.isdir(baseline):
        baseline = os.path.join(os.path.dirname(os.path.dirname(
            os.path.dirname(here))), "qgis", "baseline")

    data = os.path.join(tmp, "data")
    os.makedirs(data)
    for suffix in (".shp", ".shx", ".dbf", ".prj", ".cpg"):
        source = os.path.join(baseline, "FE" + suffix)
        if os.path.exists(source):
            shutil.copy2(source, os.path.join(data, "FE" + suffix))

    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))
    STORE.reset_settings()
    CRS.ensure_project_crs()
    return tmp


def _use_fe(path):
    """Put this FE in the project (so its CRS assignment is found) and name it."""
    project = QgsProject.instance()
    layer = None
    for candidate in project.mapLayers().values():
        if os.path.normcase(os.path.abspath(candidate.source() or u"")) == \
                os.path.normcase(os.path.abspath(path)):
            layer = candidate
            break
    if layer is None:
        layer = QgsVectorLayer(path, os.path.basename(path), "ogr")
        project.addMapLayer(layer)
    layer.setCrs(CRS.local_metric_crs())
    # Settings live in the shared QgsProject, so a test that set cushion_style=disc
    # would otherwise leak into every test after it -- and the first symptom was a
    # "union" build quietly producing discs.
    STORE.reset_settings()
    cfg = STORE.config()
    cfg.set("out", os.path.join(_STATE["tmp"], "forward_paths.shp"))
    cfg.set("fe", path)
    return cfg


def _write_fe(name, wkt_list):
    tmp = _setup()
    path = os.path.join(tmp, name + ".gpkg")
    features = [(wkt, [u"f%d" % i]) for i, wkt in enumerate(wkt_list)]
    WRITE.create_feature_layer(path, name, u"polygon",
                               ((u"name", u"TEXT", 32),),
                               CRS.local_metric_crs(), features)
    return _use_fe(path)


def _square(x=0.0, y=0.0, size=20.0):
    return [(x, y), (x + size, y), (x + size, y + size), (x, y + size)]


def _strip_closing(ring):
    """GPKG round-trips keep the duplicate closing vertex; QGIS does not."""
    if len(ring) > 1 and ring[0] == ring[-1]:
        return ring[:-1]
    return ring


def _rings_of(feature):
    poly = feature.geometry().asPolygon()
    outer = _strip_closing([(p.x(), p.y()) for p in poly[0]])
    holes = [_strip_closing([(p.x(), p.y()) for p in ring])
             for ring in poly[1:]]
    return outer, holes


def _build(cfg, name, **overrides):
    for key, value in overrides.items():
        cfg.set(key, value)
    out = os.path.join(_STATE["tmp"], name + ".gpkg")
    rep = CONSTRAINT.build(cfg, out_path=out, set_as_fe=False)
    assert not rep.errors, rep.errors
    layer = OUT._existing(out, name)
    assert layer is not None and layer.isValid(), out
    return rep, layer


# ---------------------------------------------------------------------------
# Pure geometry
# ---------------------------------------------------------------------------
def test_a_square_has_exactly_four_convex_corners():
    assert len(CONSTRAINT._sharp_corners(_square(), ccw=True)) == 4


def test_a_concave_corner_is_not_cushioned():
    l_shape = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.0),
               (4.0, 4.0), (4.0, 10.0), (0.0, 10.0)]
    corners = CONSTRAINT._sharp_corners(l_shape, ccw=True)
    assert len(corners) == 5, corners
    assert (4.0, 4.0) not in corners


def test_winding_is_respected():
    clockwise = [(0.0, 0.0), (0.0, 10.0), (10.0, 10.0), (10.0, 0.0)]
    assert len(CONSTRAINT._sharp_corners(clockwise, ccw=False)) == 4


def test_a_sliver_edge_is_not_cushioned():
    sliver = [(0.0, 0.0), (0.2, 0.0), (0.2, 10.0), (0.0, 10.0)]
    tiny = [0]
    corners = CONSTRAINT._sharp_corners(sliver, ccw=True, min_edge_m=1.0,
                                        tiny=tiny)
    assert corners == [], corners
    assert tiny[0] == 4, tiny


def test_a_gentle_corner_follows_the_sharp_angle_setting():
    """The operator's 144 deg yard corner: sharp enough at 150, not at 120.

    Interior 144 deg at A -> the boundary turns 36 deg. With the old 120 threshold
    that corner was left sharp, and the operator reported it ("这个角没有圆形余量").
    Only A is measured: the triangle's other two corners are much sharper and are
    cushioned either way.
    """
    a, b, c = (0.0, 0.0), (10.0, 0.0), (-8.09, 5.88)   # 144 deg at A
    ring = [a, b, c]
    assert CONSTRAINT._signed_area(ring) > 0.0, "fixture must be CCW"
    assert abs(CONSTRAINT._turn_deg(c, a, b) - 36.0) < 0.5, \
        CONSTRAINT._turn_deg(c, a, b)

    def nearest_to_a(points):
        return min(math.hypot(x - a[0], y - a[1]) for x, y in points)

    old = CONSTRAINT._cushion_ring(ring, 0.5, 0.0, True, {}, sharp_deg=120.0)
    assert nearest_to_a(old) < 1e-6, "a 36 deg turn must stay a vertex at 120 deg"

    new = CONSTRAINT._cushion_ring(ring, 0.5, 0.0, True, {}, sharp_deg=150.0)
    assert 0.45 < nearest_to_a(new) < 0.55, nearest_to_a(new)


def test_a_small_obstacle_is_rounded_instead_of_left_sharp():
    """The head-lamppost: 0.87 x 0.67 m, so EVERY edge is below the old 1 m floor.

    All four of its 90 degree corners were dropped as "slivers" and it came out of
    the constraint layer as a sharp box, which is exactly what the operator saw.
    The arc radius scales to 45% of the edges; the corner is not skipped.
    """
    w, h = 0.87, 0.67
    ring = [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]
    tiny = [0]
    assert CONSTRAINT._sharp_corners(ring, True, min_edge_m=0.0,
                                     tiny=tiny) != [], "corners must be found"
    stats = {}
    rounded = CONSTRAINT._cushion_ring(ring, 0.5, 0.0, True, stats)
    assert len(rounded) > 4, rounded
    assert stats.get("corners") == 4, stats
    assert stats.get("tiny", 0) == 0, stats
    assert stats.get("shrunk") == 4, stats
    expected = 0.45 * h
    for corner in ring:
        near = min(math.hypot(x - corner[0], y - corner[1]) for x, y in rounded)
        assert abs(near - expected) < 0.02, (corner, near, expected)


def test_the_defaults_round_every_sharp_corner():
    """Pinned: both defaults were why the operator's corners were left sharp."""
    from port_planner.core import config as CFG
    assert CONSTRAINT.MIN_EDGE_M == 0.0, CONSTRAINT.MIN_EDGE_M
    assert CONSTRAINT.SHARP_DEG == 150.0, CONSTRAINT.SHARP_DEG
    assert float(CFG.DEFAULT_CONFIG["cushion_min_edge_m"]) == 0.0
    assert float(CFG.DEFAULT_CONFIG["cushion_sharp_deg"]) == 150.0


# ---------------------------------------------------------------------------
# The corner really is removed
# ---------------------------------------------------------------------------
def test_a_lamppost_sized_face_is_rounded_by_the_build():
    """End to end on the case the operator reported (0.87 x 0.67 m, all edges < 1 m)."""
    _setup()
    cfg = _write_fe("lamppost",
                    ["POLYGON ((0 0, 0.87 0, 0.87 0.67, 0 0.67, 0 0))"])
    _rep, layer = _build(cfg, "lamppost_rounded")
    assert layer.featureCount() == 1, layer.featureCount()
    ring, _holes = _rings_of(next(layer.getFeatures()))
    assert len(ring) > 4, ring
    near = min(math.hypot(x - 0.87, y - 0.0) for x, y in ring)
    assert 0.25 < near < 0.35, near


def test_a_corner_inside_another_face_gets_no_cushion():
    """The head-lamppost straddling the yard edge: only the TWO outside corners.

    Its two inside corners sit in space the yard already blocks, so a lobe there
    changes no collision result and only adds vertices -- the operator drew exactly
    two cushions by hand to say so.
    """
    _setup()
    cfg = _write_fe("buried", [
        "POLYGON ((0 0, 40 0, 40 40, 0 40, 0 0))",
        "POLYGON ((18 38, 22 38, 22 42, 18 42, 18 38))"])   # straddles y=40
    rep, layer = _build(cfg, "buried_kept")
    assert layer.featureCount() == 2, layer.featureCount()

    small = None
    for feature in layer.getFeatures():
        if feature.geometry().area() < 40.0:
            small = feature
    assert small is not None, "the 4x4 face is missing"
    ring, _holes = _rings_of(small)

    def nearest(corner):
        return min(math.hypot(x - corner[0], y - corner[1]) for x, y in ring)

    for corner in ((18.0, 42.0), (22.0, 42.0)):     # free space: rounded
        assert 0.45 < nearest(corner) < 0.55, (corner, nearest(corner))
    for corner in ((18.0, 38.0), (22.0, 38.0)):     # inside the yard: untouched
        assert nearest(corner) < 1e-6, (corner, nearest(corner))
    assert any(u"别的障碍面里面" in m for _l, m in rep.items), \
        [m for _l, m in rep.items]


def test_a_corner_inside_a_hole_is_still_rounded():
    """A hole is drivable, so a face standing in one has real, cushioned corners."""
    _setup()
    cfg = _write_fe("in_hole2", [
        "POLYGON ((0 0, 40 0, 40 40, 0 40, 0 0), (10 10, 30 10, 30 30, 10 30, 10 10))",
        "POLYGON ((14 14, 20 14, 20 20, 14 20, 14 14))"])
    _rep, layer = _build(cfg, "in_hole2_kept")
    assert layer.featureCount() == 2, layer.featureCount()
    small = None
    for feature in layer.getFeatures():
        if feature.geometry().area() < 100.0:
            small = feature
    assert small is not None
    ring, _holes = _rings_of(small)
    near = min(math.hypot(x - 14.0, y - 14.0) for x, y in ring)
    assert 0.45 < near < 0.55, near


def test_the_sharp_corner_is_gone_and_an_arc_took_its_place():
    _setup()
    cfg = _write_fe("square", ["POLYGON ((0 0, 20 0, 20 20, 0 20, 0 0))"])
    _rep, layer = _build(cfg, "square_rounded", cushion_m=0.5)

    assert layer.featureCount() == 1, layer.featureCount()
    ring, _holes = _rings_of(next(layer.getFeatures()))
    assert len(ring) > 4, "an arc must have been inserted"

    for corner in _square():
        nearest = min(math.hypot(x - corner[0], y - corner[1]) for x, y in ring)
        # The corner vertex is gone: nothing is closer than the arc, and the arc
        # itself sits exactly one radius away. (Distance to the OPPOSITE corner is
        # 28 m and says nothing -- the first version of this test measured that by
        # mistake and failed on correct geometry.)
        assert nearest > 0.45, (
            u"a vertex is still sitting at the corner %r (nearest %.3f)"
            % (corner, nearest))
        assert nearest < 0.55, (
            u"the arc is not at the requested radius: nearest %.3f" % nearest)

    area = next(layer.getFeatures()).geometry().area()
    assert area > 400.0, area


def test_no_arc_is_left_inside_the_face():
    """THE requirement, stated as an invariant: the part of a cushion that overlaps
    the FE must be gone. Only the outside arc may remain, and its endpoints sit ON
    the boundary (they are the tangent points)."""
    _setup()
    cfg = _write_fe("inside_check",
                    ["POLYGON ((0 0, 20 0, 20 20, 0 20, 0 0))"])
    rep, layer = _build(cfg, "inside_rounded", cushion_m=0.5)
    ring, _holes = _rings_of(next(layer.getFeatures()))
    square = _square()
    for point in ring:
        distance = CONSTRAINT._distance_to_ring(point, square)
        if CONSTRAINT._point_in_ring(point, square):
            assert distance <= 1e-6, (
                u"vertex %r is strictly inside the face (%.6f from the boundary)"
                % (point, distance))
    assert CONSTRAINT.vertices_inside(ring, square) == 0
    assert any(u"自检" in m for _l, m in rep.items), [m for _l, m in rep.items]


def test_the_rounded_ring_keeps_its_winding_and_closes():
    _setup()
    cfg = _write_fe("square2", ["POLYGON ((0 0, 20 0, 20 20, 0 20, 0 0))"])
    _rep, layer = _build(cfg, "square_rounded2", cushion_m=0.5)
    ring, _holes = _rings_of(next(layer.getFeatures()))
    signed = sum(ring[i][0] * ring[(i + 1) % len(ring)][1] -
                 ring[(i + 1) % len(ring)][0] * ring[i][1]
                 for i in range(len(ring)))
    assert signed > 0, "the winding must not flip"


def test_a_hole_is_kept_but_its_corners_are_not_cushioned():
    """A hole's corner is a CONCAVE corner of the polygon: rounding it would eat
    the drivable area inside the hole."""
    _setup()
    cfg = _write_fe("with_hole", [
        "POLYGON ((0 0, 20 0, 20 20, 0 20, 0 0), (5 5, 15 5, 15 15, 5 15, 5 5))"])
    _rep, layer = _build(cfg, "hole_kept", cushion_m=0.5)

    assert layer.featureCount() == 1
    _ring, holes = _rings_of(next(layer.getFeatures()))
    assert len(holes) == 1, holes
    assert len(holes[0]) == 4, holes[0]
    assert (5.0, 5.0) in holes[0], holes[0]


def test_the_min_edge_setting_changes_the_result_and_zero_means_no_filter():
    _setup()
    cfg = _write_fe("sliver", ["POLYGON ((0 0, 0.3 0, 0.3 10, 0 10, 0 0))"])

    _rep, tightened = _build(cfg, "sliver_tight", cushion_min_edge_m=1.0)
    tight_ring, _h = _rings_of(next(tightened.getFeatures()))
    assert len(tight_ring) == 4, tight_ring

    _rep, loose = _build(cfg, "sliver_loose", cushion_min_edge_m=0.0)
    loose_ring, _h = _rings_of(next(loose.getFeatures()))
    assert len(loose_ring) > 4, loose_ring


def test_the_radius_setting_is_honoured():
    _setup()
    cfg = _write_fe("square3", ["POLYGON ((0 0, 20 0, 20 20, 0 20, 0 0))"])
    _rep, layer = _build(cfg, "square_big", cushion_m=1.5)
    ring, _holes = _rings_of(next(layer.getFeatures()))
    corner = _square()[0]
    nearest = min(math.hypot(x - corner[0], y - corner[1]) for x, y in ring)
    assert 1.4 < nearest < 1.6, nearest


# ---------------------------------------------------------------------------
# Idempotence and the old style
# ---------------------------------------------------------------------------
def test_building_on_top_of_a_rounded_layer_is_refused():
    _setup()
    cfg = _write_fe("square4", ["POLYGON ((0 0, 20 0, 20 20, 0 20, 0 0))"])
    out = os.path.join(_STATE["tmp"], "rounded_once.gpkg")
    rep = CONSTRAINT.build(cfg, out_path=out, set_as_fe=True)
    assert not rep.errors, rep.errors
    again = CONSTRAINT.build(cfg, out_path=out, set_as_fe=False)
    assert again.errors, "rounding a rounded layer would compound the arcs"
    assert any(u"约束层" in m for m in again.errors), again.errors


def test_the_disc_style_still_works_and_dedupes_shared_corners():
    _setup()
    cfg = _write_fe("twins", [
        "POLYGON ((0 0, 10 0, 10 10, 0 10, 0 0))",
        "POLYGON ((10 0, 20 0, 20 10, 10 10, 10 0))"])
    _rep, layer = _build(cfg, "twins_disc", cushion_style=u"disc")

    index = layer.fields().lookupField(u"SOURCE")
    cushions = []
    for feature in layer.getFeatures():
        if u"%s" % (feature[index],) != u"cushion":
            continue
        poly = feature.geometry().asPolygon()
        pts = [(p.x(), p.y()) for p in poly[0]]
        cushions.append((round(sum(p[0] for p in pts) / len(pts), 6),
                         round(sum(p[1] for p in pts) / len(pts), 6)))
    assert cushions, "the disc style must still place cushions"
    assert len(cushions) == len(set(cushions)), cushions


# ---------------------------------------------------------------------------
# The real data
# ---------------------------------------------------------------------------
def test_the_real_fe_produces_one_rounded_polygon_per_face():
    _setup()
    cfg = _use_fe(os.path.join(_STATE["tmp"], "data", "FE.shp"))
    _rep, layer = _build(cfg, "real_rounded")
    # 95 faces minus the ones covered by a bigger face (see the report line)
    assert 60 <= layer.featureCount() <= 85, layer.featureCount()
    # Not every face has a sharp corner (some are already obtuse), so check the
    # layer: at least one face must have gained arc vertices.
    rounded = 0
    for feature in layer.getFeatures():
        outer, _holes = _rings_of(feature)
        if len(outer) > 4:
            rounded += 1
    # Measured on this data: 49 of 95 faces have at least one corner sharp enough
    # to round. The rest are long strips whose corners are obtuse, or whose short
    # edges are below the 1 m floor -- both are correctly left alone.
    assert rounded > 30, (rounded, layer.featureCount())


def test_a_face_inside_another_face_is_dropped():
    """The Wanhai export carries small 0.3 m2 faces inside 13,000 m2 blocks: hitting
    them is hitting the block. They cost time in every collision test and show up as
    a stray rectangle inside a face in the constraint layer."""
    _setup()
    cfg = _write_fe("nested", [
        "POLYGON ((0 0, 40 0, 40 40, 0 40, 0 0))",
        "POLYGON ((10 10, 10.6 10, 10.6 10.6, 10 10.6, 10 10))"])
    rep, layer = _build(cfg, "nested_dropped")
    assert layer.featureCount() == 1, layer.featureCount()
    assert any(u"冗余面" in m for _l, m in rep.items), \
        [m for _l, m in rep.items]


def test_a_face_inside_a_hole_is_kept():
    """The hole is DRIVABLE, so a face standing in it is a real obstacle."""
    _setup()
    cfg = _write_fe("in_hole", [
        "POLYGON ((0 0, 40 0, 40 40, 0 40, 0 0), (10 10, 30 10, 30 30, 10 30, 10 10))",
        "POLYGON ((15 15, 15.6 15, 15.6 15.6, 15 15.6, 15 15))"])
    _rep, layer = _build(cfg, "in_hole_kept")
    assert layer.featureCount() == 2, layer.featureCount()


def test_dropping_contained_faces_can_be_switched_off():
    _setup()
    cfg = _write_fe("nested2", [
        "POLYGON ((0 0, 40 0, 40 40, 0 40, 0 0))",
        "POLYGON ((10 10, 10.6 10, 10.6 10.6, 10 10.6, 10 10))"])
    _rep, layer = _build(cfg, "nested_kept", drop_contained=False)
    assert layer.featureCount() == 2, layer.featureCount()
