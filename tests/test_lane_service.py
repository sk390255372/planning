# -*- coding: utf-8 -*-
"""车道线连接器: survey points to lane lines, then read back as lanes.

The point of this test is the SEAM, not the graph walk (that is test_core_lane):
the layer the connector writes must be the layer the 入栏规划器 discovers as
"车道" -- by its fields, with LANE_NAME populated. If that seam breaks, the two
toolbars stop talking and the failure looks like "找不到车道图层".

The fixture is qgis/fixtures/BAY/lane_points.shp: 176 surveyed points with
NODE_ID / PARENT_ID / CHILD_ID / LANE_NAME, the same shape the crew fills in.
"""
from __future__ import print_function

import os
import shutil
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.core import convention as K
from port_planner.qgisio import crs as CRS
from port_planner.qgisio import layers as LAYERS
from port_planner.qgisio import read as READ
from port_planner.services import lane as LANE_SERVICE
from port_planner.services import store as STORE

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
FIXTURES = os.path.join(os.path.dirname(PLUGIN), "fixtures", "BAY")
if not os.path.isdir(FIXTURES):                       # pragma: no cover
    FIXTURES = os.path.join(os.path.dirname(os.path.dirname(PLUGIN)),
                            "qgis", "fixtures", "BAY")

_STATE = {"tmp": None, "points": None}


def _setup():
    if _STATE["tmp"] is not None:
        return _STATE["tmp"]
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-lane-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")

    data = os.path.join(tmp, "data")
    os.makedirs(data)
    for suffix in (".shp", ".shx", ".dbf", ".prj", ".cpg"):
        source = os.path.join(FIXTURES, "lane_points" + suffix)
        if os.path.exists(source):
            shutil.copy2(source, os.path.join(data, "lane_points" + suffix))
    _STATE["points"] = os.path.join(data, "lane_points.shp")

    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "t.qgz"))
    layer = QgsVectorLayer(_STATE["points"], u"采集点", "ogr")
    assert layer.isValid(), _STATE["points"]
    project.addMapLayer(layer)
    CRS.ensure_project_crs()
    return tmp


def _cfg(points=u""):
    """A config with the connector's keys RESET.

    Settings live in the project, and the project outlives a single test, so
    without this a test that points the connector at a synthetic layer leaves the
    next test reading it -- and the next test then fails for a reason that has
    nothing to do with what it checks.
    """
    cfg = STORE.config()
    cfg.set("strict", False)
    cfg.set("points", points)
    return cfg


# ---------------------------------------------------------------------------
def test_the_fixture_points_are_discovered():
    _setup()
    layer, problem = LANE_SERVICE.points_layer(_cfg())
    assert problem is None, problem
    assert layer is not None
    points = READ.read_points_attrs(layer)
    assert len(points) == 176, len(points)
    assert all(p["NODE_ID"] for p in points)


def test_validate_is_a_dry_run():
    tmp = _setup()
    before = set(os.listdir(tmp))
    rep = LANE_SERVICE.validate(_cfg())
    assert not rep.errors, rep.errors
    joined = u"\n".join(m for _l, m in rep.items)
    assert u"采集点" in joined and u"将生成车道线" in joined, joined
    assert set(os.listdir(tmp)) == before, "validate must not write anything"


def test_connect_writes_a_lane_layer_with_the_convention_fields():
    _setup()
    cfg = _cfg()
    out = os.path.join(_STATE["tmp"], "lane_lines.gpkg")
    rep = LANE_SERVICE.connect(cfg, out_path=out)
    assert not rep.errors, rep.errors
    assert os.path.exists(out), out

    layer = LAYERS.load(out) if hasattr(LAYERS, "load") else None
    if layer is None or not layer.isValid():
        from port_planner.qgisio import write as WRITE
        layer = WRITE.open_layer(out, "lane_lines", "lane_lines")
    assert layer is not None and layer.isValid()

    names = [f.name().upper() for f in layer.fields()]
    for name, _kind, _width in K.LANE_OUT_FIELDS:
        assert name in names, (name, names)
    assert READ.count(layer) == 16, READ.count(layer)

    lanes = READ.read_lanes(layer)
    assert len(lanes) == 16, len(lanes)
    assert all(code for code in lanes), sorted(lanes)[:5]


def test_the_written_layer_is_what_the_bay_planner_looks_for():
    """发现规则要求：线几何 + LANE_NAME。两边对不上就是"找不到车道图层"。"""
    _setup()
    out = os.path.join(_STATE["tmp"], "lane_lines_discovery.gpkg")
    rep = LANE_SERVICE.connect(_cfg(), out_path=out)
    assert not rep.errors, rep.errors

    from port_planner.qgisio import write as WRITE
    layer = WRITE.open_layer(out, "lane_lines_discovery", "lane_lines")
    assert layer is not None and layer.isValid()

    found, why = LAYERS.find(LAYERS.ROLE_LANES)
    assert found is not None, why
    assert LAYERS.geom_kind(found) == u"line", LAYERS.geom_kind(found)
    assert u"LANE_NAME" in LAYERS.field_names(found)


def test_strict_mode_refuses_the_asymmetric_links():
    """A one-sided link is a warning by default and an error under strict.

    The BAY fixture is clean, so the asymmetric pair is built here: N1 declares a
    child, N2 declares no parent. By default that still connects (the graph is the
    union of both directions); strict must refuse to write anything, because a
    half-tagged network is how a lane quietly ends up with no successor.
    """
    tmp = _setup()
    from port_planner.qgisio import write as WRITE

    path = os.path.join(tmp, "asym.gpkg")
    fields = ((u"NODE_ID", u"TEXT", 32), (u"PARENT_ID", u"TEXT", 32),
              (u"CHILD_ID", u"TEXT", 32), (u"LANE_NAME", u"TEXT", 64),
              (u"KIND", u"TEXT", 32))
    features = [("POINT (0 0)", [u"N1", u"", u"N2", u"R1", u"lane"]),
                ("POINT (10 0)", [u"N2", u"", u"", u"R1", u"lane"])]
    WRITE.create_feature_layer(path, "asym", u"point", fields,
                               CRS.local_metric_crs(), features)

    cfg = _cfg(path)
    out = os.path.join(tmp, "asym_lanes.gpkg")

    lenient = LANE_SERVICE.connect(cfg, out_path=out)
    assert not lenient.errors, lenient.errors
    assert any(u"单向" in m or u"PARENT_ID" in m for m in lenient.warnings), \
        lenient.warnings
    assert os.path.exists(out)

    cfg.set("strict", True)
    out2 = os.path.join(tmp, "asym_lanes_strict.gpkg")
    strict = LANE_SERVICE.connect(cfg, out_path=out2)
    assert strict.errors, "strict mode must refuse a half-tagged network"
    assert not os.path.exists(out2), "nothing may be written when it refuses"


def test_connect_without_points_is_an_error_not_a_crash():
    _setup()
    project = QgsProject.instance()
    hidden = []
    for layer in list(project.mapLayers().values()):
        if u"NODE_ID" in LAYERS.field_names(layer):
            hidden.append(layer)
            project.removeMapLayer(layer.id())
    # removeMapLayer deletes the layer, so restore by re-adding the file
    try:
        cfg = STORE.config()
        cfg.set("points", u"")
        rep = LANE_SERVICE.connect(cfg, out_path=os.path.join(_STATE["tmp"], "x.gpkg"))
        assert rep.errors
        assert any(u"采集点" in m for m in rep.errors), rep.errors
    finally:
        from qgis.core import QgsVectorLayer
        layer = QgsVectorLayer(_STATE["points"], u"采集点", "ogr")
        if layer.isValid():
            project.addMapLayer(layer)
