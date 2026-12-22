# -*- coding: utf-8 -*-
"""Which layer is the FE -- and WHY that one.

THE BUG THIS FILE EXISTS FOR
---------------------------
The operator selected FE in 设置, pressed 约束层, and the layer came out built on OB.
Nothing in the output said which layer had been read, so there was no way to answer
it from the tool.

Two real defects behind it:

1. When the setting was empty (never applied, or cleared by a reset) discovery took
   the FIRST polygon layer in the legend -- and OB sits above FE, so it silently
   planned against the wrong obstacle set.
2. The report named neither the layer nor where the choice came from.

Discovery now prefers a layer whose NAME says FE, and every report says where the
FE came from: "设置里指定" or "自动发现（...）".
"""
from __future__ import print_function

import os
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.qgisio import crs as CRS
from port_planner.services import plan as PLAN
from port_planner.services import store as STORE

_STATE = {"tmp": None}


def _setup():
    if _STATE["tmp"] is not None:
        return _STATE["tmp"]
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-fe-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))
    STORE.reset_settings()
    CRS.ensure_project_crs()
    return tmp


def _polygon(name, wkt):
    tmp = _setup()
    from port_planner.qgisio import write as WRITE
    path = os.path.join(tmp, name + ".gpkg")
    if not os.path.exists(path):
        WRITE.create_feature_layer(path, name, u"polygon",
                                   ((u"name", u"TEXT", 32),),
                                   CRS.local_metric_crs(),
                                   [(wkt, [u"a"])])
    layer = QgsVectorLayer(path + u"|layername=" + name, name, "ogr")
    layer.setCrs(CRS.local_metric_crs())
    QgsProject.instance().addMapLayer(layer)
    return layer


def _square(size=20.0):
    return (u"POLYGON ((0 0, %d 0, %d %d, 0 %d, 0 0))"
            % (size, size, size, size))


def test_discovery_prefers_a_layer_named_fe_over_the_first_polygon():
    """OB above FE in the legend must not make OB the FE."""
    _setup()
    _polygon("OB", _square(30.0))
    _polygon("FE", _square(20.0))
    cfg = STORE.config()
    cfg.set("fe", u"")

    layer, problem = PLAN.fe_layer(cfg)
    assert problem is None, problem
    assert layer.name() == u"FE", layer.name()


def test_the_report_says_the_fe_was_discovered():
    _setup()
    cfg = STORE.config()
    cfg.set("fe", u"")
    layer, _problem = PLAN.fe_layer(cfg)
    origin = PLAN.fe_origin(cfg, layer)
    assert u"自动发现" in origin, origin


def test_the_report_says_the_fe_was_configured():
    _setup()
    fe = _polygon("FE", _square(20.0))
    cfg = STORE.config()
    cfg.set("fe", fe.source())
    layer, _problem = PLAN.fe_layer(cfg)
    assert layer.name() == u"FE"
    assert PLAN.fe_origin(cfg, layer) == u"设置里指定"


def test_a_configured_fe_beats_a_better_named_one():
    """An explicit choice is never overruled by the name heuristic."""
    _setup()
    ob = _polygon("OB", _square(30.0))
    _polygon("FE", _square(20.0))
    cfg = STORE.config()
    cfg.set("fe", ob.source())
    layer, _problem = PLAN.fe_layer(cfg)
    assert layer.name() == u"OB", layer.name()
    assert PLAN.fe_origin(cfg, layer) == u"设置里指定"


def test_a_broken_configured_path_falls_back_and_says_so():
    _setup()
    _polygon("FE", _square(20.0))
    cfg = STORE.config()
    cfg.set("fe", os.path.join(_STATE["tmp"], "gone.shp"))
    layer, problem = PLAN.fe_layer(cfg)
    assert problem is None, problem
    assert layer.name() == u"FE"
    assert u"退回自动发现" in PLAN.fe_origin(cfg, layer)


def test_a_gpkg_source_with_a_layername_suffix_is_honoured():
    """THE bug. layer.source() for a GeoPackage is "file.gpkg|layername=x", and
    os.path.exists() rejects that string -- so the configured FE was ignored and
    discovery ran instead, picking OB because it sits higher in the legend."""
    _setup()
    ob = _polygon("OB", _square(30.0))
    _polygon("FE", _square(20.0))
    assert u"|layername=" in ob.source(), ob.source()

    cfg = STORE.config()
    cfg.set("fe", ob.source())          # exactly what the settings dialog writes
    layer, problem = PLAN.fe_layer(cfg)
    assert problem is None, problem
    assert layer.name() == u"OB", layer.name()
    assert PLAN.fe_origin(cfg, layer) == u"设置里指定"


def test_the_name_hints_cover_the_real_layer_names():
    assert PLAN._looks_like_fe(u"FE")
    assert PLAN._looks_like_fe(u"fe_obstacles")
    assert PLAN._looks_like_fe(u"围栏")
    assert not PLAN._looks_like_fe(u"OB")
    assert not PLAN._looks_like_fe(u"GM")
