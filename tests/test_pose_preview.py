# -*- coding: utf-8 -*-
"""位姿预检: the boxes must be the SAME boxes the planner collides.

WHY THIS FILE EXISTS
--------------------
The preview is only useful if it agrees with the planner. A preview that drew a
slightly different rectangle would send the operator hunting for a bug in their
drawing when the fault was here -- worse than no preview at all.

So the tests do three things:

1. pin the derived dimensions against the PlannerParams numbers in
   ``planner_core.h`` (front / rear / half-width, hinge, fold);
2. check the coloured layer marks the colliding body and only that one;
3. when the DLL is built, cross-examine it: ask the DLL whether the rig collides
   at a pose (a zero-length query returns code 1 for that), and assert the Python
   box test reaches the same verdict. That is the only test that can catch the
   preview drifting away from the planner.
"""
from __future__ import print_function

import math
import os

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsApplication, QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.qgisio import crs as CRS
from port_planner.qgisio import write as WRITE
from port_planner.services import pose_preview as PREVIEW
from port_planner.services import store as STORE

_STATE = {"tmp": None}


def _setup():
    if _STATE["tmp"] is not None:
        return _STATE["tmp"]
    qgis_app.ensure_app()
    tmp = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                       "_tmp_preview")
    import tempfile
    tmp = tempfile.mkdtemp(prefix="pp-pv-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))
    STORE.reset_settings()
    CRS.ensure_project_crs()
    return tmp


def _wall_fe(top=3.0, bottom=9.0):
    """A 100 m wall; the drivable side is y < top."""
    tmp = _setup()
    path = os.path.join(tmp, "wall.gpkg")
    wkt = (u"POLYGON ((-50 %f, 50 %f, 50 %f, -50 %f, -50 %f))"
           % (top, top, bottom, bottom, top))
    WRITE.create_feature_layer(path, "FE", u"polygon",
                               ((u"name", u"TEXT", 32),),
                               CRS.local_metric_crs(), [(wkt, [u"wall"])])
    layer = QgsVectorLayer(path + u"|layername=FE", "FE", "ogr")
    layer.setCrs(CRS.local_metric_crs())
    QgsProject.instance().addMapLayer(layer)
    cfg = STORE.config()
    cfg.set("fe", path + u"|layername=FE")
    # every test starts from an empty queue AND without a preview layer: both live
    # beside/inside the shared project and would otherwise leak across tests
    STORE.ledger(cfg).purge(only_generated=False)
    project = QgsProject.instance()
    for layer in list(project.mapLayers().values()):
        if layer.customProperty(u"port_planner_preview"):
            project.removeMapLayer(layer.id())
    return cfg


# ---------------------------------------------------------------------------
# The constants mirror PlannerParams
# ---------------------------------------------------------------------------
def test_the_tractor_box_matches_the_dll_constants():
    corners = PREVIEW.tractor_box((0.0, 0.0, 0.0))
    xs = [x for x, _y in corners]
    ys = [y for _x, y in corners]
    # WH geometry: front = 6.369 - 0.932 + 0.20 = 5.637 ;
    # rear = 0.932 + 0.20 = 1.132
    assert abs(max(xs) - 5.637) < 1e-9, max(xs)
    assert abs(min(xs) + 1.132) < 1e-9, min(xs)
    # half width = 2.80 / 2 + 0.20 = 1.60
    assert abs(max(ys) - 1.60) < 1e-9, max(ys)
    assert abs(min(ys) + 1.60) < 1e-9, min(ys)


def test_the_trailer_box_matches_the_dll_constants():
    # trailer aligned behind: centre is (d1 - L1) = 0.459 - 9.83 = -9.371
    centre = PREVIEW.trailer_pose((0.0, 0.0, 0.0))
    assert abs(centre[0] + 9.371) < 1e-9, centre
    corners = PREVIEW.trailer_box((0.0, 0.0, 0.0))
    xs = [x for x, _y in corners]
    # front = 14.136 - 3.45 + 0.20 = 10.886 -> 10.886 - 9.371 = 1.515
    assert abs(max(xs) - 1.515) < 1e-9, max(xs)
    # rear = 3.45 + 0.20 = 3.65 -> -9.371 - 3.65 = -13.021
    assert abs(min(xs) + 13.021) < 1e-6, min(xs)
    assert abs(max(y for _x, y in corners) - 1.56) < 1e-9


def test_a_folded_trailer_swings_to_the_given_heading():
    pose = (0.0, 0.0, 0.0)
    straight = PREVIEW.trailer_box(pose, 0.0)
    folded = PREVIEW.trailer_box(pose, math.radians(45.0))
    assert straight != folded
    assert abs(PREVIEW.fold_deg(pose, math.radians(45.0)) - 45.0) < 1e-6
    assert PREVIEW.fold_deg(pose, None) == 0.0


# ---------------------------------------------------------------------------
# The layer colours what collides
# ---------------------------------------------------------------------------
def test_a_goal_driven_into_a_wall_is_marked_red():
    _setup()
    cfg = _wall_fe()
    ledger = STORE.ledger(cfg)
    ledger.add_group([-40.0, 0.0, 0.0], [0.0, 0.0, math.radians(90.0)])

    rep, layer = PREVIEW.check(cfg)
    assert layer is not None, rep.errors
    rows = list(layer.getFeatures())
    assert len(rows) == 4, len(rows)         # start/goal x tractor/trailer
    hit = [(f[u"WHICH"], f[u"BODY"]) for f in rows if int(f[u"COLLIDES"]) == 1]
    assert hit == [(u"终点", u"车头")], hit
    assert any(u"撞了" in m for _l, m in rep.items), [m for _l, m in rep.items]


def test_a_pose_parallel_to_the_wall_is_all_green():
    _setup()
    cfg = _wall_fe()
    ledger = STORE.ledger(cfg)
    ledger.add_group([-40.0, -20.0, 0.0], [0.0, -20.0, 0.0])

    rep, layer = PREVIEW.check(cfg)
    assert layer is not None, rep.errors
    assert all(int(f[u"COLLIDES"]) == 0 for f in layer.getFeatures())
    assert any(u"放得下" in m for _l, m in rep.items), [m for _l, m in rep.items]


def test_the_preview_uses_the_project_crs_and_a_readable_style():
    _setup()
    cfg = _wall_fe()
    ledger = STORE.ledger(cfg)
    ledger.add_group([-40.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    _rep, layer = PREVIEW.check(cfg)
    assert layer.crs().authid() == QgsProject.instance().crs().authid()
    assert layer.renderer() is not None
    assert layer.name() == u"位姿预检"


# ---------------------------------------------------------------------------
# The preview against the DLL itself
# ---------------------------------------------------------------------------
def test_the_python_box_agrees_with_the_dll():
    """The only test that can catch the preview drifting from the planner."""
    _setup()
    cfg = _wall_fe()
    from port_planner.planner import abi as ABI
    from port_planner.planner import bridge as BRIDGE
    from port_planner.planner import tuning as TUNING
    from port_planner.services import plan as PLAN

    if not os.path.isfile(ABI.default_dll_path()):
        raise SkipTest(u"DLL 还没编译")

    rings, _fe, problem = PLAN.obstacles(cfg)
    assert problem is None, problem
    core = BRIDGE.Core()
    tuning = TUNING.build(cfg)
    dll_rows, py_rows = [], []

    for degrees in (0.0, 45.0, 60.0, 90.0):
        pose = (0.0, 0.0, math.radians(degrees))
        # zero-length query: the DLL only checks the start pose, which is what we
        # want to compare
        query = {"qid": 0, "sx": pose[0], "sy": pose[1], "sphi": pose[2],
                 "stphi": None, "ex": pose[0], "ey": pose[1], "ephi": pose[2]}
        code = int((core.plan([query], rings, tuning, chunk=None).get(0)
                    or {}).get("code") or 0)
        dll_rows.append(code == ABI.CODE_START_COLLIDES)

        overlap_t, _ = PREVIEW._overlap(PREVIEW._geometry(
            PREVIEW.tractor_box(pose)), rings)
        overlap_r, _ = PREVIEW._overlap(PREVIEW._geometry(
            PREVIEW.trailer_box(pose)), rings)
        py_rows.append((overlap_t + overlap_r) > 1e-6)

    assert dll_rows == py_rows, list(zip(dll_rows, py_rows))


def test_only_one_preview_layer_however_many_times_you_click():
    """Every click used to ADD another 位姿预检 layer; the operator ends up with a
    stack of stale copies and no idea which one is current."""
    from qgis.core import QgsProject
    _setup()
    cfg = _wall_fe()
    ledger = STORE.ledger(cfg)
    ledger.add_group([-40.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    for _ in range(3):
        PREVIEW.check(cfg)
    names = [layer.name() for layer in QgsProject.instance().mapLayers().values()]
    assert names.count(u"位姿预检") == 1, names


def test_deleting_a_group_clears_its_boxes():
    """The preview is a VIEW of the queue: delete the group, its boxes must go."""
    _setup()
    cfg = _wall_fe()
    ledger = STORE.ledger(cfg)
    ledger.add_group([-40.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    ledger.add_group([-40.0, -20.0, 0.0], [0.0, -20.0, 0.0])
    _rep, layer = PREVIEW.check(cfg)
    assert len(list(layer.getFeatures())) == 8, len(list(layer.getFeatures()))

    ledger.delete([2])
    info = PREVIEW.refresh(cfg)
    assert info is not None and info["groups"] == 1, info
    rows = list(layer.getFeatures())
    assert len(rows) == 4, len(rows)
    assert all(int(f[u"GROUP_NO"]) == 1 for f in rows)


def test_purging_everything_empties_the_preview():
    _setup()
    cfg = _wall_fe()
    ledger = STORE.ledger(cfg)
    ledger.add_group([-40.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    _rep, layer = PREVIEW.check(cfg)
    ledger.purge(only_generated=False)
    info = PREVIEW.refresh(cfg)
    assert info == {"boxes": 0, "collides": 0, "groups": 0}, info
    assert len(list(layer.getFeatures())) == 0


def test_refresh_without_a_preview_layer_is_harmless():
    _setup()
    cfg = _wall_fe()
    STORE.ledger(cfg).add_group([-40.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    assert PREVIEW.refresh(cfg) is None
