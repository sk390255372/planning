# -*- coding: utf-8 -*-
"""输出图层与 ABI 打包。

两部分都跑在没有 DLL 的情况下：

  * 输出图层的 upsert 语义（按 GROUP_NO 替换、PATH_ID 递增、扫掠层带 GROUP_NO）；
  * 打包函数（环 -> double**、查询 -> PlanQuery）的形状与边界值。

真正调 DLL 的那一步在 test_plan_core.py 里，DLL 没编出来时整组跳过。
"""
from __future__ import print_function

import ctypes
import os
import shutil
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsApplication
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.core import convention as K
from port_planner.planner import abi
from port_planner.qgisio import output as OUT

_TMP = {"dir": None}


def _setup():
    qgis_app.ensure_app()
    if _TMP["dir"] is None:
        _TMP["dir"] = tempfile.mkdtemp(prefix="pp-out-")
    return _TMP["dir"]


def _record(group_no, length=10.0, n_points=3):
    return {
        u"GROUP_NO": group_no,
        u"SRC_OID": group_no + 100,
        u"PAIR_KEY": u"T1>R1#head",
        u"CODE_NO": 0,
        u"COST": length * 2.0,
        u"LEN_M": length,
        u"POINTS": n_points,
        u"NODES": 12345,
        u"ANYTIME": 0,
        "path": [(0.0, 0.0, 0.0), (length / 2.0, 0.0, 0.0),
                 (length, 0.0, 0.0)],
    }


def test_output_layer_is_created_once_and_reused():
    tmp = _setup()
    path = os.path.join(tmp, "forward_paths.gpkg")
    layer, created = OUT.ensure_output(path)
    assert created is True
    assert layer.isValid()
    names = [f.name() for f in layer.fields()]
    if names and names[0].lower() == "fid":
        names = names[1:]        # GPKG adds its own primary key
    assert names == [name for name, _k, _w in K.PATH_SCHEMA_FIELDS], names

    again, created_again = OUT.ensure_output(path)
    assert created_again is False
    assert again.fields().names() == layer.fields().names()


def test_paths_are_upserted_by_group_no():
    tmp = _setup()
    layer, _c = OUT.ensure_output(os.path.join(tmp, "paths_upsert.gpkg"))
    written, ids, deleted = OUT.upsert_paths(layer, [_record(1), _record(2)],
                                             run_id=u"run-a")
    assert (written, deleted) == (2, 0), (written, deleted)
    assert ids == [1, 2], ids
    assert layer.featureCount() == 2

    # Re-running group 1 replaces its row; group 2 must be untouched.
    written2, ids2, deleted2 = OUT.upsert_paths(layer, [_record(1, length=99.0)],
                                                run_id=u"run-b")
    assert deleted2 == 1, deleted2
    assert layer.featureCount() == 2
    rows = dict((int(r["GROUP_NO"]), r) for r in OUT.read_rows(layer))
    assert abs(float(rows[1]["LEN_M"]) - 99.0) < 1e-9, rows[1]["LEN_M"]
    assert rows[1]["RUN_ID"] == u"run-b"
    assert abs(float(rows[2]["LEN_M"]) - 10.0) < 1e-9, rows[2]["LEN_M"]
    assert ids2 and ids2[0] > 2, "PATH_ID must continue past the maximum in use"


def test_path_geometry_carries_every_vertex():
    tmp = _setup()
    layer, _c = OUT.ensure_output(os.path.join(tmp, "paths_geom.gpkg"))
    OUT.upsert_paths(layer, [_record(7, n_points=3)])
    feature = next(layer.getFeatures())
    geom = feature.geometry()
    assert geom is not None and not geom.isEmpty()
    assert geom.asPolyline()[-1].x() == 10.0


def test_sweep_layer_is_multipart_and_carries_group_no():
    tmp = _setup()
    path = os.path.join(tmp, "paths_sweep.gpkg")
    layer, sweep_path = OUT.ensure_sweep(path, K.SWEEP_VEHICLE_SUFFIX)
    assert sweep_path.endswith("_vehicle_sweep.gpkg"), sweep_path

    frames = [[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)],
              [(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0)]]
    n = OUT.upsert_sweeps(layer, [{"GROUP_NO": 3, "QUERY_ID": 3,
                                   "frames": frames}])
    assert n == 1, n
    feature = next(layer.getFeatures())
    assert int(feature[u"GROUP_NO"]) == 3
    assert feature.geometry().asMultiPolygon(), "two frames = two rings"

    # Re-running the same group replaces its row instead of stacking a second one.
    OUT.upsert_sweeps(layer, [{"GROUP_NO": 3, "QUERY_ID": 3, "frames": frames}])
    assert layer.featureCount() == 1, layer.featureCount()


def test_a_failed_plan_writes_no_geometry():
    tmp = _setup()
    layer, _c = OUT.ensure_output(os.path.join(tmp, "paths_empty.gpkg"))
    written, ids, _deleted = OUT.upsert_paths(
        layer, [{"GROUP_NO": 9, "STATUS": 3, "path": []}])
    assert written == 0 and ids == [], (written, ids)
    assert layer.featureCount() == 0


# ---------------------------------------------------------------------------
# ABI packing (no DLL needed)
# ---------------------------------------------------------------------------
def test_rings_pack_into_double_arrays():
    rings = [[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)],
             [(5.0, 5.0), (6.0, 5.0), (6.0, 6.0)]]
    xs, ys, counts, n, keepalive = __import__(
        "port_planner.planner.bridge", fromlist=["bridge"])._pack_rings(rings)
    assert n == 2, n
    assert counts[0] == 3 and counts[1] == 3
    assert abs(xs[1][2] - 6.0) < 1e-9
    assert abs(ys[0][1] - 0.0) < 1e-9
    assert len(keepalive) == 4, len(keepalive)


def test_degenerate_rings_are_dropped_at_pack_time():
    from port_planner.planner import bridge
    rings = [[], [(0.0, 0.0)], [(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)]]
    _xs, _ys, _counts, n, _ka = bridge._pack_rings(rings)
    assert n == 1, n


def test_queries_pack_and_a_missing_trailer_heading_becomes_nan():
    from port_planner.planner import bridge
    queries = [{"qid": 0, "sx": 1.0, "sy": 2.0, "sphi": 0.5, "stphi": None,
                "ex": 3.0, "ey": 4.0, "ephi": 1.5},
               {"qid": 7, "sx": 0.0, "sy": 0.0, "sphi": 0.0, "stphi": 0.25,
                "ex": 1.0, "ey": 1.0, "ephi": 0.0}]
    arr, n = bridge._pack_queries(queries)
    assert n == 2
    assert arr[0].query_id == 0 and arr[1].query_id == 7
    assert ctypes.sizeof(arr[0]) == 64
    assert arr[0].stphi != arr[0].stphi, "stphi None must become NaN"
    assert abs(arr[1].stphi - 0.25) < 1e-12


def test_loading_without_the_dll_explains_how_to_build_it():
    from port_planner.planner import abi as ABI
    missing = os.path.join(_setup(), "no_such_dll.dll")
    try:
        ABI.load(missing)
    except FileNotFoundError as exc:
        assert u"build_x64" in u"%s" % (exc,), exc
    else:
        raise AssertionError(u"a missing DLL must raise FileNotFoundError")


def test_a_shapefile_output_round_trips():
    """The default output is a SHAPEFILE now, so this exact path must work: create,
    upsert, re-read, delete. A DBF has a 10-character field limit and no
    null/empty distinction to speak of, and both bit the ArcMap build."""
    tmp = _setup()
    path = os.path.join(tmp, "forward_paths.shp")
    layer, created = OUT.ensure_output(path)
    assert created is True
    assert layer.isValid()

    written, ids, _deleted = OUT.upsert_paths(layer, [_record(1), _record(2)],
                                             run_id=u"shp-run")
    assert written == 2, written
    rows = OUT.read_rows(layer)
    assert len(rows) == 2, len(rows)
    by_group = dict((int(r["GROUP_NO"]), r) for r in rows)
    assert abs(float(by_group[1]["LEN_M"]) - 10.0) < 1e-6
    assert by_group[1]["RUN_ID"] == u"shp-run"
    assert int(by_group[2]["CODE_NO"]) == 0

    # replace one, keep the other
    OUT.upsert_paths(layer, [_record(1, length=42.0)], run_id=u"shp-run2")
    rows = OUT.read_rows(layer)
    assert len(rows) == 2, len(rows)
    by_group = dict((int(r["GROUP_NO"]), r) for r in rows)
    assert abs(float(by_group[1]["LEN_M"]) - 42.0) < 1e-6


def test_a_shapefile_sweep_layer_is_multipart():
    tmp = _setup()
    path = os.path.join(tmp, "forward_paths_shp_sweep.shp")
    layer, sweep_path = OUT.ensure_sweep(path, K.SWEEP_TRAILER_SUFFIX)
    assert sweep_path.endswith("_trailer_sweep.shp"), sweep_path
    frames = [[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)],
              [(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0)]]
    assert OUT.upsert_sweeps(layer, [{"GROUP_NO": 5, "QUERY_ID": 5,
                                      "frames": frames}]) == 1
    feature = next(layer.getFeatures())
    assert int(feature[u"GROUP_NO"]) == 5
    assert feature.geometry().asMultiPolygon()
