# -*- coding: utf-8 -*-
"""Parity against the frozen ArcMap baseline, on the REAL Wanhai subset.

Run under the QGIS Python (the only interpreter with qgis.core); skipped
elsewhere. This is acceptance A2: the ported convention must derive exactly the
manoeuvres the ArcMap build recorded, from the same four files, with no manual
intervention.

Baseline (frozen in qgis/baseline/, see the plan's section 9):
    lane_lines.shp   960 lanes, LANE_NAME populated
    bay_points.shp  1071 bay points, ROW/SEQ/HEADING/LANE_CODE
    lane_links.dbf   418 link rows, every OUT_IDS filled
    FE.shp            95 obstacle polygons
    groups_db496ff633.json   20 groups the ArcMap Bay Planner derived and wrote
"""
from __future__ import print_function

import json
import os

from port_planner.core._skip import SkipTest

import qgis_app

BASELINE = os.path.join(os.environ.get("PLUGIN_WORKSPACE", u""), "qgis",
                        "baseline")
if not os.path.isdir(BASELINE):                       # pragma: no cover
    _here = os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.dirname(os.path.abspath(__file__)))))
    BASELINE = os.path.join(_here, "qgis", "baseline")

#: Importing qgis.core FAILS under any interpreter that is not the QGIS one, and
#: a module that raises on import is reported as an error by every runner (and by
#: a plain import in a REPL). So the failure is recorded and turned into a Skip at
#: TEST time instead, which is where a skip belongs.
_QGIS_ERROR = None
try:
    from qgis.core import (Qgis, QgsApplication, QgsCoordinateReferenceSystem)
except ImportError as exc:                            # pragma: no cover
    _QGIS_ERROR = exc
    Qgis = QgsApplication = QgsCoordinateReferenceSystem = None

_app = None


def _ensure_app():
    """Skip (not fail) when qgis is absent; start an offscreen app otherwise."""
    if _QGIS_ERROR is not None:
        raise SkipTest(u"需要 QGIS Python：%s" % _QGIS_ERROR)
    global _app
    if QgsApplication.instance() is None:
        QgsApplication.setPrefixPath(os.environ.get("QGIS_PREFIX_PATH", u""), True)
        _app = QgsApplication([], False)
        _app.initQgis()
    return _app


def _shp(name):
    from port_planner.qgisio import layers
    path = os.path.join(BASELINE, name)
    assert os.path.exists(path), path
    layer = layers.load(path)
    assert layer is not None and layer.isValid(), path
    return layer


def _baseline_groups():
    path = os.path.join(BASELINE, "groups_db496ff633.json")
    with open(path, "rb") as fh:
        data = json.loads(fh.read().decode("utf-8"))
    return data.get("groups") or []


# ---------------------------------------------------------------------------
def test_baseline_files_exist():
    _ensure_app()
    for name in ("lane_lines.shp", "bay_points.shp", "lane_links.dbf",
                 "FE.shp", "groups_db496ff633.json"):
        assert os.path.exists(os.path.join(BASELINE, name)), name


def test_read_lanes_finds_all_nine_hundred_and_sixty():
    _ensure_app()
    from port_planner.qgisio import read
    lanes = read.read_lanes(_shp("lane_lines.shp"))
    assert len(lanes) == 960, len(lanes)
    code, lane = sorted(lanes.items())[0]
    assert len(lane["pts"]) >= 2, (code, lane)


def test_read_bays_finds_all_points_with_radian_headings():
    _ensure_app()
    from port_planner.qgisio import read
    bays = read.read_bays(_shp("bay_points.shp"))
    assert len(bays) == 1071, len(bays)
    rows = set(b["row"] for b in bays)
    assert u"YC.A" in rows, sorted(rows)[:5]
    assert all(-4.0 < b["heading"] < 4.0 for b in bays if b["heading"] is not None), \
        "HEADING must be radians, not degrees"


def test_read_links_finds_every_out_ids():
    _ensure_app()
    from port_planner.qgisio import read
    links = read.read_links(_shp("lane_links.dbf"))
    assert len(links) == 418, len(links)
    assert all(l["out_ids"] for l in links), "every recorded row has OUT_IDS"
    assert all(l["dir"] in (u"F", u"R") for l in links), \
        sorted(set(l["dir"] for l in links))


def test_validate_reports_no_errors_on_the_real_data():
    _ensure_app()
    from port_planner.core import bay_core as C
    from port_planner.qgisio import read
    lane_rows = read.read_lanes(_shp("lane_lines.shp"))
    bays = read.read_bays(_shp("bay_points.shp"))
    links = read.read_links(_shp("lane_links.dbf"))
    lanes = C.merge_lanes(lane_rows, links, bays)
    report = C.validate(lanes, bays, links, lane_rows.keys())
    errs = C.errors(report)
    assert not errs, u"\n".join(u"%s" % (m,) for _lvl, m in errs[:8])


def test_derivation_reproduces_the_twenty_recorded_groups():
    """A2: the 20 bay-tagged keys the ArcMap build wrote must all be derivable."""
    _ensure_app()
    from port_planner.core import bay_core as C
    from port_planner.qgisio import read
    lane_rows = read.read_lanes(_shp("lane_lines.shp"))
    bays = read.read_bays(_shp("bay_points.shp"))
    links = read.read_links(_shp("lane_links.dbf"))
    lanes = C.merge_lanes(lane_rows, links, bays)

    groups, skipped = C.derive_groups(lanes, bays)
    derived = set(C.group_key(g) for g in groups)
    recorded = set(g.get(u"bay") or u"" for g in _baseline_groups())
    recorded.discard(u"")

    missing = sorted(recorded - derived)
    assert not missing, (
        u"推导不出这 %d 个已记录的组：%r\n（推导出 %d 组，跳过 %d）"
        % (len(missing), missing[:8], len(groups), len(skipped)))


def test_fe_rings_are_read_as_separate_rings():
    _ensure_app()
    from port_planner.qgisio import read
    layer = _shp("FE.shp")
    assert read.is_polygon(layer)
    rings = read.read_rings(layer)
    assert len(rings) >= 95, len(rings)
    assert all(len(r) >= 3 for r in rings)
    xs = [p[0] for r in rings for p in r]
    ys = [p[1] for r in rings for p in r]
    assert 0.0 <= min(xs) and max(xs) < 1000.0, (min(xs), max(xs))
    assert -10.0 < min(ys) and max(ys) < 1000.0, (min(ys), max(ys))


def test_local_metric_crs_is_metric_and_undefined_is_refused():
    _ensure_app()
    from port_planner.qgisio import crs as CRS
    local = CRS.local_metric_crs()
    assert local.isValid(), local.toProj()
    assert CRS.is_metric(local)
    assert CRS.crs_problem(local, u"车道层") is None

    geographic = QgsCoordinateReferenceSystem("EPSG:4326")
    problem = CRS.crs_problem(geographic, u"车道层")
    assert problem and u"地理坐标系" in problem, problem

    undefined = QgsCoordinateReferenceSystem()
    problem = CRS.crs_problem(undefined, u"车道层")
    assert problem and u"没有坐标系" in problem, problem
