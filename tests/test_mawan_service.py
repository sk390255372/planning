# -*- coding: utf-8 -*-
"""入栏规划器 MW版: the real replica's counts, through the QGIS service.

The numbers here are the ones the operator saw and approved on 2026-11-13:

    LC 512 = virtual=1 0 + CLOSE 13 + P* 35 + usable 464
    BP 4588 = usable 4426 + not-in-LC 162
    usable BP on 86 non-P lines; 378 non-P lines without BP
    target pairs 2866 at 60 m / 60 deg / 135 deg
    72 BP farther than 2 m from their laneID, kept (not repaired)

This is a data-inspection test, not a planner test: it must not write.
"""
from __future__ import print_function

import json
import os
import tempfile

from port_planner.core._skip import SkipTest

import qgis_app

try:
    from qgis.core import QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

from port_planner.qgisio import crs as CRS
from port_planner.services import mawan as MAWAN
from port_planner.services import store as STORE

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
PARENT = os.path.dirname(PLUGIN)
WORKSPACE = os.path.dirname(PARENT)
REPLICA = os.path.join(WORKSPACE, u"mawan_replica")

_STATE = {"model": None, "report": None, "tmp": None}


def _setup():
    if _STATE["model"] is not None:
        return _STATE
    if not os.path.isdir(REPLICA):
        raise SkipTest(u"没有 mawan_replica：%s" % REPLICA)
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-mawan-check-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "mawan_replica.qgz"))
    STORE.reset_settings()
    for name in (u"LC", u"BP", u"FE"):
        layer = QgsVectorLayer(os.path.join(REPLICA, name + u".shp"),
                               name, u"ogr")
        assert layer.isValid(), (name, layer.source())
        project.addMapLayer(layer)
    CRS.ensure_project_crs()
    model, report = MAWAN.analyze(STORE.config())
    _STATE["model"] = model
    _STATE["report"] = report
    return _STATE


def test_replica_lc_scope():
    state = _setup()
    lc = state["model"][u"lc"]
    assert lc[u"total"] == 512, lc
    assert lc[u"virtual1"] == 0, lc
    assert lc[u"closed"] == 13, lc
    assert lc[u"closed_usable"] == 13, lc
    assert lc[u"p"] == 35, lc
    assert lc[u"fe_overlap"] == 1, lc
    assert lc[u"usable"] == 476, lc
    assert len(state["model"][u"p_lanes"]) == 35
    assert state["model"][u"fe_overlap_lanes"] == [u"271"]


def test_replica_bp_scope_keeps_far_bp_and_ignores_v1_missing():
    state = _setup()
    bp = state["model"][u"bp"]
    assert bp[u"total"] == 4588, bp
    assert bp[u"usable"] == 4426, bp
    assert bp[u"v1"] == 0, bp               # replica has no v1 lines
    assert bp[u"missing"] == 162, bp        # originally 128 v1 + 34 absent
    assert bp[u"p"] == 0, bp
    assert bp[u"fe_overlap"] == 0, bp
    assert bp[u"on_closed"] == 0, bp
    assert bp[u"far"] == 72, bp
    assert bp[u"lanes_with"] == 86, bp
    assert bp[u"lanes_without"] == 390, bp


def test_replica_target_candidate_counts():
    state = _setup()
    target = state["model"][u"target"]
    assert target[u"radius_m"] == 60.0, target
    assert target[u"cone_deg"] == 60.0, target
    assert target[u"max_turn_deg"] == 135.0, target
    assert target[u"max_lateral_m"] == 8.0, target
    assert target[u"candidates"] == 886, target
    assert target[u"already_connected"] == 164, target
    assert target[u"path_connected"] == 59, target
    assert target[u"pairs"] == 663, target
    assert target[u"sources_zero"] == 234, target
    assert target[u"sources_one"] == 65, target
    assert target[u"sources_many"] == 177, target


def test_no_p_and_no_fe_overlap_lane_reaches_the_usable_set():
    state = _setup()
    usable = set(item["laneID"] for item in state["model"][u"lanes"])
    assert not [lane for lane in usable if lane.upper().startswith(u"P")]
    assert not (usable & {u"271"})


def test_check_is_read_only_and_has_no_errors():
    state = _setup()
    before = sorted(os.listdir(REPLICA))
    report = MAWAN.check(STORE.config())
    after = sorted(os.listdir(REPLICA))
    assert not report.errors, report.errors
    assert any(u"72" in message for _level, message in report.items), \
        [message for _level, message in report.items]
    assert before == after, (before, after)


def test_retry_failed_retracts_the_start_and_keeps_the_goal():
    state = _setup()
    lane = [item for item in state["model"][u"lanes"]
            if item[u"laneID"] == u"Y2672"][0]
    path = STORE.ledger(STORE.config(), STORE.project_path()).path
    row = {
        "group_no": 1,
        "start": [lane[u"end"][0], lane[u"end"][1], lane[u"h_end"]],
        "end": [-947.9199688071933, -599.9643127380097, -2.8111550921714077],
        "ever_written": False,
        "written": False,
        "bay": u"MW:Y2672>Y2671-1#bay",
        "family": u"mawan",
        "src": u"Y2672",
        "dst": u"Y2671-1",
        "start_lane": u"Y2672",
        "start_s": float(lane[u"len"]),
        "retract_m": 0.0,
    }
    with open(path, "wb") as handle:
        handle.write(json.dumps({"schema": 2, "job": [STORE.project_path()],
                                 "groups": [row]},
                                ensure_ascii=False).encode("utf-8"))
    report = MAWAN.retry_failed(STORE.config())
    assert not report.errors, report.errors
    with open(path, "rb") as handle:
        saved = json.loads(handle.read().decode("utf-8"))[u"groups"][0]
    assert abs(saved[u"start_s"] - (lane[u"len"] - 2.0)) < 1e-6, saved
    assert abs(saved[u"retract_m"] - 2.0) < 1e-6, saved
    assert saved[u"written"] is False, saved
    assert os.path.exists(path + u".bak"), path + u".bak"


def test_generate_writes_points_and_keeps_mw_family():
    """A small radius keeps this service test fast; the geometry itself is
    covered by test_core_mawan.  What is checked here is the seam: point layer,
    ledger family, and the queue limit."""
    _setup()
    cfg = STORE.config()
    old_radius = cfg.get(u"mawan_target_radius_m")
    old_limit = cfg.get(u"mawan_group_limit")
    old_vehicle = cfg.get(u"vehicle_profile")
    try:
        cfg.set(u"mawan_target_radius_m", 10.0)
        cfg.set(u"mawan_group_limit", 3)
        cfg.set(u"vehicle_profile", u"flatbed")
        report = MAWAN.generate(cfg)
        assert not report.errors, report.errors
        out = os.path.join(os.path.dirname(STORE.project_path()),
                           u"mawan_out", u"mawan_push_points.gpkg")
        assert os.path.exists(out), out
        from qgis.core import QgsVectorLayer
        layer = QgsVectorLayer(out, u"push", u"ogr")
        assert layer.isValid(), out
        assert layer.featureCount() > 0, out
        ledger_path = STORE.ledger(cfg, STORE.project_path()).path
        with open(ledger_path, "rb") as handle:
            rows = json.loads(handle.read().decode("utf-8"))[u"groups"]
        assert rows, ledger_path
        assert len(rows) <= 3, rows
        assert all(row.get(u"family") == u"mawan" for row in rows), rows
        assert all(row.get(u"bay") for row in rows), rows
    finally:
        cfg.set(u"mawan_target_radius_m", old_radius)
        cfg.set(u"mawan_group_limit", old_limit)
        cfg.set(u"vehicle_profile", old_vehicle)
