# -*- coding: utf-8 -*-
"""The real MW map: virtual=1 routes vs the current MW groups.

This is the acceptance this change exists for.  It reads, it does not write:

    mawan_replica/LC|BP|FE.shp  -> the current MW model and its 593 groups
    mawan/LC.shp                -> 2113 virtual=1 lines -> 1480 direct routes

The numbers are evidence, not truth: the operator has already found bad points
in the current 593.  The test pins the extraction and the diff so a later
change cannot silently move either side.
"""
from __future__ import print_function

import os

from port_planner.core._skip import SkipTest

import qgis_app

try:
    from qgis.core import QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
PARENT = os.path.dirname(PLUGIN)
WORKSPACE = os.path.dirname(PARENT)
REPLICA = os.path.join(WORKSPACE, u"mawan_replica")
MW_LC = os.path.join(WORKSPACE, u"mawan", u"LC.shp")

_STATE = {u"ready": False}


def _setup():
    if _STATE[u"ready"]:
        return _STATE
    if not os.path.isdir(REPLICA) or not os.path.exists(MW_LC):
        raise SkipTest(u"没有 mawan_replica 或 mawan/LC.shp")
    qgis_app.ensure_app()
    import tempfile
    tmp = tempfile.mkdtemp(prefix="pp-v1-real-")
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, u"store")
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, u"replica.qgz"))
    from port_planner.qgisio import crs as CRS
    from port_planner.services import store as STORE
    STORE.reset_settings()
    for name in (u"LC", u"BP", u"FE"):
        layer = QgsVectorLayer(os.path.join(REPLICA, name + u".shp"),
                               name, u"ogr")
        assert layer.isValid(), (name, layer.source())
        project.addMapLayer(layer)
    CRS.ensure_project_crs()

    from port_planner.core import mawan as C
    from port_planner.core import vehicle as VEHICLE
    from port_planner.services import mawan as MAWAN
    model, report = MAWAN.analyze(STORE.config())
    params = VEHICLE.VEHICLES[VEHICLE.TRUCK]
    groups, queued, stats = C.generate_groups(
        model, params, rings=model.get(u"rings"), limit=0)

    from port_planner.qgisio import read as READ
    from port_planner.core import mawan_virtual as V
    from port_planner.core import mawan_rules as R
    v1_layer = QgsVectorLayer(MW_LC, u"LC_V1", u"ogr")
    assert v1_layer.isValid(), v1_layer.source()
    v1_rows = READ.read_mawan_lanes(v1_layer)
    virtual = V.extract(v1_rows)
    rules = R.rules_from_virtual(virtual[u"routes"])
    diff = V.diff_groups(virtual[u"routes"], groups)

    _STATE.update({
        u"ready": True, u"model": model, u"report": report,
        u"groups": groups, u"queued": queued, u"stats": stats,
        u"v1_rows": v1_rows, u"virtual": virtual, u"rules": rules,
        u"diff": diff,
    })
    return _STATE


def test_lc_row_counts_and_virtual_split():
    state = _setup()
    assert len(state[u"v1_rows"]) == 2625, len(state[u"v1_rows"])
    stats = state[u"virtual"][u"stats"]
    assert stats[u"v0"] == 512, stats
    assert stats[u"v1"] == 2113, stats


def test_direct_routes_are_extracted_with_sides_and_confidence():
    stats = _setup()[u"virtual"][u"stats"]
    assert stats[u"direct"] == 1485, stats
    assert stats[u"unique"] == 1480, stats
    assert stats[u"enabled"] == 1286, stats
    assert stats[u"disabled"] == 194, stats
    assert stats[u"ambiguous_endpoints"] == 144, stats
    assert stats[u"duplicate_pairs"] == 5, stats
    assert stats[u"side_counts"] == {u"E>E": 16, u"E>S": 1452, u"S>S": 17}, stats
    assert stats[u"no_v0"] > 0, stats


def test_rules_are_one_per_pair_and_enabled_routes_are_allow():
    state = _setup()
    rules = state[u"rules"]
    assert len(rules) == 1480, len(rules)
    enabled = [rule for rule in rules if rule[u"enabled"]]
    assert len(enabled) == 1286, len(enabled)
    assert all(rule[u"scope"] == u"pair" for rule in rules), rules[:3]
    assert all(rule[u"action"] == u"allow" for rule in rules), rules[:3]
    assert all(rule[u"source"] == u"map_virtual" for rule in rules), rules[:3]
    sample = sorted(enabled, key=lambda r: r[u"key"])[0]
    from port_planner.core import mawan_rules as R
    decision = R.resolve(rules, sample[u"key"].split(u">", 1)[0],
                         sample[u"key"].split(u">", 1)[1])
    assert decision[u"action"] == u"allow", decision
    assert decision[u"source"] == u"map_virtual", decision


def test_current_mw_599_is_only_partly_supported_by_v1():
    state = _setup()
    assert len(state[u"groups"]) == 599, len(state[u"groups"])
    diff = state[u"diff"]
    stats = diff[u"stats"]
    assert stats[u"groups"] == 599, stats
    assert stats[u"route_pairs"] == 1480, stats
    assert stats[u"supported"] == 317, stats
    assert stats[u"unsupported"] == 282, stats
    assert stats[u"missing"] == 1163, stats
    assert stats[u"supported_bay"] == 14, stats
    assert stats[u"unsupported_bay"] == 33, stats
    assert stats[u"supported_start"] == 303, stats
    assert stats[u"unsupported_start"] == 249, stats
    assert stats[u"supported"] + stats[u"unsupported"] == 599, stats
    assert not diff[u"no_lane"], diff[u"no_lane"][:3]


def test_the_diff_has_both_sides_so_the_operator_can_review():
    diff = _setup()[u"diff"]
    assert diff[u"unsupported"], diff[u"stats"]
    assert diff[u"missing"], diff[u"stats"]
    unsupported = diff[u"unsupported"][0]
    missing = diff[u"missing"][0]
    assert unsupported.get(u"src") and unsupported.get(u"dst"), unsupported
    assert missing.get(u"src") and missing.get(u"dst"), missing
    assert missing.get(u"route_id"), missing


def test_a_manual_rule_survives_the_v1_import():
    state = _setup()
    from port_planner.core import mawan_rules as R
    enabled = [rule for rule in state[u"rules"] if rule[u"enabled"]]
    sample = sorted(enabled, key=lambda r: r[u"key"])[0]
    src, dst = sample[u"key"].split(u">", 1)
    manual = R.make_rule(R.SCOPE_PAIR, sample[u"key"], R.ACTION_DENY,
                         source=R.SOURCE_MANUAL)
    merged, added, updated, skipped = R.merge_rules(
        [manual], [rule for rule in state[u"rules"]
                   if rule[u"key"] == sample[u"key"]])
    assert (added, updated, skipped) == (0, 0, 1), (added, updated, skipped)
    assert R.resolve(merged, src, dst)[u"action"] == R.ACTION_DENY
