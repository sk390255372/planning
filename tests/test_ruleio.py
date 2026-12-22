# -*- coding: utf-8 -*-
"""ruleio: the sidecar GeoPackage must round-trip and never erase a field."""
from __future__ import print_function

import os
import tempfile

from port_planner.core._skip import SkipTest

import qgis_app

try:
    from qgis.core import QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

from port_planner.core import convention as K
from port_planner.core import mawan_rules as R
from port_planner.qgisio import ruleio
from port_planner.qgisio import write as WRITE


def _path():
    qgis_app.ensure_app()
    return os.path.join(tempfile.mkdtemp(prefix="pp-ruleio-"),
                        u"mawan_rules.gpkg")


def _route(src=u"A", dst=u"B", enabled=True, confidence=1.0):
    return {
        u"route_id": u"%s>%s#E>S" % (src, dst), u"src": src, u"dst": dst,
        u"src_side": u"E", u"dst_side": u"S", u"v1_ids": [u"V-%s" % src],
        u"v1_count": 1, u"status": u"OPEN", u"path_len": 10.0,
        u"max_turn": 2.0, u"confidence": confidence, u"enabled": enabled,
        u"note": u"",
    }


def test_rules_roundtrip_keeps_action_params_and_source():
    path = _path()
    rule = R.rule_from_virtual(_route())
    added, updated = ruleio.save_rules(path, [rule])
    assert (added, updated) == (1, 0), (added, updated)
    loaded = ruleio.load_rules(path)
    assert len(loaded) == 1, loaded
    assert loaded[0][u"rule_id"] == rule[u"rule_id"], loaded
    assert loaded[0][u"scope"] == u"pair", loaded
    assert loaded[0][u"key"] == u"A>B", loaded
    assert loaded[0][u"action"] == u"allow", loaded
    assert loaded[0][u"source"] == u"map_virtual", loaded
    assert loaded[0][u"enabled"] == 1, loaded
    assert loaded[0][u"params"][u"goal"][u"mode"] == u"v1_target_start", loaded
    assert loaded[0][u"note"] == u"", loaded


def test_upsert_updates_same_rule_without_duplicating():
    path = _path()
    rule = R.rule_from_virtual(_route())
    ruleio.save_rules(path, [rule])
    changed = dict(rule)
    changed[u"enabled"] = 0
    changed[u"action"] = u"deny"
    changed[u"params"] = {u"start": {u"mode": u"standoff", u"m": 12}}
    added, updated = ruleio.save_rules(path, [changed])
    assert (added, updated) == (0, 1), (added, updated)
    layer = WRITE.open_layer(path, ruleio.RULE_TABLE, ruleio.RULE_TABLE)
    assert layer.featureCount() == 1, layer.featureCount()
    loaded = ruleio.load_rules(path)
    assert loaded[0][u"enabled"] == 0, loaded
    assert loaded[0][u"action"] == u"deny", loaded
    assert loaded[0][u"params"][u"start"][u"m"] == 12, loaded


def test_missing_columns_are_added_and_old_columns_survive():
    path = _path()
    # A deliberately small, older table: only the two columns that identify a
    # rule.  Opening it through save_rules must add fields, not replace it.
    WRITE.create_table(path, ruleio.RULE_TABLE,
                       ((u"RULE_ID", u"TEXT", 64), (u"KEY", u"TEXT", 128)), [])
    rule = R.make_rule(u"pair", u"A>B", u"deny", source=u"manual")
    added, updated = ruleio.save_rules(path, [rule])
    assert (added, updated) == (1, 0), (added, updated)
    layer = WRITE.open_layer(path, ruleio.RULE_TABLE, ruleio.RULE_TABLE)
    names = set(name.upper() for name in layer.fields().names())
    assert u"KEY" in names, names
    assert u"SCOPE" in names and u"PARAMS" in names, names
    loaded = ruleio.load_rules(path)
    assert loaded[0][u"key"] == u"A>B", loaded
    assert loaded[0][u"source"] == u"manual", loaded


def test_virtual_routes_roundtrip():
    path = _path()
    route = _route()
    added, updated = ruleio.save_virtual_routes(path, [route])
    assert (added, updated) == (1, 0), (added, updated)
    rows = ruleio.load_virtual_routes(path)
    assert len(rows) == 1, rows
    assert rows[0][u"ROUTE_ID"] == u"A>B#E>S", rows
    assert rows[0][u"SRC"] == u"A", rows
    assert rows[0][u"DST"] == u"B", rows
    assert rows[0][u"SRC_SIDE"] == u"E", rows
    assert rows[0][u"DST_SIDE"] == u"S", rows
    assert rows[0][u"V1_IDS"] == u"V-A", rows
    assert rows[0][u"ENABLED"] == 1, rows


def test_backup_is_created_before_a_second_save():
    path = _path()
    ruleio.save_rules(path, [R.rule_from_virtual(_route())])
    ruleio.save_rules(path, [R.rule_from_virtual(_route(dst=u"C"))],
                      make_backup=True)
    names = os.listdir(os.path.dirname(path))
    assert any(u".bak_" in name for name in names), names


def test_ruleio_uses_the_convention_fields():
    assert K.MW_RULE_FIELDS, K.MW_RULE_FIELDS
    assert any(name == u"PARAMS" for name, _kind, _width in K.MW_RULE_FIELDS)
    assert any(name == u"ROUTE_ID" for name, _kind, _width in K.MW_VIRTUAL_FIELDS)
