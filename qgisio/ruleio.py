# -*- coding: utf-8 -*-
"""ruleio -- the mawan_rules.gpkg sidecar: virtual evidence and active rules.

The rules file is never a replacement for the map layers.  LC/BP/FE are read
only; this module creates/updates two geometry-free tables in one GeoPackage:

    virtual_routes   the direct V0->V0 routes learned from virtual=1
    jct_rules        the active rule set (PARAMS is JSON)

WHY UPSERT, NOT CREATE-AND-REPLACE
----------------------------------
The operator may edit a rule in QGIS between imports.  Re-creating the table
would erase it.  Every write here opens the table, adds only missing fields and
updates rows by their stable id; a rule is disabled (ENABLED=0), never deleted
by the plugin.
"""
from __future__ import print_function

import json
import os
import shutil
import time

from qgis.core import QgsFeature

from ..core import convention as K
from ..core import mawan_rules as R
from . import write as WRITE

VIRTUAL_TABLE = u"virtual_routes"
RULE_TABLE = u"jct_rules"


def _table(path, name, fields):
    """Open the table, creating it only when it is really missing."""
    layer = WRITE.open_layer(path, name, name)
    if layer is None:
        WRITE.create_table(path, name, fields, [])
        layer = WRITE.open_layer(path, name, name)
    if layer is None:
        raise RuntimeError(u"无法建/开规则表：%s/%s" % (path, name))
    WRITE.ensure_fields(layer, fields)
    return layer


def _value(kind, value):
    if value is None:
        return None
    if kind in (u"INT", u"SHORT"):
        try:
            return int(value)
        except (TypeError, ValueError):
            return None
    if kind == u"DOUBLE":
        try:
            return float(value)
        except (TypeError, ValueError):
            return None
    text = K.text(value)
    return text if text != u"" else None


def _read_rows(layer):
    if layer is None:
        return []
    names = [field.name() for field in layer.fields()]
    rows = []
    for feature in layer.getFeatures():
        row = {}
        for name in names:
            try:
                row[name] = feature[name]
            except Exception:
                row[name] = None
        rows.append(row)
    return rows


def _upsert(layer, key_field, rows, fields):
    """Update by key, add missing keys.  Returns (added, updated)."""
    field_names = [field.name() for field in layer.fields()]
    key_index = layer.fields().indexOf(key_field)
    if key_index < 0:
        raise RuntimeError(u"规则表缺少主键：%s" % key_field)
    existing = {}
    for feature in layer.getFeatures():
        try:
            existing[K.text(feature[key_index])] = feature.id()
        except Exception:
            continue
    provider = layer.dataProvider()
    features = []
    added = updated = 0
    for row in rows or ():
        key = K.text(row.get(key_field))
        if not key:
            continue
        values = {}
        for name, kind, _width in fields:
            if name == key_field:
                values[name] = key
            elif name in row:
                values[name] = _value(kind, row.get(name))
            else:
                values[name] = None
        if key in existing:
            changes = {}
            for name, value in values.items():
                index = layer.fields().indexOf(name)
                if index >= 0:
                    changes[index] = value
            if changes:
                # QGIS 3.44/PyQt6 exposes the dict-of-fid form; the old
                # (fid, dict) call raises "argument 1 has unexpected type int".
                provider.changeAttributeValues({existing[key]: changes})
            updated += 1
        else:
            feature = QgsFeature(layer.fields())
            for name, value in values.items():
                index = layer.fields().indexOf(name)
                if index >= 0:
                    feature[index] = value
            features.append(feature)
            added += 1
    if features:
        provider.addFeatures(features)
    layer.updateExtents()
    return added, updated


def backup(path):
    """Copy an existing file to .bak_<timestamp>; returns the backup path."""
    if not path or not os.path.exists(path):
        return u""
    stamp = time.strftime("%Y%m%d_%H%M%S")
    target = u"%s.bak_%s" % (path, stamp)
    n = 1
    while os.path.exists(target):
        n += 1
        target = u"%s.bak_%s_%d" % (path, stamp, n)
    shutil.copy2(path, target)
    return target


def default_path(out_dir):
    return os.path.join(out_dir, K.MW_RULES_BASENAME + u".gpkg")


def rule_row(rule):
    params = rule.get(u"params") or {}
    return {
        u"RULE_ID": rule.get(u"rule_id"),
        u"SCOPE": rule.get(u"scope"),
        u"KEY": rule.get(u"key"),
        u"ACTION": rule.get(u"action"),
        u"PARAMS": json.dumps(params, ensure_ascii=False, sort_keys=True),
        u"PRIORITY": rule.get(u"priority", 0),
        u"ENABLED": rule.get(u"enabled", 1),
        u"SOURCE": rule.get(u"source"),
        u"CONFIDENCE": rule.get(u"confidence", 0.0),
        u"EVIDENCE": rule.get(u"evidence", u""),
        u"NOTE": rule.get(u"note", u""),
        u"CREATED": rule.get(u"created") or time.strftime("%Y-%m-%dT%H:%M:%S"),
    }


def _line_wkt(points):
    pts = [(float(p[0]), float(p[1])) for p in (points or ())
           if len(p) >= 2]
    if len(pts) < 2:
        return None
    return u"LINESTRING (%s)" % u", ".join(
        u"%.3f %.3f" % (x, y) for x, y in pts)


def virtual_row(route):
    return {
        u"ROUTE_ID": route.get(u"route_id"),
        u"SRC": route.get(u"src"),
        u"DST": route.get(u"dst"),
        u"SRC_SIDE": route.get(u"src_side"),
        u"DST_SIDE": route.get(u"dst_side"),
        u"V1_IDS": u";".join(route.get(u"v1_ids") or ()),
        u"V1_COUNT": route.get(u"v1_count", 1),
        u"STATUS": route.get(u"status"),
        u"PATH_LEN": route.get(u"path_len", 0.0),
        u"MAX_TURN": route.get(u"max_turn", 0.0),
        u"CONFIDENCE": route.get(u"confidence", 0.0),
        u"ENABLED": 1 if route.get(u"enabled") else 0,
        u"NOTE": route.get(u"note", u""),
        u"GUIDE_PATH": _line_wkt(route.get(u"guide")),
    }


def save_virtual_routes(path, routes, make_backup=False):
    if make_backup:
        backup(path)
    layer = _table(path, VIRTUAL_TABLE, K.MW_VIRTUAL_FIELDS)
    rows = [virtual_row(route) for route in routes or ()]
    added, updated = _upsert(layer, u"ROUTE_ID", rows, K.MW_VIRTUAL_FIELDS)
    return added, updated


def load_virtual_routes(path):
    if not os.path.exists(path):
        return []
    layer = WRITE.open_layer(path, VIRTUAL_TABLE, VIRTUAL_TABLE)
    return _read_rows(layer)


def save_rules(path, rules, make_backup=False):
    if make_backup:
        backup(path)
    layer = _table(path, RULE_TABLE, K.MW_RULE_FIELDS)
    rows = [rule_row(rule) for rule in rules or ()]
    added, updated = _upsert(layer, u"RULE_ID", rows, K.MW_RULE_FIELDS)
    return added, updated


def load_rules(path):
    if not os.path.exists(path):
        return []
    layer = WRITE.open_layer(path, RULE_TABLE, RULE_TABLE)
    out = []
    for row in _read_rows(layer):
        rule = R.parse_rule(row)
        if not R.validate_rule(rule):
            out.append(rule)
    return out
