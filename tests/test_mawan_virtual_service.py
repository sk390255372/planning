# -*- coding: utf-8 -*-
"""mawan_virtual service: audit the replica against the real mw V1 routes."""
from __future__ import print_function

import os
import tempfile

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
    tmp = tempfile.mkdtemp(prefix="pp-v1-service-")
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
    cfg = STORE.config()
    cfg.set(u"mawan_out_dir", os.path.join(tmp, u"out"))
    cfg.set(u"mawan_rules_path", os.path.join(tmp, u"out",
                                               u"mawan_rules.gpkg"))
    cfg.set(u"mawan_virtual_lc", MW_LC)
    _STATE.update({u"ready": True, u"cfg": cfg, u"tmp": tmp})
    return _STATE


def test_audit_reports_the_v1_support_gap_without_writing():
    state = _setup()
    from port_planner.services import mawan_virtual as SV
    cfg = state[u"cfg"]
    assert not os.path.exists(cfg.get(u"mawan_rules_path")), \
        "audit must not create the rules file"
    report = SV.audit(cfg)
    text = report.text(limit=200)
    assert u"LC：2625 条 = V0 512 + V1 2113" in text, text
    assert u"V1 直接路线：1485 条；去重 1480 对" in text, text
    assert u"差异：支持 268 / 无 V1 支持 235 / V1 未生成 1212" in text, text
    assert report.warnings, report.text()
    assert u"235" in report.warnings[0], report.warnings


def test_import_writes_routes_and_rules_and_is_idempotent():
    state = _setup()
    from port_planner.services import mawan_virtual as SV
    cfg = state[u"cfg"]
    report = SV.import_rules(cfg)
    assert not report.errors, report.text()
    path = cfg.get(u"mawan_rules_path")
    assert os.path.exists(path), path
    rules = SV.load_rules(cfg)
    assert len(rules) == 1552, len(rules)
    assert sum(1 for rule in rules if rule[u"enabled"]) == 1337, \
        sum(1 for rule in rules if rule[u"enabled"])
    assert all(rule[u"source"] == u"map_virtual" for rule in rules), rules[:2]
    connector = [rule for rule in rules
                 if rule[u"key"] == u"M0022>3566383dcc8a440a8cea3310ea88c035"]
    assert connector and not connector[0][u"enabled"], connector
    chain = [rule for rule in rules if rule[u"key"] == u"M0022>M0013"]
    assert chain and chain[0][u"enabled"], chain
    assert len(chain[0][u"params"].get(u"chain") or []) == 2, chain[0]
    from port_planner.qgisio import ruleio
    routes = ruleio.load_virtual_routes(path)
    assert len(routes) == 1552, len(routes)
    uturn = [route for route in routes
             if route.get(u"ROUTE_ID") == u"B5022>Y2512#E>S"]
    assert uturn and len(u"%s" % (uturn[0].get(u"GUIDE_PATH") or u"")) > 100, uturn
    # A second import updates, never duplicates.
    report2 = SV.import_rules(cfg)
    assert not report2.errors, report2.text()
    assert len(SV.load_rules(cfg)) == 1552, len(SV.load_rules(cfg))
    assert len(ruleio.load_virtual_routes(path)) == 1552


def test_manual_rule_survives_a_v1_import():
    state = _setup()
    from port_planner.services import mawan_virtual as SV
    from port_planner.qgisio import ruleio
    from port_planner.core import mawan_rules as R
    cfg = state[u"cfg"]
    path = cfg.get(u"mawan_rules_path")
    # Import once, then make one pair manual/deny and import again.
    SV.import_rules(cfg)
    rules = SV.load_rules(cfg)
    sample = sorted((rule for rule in rules if rule[u"enabled"]),
                    key=lambda rule: rule[u"key"])[0]
    manual = R.make_rule(R.SCOPE_PAIR, sample[u"key"], R.ACTION_DENY,
                         source=R.SOURCE_MANUAL)
    ruleio.save_rules(path, rules + [manual], make_backup=True)
    report = SV.import_rules(cfg)
    assert not report.errors, report.text()
    after = SV.load_rules(cfg)
    found = [rule for rule in after if rule[u"key"] == sample[u"key"]]
    assert len(found) == 1, found
    assert found[0][u"source"] == R.SOURCE_MANUAL, found[0]
    assert found[0][u"action"] == R.ACTION_DENY, found[0]


def _push_pairs(cfg):
    import sqlite3
    path = os.path.join(cfg.get(u"mawan_out_dir"),
                        u"mawan_push_points.gpkg")
    assert os.path.exists(path), path
    con = sqlite3.connect(path)
    cur = con.cursor()
    cur.execute("SELECT SRC_ID, DST_ID, RULE_ID, VIRTUAL FROM push_points")
    rows = cur.fetchall()
    con.close()
    pairs = sorted(set((row[0], row[1]) for row in rows))
    return pairs, rows


def test_generation_modes_read_the_imported_rules():
    state = _setup()
    from port_planner.services import mawan as MAWAN
    from port_planner.services import mawan_virtual as SV
    cfg = state[u"cfg"]
    cfg.set(u"mawan_group_limit", 0)
    SV.import_rules(cfg)
    # From here on the learning map is gone: generation must read only the
    # learned rules and the target map's V0 lanes.
    cfg.set(u"mawan_virtual_lc", os.path.join(state[u"tmp"],
                                              u"no-such-learning-map.shp"))

    cfg.set(u"mawan_rule_mode", u"legacy")
    rep = MAWAN.generate(cfg)
    assert not rep.errors, rep.text()
    pairs, rows = _push_pairs(cfg)
    assert len(pairs) == 503, len(pairs)
    assert u"模式" not in rep.text(), u"legacy should not print a mode line"

    cfg.set(u"mawan_rule_mode", u"rules")
    rep = MAWAN.generate(cfg)
    assert not rep.errors, rep.text()
    assert u"模式：rules" in rep.text(), rep.text(limit=20)
    pairs, rows = _push_pairs(cfg)
    assert len(pairs) == 1028, len(pairs)
    # C41>243 is the 0.98 m stub that made a 86 m loop in the real Run; the
    # short-target filter must drop it before it reaches Forward Planner.
    assert (u"C41", u"243") not in pairs, [p for p in pairs if p[0] == u"C41"]
    assert (u"B0011", u"C42") in pairs, [p for p in pairs if p[1] == u"C42"]
    assert (u"B0012", u"C42") in pairs, [p for p in pairs if p[1] == u"C42"]
    for dst in (u"M0011", u"M0012", u"M0013", u"M0014", u"M0015", u"M0016"):
        assert (u"M0022", dst) in pairs, [p for p in pairs if p[0] == u"M0022"]
    assert (u"M0022", u"3566383dcc8a440a8cea3310ea88c035") not in pairs
    import sqlite3
    con = sqlite3.connect(os.path.join(cfg.get(u"mawan_out_dir"),
                                       u"mawan_push_points.gpkg"))
    cur = con.cursor()
    cur.execute("SELECT DISTINCT KIND, TARGET_HAS_BAY, FIRST_BAY, GOAL_S "
                "FROM push_points WHERE SRC_ID IN ('251','252','253') "
                "AND DST_ID='101'")
    goal = cur.fetchall()
    con.close()
    assert goal and all(row[0] == u"start" and row[1] == 0
                        and row[2] == u"" and abs(row[3]) < 1e-9
                        for row in goal), goal
    assert u"目标过短 301" in rep.text(), rep.text(limit=30)
    assert u"短移动加前导" in rep.text(), rep.text(limit=30)
    assert rows and all(row[2] for row in rows), rows[:3]
    assert all(row[3] == u"SUPPORTED" for row in rows), rows[:3]
    allowed = set(rule[u"key"] for rule in SV.load_rules(cfg)
                  if rule[u"enabled"])
    assert all((u"%s>%s" % pair) in allowed for pair in pairs), \
        [pair for pair in pairs if (u"%s>%s" % pair) not in allowed][:5]

    cfg.set(u"mawan_rule_mode", u"hybrid")
    rep = MAWAN.generate(cfg)
    assert not rep.errors, rep.text()
    pairs, _rows = _push_pairs(cfg)
    assert len(pairs) == 1382, len(pairs)
    # Restore the learning source for the later import tests; generation above
    # deliberately ran with it missing.
    cfg.set(u"mawan_virtual_lc", MW_LC)


def test_rules_audit_is_black_box():
    state = _setup()
    from port_planner.services import mawan_virtual as SV
    cfg = state[u"cfg"]
    SV.import_rules(cfg)
    cfg.set(u"mawan_virtual_lc", os.path.join(state[u"tmp"],
                                              u"no-such-learning-map.shp"))
    report = SV.audit_rules(cfg)
    assert not report.errors, report.text()
    text = report.text(limit=100)
    assert u"规则 1552 条，启用 1337 / 禁用 215" in text, text
    assert u"规则覆盖 251 / 无规则 252 / 规则未生成 1085" in text, text
    assert u"黑盒审计" in text, text


def _queued_pairs(cfg):
    import sqlite3
    path = os.path.join(cfg.get(u"mawan_out_dir"),
                        u"mawan_push_points.gpkg")
    con = sqlite3.connect(path)
    cur = con.cursor()
    cur.execute("SELECT DISTINCT SRC_ID, DST_ID FROM push_points "
                "WHERE QUEUED=1")
    pairs = set(cur.fetchall())
    con.close()
    return pairs


def test_next_batch_skips_the_previous_batch():
    state = _setup()
    from port_planner.services import mawan as MAWAN
    cfg = state[u"cfg"]
    old_mode = cfg.get(u"mawan_rule_mode")
    old_radius = cfg.get(u"mawan_target_radius_m")
    old_limit = cfg.get(u"mawan_group_limit")
    try:
        cfg.set(u"mawan_rule_mode", u"legacy")
        cfg.set(u"mawan_target_radius_m", 10.0)
        cfg.set(u"mawan_group_limit", 2)
        first_report = MAWAN.generate(cfg)
        assert not first_report.errors, first_report.text()
        first = _queued_pairs(cfg)
        assert len(first) == 2, first
        second_report = MAWAN.generate_next(cfg)
        assert not second_report.errors, second_report.text()
        second = _queued_pairs(cfg)
        assert len(second) == 2, second
        assert not (first & second), (first, second)
        third_report = MAWAN.generate_next(cfg)
        assert not third_report.errors, third_report.text()
        third = _queued_pairs(cfg)
        assert len(third) == 1, third
        assert not (third & (first | second)), (first, second, third)
        assert u"第 1 批" in first_report.text(), first_report.text(limit=12)
        assert u"第 2 批" in second_report.text(), second_report.text(limit=12)
        assert u"第 3 批" in third_report.text(), third_report.text(limit=12)
    finally:
        cfg.set(u"mawan_rule_mode", old_mode)
        cfg.set(u"mawan_target_radius_m", old_radius)
        cfg.set(u"mawan_group_limit", old_limit)


def test_import_route_ids_fit_the_field_width():
    state = _setup()
    from port_planner.services import mawan_virtual as SV
    from port_planner.qgisio import ruleio
    cfg = state[u"cfg"]
    SV.import_rules(cfg)
    routes = ruleio.load_virtual_routes(cfg.get(u"mawan_rules_path"))
    assert routes, routes
    assert all(len(route[u"ROUTE_ID"] or u"") <= 64 for route in routes), \
        max(len(route[u"ROUTE_ID"] or u"") for route in routes)
