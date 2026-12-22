# -*- coding: utf-8 -*-
"""Phase 2 acceptance: the 入栏规划器 panel, end to end, headless.

This is the test that would have caught the ArcMap bugs that took weeks:

  * "it worked" while reading another map's layers -- the report must NAME the
    three inputs it read and their data range;
  * a link table that silently goes stale when the lane layer is regenerated --
    so building it must be idempotent and must never touch an existing OUT_IDS;
  * a derivation that writes poses from another yard -- so out-of-range groups
    must be refused, not warned about and written anyway.

Everything runs on a COPY of qgis/baseline (the frozen real Wanhai subset): a
pass here means the port reproduces the ArcMap build on real data, and the frozen
baseline itself is never written to.
"""
from __future__ import print_function

import json
import os
import shutil
import tempfile

from port_planner.core._skip import SkipTest

import qgis_app

try:
    from qgis.core import (QgsApplication, QgsCoordinateReferenceSystem,
                           QgsFeature, QgsProject, QgsVectorLayer)
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

from port_planner.core import convention as K
from port_planner.core import ledger as LEDGER
from port_planner.qgisio import crs as CRS
from port_planner.qgisio import layers as LAYERS
from port_planner.qgisio import read as READ
from port_planner.qgisio import write as WRITE
from port_planner.services import bay as BAY
from port_planner.services import report as REPORT
from port_planner.services import store as STORE

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
PARENT = os.path.dirname(PLUGIN)
BASELINE = os.path.join(PARENT, "baseline")
if not os.path.isdir(BASELINE):                       # pragma: no cover
    BASELINE = os.path.join(os.path.dirname(PARENT), "qgis", "baseline")

#: baseline file -> project layer name
_FILES = (("lane_lines.shp", u"车道"),
          ("bay_points.shp", u"贝位"),
          ("lane_links.dbf", u"车道连接"),
          ("FE.shp", u"围栏"))

_STATE = {"tmp": None, "project": None, "copies": {}}


def _app():
    """The shared, GUI-enabled QgsApplication (see tests/qgis_app.py)."""
    return qgis_app.ensure_app()


def _copy_baseline(tmp):
    """Copy the frozen inputs into the throwaway folder, sidecars included."""
    target_dir = os.path.join(tmp, "data")
    if not os.path.isdir(target_dir):
        os.makedirs(target_dir)
    copies = {}
    for name, _label in _FILES:
        stem, ext = os.path.splitext(name)
        for suffix in (ext, ".shx", ".dbf", ".prj", ".cpg"):
            src = os.path.join(BASELINE, stem + suffix)
            if os.path.exists(src):
                shutil.copy2(src, os.path.join(target_dir, stem + suffix))
        copies[name] = os.path.join(target_dir, name)
    return copies


def _setup():
    """One project holding a private copy of the real data."""
    if _STATE["project"] is not None:
        return _STATE["project"]
    _app()
    tmp = tempfile.mkdtemp(prefix="pp-bay-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")
    _STATE["copies"] = _copy_baseline(tmp)

    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))
    STORE.reset_settings()
    for name, label in _FILES:
        layer = QgsVectorLayer(_STATE["copies"][name], label, "ogr")
        assert layer.isValid(), (name, _STATE["copies"][name])
        project.addMapLayer(layer)
    CRS.ensure_project_crs()
    _STATE["project"] = project
    return project


def _fresh_ledger():
    """Drop the group queue so a test can assert on absolute counts."""
    led = STORE.ledger()
    try:
        if os.path.exists(led.path):
            os.remove(led.path)
    except Exception:
        pass
    return led


def _recorded_keys():
    path = os.path.join(BASELINE, "groups_db496ff633.json")
    with open(path, "rb") as fh:
        data = json.loads(fh.read().decode("utf-8"))
    return set(g.get(u"bay") or u"" for g in (data.get("groups") or []))


# ---------------------------------------------------------------------------
def test_validate_reports_no_errors_and_names_its_inputs():
    _setup()
    rep = BAY.validate()
    assert not rep.errors, u"\n".join(rep.errors[:6])
    first = rep.items[0][1]
    assert u"车道「" in first and u"连接表「" in first and u"贝位「" in first, first
    assert u"数据范围" in first, first
    joined = u"\n".join(m for _l, m in rep.items)
    assert u"车道 960 条" in joined, joined
    assert u"贝位 1071 个" in joined, joined


def test_validate_flags_a_dangling_out_ids():
    """The check that caught a 98%-wrong legacy table: an OUT_IDS naming a lane
    that does not exist.

    The row's own LANE_CODE must be a REAL lane, because validate reports a row
    whose code is unknown as that error and moves on -- an OUT_IDS on a ghost row
    never gets looked at. So an existing row is borrowed, broken, checked and put
    back.
    """
    _setup()
    layer, _why = LAYERS.find(LAYERS.ROLE_LINKS)
    fields = layer.fields()
    i_code = fields.lookupField(u"LANE_CODE")
    i_out = fields.lookupField(u"OUT_IDS")
    assert i_code >= 0 and i_out >= 0, fields.names()

    borrowed = None
    for feature in layer.getFeatures():
        if K.text(feature[u"OUT_IDS"]):
            borrowed = (feature.id(), u"%s" % (feature[u"OUT_IDS"],))
            break
    assert borrowed, "need a row with an OUT_IDS to break"

    fid, original = borrowed
    layer.dataProvider().changeAttributeValues(
        {fid: {i_out: u"NO_SUCH_LANE"}})
    try:
        rep = BAY.validate()
        assert rep.errors, "a dangling OUT_IDS must be an error"
        joined = u"\n".join(rep.errors)
        assert u"NO_SUCH_LANE" in joined, joined
    finally:
        layer.dataProvider().changeAttributeValues({fid: {i_out: original}})


def test_prepare_link_table_is_idempotent_and_keeps_typed_out_ids():
    _setup()
    layer, _why = LAYERS.find(LAYERS.ROLE_LINKS)
    before = READ.read_links(layer)
    sample = [r for r in before if r["out_ids"]][:3]
    assert sample, "the fixture must have some OUT_IDS to protect"

    rep = BAY.prepare_link_table()
    assert not rep.errors, u"\n".join(rep.errors[:6])

    layer, _why = LAYERS.find(LAYERS.ROLE_LINKS)
    after = READ.read_links(layer)
    by_code = dict((r["lane_code"], r) for r in after)
    for row in sample:
        assert by_code[row["lane_code"]]["out_ids"] == row["out_ids"], row
    assert len(after) >= len(before), (len(before), len(after))


def test_prepare_link_table_covers_every_lane():
    _setup()
    rep = BAY.prepare_link_table()
    assert not rep.errors, rep.errors
    lane_layer, _why = LAYERS.find(LAYERS.ROLE_LANES)
    lanes = set(READ.read_lanes(lane_layer))
    link_layer, _why = LAYERS.find(LAYERS.ROLE_LINKS)
    codes = set(r["lane_code"] for r in READ.read_links(link_layer))
    assert lanes <= codes, sorted(lanes - codes)[:8]


def test_generate_writes_the_groups_arcmap_recorded():
    """A2 through the BUTTON: derive -> filter -> guard -> ledger."""
    _setup()
    led = _fresh_ledger()
    rep = BAY.generate()
    assert not rep.errors, u"\n".join(rep.errors[:6])

    rows = led.load()
    assert rows, "the queue must not be empty after 生成入栏组"
    derived = set(g.get(K.BAY_TAG) or u"" for g in rows if g.get(K.BAY_TAG))
    recorded = _recorded_keys() - set([u""])
    missing = recorded - derived
    assert not missing, u"按钮没能推出这些已记录的组：%r" % sorted(missing)[:8]

    stamp = LEDGER.project_hash(QgsProject.instance().fileName())
    for g in rows:
        if not g.get(K.BAY_TAG):
            continue
        assert g.get(K.SRC_MAP) == stamp, g


def test_generate_is_stable_when_pressed_twice():
    """Re-deriving must not duplicate or renumber: that was the '13 rows for 7
    manoeuvres' bug."""
    _setup()
    led = _fresh_ledger()
    BAY.generate()
    first = dict((g[K.BAY_TAG], g["group_no"])
                 for g in led.load() if g.get(K.BAY_TAG))
    BAY.generate()
    second = dict((g[K.BAY_TAG], g["group_no"])
                  for g in led.load() if g.get(K.BAY_TAG))
    assert len(second) == len(first), (len(first), len(second))
    for key, no in first.items():
        assert second[key] == no, (key, no, second[key])


def test_generate_keeps_a_hand_drawn_group():
    _setup()
    led = _fresh_ledger()
    led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.5])
    BAY.generate()
    hand = [g for g in led.load() if not g.get(K.BAY_TAG)]
    assert len(hand) == 1, len(hand)
    assert hand[0]["start"] == [1.0, 2.0, 0.0]


def test_generate_refuses_a_pose_outside_the_project_data():
    """A pose 5 km away must be refused, not warned about and written anyway."""
    _setup()
    led = _fresh_ledger()
    groups = [{"src": "T1", "dst": "R1", "case": "head",
               "start": [5000.0, 5000.0, 0.0], "end": [5001.0, 5001.0, 0.0]}]
    rep = REPORT.Report(u"test")
    out = BAY._write_groups(STORE.config(), QgsProject.instance().fileName(),
                            groups, rep, sources={})
    assert out.errors, "an out-of-range pose must be refused"
    assert not [g for g in led.load()
                if u"%s" % (g.get(K.BAY_TAG) or u"") == u"T1>R1#head"]


def test_settings_summary_names_the_discovered_layers():
    _setup()
    rep = BAY.settings_summary()
    joined = u"\n".join(m for _l, m in rep.items)
    assert u"自动发现" in joined, joined
    assert u"头贝位序号" in joined, joined


def test_repair_crs_makes_the_project_metric():
    _setup()
    QgsProject.instance().setCrs(QgsCoordinateReferenceSystem("EPSG:4326"))
    assert CRS.project_crs_problem() is not None
    rep = BAY.repair_crs()
    assert not rep.errors, rep.errors
    assert CRS.project_crs_problem() is None
