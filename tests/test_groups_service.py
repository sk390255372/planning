# -*- coding: utf-8 -*-
"""The three queue buttons: 显示 / 删除 / 清空.

The distinction they encode, and the reason it must not blur:

  * 清除未生成 keeps generated groups -- they are the ledger a redraw is matched
    against;
  * 删除 removes the group AND its rows in the output and in BOTH sweep layers.
    A leftover sweep row draws a picture of a manoeuvre that no longer exists, in
    the very layer used to judge whether a path is sound.
"""
from __future__ import print_function

import os
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsProject
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.core import convention as K
from port_planner.qgisio import output as OUT
from port_planner.qgisio import read as READ
from port_planner.services import groups as GROUPS
from port_planner.services import store as STORE

_STATE = {"tmp": None}


def _fresh(name):
    if _STATE["tmp"] is None:
        qgis_app.ensure_app()
        _STATE["tmp"] = tempfile.mkdtemp(prefix="pp-groups-")
        os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(_STATE["tmp"], "store")
        QgsProject.instance().clear()
        QgsProject.instance().setFileName(
            os.path.join(_STATE["tmp"], "t.qgz"))
    cfg = STORE.config()
    cfg.set("out", os.path.join(_STATE["tmp"], "out_%s.gpkg" % name))
    ledger = STORE.ledger(cfg)
    if os.path.exists(ledger.path):
        os.remove(ledger.path)
    return cfg, ledger


def _n(layer):
    """Count by iterating: featureCount() can be a cached value on a provider."""
    return sum(1 for _ in layer.getFeatures())


def _add(ledger, n=3, written=0):
    numbers = []
    for i in range(n):
        no, _total, _repl = ledger.add_group(
            [float(i), 0.0, 0.0], [float(i) + 1.0, 1.0, 0.0])
        numbers.append(no)
    rows = ledger.load()
    for row in rows[:written]:
        row["written"] = True
        row["ever_written"] = True
    ledger.save(rows)
    return numbers


def test_listing_names_every_group():
    cfg, ledger = _fresh("list")
    _add(ledger, 2)
    rep, rows = GROUPS.listing(cfg)
    assert len(rows) == 2
    text = u"\n".join(m for _l, m in rep.items)
    assert u"共 2 组" in text, text
    assert u"待生成" in text


def test_clear_pending_keeps_generated_groups():
    cfg, ledger = _fresh("clear")
    _add(ledger, 3, written=1)
    rep = GROUPS.clear_pending(cfg)
    assert not rep.errors, rep.errors
    rows = ledger.load()
    assert len(rows) == 1, rows
    assert rows[0]["written"] is True


def test_delete_removes_the_group_and_its_output_rows():
    cfg, ledger = _fresh("delete")
    numbers = _add(ledger, 2)
    layer, _c = OUT.ensure_output(cfg.get("out"))
    OUT.upsert_paths(layer, [
        {u"GROUP_NO": numbers[0], u"STATUS": 0, "path": [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]},
        {u"GROUP_NO": numbers[1], u"STATUS": 0, "path": [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]},
    ])
    assert _n(layer) == 2

    rep = GROUPS.delete(cfg, [numbers[0]])
    assert not rep.errors, rep.errors
    assert [g["group_no"] for g in ledger.load()] == [numbers[1]]
    assert _n(layer) == 1
    assert int(next(layer.getFeatures())[u"GROUP_NO"]) == numbers[1]


def test_delete_also_clears_the_sweep_rows():
    cfg, ledger = _fresh("sweep")
    numbers = _add(ledger, 1)
    out_path = cfg.get("out")
    sweep_layer, _p = OUT.ensure_sweep(out_path, K.SWEEP_VEHICLE_SUFFIX)
    OUT.upsert_sweeps(sweep_layer, [{
        "GROUP_NO": numbers[0], "QUERY_ID": 0,
        "frames": [[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]]}])
    assert _n(sweep_layer) == 1

    GROUPS.delete(cfg, [numbers[0]])
    again, _p = OUT.ensure_sweep(out_path, K.SWEEP_VEHICLE_SUFFIX)
    assert _n(again) == 0, ("a leftover sweep row is a picture of a manoeuvre "
                            "that no longer exists")


def test_purge_only_generated_keeps_the_drawn_ones():
    cfg, ledger = _fresh("purge")
    _add(ledger, 2, written=1)
    rep = GROUPS.purge(cfg, only_generated=True)
    assert not rep.errors, rep.errors
    rows = ledger.load()
    assert len(rows) == 1 and rows[0]["written"] is False, rows


def test_purge_everything_empties_the_queue():
    cfg, ledger = _fresh("purge_all")
    _add(ledger, 2, written=1)
    GROUPS.purge(cfg, only_generated=False)
    assert ledger.load() == []


def test_a_false_setting_survives_the_project_round_trip():
    """The bug this pins: setting sweep=False in the dialog, saving the .qgz, and
    finding sweep ON next time because the stored bool came back as "false"."""
    cfg, _ledger = _fresh("bool")
    cfg.set("sweep", False)
    again = STORE.config()
    assert again.flag("sweep") is False
    cfg.set("sweep", True)
    assert STORE.config().flag("sweep") is True
