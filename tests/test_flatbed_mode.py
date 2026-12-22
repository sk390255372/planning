# -*- coding: utf-8 -*-
"""Flatbed full-eight checkbox: one project setting, not a per-row mode."""
from __future__ import print_function

import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.dirname(HERE) not in sys.path:
    sys.path.insert(0, os.path.dirname(HERE))

import qgis_app                                              # noqa: E402

try:
    from qgis.core import QgsApplication, QgsProject
except ImportError as exc:                                    # pragma: no cover
    from port_planner.core._skip import SkipTest
    raise SkipTest(u"需要 QGIS Python：%s" % (exc,))

from port_planner.planner import tuning as TUNING           # noqa: E402
from port_planner.qgisio import output as OUT               # noqa: E402
from port_planner.services import cache as CACHE            # noqa: E402
from port_planner.services import plan as PLAN              # noqa: E402
from port_planner.services import store as STORE            # noqa: E402


def _cfg(tmp):
    qgis_app.ensure_app()
    QgsProject.instance().clear()
    cfg = STORE.config()
    cfg.set("out", os.path.join(tmp, "forward_paths.shp"))
    cfg.set("vehicle_profile", u"flatbed")
    cfg.set("threads", 1)
    cfg.set("flatbed_full8", False)
    return cfg


def test_unchecked_keeps_crab_and_checked_disables_it():
    tmp = tempfile.mkdtemp(prefix="pp-full8-")
    try:
        cfg = _cfg(tmp)
        hybrid = TUNING.build(cfg)
        assert abs(hybrid.crab_max_deg - 28.0) < 1e-9, hybrid.crab_max_deg
        cfg.set("flatbed_full8", True)
        full8 = TUNING.build(cfg)
        assert abs(full8.crab_max_deg) < 1e-9, full8.crab_max_deg
    finally:
        QgsProject.instance().clear()
        shutil.rmtree(tmp, ignore_errors=True)


def test_output_row_names_the_global_mode():
    tmp = tempfile.mkdtemp(prefix="pp-full8-row-")
    try:
        record = {
            "code": 0,
            "path": [(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)],
            "length": 5.0,
            "expanded": 1,
            "group_no": 4,
            "group": {"group_no": 4},
        }
        cfg = _cfg(tmp)
        cfg.set("flatbed_full8", True)
        rep, summary = PLAN.write_results(cfg, {0: dict(record)}, sweep=False)
        assert not rep.errors, rep.items
        rows = OUT.read_rows(summary["layer"])
        assert rows[0]["DRIVE_MODE"] == u"full8", rows[0]

        cfg.set("out", os.path.join(tmp, "hybrid.shp"))
        cfg.set("flatbed_full8", False)
        rep2, summary2 = PLAN.write_results(cfg, {0: dict(record)}, sweep=False)
        assert not rep2.errors, rep2.items
        rows2 = OUT.read_rows(summary2["layer"])
        assert rows2[0]["DRIVE_MODE"] == u"hybrid", rows2[0]
    finally:
        QgsProject.instance().clear()
        shutil.rmtree(tmp, ignore_errors=True)


def test_cache_fingerprint_changes_with_the_checkbox():
    tmp = tempfile.mkdtemp(prefix="pp-full8-cache-")
    try:
        cfg = _cfg(tmp)
        before = CACHE.fingerprint(cfg)
        cfg.set("flatbed_full8", True)
        after = CACHE.fingerprint(cfg)
        assert before != after, (before, after)
    finally:
        QgsProject.instance().clear()
        shutil.rmtree(tmp, ignore_errors=True)
