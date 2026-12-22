# -*- coding: utf-8 -*-
"""The MW toolbar is a SEPARATE toolbar; the original 入栏规划器 stays intact.

A shared toolbar would make "which planner generated this group?" unanswerable
and would put MW buttons in the ArcMap-era operator's way.  This test pins the
separation at the table level, before any QWidget is built.
"""
from __future__ import print_function

from port_planner.core._skip import SkipTest

import qgis_app

try:
    from qgis.core import QgsApplication
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

from port_planner.ui import toolbar as TOOLBAR


def test_mawan_toolbar_is_separate_from_the_original_bay_toolbar():
    assert u"入栏规划器" in TOOLBAR.TOOLBARS
    assert u"入栏规划器 MW版" in TOOLBAR.TOOLBARS
    assert TOOLBAR.TOOLBARS.index(u"入栏规划器 MW版") != \
        TOOLBAR.TOOLBARS.index(u"入栏规划器")


def test_mawan_toolbar_has_its_own_actions():
    keys = [row[0] for row in TOOLBAR.ACTIONS
            if row[1] == u"入栏规划器 MW版"]
    assert keys == [u"mawan.check", u"mawan.generate", u"mawan.next",
                    u"mawan.retry", u"mawan.audit", u"mawan.rules",
                    u"mawan.repair_crs", u"mawan.settings",
                    u"mawan.help"], keys
    captions = [row[2] for row in TOOLBAR.ACTIONS
                if row[1] == u"入栏规划器 MW版"]
    for expected in (u"数据检查", u"生成推点", u"下一批", u"按失败回退",
                     u"推点审计", u"路口规则",
                     u"修复坐标系", u"设置", u"帮助"):
        assert expected in captions, captions


def test_mawan_actions_are_wired_to_plugin_methods():
    qgis_app.ensure_app()
    import port_planner
    plugin = port_planner.classFactory(None)
    for key, bar, _caption, _tip, method, _icon in TOOLBAR.ACTIONS:
        if bar == u"入栏规划器 MW版":
            assert hasattr(plugin, method), (key, method)


def test_original_bay_toolbar_actions_are_still_present():
    keys = set(row[0] for row in TOOLBAR.ACTIONS
               if row[1] == u"入栏规划器")
    for expected in (u"bay.validate", u"bay.prepare", u"bay.generate",
                     u"bay.infer", u"bay.settings", u"bay.repair_crs",
                     u"bay.help"):
        assert expected in keys, (expected, keys)
