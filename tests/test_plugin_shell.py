# -*- coding: utf-8 -*-
"""The plugin shell: does it build without a GUI, and does it register what it says.

ArcMap made this untestable (a command class could only be instantiated by the
host), which is how a toolbar shipped with a button wired to a missing method.
Here the shell takes an injectable ``iface``, so the button table, the wiring and
the unload path are all checked without a screen.
"""
from __future__ import print_function

import os

from port_planner.core._skip import SkipTest

import qgis_app

try:
    from qgis.core import QgsApplication
    from qgis.PyQt.QtWidgets import QAction
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

from port_planner.ui import toolbar as TOOLBAR


class _StubIface(object):
    """The three iface methods the plugin actually calls."""

    def __init__(self):
        self.toolbars = []
        self.menu_items = []

    def addToolBar(self, bar):                        # noqa: N802
        self.toolbars.append(bar)
        return bar

    def removeToolBarIcon(self, bar):                 # noqa: N802
        if bar in self.toolbars:
            self.toolbars.remove(bar)

    def addPluginToMenu(self, name, action):          # noqa: N802
        self.menu_items.append((name, action))

    def messageBar(self):                             # noqa: N802
        raise RuntimeError("no message bar in the stub")


def _app():
    """The shared, GUI-enabled QgsApplication (see tests/qgis_app.py)."""
    return qgis_app.ensure_app()


def test_class_factory_returns_the_plugin():
    _app()
    import port_planner
    plugin = port_planner.classFactory(None)
    assert plugin.__class__.__name__ == "PortPlannerPlugin"
    assert callable(plugin.initGui) and callable(plugin.unload)
    assert port_planner.name() and port_planner.version()


def test_every_action_names_a_method_the_plugin_has():
    """The failure this catches: a toolbar button wired to a missing method, which
    only shows up when the operator clicks it."""
    _app()
    import port_planner
    plugin = port_planner.classFactory(None)
    for key, _bar, _caption, _tip, method, _icon in TOOLBAR.ACTIONS:
        assert hasattr(plugin, method), (key, method)


def test_shell_builds_four_toolbars_and_the_bay_buttons():
    _app()
    import port_planner
    iface = _StubIface()
    plugin = port_planner.classFactory(iface)
    bars = plugin.initGui()

    implemented = set(spec[1] for spec in TOOLBAR.ACTIONS)
    assert set(bars) == implemented, sorted(bars)
    assert set(bars) <= set(TOOLBAR.TOOLBARS), sorted(bars)
    assert u"入栏规划器" in bars
    assert sorted(b.windowTitle() for b in iface.toolbars) == sorted(bars)
    assert len(plugin.actions) == len(TOOLBAR.ACTIONS)

    bay = bars[u"入栏规划器"]
    captions = [a.text() for a in bay.actions() if a.text()]
    for expected in (u"校验属性", u"建连接表", u"生成入栏组", u"反推入栏组",
                     u"设置", u"帮助"):
        assert expected in captions, (expected, captions)

    for action in plugin.actions.values():
        assert isinstance(action, QAction)
        assert action.isEnabled(), action.objectName()


def test_unload_removes_every_toolbar():
    _app()
    import port_planner
    iface = _StubIface()
    plugin = port_planner.classFactory(iface)
    plugin.initGui()
    assert len(iface.toolbars) == len(plugin.bars)
    plugin.unload()
    assert iface.toolbars == [], iface.toolbars
    assert plugin.actions == {} and plugin.bars == {}


def test_handlers_are_callable_and_report_errors_without_raising():
    """A handler must never let an exception reach QGIS: the toolbar would be dead
    until a restart. Here the project is empty, so every service must report a
    problem rather than throw."""
    _app()
    import port_planner
    from qgis.core import QgsProject

    project = QgsProject.instance()
    for layer in list(project.mapLayers().values()):
        project.removeMapLayer(layer.id())

    iface = _StubIface()
    plugin = port_planner.classFactory(iface)
    # dialogs would block; the shell's job is to hand the report back, so stub the box.
    from port_planner.ui import dialogs
    shown = []
    original = dialogs.box
    dialogs.box = lambda *a, **k: shown.append(a[0] if a else None)
    try:
        plugin.initGui()
        rep = plugin.on_validate()
        assert rep is not None, "validate must return a report, not raise"
        assert rep.errors, "an empty project must be reported as an error"
    finally:
        dialogs.box = original


def test_the_view_only_moves_when_the_new_paths_are_off_screen():
    """Re-centring on every Run costs the operator their context. If the new paths
    are already visible, select them instead of moving the map."""
    from qgis.core import QgsRectangle
    from port_planner import plugin as PLUGIN

    canvas = QgsRectangle(0.0, 0.0, 100.0, 100.0)
    inside = QgsRectangle(20.0, 20.0, 40.0, 40.0)
    outside = QgsRectangle(200.0, 200.0, 260.0, 260.0)
    assert PLUGIN.PortPlannerPlugin._needs_zoom(canvas, inside) is False
    assert PLUGIN.PortPlannerPlugin._needs_zoom(canvas, outside) is True
    assert PLUGIN.PortPlannerPlugin._needs_zoom(canvas, QgsRectangle()) is False


def test_showing_written_paths_does_not_steal_the_active_layer():
    """QGIS's rectangle select acts on the CURRENT layer. Making the output layer
    current sends the operator's next selection to a layer with nothing under the
    cursor -- "选中 0 元素" while looking straight at the lanes."""
    import io as _io
    import os as _os
    source = _io.open(_os.path.join(
        _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))),
        "plugin.py"), encoding="utf-8").read()
    start = source.index("def _show_written")
    end = source.index("def _refresh_preview")
    body = source[start:end]
    offenders = [line.strip() for line in body.splitlines()
                 if "setActiveLayer" in line and not line.strip().startswith("#")]
    assert not offenders, offenders


def test_every_toolbar_says_its_name_on_the_bar():
    """A row of icons with no words is unreadable to a newcomer, and three of these
    actions carried the SAME theme icon -- 画组 / 三点 / 挂车 were visually
    identical."""
    from qgis.PyQt.QtWidgets import QLabel
    import port_planner

    _app()
    plugin = port_planner.classFactory(None)
    plugin.initGui()
    try:
        for title, bar in plugin.bars.items():
            labels = [w.text() for w in bar.findChildren(QLabel)]
            assert any(title in text for text in labels), (title, labels)
    finally:
        plugin.unload()


def test_the_two_drawing_actions_have_different_icons():
    import port_planner

    _app()
    plugin = port_planner.classFactory(None)
    plugin.initGui()
    try:
        keys = ("fp.draw_group", "fp.draw_three")
        images = []
        for key in keys:
            action = plugin.actions[key]
            icon = action.icon()
            assert not icon.isNull(), key
            images.append(icon.pixmap(24, 24).toImage().bits().asstring(24 * 24 * 4))
        assert len(set(images)) == 2, "the two drawing buttons must look different"
    finally:
        plugin.unload()


def test_the_buttons_carry_their_caption():
    from qgis.PyQt.QtCore import Qt
    import port_planner

    _app()
    plugin = port_planner.classFactory(None)
    plugin.initGui()
    try:
        bar = plugin.bars[u"Forward Planner"]
        assert bar.toolButtonStyle() == Qt.ToolButtonTextBesideIcon
    finally:
        plugin.unload()


def test_delete_group_asks_with_a_tick_list_not_a_map_selection():
    """The old handler deleted the LAST group when nothing was selected. That
    fallback is gone: the dialog is the only way in."""
    import io as _io
    import os as _os
    source = _io.open(_os.path.join(
        _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))),
        "plugin.py"), encoding="utf-8").read()
    start = source.index("def on_fp_delete")
    end = source.index("def on_fp_purge")
    body = source[start:end]
    assert "DeleteGroupsDialog" in body, body
    assert "ledger(cfg).rows()" in body or "STORE.ledger(cfg).rows()" in body
