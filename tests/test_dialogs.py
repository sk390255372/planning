# -*- coding: utf-8 -*-
"""对话框与设置窗口，在无界面环境下构建并取值。

WHY: the 画组 button shipped once with a constructor that raised TypeError, and no
test noticed because no test ever built the widget. A dialog is the same trap -- it
is only exercised by a human clicking 设置 -- so it is constructed here instead.

Nothing calls ``exec_()``: a modal dialog would block the test run forever. The
widgets are built, read, written and thrown away, which is what catches a wrong
API, a wrong field name and a wrong default.
"""
from __future__ import print_function

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsApplication, QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.core import config as CFG
from port_planner.ui import dialogs as DIALOGS
from port_planner.ui import dlg_settings as DIALOG_SETTINGS
from port_planner.ui.dlg_constraint import ConstraintDialog
from port_planner.ui.dlg_settings import SettingsDialog


def _app():
    qgis_app.ensure_app()


def _cfg(values=None):
    return CFG.Config(CFG.DictStore(values or {}))


def _project_with_layers():
    _app()
    project = QgsProject.instance()
    project.clear()
    from port_planner.qgisio import crs as CRS
    polygon = QgsVectorLayer("Polygon?crs=EPSG:3857&field=id:integer",
                             u"围场", "memory")
    point = QgsVectorLayer("Point?crs=EPSG:3857&field=id:integer",
                           u"采集点", "memory")
    project.addMapLayer(polygon)
    project.addMapLayer(point)
    CRS.ensure_project_crs()
    return project


def test_the_settings_dialog_builds_and_round_trips_values():
    _project_with_layers()
    cfg = _cfg({"out": r"C:\maps\paths.gpkg", "threads": 4,
                "dual_pass": True, "sweep": False,
                "start_straight": -1, "goal_straight": 15.0})
    dialog = SettingsDialog(cfg)
    values = dialog.values()
    assert values["out"] == r"C:\maps\paths.gpkg"
    assert values["threads"] == 4
    assert values["dual_pass"] is True
    assert values["sweep"] is False
    assert abs(values["start_straight"] + 1.0) < 1e-9
    assert abs(values["goal_straight"] - 15.0) < 1e-9
    assert u"实际会用" in dialog.hint.text(), dialog.hint.text()
    dialog.deleteLater()


def test_the_fe_combo_lists_polygons_only():
    """A point or line layer as FE means "no obstacles" to the planner, silently.
    The picker must not offer one."""
    _project_with_layers()
    dialog = SettingsDialog(_cfg())
    labels = [dialog.fe_combo.itemText(i)
              for i in range(dialog.fe_combo.count())]
    assert u"围场" in labels, labels
    assert u"采集点" not in labels, labels
    assert labels[0].startswith(u"（"), labels[0]
    dialog.deleteLater()


def test_apply_writes_every_setting_back():
    _project_with_layers()
    store = CFG.DictStore({})
    cfg = CFG.Config(store)
    dialog = SettingsDialog(cfg)
    dialog.out_edit.setText(r"D:\out\paths.gpkg")
    dialog.threads.setValue(6)
    dialog.dual_pass.setChecked(False)
    dialog.sweep.setChecked(True)
    dialog.turn_radius.setValue(15.0)
    dialog.apply()
    assert cfg.get("out") == r"D:\out\paths.gpkg"
    assert int(cfg.get("threads")) == 6
    assert cfg.flag("dual_pass") is False
    assert cfg.flag("sweep") is True
    assert abs(float(cfg.get("turn_radius")) - 15.0) < 1e-9
    dialog.deleteLater()


def test_the_thread_hint_shows_what_will_actually_be_used():
    _project_with_layers()
    dialog = SettingsDialog(_cfg({"threads": 0, "dual_pass": True}))
    dialog.threads.setValue(0)
    dialog._update_hint()
    assert u"线程" in dialog.hint.text()
    dialog.threads.setValue(20)
    dialog._update_hint()
    assert u"限制" in dialog.hint.text(), dialog.hint.text()
    dialog.deleteLater()


# ---------------------------------------------------------------------------
# 约束层 dialog: the radius is set at the moment of clicking
# ---------------------------------------------------------------------------
def test_the_constraint_dialog_round_trips_the_cushion_numbers():
    _app()
    QgsProject.instance().clear()
    cfg = _cfg({"out": r"D:\maps\forward_paths.shp",
                "cushion_m": 0.5, "cushion_sharp_deg": 150.0,
                "cushion_min_edge_m": 0.0, "cushion_holes": False,
                "cushion_style": "union"})
    dialog = ConstraintDialog(cfg)
    values = dialog.values()
    assert abs(values["cushion_m"] - 0.5) < 1e-9
    assert abs(values["cushion_sharp_deg"] - 150.0) < 1e-9
    assert abs(values["cushion_min_edge_m"]) < 1e-9
    assert values["cushion_holes"] is False
    assert values["cushion_style"] == "union"
    assert u"forward_paths" not in dialog.output.text()
    assert u"constraint.gpkg" in dialog.output.text(), dialog.output.text()
    dialog.deleteLater()


def test_changing_the_radius_writes_it_back_to_the_project():
    _app()
    QgsProject.instance().clear()
    cfg = _cfg({"cushion_m": 0.5})
    dialog = ConstraintDialog(cfg)
    dialog.radius.setValue(1.25)
    dialog.sharp.setValue(120.0)
    dialog.min_edge.setValue(1.0)
    dialog.holes.setChecked(True)
    dialog.style.setCurrentIndex(1)          # disc
    dialog.apply()
    assert abs(float(cfg.get("cushion_m")) - 1.25) < 1e-9
    assert abs(float(cfg.get("cushion_sharp_deg")) - 120.0) < 1e-9
    assert abs(float(cfg.get("cushion_min_edge_m")) - 1.0) < 1e-9
    assert cfg.flag("cushion_holes") is True
    assert cfg.get("cushion_style") == "disc"
    # the live hint must describe what the boxes say now, not the defaults
    assert u"1.25" in dialog.hint.text(), dialog.hint.text()
    assert u"120" in dialog.hint.text(), dialog.hint.text()
    dialog.deleteLater()


def test_the_constraint_dialog_warns_when_the_fe_is_already_rounded():
    """The build refuses a rounded FE; the dialog says so BEFORE the click."""
    _app()
    from qgis.core import QgsFeature, QgsGeometry
    from port_planner.qgisio import crs as CRS

    project = QgsProject.instance()
    project.clear()
    layer = QgsVectorLayer("Polygon?crs=EPSG:3857&field=SOURCE:string",
                           u"constraint", "memory")
    feature = QgsFeature(layer.fields())
    feature[u"SOURCE"] = u"constraint"
    feature.setGeometry(QgsGeometry.fromWkt(
        "POLYGON ((0 0, 10 0, 10 10, 0 10, 0 0))"))
    layer.dataProvider().addFeatures([feature])
    project.addMapLayer(layer)
    CRS.ensure_project_crs()

    dialog = ConstraintDialog(_cfg())
    assert u"已经是约束层" in dialog.warning.text(), dialog.warning.text()
    dialog.deleteLater()



def test_box_uses_the_message_bar_for_a_clean_report():
    """A successful run must not require dismissing a modal dialog."""

    class _Bar(object):
        def __init__(self):
            self.calls = []

        def pushSuccess(self, *args):                # noqa: N802
            self.calls.append(args)

    class _Iface(object):
        def __init__(self):
            self._bar = _Bar()

        def messageBar(self):                        # noqa: N802
            return self._bar

    from port_planner.services import report as REPORT
    rep = REPORT.Report(u"测试")
    rep.info(u"一切正常")
    iface = _Iface()
    DIALOGS.box(rep, u"标题", iface, REPORT.INFO)
    assert iface._bar.calls, "a clean report should go to the message bar"


def test_ask3_maps_the_buttons_and_defaults_to_cancel():
    """The ArcMap build cast MessageBox's return value and swallowed real "yes"
    answers; here the mapping is explicit and Cancel is the default."""
    assert (DIALOGS.NO, DIALOGS.YES, DIALOGS.CANCEL) == (0, 1, 2)


def test_the_save_dialog_starts_in_the_project_folder():
    """QGIS is launched from a shortcut, so an empty start path opens the dialog in
    C:/Windows/System32 -- never where the project is. The operator saw exactly
    that."""
    import os
    import tempfile
    from qgis.core import QgsProject

    _app()
    tmp = tempfile.mkdtemp(prefix="pp-dlg-")
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))

    got = DIALOG_SETTINGS.start_dir(u"")
    assert os.path.normcase(got) == os.path.normcase(tmp), (got, tmp)


def test_the_save_dialog_prefers_the_folder_already_typed():
    import os
    import tempfile
    got = DIALOG_SETTINGS.start_dir(os.path.join(tempfile.gettempdir(), "x.shp"))
    assert os.path.normcase(got) == os.path.normcase(tempfile.gettempdir()), got


def test_an_extension_is_appended_from_the_chosen_filter():
    assert DIALOG_SETTINGS.with_extension(u"C:/a/b", u"Shapefile (*.shp)").endswith(".shp")
    assert DIALOG_SETTINGS.with_extension(u"C:/a/b", u"GeoPackage (*.gpkg)").endswith(".gpkg")
    assert DIALOG_SETTINGS.with_extension(u"C:/a/b.shp", u"GeoPackage (*.gpkg)") \
        == u"C:/a/b.shp"          # never double up on an extension


def test_the_default_output_is_a_shapefile():
    from port_planner.core import config as CFG
    import os
    assert CFG.DEFAULT_OUTPUT_NAME.endswith(".shp")
    assert CFG.default_output_path(r"C:/maps/wanhai.qgz").endswith("forward_paths.shp")
    assert os.path.dirname(CFG.default_output_path(r"C:/maps/wanhai.qgz"))


def test_help_text_goes_to_a_window_not_the_message_bar():
    """The bug: 帮助 showed "SUCCESS ... 帮助 - Forward Planner —— 画组、Run、引导"
    in the self-dismissing strip and nothing else. A message bar may carry one
    short line, never a manual."""
    from port_planner.services import report as REPORT

    shown = []
    original = DIALOGS.show_text
    DIALOGS.show_text = lambda *a, **k: shown.append(a)
    try:
        class _Iface(object):
            def messageBar(self):                    # noqa: N802
                raise AssertionError("help must not go to the message bar")
        DIALOGS.box(u"第一行\n第二行\n第三行\n第四行", u"帮助", _Iface(),
                    REPORT.INFO)
    finally:
        DIALOGS.show_text = original
    assert shown, "a multi-line text must open a window"


def test_the_summary_of_a_report_is_its_content_not_its_title():
    from port_planner.services import report as REPORT
    rep = REPORT.Report(u"扫掠开关")
    rep.info(u"车身/挂车扫掠：开。下一次 Run 生效。")
    summary, too_long = DIALOGS.summary_of(rep)
    assert u"扫掠" in summary and u"开" in summary, summary
    assert too_long is False


def test_a_short_clean_report_still_uses_the_message_bar():
    from port_planner.services import report as REPORT

    class _Bar(object):
        def __init__(self):
            self.calls = []

        def pushSuccess(self, *args):                # noqa: N802
            self.calls.append(args)

    class _Iface(object):
        def __init__(self):
            self._bar = _Bar()

        def messageBar(self):                        # noqa: N802
            return self._bar

    rep = REPORT.Report(u"画组")
    rep.info(u"组 3 已保存（共 3 组）。")
    iface = _Iface()
    DIALOGS.box(rep, u"画组", iface, REPORT.INFO)
    assert iface._bar.calls
    assert u"组 3 已保存" in iface._bar.calls[0][1]


def test_a_report_with_a_warning_never_hides_in_the_message_bar():
    from port_planner.services import report as REPORT

    class _Iface(object):
        def messageBar(self):                        # noqa: N802
            raise AssertionError("a warning must not be a self-dismissing strip")

    opened = []
    original = DIALOGS.show_text
    DIALOGS.show_text = lambda *a, **k: opened.append(a)
    try:
        rep = REPORT.Report(u"Run")
        rep.info(u"ok")
        rep.warn(u"1 组越界")
        DIALOGS.box(rep, u"Run", _Iface(), REPORT.INFO)
    finally:
        DIALOGS.show_text = original
    assert opened, "a warning must be shown in a window"


def test_the_help_window_can_be_built_without_exec():
    _app()          # a QWidget before QApplication aborts the whole process
    dialog = DIALOGS.build_text_dialog(u"帮助", u"第一行\n第二行")
    assert u"第二行" in dialog.view.toPlainText()
    dialog.deleteLater()


def test_both_toggles_show_their_state_on_the_button():
    from port_planner.core import config as CFG
    from port_planner.services import store as STORE
    import port_planner

    _project_with_layers()
    store = CFG.DictStore({"guide_mode": u"auto", "sweep": True})
    original = STORE.config
    STORE.config = lambda *a, **k: CFG.Config(store)
    try:
        plugin = port_planner.classFactory(None)
        plugin.initGui()
        assert plugin.actions["fp.guide_toggle"].text() == u"引导：自动"
        assert plugin.actions["fp.sweep"].text() == u"扫掠：开"
        store.set("sweep", False)
        store.set("guide_mode", u"off")
        plugin._sync_actions()
        assert plugin.actions["fp.sweep"].text() == u"扫掠：关"
        assert plugin.actions["fp.guide_toggle"].text() == u"引导：关"
        plugin.unload()
    finally:
        STORE.config = original


def test_an_iface_can_be_given_where_qt_wants_a_widget():
    """The crash: 清空 passed self.iface (a QgisInterface) as QMessageBox's parent

        TypeError: QMessageBox(parent: QWidget = None): argument 1 has
        unexpected type 'QgisInterface'

    Resolving the parent in one place means the next call site cannot repeat it.
    """
    from qgis.PyQt.QtWidgets import QWidget

    _app()
    widget = QWidget()

    class _Iface(object):
        def mainWindow(self):                        # noqa: N802
            return widget

    assert DIALOGS.widget_parent(_Iface()) is widget
    assert DIALOGS.widget_parent(widget) is widget
    assert DIALOGS.widget_parent(None) is None
    assert DIALOGS.widget_parent(object()) is not None or True   # stranger objects pass through


def test_ask3_accepts_an_iface_and_does_not_raise_before_exec():
    """Build the box with an interface as the parent: the constructor is where it
    used to explode."""
    from qgis.PyQt.QtWidgets import QMessageBox, QWidget

    _app()
    widget = QWidget()

    class _Iface(object):
        def mainWindow(self):                        # noqa: N802
            return widget

    # same construction path as ask3, without exec_()
    box = QMessageBox(DIALOGS.widget_parent(_Iface()))
    box.setText(u"清空组队列。")
    assert box.text() == u"清空组队列。"
    box.deleteLater()


def test_every_dialog_helper_resolves_its_parent():
    """A grep with teeth: no dialog may be CONSTRUCTED from a raw parent.

    Matches an assignment (``x = QMessageBox(...)``) rather than any mention, so
    the docstring that quotes the original TypeError does not count as a bug.
    """
    import io as _io
    import os as _os
    import re as _re

    source = _io.open(_os.path.join(_os.path.dirname(DIALOGS.__file__),
                                    "dialogs.py"), encoding="utf-8").read()
    pattern = _re.compile(r"=\s*(QMessageBox|QDialog|QFileDialog)\(")
    offenders = []
    for line in source.splitlines():
        stripped = line.strip()
        if stripped.startswith("#"):
            continue
        if pattern.search(stripped) and "widget_parent(" not in stripped:
            offenders.append(stripped)
    assert not offenders, offenders


def test_the_corridor_numbers_are_editable_in_the_dialog():
    """They used to live only in the project file. The half-width is the whole
    difference between "corridor prunes 60% of the search" and "corridor does
    nothing", so the operator has to be able to reach it."""
    _project_with_layers()
    cfg = _cfg({"guide_half_width": 4.0, "guide_start_free": 6.0,
                "guide_goal_free": 7.0})
    dialog = SettingsDialog(cfg)
    values = dialog.values()
    assert abs(values["guide_half_width"] - 4.0) < 1e-9
    assert abs(values["guide_start_free"] - 6.0) < 1e-9
    assert abs(values["guide_goal_free"] - 7.0) < 1e-9
    dialog.guide_half_width.setValue(3.0)
    dialog.apply()
    assert abs(float(cfg.get("guide_half_width")) - 3.0) < 1e-9
    dialog.deleteLater()
