# -*- coding: utf-8 -*-
"""The 画组 tool: TWO clicks, and the heading comes from the line you drew.

WHY THIS FILE EXISTS (twice now)
--------------------------------
First bug: the tool built its preview with ``QgsRubberBand(canvas, False)`` -- the
QGIS 2 signature -- so it raised TypeError in its constructor and every click on
画组 produced a traceback. No test had ever constructed the tool.

Second bug, the one that matters here: it asked for two clicks PER POSE (position,
then a point in the direction). The position was pinned at the first click, so while
the operator clicked around to set a heading the pose did not move. "一直固定在一
个点." A group is one segment; its headings are the segment's direction.

These tests pin the schedule: one click places nothing, two clicks place a group,
the headings are the segment direction, Shift asks for the terminal heading
explicitly, and a lane snap overrides the segment direction.
"""
from __future__ import print_function

import math

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsPointXY, QgsRectangle
    from qgis.gui import QgsMapCanvas
    from qgis.PyQt.QtCore import Qt
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.ui.maptool_draw import DrawGroupTool


def _canvas():
    qgis_app.ensure_app()
    canvas = QgsMapCanvas()
    canvas.resize(400, 300)
    canvas.setExtent(QgsRectangle(-100.0, -100.0, 100.0, 100.0))
    return canvas


class _Recorder(object):
    def __init__(self):
        self.groups = []
        self.cancelled = 0

    def on_group(self, start, end, trailer_phi, replaces):
        self.groups.append((start, end, trailer_phi, replaces))

    def on_cancel(self):
        self.cancelled += 1


def _tool(canvas, mode=u"aligned", lanes=None, snap_max=4.0):
    tool = DrawGroupTool(canvas, mode=mode)
    tool._lanes = lanes or {}
    tool._snap_max = snap_max
    recorder = _Recorder()
    tool.group_ready.connect(recorder.on_group)
    tool.cancelled.connect(recorder.on_cancel)
    return tool, recorder


def test_the_tool_can_be_constructed_at_all():
    canvas = _canvas()
    tool, _recorder = _tool(canvas)
    assert tool is not None
    assert tool._band is not None
    tool.deactivate()


def test_one_click_places_nothing_yet():
    """A single click has no direction, so it must not commit a pose."""
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    assert recorder.groups == []
    assert tool._start is not None and tool._start[2] is None
    tool.deactivate()


def test_two_clicks_make_a_group_with_the_segment_heading():
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    tool._click(QgsPointXY(10.0, 10.0))
    assert len(recorder.groups) == 1, recorder.groups
    start, end, trailer, replaces = recorder.groups[0]
    assert (round(start[0], 6), round(start[1], 6)) == (0.0, 0.0)
    assert (round(end[0], 6), round(end[1], 6)) == (10.0, 10.0)
    assert abs(start[2] - math.radians(45.0)) < 1e-9, start
    assert abs(end[2] - math.radians(45.0)) < 1e-9, end
    assert trailer is None
    assert replaces is False
    tool.deactivate()


def test_the_pose_moves_with_the_second_click():
    """The old tool pinned the start at click 1. The curve must FOLLOW the cursor,
    which is what makes the drawing predictable."""
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    tool._click(QgsPointXY(30.0, 0.0))
    start, end, _t, _r = recorder.groups[0]
    assert end[0] == 30.0, end
    assert abs(start[2]) < 1e-9 and abs(end[2]) < 1e-9, (start, end)
    tool.deactivate()


def test_the_two_headings_come_from_the_two_lanes():
    """两点模式：起点航向 = 起点所在 LC 的航向，终点航向 = 终点所在 LC 的航向。
    This is what makes a turn drawable: two clicks on two different lanes give two
    headings, without a third click."""
    canvas = _canvas()
    lanes = {
        "EAST": {"pts": [(0.0, 0.0), (100.0, 0.0)], "dir": "F"},   # 0 deg
        "NORTH": {"pts": [(60.0, 0.0), (60.0, 100.0)], "dir": "F"},  # 90 deg
    }
    tool, recorder = _tool(canvas, lanes=lanes, snap_max=5.0)
    tool._click(QgsPointXY(2.0, 1.0))        # on the east lane
    tool._click(QgsPointXY(60.5, 30.0))      # on the north lane
    assert len(recorder.groups) == 1, recorder.groups
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2]) < 1e-9, start                     # 起点沿东向车道
    assert abs(end[2] - math.pi / 2) < 1e-9, end           # 终点沿北向车道
    tool.deactivate()


def test_a_lane_gives_a_heading_but_never_moves_the_clicked_point():
    """The old tool snapped the whole pose onto the centreline, so a click two metres
    off a lane silently MOVED the pose -- "这个位姿跟我想要的不一样"."""
    canvas = _canvas()
    lanes = {"EAST": {"pts": [(0.0, 0.0), (100.0, 0.0)], "dir": "F"}}
    tool, recorder = _tool(canvas, lanes=lanes, snap_max=5.0)
    tool._click(QgsPointXY(10.0, 2.0))
    tool._click(QgsPointXY(40.0, 2.5))
    start, end, _t, _r = recorder.groups[0]
    assert (round(start[0], 6), round(start[1], 6)) == (10.0, 2.0), start
    assert (round(end[0], 6), round(end[1], 6)) == (40.0, 2.5), end
    assert abs(start[2]) < 1e-9 and abs(end[2]) < 1e-9, (start, end)
    tool.deactivate()


def test_a_lane_driven_backwards_gives_the_opposite_heading():
    canvas = _canvas()
    lanes = {"R1": {"pts": [(0.0, 0.0), (0.0, 100.0)], "dir": "R"}}
    tool, recorder = _tool(canvas, lanes=lanes, snap_max=5.0)
    tool._click(QgsPointXY(1.0, 10.0))
    tool._click(QgsPointXY(1.0, 40.0))
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2] + math.pi / 2) < 1e-9, start[2]
    assert abs(end[2] + math.pi / 2) < 1e-9, end[2]
    tool.deactivate()


def test_without_a_lane_the_segment_direction_is_the_fallback():
    """No lane under the points: two clicks still draw a straight group."""
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    tool._click(QgsPointXY(0.0, 20.0))
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2] - math.pi / 2) < 1e-9, start
    assert abs(end[2] - math.pi / 2) < 1e-9, end
    tool.deactivate()


def test_three_clicks_set_the_terminal_heading_in_three_mode():
    """画组（三点）: 起点, 终点, then a point whose direction FROM THE END is the
    terminal heading. The start keeps the start->end direction."""
    canvas = _canvas()
    tool, recorder = _tool(canvas, mode=u"three")
    tool._click(QgsPointXY(0.0, 0.0))        # 起点
    tool._click(QgsPointXY(10.0, 0.0))       # 终点
    assert recorder.groups == [], "three mode must wait for the heading click"
    assert tool._end is not None
    tool._click(QgsPointXY(10.0, 10.0))      # 终点航向：朝北（终点->第三点）
    assert len(recorder.groups) == 1, recorder.groups
    start, end, trailer, _r = recorder.groups[0]
    assert abs(start[2]) < 1e-9, start                 # 起点朝东（起点->终点）
    assert abs(end[2] - math.pi / 2) < 1e-9, end       # 终点朝北（终点->第三点）
    assert trailer is None
    tool.deactivate()


def test_three_mode_keeps_the_start_heading_from_the_first_segment():
    canvas = _canvas()
    tool, recorder = _tool(canvas, mode=u"three")
    tool._click(QgsPointXY(0.0, 0.0))
    tool._click(QgsPointXY(0.0, 10.0))       # 起点航向朝北
    tool._click(QgsPointXY(-10.0, 10.0))     # 终点航向朝西
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2] - math.pi / 2) < 1e-9, start
    assert abs(end[2] - math.pi) < 1e-9, end
    tool.deactivate()


def test_shift_on_the_second_click_asks_for_the_terminal_heading():
    """The opt-in for a pose whose terminal heading differs from the approach."""
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    tool._click(QgsPointXY(10.0, 0.0), Qt.ShiftModifier)
    assert recorder.groups == [], "must wait for the heading click"
    assert tool._end is not None
    tool._click(QgsPointXY(10.0, 10.0))       # heading now points north
    assert len(recorder.groups) == 1
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2]) < 1e-9, start                 # approach heading kept
    assert abs(end[2] - math.pi / 2) < 1e-9, end       # terminal heading set
    tool.deactivate()


def test_the_group_always_starts_with_the_trailer_in_line():
    """画组（含挂车朝向） was removed: the rigs start in line, and the planner aligns
    the trailer itself. The signal keeps trailer_phi so old groups still load, but
    it is always None now."""
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    tool._click(QgsPointXY(20.0, 0.0))
    _start, _end, trailer, _r = recorder.groups[0]
    assert trailer is None, trailer
    assert not hasattr(tool, "_trailer") or tool._trailer is None


def test_a_second_group_needs_a_fresh_pair():
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    for first, second in (((0.0, 0.0), (10.0, 0.0)),
                          ((20.0, 0.0), (30.0, 0.0))):
        tool._click(QgsPointXY(*first))
        tool._click(QgsPointXY(*second))
    assert len(recorder.groups) == 2, recorder.groups
    tool.deactivate()


def test_a_click_on_the_same_spot_is_ignored():
    """No direction, no group -- and the tool keeps waiting instead of committing a
    zero-length line."""
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(5.0, 5.0))
    tool._click(QgsPointXY(5.0, 5.0))
    assert recorder.groups == []
    assert tool._step == u"end"
    tool._click(QgsPointXY(15.0, 5.0))
    assert len(recorder.groups) == 1
    tool.deactivate()


def test_the_new_group_starts_from_a_clean_state():
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    tool._click(QgsPointXY(10.0, 0.0))
    assert tool._start is None and tool._end is None
    assert tool._step == u"start"
    tool.deactivate()


def test_in_three_mode_the_start_still_takes_its_lane_heading():
    """三点模式的起点航向同样取起点所在 LC，第三点只改终点航向。"""
    canvas = _canvas()
    lanes = {"NORTH": {"pts": [(0.0, 0.0), (0.0, 100.0)], "dir": "F"}}
    tool, recorder = _tool(canvas, mode=u"three", lanes=lanes, snap_max=5.0)
    tool._click(QgsPointXY(1.0, 10.0))        # 起点：北向车道
    tool._click(QgsPointXY(30.0, 60.0))       # 终点
    tool._click(QgsPointXY(40.0, 60.0))       # 终点航向：朝东
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2] - math.pi / 2) < 1e-9, start    # 来自车道，不是连线
    assert abs(end[2]) < 1e-9, end                      # 终点->第三点
    tool.deactivate()


def test_a_plain_lc_layer_without_lane_name_still_gives_headings():
    """THE bug the operator hit: the project's LC layer has no LANE_NAME field, so
    read_lanes returned {} and every heading fell back to the segment direction --
    they clicked on a lane and got the line they drew."""
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer
    from port_planner.qgisio import crs as CRS

    qgis_app.ensure_app()
    canvas = _canvas()
    project = __import__("qgis.core", fromlist=["QgsProject"]).QgsProject.instance()
    project.clear()
    CRS.ensure_project_crs()

    lc = QgsVectorLayer("LineString?crs=EPSG:3857&field=id:integer", "LC", "memory")
    for start, end in (((0.0, 0.0), (100.0, 0.0)),      # 东西
                       ((60.0, 0.0), (60.0, 100.0))):   # 南北
        feature = QgsFeature(lc.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(*start), QgsPointXY(*end)]))
        lc.dataProvider().addFeatures([feature])
    project.addMapLayer(lc)

    tool = DrawGroupTool(canvas)          # no injection: it must find the layer
    tool._snap_max = 5.0
    recorder = _Recorder()
    tool.group_ready.connect(recorder.on_group)
    assert tool.lane_source.startswith(u"LC"), tool.lane_source
    tool._click(QgsPointXY(2.0, 1.0))
    tool._click(QgsPointXY(60.5, 30.0))
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2]) < 1e-9, start
    assert abs(end[2] - math.pi / 2) < 1e-9, end
    tool.deactivate()


def test_offset_and_boundary_layers_are_not_taken_as_the_centreline():
    """LC_LEFT and LC_Boundary_siwei contain "LC" but their heading is not the
    traffic direction."""
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer
    from port_planner.qgisio import crs as CRS

    qgis_app.ensure_app()
    canvas = _canvas()
    project = __import__("qgis.core", fromlist=["QgsProject"]).QgsProject.instance()
    project.clear()
    CRS.ensure_project_crs()

    def _line(name, start, end):
        layer = QgsVectorLayer("LineString?crs=EPSG:3857&field=id:integer",
                               name, "memory")
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(*start), QgsPointXY(*end)]))
        layer.dataProvider().addFeatures([feature])
        project.addMapLayer(layer)
        return layer

    _line("LC_LEFT", (0.0, 0.0), (0.0, 100.0))       # would give 90 deg
    _line("LC_Boundary_siwei", (0.0, 0.0), (0.0, 100.0))
    _line("LC", (0.0, 0.0), (100.0, 0.0))            # the real one: 0 deg

    tool = DrawGroupTool(canvas)
    tool._snap_max = 5.0
    assert tool.lane_source.startswith(u"LC"), tool.lane_source
    assert u"LEFT" not in tool.lane_source and u"Boundary" not in tool.lane_source, \
        tool.lane_source
    tube = _Recorder()
    tool.group_ready.connect(tube.on_group)
    tool._click(QgsPointXY(5.0, 1.0))
    tool._click(QgsPointXY(40.0, 1.0))
    start, end, _t, _r = tube.groups[0]
    assert abs(start[2]) < 1e-9 and abs(end[2]) < 1e-9, (start, end)
    tool.deactivate()


def test_the_lc_layers_real_fields_are_read_and_reverse_flips_the_heading():
    """The operator's LC has name / laneID / laneIdEx / laneNo -- not LANE_NAME -- and
    a reverse flag. Reading only LANE_NAME made a layer WITH attributes look like a
    layer with none, and a reversed one-way would have been drawn backwards."""
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer
    from port_planner.qgisio import crs as CRS
    from port_planner.qgisio import read as READ

    qgis_app.ensure_app()
    canvas = _canvas()
    project = __import__("qgis.core", fromlist=["QgsProject"]).QgsProject.instance()
    project.clear()
    CRS.ensure_project_crs()

    lc = QgsVectorLayer(
        "LineString?crs=EPSG:3857&field=laneID:string(24)&field=reverse:integer",
        "LC", "memory")
    for code, reverse, y in ((u"L-FORWARD", 0, 0.0), (u"L-REVERSE", 1, 20.0)):
        feature = QgsFeature(lc.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(0.0, y), QgsPointXY(50.0, y)]))
        feature[u"laneID"] = code
        feature[u"reverse"] = reverse
        lc.dataProvider().addFeatures([feature])
    project.addMapLayer(lc)

    lanes = READ.read_lanes(lc)
    assert set(lanes) == {u"L-FORWARD", u"L-REVERSE"}, lanes
    assert lanes[u"L-FORWARD"].get("dir") is None
    assert lanes[u"L-REVERSE"][u"dir"] == u"R"

    tool = DrawGroupTool(canvas)          # it finds the LC layer by itself
    tool._snap_max = 5.0
    recorder = _Recorder()
    tool.group_ready.connect(recorder.on_group)

    tool._click(QgsPointXY(10.0, 0.5))    # forward lane, drawn east
    tool._click(QgsPointXY(40.0, 0.5))
    start, end, _t, _r = recorder.groups[0]
    assert abs(start[2]) < 1e-9 and abs(end[2]) < 1e-9, (start, end)

    tool._click(QgsPointXY(10.0, 20.5))   # reversed lane, drawn east, traffic west
    tool._click(QgsPointXY(40.0, 20.5))
    start, end, _t, _r = recorder.groups[1]
    assert abs(abs(start[2]) - math.pi) < 1e-9, start
    assert abs(abs(end[2]) - math.pi) < 1e-9, end
    tool.deactivate()


def test_right_click_does_not_get_swallowed_when_nothing_is_being_drawn():
    """Swallowing every right-click replaced QGIS's layer menu (属性 / 缩放至要素 /
    打开属性表) with a three-item stub. When idle the event must go through."""
    from qgis.PyQt.QtCore import QPoint
    from qgis.PyQt.QtGui import QMouseEvent
    from qgis.PyQt.QtWidgets import QApplication

    qgis_app.ensure_app()
    canvas = _canvas()
    tool, recorder = _tool(canvas)

    called = {"base": 0}
    original = DrawGroupTool.__mro__[1].canvasPressEvent

    def _spy(self, event):
        called["base"] += 1

    DrawGroupTool.__mro__[1].canvasPressEvent = _spy
    try:
        event = QMouseEvent(QMouseEvent.MouseButtonPress, QPoint(10, 10),
                            Qt.RightButton, Qt.RightButton, Qt.NoModifier)
        event.mapPoint = lambda: QgsPointXY(0.0, 0.0)
        tool.canvasPressEvent(event)
    finally:
        DrawGroupTool.__mro__[1].canvasPressEvent = original
    assert called["base"] == 1, "the idle right-click must reach QGIS"
    assert recorder.cancelled == 0
    tool.deactivate()


def test_right_click_still_cancels_a_half_drawn_group():
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    assert tool._step == u"end"

    from qgis.PyQt.QtCore import QPoint
    from qgis.PyQt.QtGui import QMouseEvent

    qgis_app.ensure_app()
    event = QMouseEvent(QMouseEvent.MouseButtonPress, QPoint(10, 10),
                        Qt.RightButton, Qt.RightButton, Qt.NoModifier)
    event.mapPoint = lambda: QgsPointXY(0.0, 0.0)
    tool.canvasPressEvent(event)
    assert recorder.cancelled == 1, recorder.cancelled
    assert tool._step == u"start"
    tool.deactivate()


def _key(key):
    from qgis.PyQt.QtGui import QKeyEvent
    from qgis.PyQt.QtCore import QEvent
    return QKeyEvent(QEvent.KeyPress, key, Qt.NoModifier)


def test_escape_cancels_a_half_drawn_group_first():
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    tool._click(QgsPointXY(0.0, 0.0))
    assert tool._step == u"end"
    tool.keyPressEvent(_key(Qt.Key_Escape))
    assert recorder.cancelled == 1
    assert tool._step == u"start"
    tool.deactivate()


def test_escape_with_nothing_drawn_exits_the_tool():
    """The operator pressed Esc repeatedly and stayed stuck in a tool that eats
    every left-click, which is how they ended up unable to select a feature at all.
    Esc must be able to LEAVE, not only cancel."""
    canvas = _canvas()
    tool, recorder = _tool(canvas)
    unset = []
    tool.canvas = type("C", (), {
        "unsetMapTool": lambda self, t: unset.append(t),
        "refresh": lambda self: None,
        "scene": lambda self: type("S", (), {"removeItem": lambda s, i: None})(),
    })()
    tool.keyPressEvent(_key(Qt.Key_Escape))
    assert unset == [tool], unset


def test_the_tool_never_re_enters_the_canvas_context_menu():
    """Calling canvas.contextMenuEvent from a map tool recurses: the canvas hands the
    event straight back to the tool. It froze the canvas, and then 识别要素 could not
    find anything."""
    import io as _io
    import os as _os
    source = _io.open(_os.path.join(
        _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))),
        "ui", "maptool_draw.py"), encoding="utf-8").read()
    offenders = [line.strip() for line in source.splitlines()
                 if "canvas.contextMenuEvent" in line
                 and not line.strip().startswith("#")
                 and not line.strip().startswith("u\"")]
    assert not offenders, offenders
