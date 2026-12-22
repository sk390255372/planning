# -*- coding: utf-8 -*-
"""maptool_draw -- click a group onto the map.

WHY TWO CLICKS AND NOT FOUR
---------------------------
The first version asked for two clicks per pose: one for the position, one "in the
direction". That reads fine on paper and is miserable in practice -- the position
is pinned at the first click, so while the operator clicks around to set a heading
the pose does not move. Their words: "一直固定在一个点", the tool feels stuck.

So a group is now ONE segment:

    click 1 = 起点      click 2 = 终点

and both headings come from the segment's own direction, which is what the
operator is actually drawing. The goal heading is then corrected by 摆正 (snap to
the nearest fence edge, within 20 m / 5 degrees), which is the feature this whole
tool exists for.

THREE MODES, ONE PER BUTTON
---------------------------
aligned  (画组)        two clicks: 起点, 终点. Each heading comes from the LANE the
                        point sits on -- "两点所在的 LC 航向", the start's lane for
                        the start and the end's lane for the end. That is what makes
                        a turn drawable: click on the entry lane, click on the exit
                        lane, and the two headings differ by themselves.
three    (画组（三点）)  three clicks: 起点, 终点, then one more point whose
                        direction FROM THE END sets the terminal heading. The start
                        still takes the start->end direction. This is for a bay that
                        is entered one way and left another.
There used to be a third mode (画组（含挂车朝向）) for drawing a folded trailer at the
start. The operator does not use it: the rigs start in line, and the planner aligns
the trailer itself. It was removed rather than left as a button nobody presses --
a toolbar full of options that do not apply is its own kind of bug.

A LANE GIVES A HEADING, NEVER A POSITION
----------------------------------------
The first version snapped the whole pose onto the lane centreline, so a click two
metres off a lane silently MOVED the pose -- "这个位姿跟我想要的不一样". The heading
belongs to the lane; the position belongs to the operator. A click near a lane now
keeps its position and takes only the direction.

When nothing is close enough there is no lane heading to use, and the segment
direction is the fallback: two clicks still draw a straight-line group anywhere.
Hold **Shift** on the second click in ``aligned`` for the third click without
switching buttons.

Rubber band only: no in-memory feature class, no layer refresh per click.
"""
from __future__ import print_function

import math

from qgis.PyQt.QtCore import Qt, pyqtSignal
from qgis.PyQt.QtGui import QColor
from qgis.core import Qgis, QgsGeometry, QgsPointXY
from qgis.gui import QgsMapToolEmitPoint, QgsRubberBand

from ..core import poses as POSES
from ..qgisio import layers as LAYERS
from ..qgisio import read as READ

#: The trailer's absolute articulation limit is 72 degrees; warn well before it.
FOLD_WARN = math.radians(60.0)

#: A click this close to the previous one carries no direction.
MIN_SEGMENT_M = 0.05


class DrawGroupTool(QgsMapToolEmitPoint):
    """Emits group_ready(start, end, trailer_phi, replaces) when a group is done."""

    group_ready = pyqtSignal(object, object, object, bool)
    cancelled = pyqtSignal()

    def __init__(self, canvas, mode=u"aligned"):
        super(DrawGroupTool, self).__init__(canvas)
        self.canvas = canvas
        self.mode = mode
        self.setCursor(Qt.CrossCursor)

        self._step = u"start"     # start -> end -> (end_heading) -> done
        self._start = None        # (x, y, phi|None) -- phi filled in at click 2
        self._start_fixed = False  # the start came from a lane: its heading stays
        self._end = None

        self._lanes = {}
        self.lane_source = u"无"
        self._snap_max = 4.0
        #: Position snapping is separate from heading snapping: the heading radius is
        #: generous (4 m) because it only decides "which lane am I on", while moving the
        #: POSITION is a real change to the group and has to be tight.
        self._snap_pose = True
        self._snap_pose_max = 0.5
        #: "起点吸附 0.31 m" style notes for the confirmation message.
        self.last_snap_notes = []
        try:
            from ..services import store as STORE
            cfg = STORE.config()
            self._snap_max = float(cfg.get("snap_max_m") or 4.0)
            self._snap_pose = bool(cfg.flag("snap_pose_to_lane"))
            self._snap_pose_max = float(cfg.get("snap_pose_max_m") or 0.5)
        except Exception:
            pass
        self._load_lanes()

        # QGIS 3 takes a GEOMETRY TYPE here, not the QGIS-2 "is it a polygon"
        # bool: QgsRubberBand(canvas, False) raises
        #   TypeError: argument 2 has unexpected type 'bool'
        # the moment the tool is constructed, i.e. the 画组 button does nothing but
        # print a traceback.
        self._band = QgsRubberBand(canvas, Qgis.GeometryType.Line)
        self._band.setColor(QColor(255, 140, 0))
        self._band.setWidth(2)

    # -- lane snapping ----------------------------------------------------
    #: Name fragments of layers that are NOT lane centrelines, even though they
    #: contain "LC": LC_LEFT / LC_Boundary_siwei are offsets and boundaries, and
    #: their heading is not the traffic direction.
    #: CONNECTION: the Adani export carries a 572-line lane_connections layer. Its
    #: name contains "LANE" and it has more lines than LC (124), so the scoring
    #: below picked IT as the lane centreline and took every drawn heading from a
    #: junction connector instead of the lane -- the poses came out 24 deg off
    #: (105.9 vs 129.5) and the trailer was drawn into the containers. A
    #: connection is not a lane.
    _NOT_CENTRELINE = (u"BOUNDARY", u"LEFT", u"RIGHT", u"SIWEI", u"OFFSET",
                       u"EDGE", u"CENTERLINE_L", u"BOUND_",
                       u"CONNECTION", u"连接")

    def _pick_lane_layer(self):
        """The lane centreline layer, chosen by NAME and size.

        LAYERS.find returns the first line layer for a project whose layer has no
        LANE_NAME field -- which in this yard is LC_LEFT or LC_Boundary_siwei, not
        the centreline. Picking here keeps the choice explainable: prefer a layer
        named LC / LANE / 车道, refuse the offset-looking ones, and among equals
        take the one with the most lines.
        """
        best = None
        for layer in LAYERS.project_layers():
            try:
                if LAYERS.geom_kind(layer) != u"line":
                    continue
                count = layer.featureCount()
            except Exception:
                continue
            if count <= 0:
                continue
            name = (u"%s" % (layer.name() or u"")).upper()
            if any(bad in name for bad in self._NOT_CENTRELINE):
                continue
            if name == u"LC":
                score = 3
            elif u"LANE" in name or u"车道" in name:
                score = 3
            elif u"LC" in name:
                score = 2
            else:
                continue
            key = (score, count)
            if best is None or key > best[0]:
                best = (key, layer)
        return best[1] if best else None

    def _load_lanes(self):
        """Cache the lane centrelines once, at activation.

        Re-reading them per click is what made the ArcMap tool feel sluggish: each
        click re-ran layer discovery, which walks the whole TOC.
        """
        self.lane_source = u"无"
        layer = self._pick_lane_layer()
        if layer is None:
            try:
                layer, _why = LAYERS.find(LAYERS.ROLE_LANES)
            except Exception:
                layer = None
        if layer is None:
            return
        lanes = {}
        try:
            lanes = READ.read_lanes(layer)
        except Exception:
            lanes = {}
        if not lanes:
            # geometry-only fallback: the yard's LC layer has no LANE_NAME
            try:
                lanes = READ.read_lane_lines(layer)
            except Exception:
                lanes = {}
        self._lanes = lanes
        self.lane_source = (u"%s（%d 条）" % (layer.name(), len(lanes))
                            if lanes else u"%s（读不出线）" % layer.name())

    def _lane_heading(self, point):
        """The heading of the lane this click sits on, or None.

        Heading only: the click's POSITION is what the operator placed, and moving
        it onto the centreline is how the old tool produced poses nobody drew.
        Position snapping is a separate, opt-in decision -- see ``_land``.
        """
        if not self._lanes:
            return None
        hit = POSES.snap_to_lanes(self._lanes, point.x(), point.y(),
                                  self._snap_max)
        if hit is None:
            return None
        return hit[1][2]

    def _land(self, point, label):
        """Where this click lands, and what to tell the operator about it.

        The vehicle matches its start pose ON the lane centreline, so a click 0.3 m
        beside the drawn line can plan here and still fail to start there. Snapping the
        POSITION onto the lane fixes that, but it must be tight and it must be said out
        loud: the first version moved poses silently and the operator's complaint was
        "这个位姿跟我想要的不一样".
        """
        x, y = point.x(), point.y()
        if not self._snap_pose or not self._lanes:
            return (x, y), None
        hit = POSES.snap_pose_to_lanes(self._lanes, x, y, 0.0, self._snap_pose_max)
        if hit is None:
            nearest = POSES.snap_to_lanes(self._lanes, x, y, self._snap_max)
            if nearest is not None and nearest[2] > self._snap_pose_max:
                return (x, y), (u"%s离 LC %.2f m（> %.2f m），未吸附"
                                % (label, nearest[2], self._snap_pose_max))
            return (x, y), None
        pose, dist, code = hit
        if dist < 0.005:
            return (pose[0], pose[1]), None
        return (pose[0], pose[1]), (u"%s吸附 %.2f m 到 LC「%s」" % (label, dist, code))

    # -- state ------------------------------------------------------------
    def _reset(self):
        self._step = u"start"
        self._start = None
        self._start_fixed = False
        self._end = None
        # One list per group: a leftover note from the previous group would be reported
        # against a pose it never described.
        self.last_snap_notes = []
        self._band.reset(Qgis.GeometryType.Line)

    def _anchor(self):
        if self._end is not None:
            return (self._end[0], self._end[1])
        if self._start is not None:
            return (self._start[0], self._start[1])
        return None

    def _preview(self, point):
        """Line from the placed anchor to the cursor, so the next click is obvious."""
        self._band.reset(Qgis.GeometryType.Line)
        anchor = self._anchor()
        if anchor is None:
            return
        self._band.setToGeometry(
            QgsGeometry.fromPolylineXY([QgsPointXY(anchor[0], anchor[1]),
                                        QgsPointXY(point.x(), point.y())]),
            None)  # None = the canvas CRS; the tool never reprojects
        self._band.setWidth(2 if self._step != u"start" else 1)

    # -- events -----------------------------------------------------------
    def canvasMoveEvent(self, event):        # noqa: N802 (Qt API)
        self._preview(event.mapPoint())

    def canvasPressEvent(self, event):       # noqa: N802 (Qt API)
        if event.button() == Qt.RightButton:
            # Right-click CANCELS while a group is half-drawn, and otherwise goes
            # through to QGIS. Swallowing it unconditionally replaced QGIS's layer
            # menu (属性 / 缩放至要素 / 打开属性表) with a three-item stub, so the
            # operator could not inspect a feature while the tool was active.
            if self._step != u"start":
                self._reset()
                self.cancelled.emit()
                event.accept()
                return
            # NOTE: do NOT call canvas.contextMenuEvent() from a map tool -- the
            # canvas forwards the event straight back to the tool and it recurses
            # until the canvas stops responding. Letting the press through is
            # enough: QGIS then builds its own menu.
            super(DrawGroupTool, self).canvasPressEvent(event)
            return
        if event.button() != Qt.LeftButton:
            super(DrawGroupTool, self).canvasPressEvent(event)
            return
        self._click(event.mapPoint(), event.modifiers())

    def keyPressEvent(self, event):          # noqa: N802 (Qt API)
        if event.key() in (Qt.Key_Escape, Qt.Key_Backspace):
            # Two levels, because one was not enough: Esc cancels the group being
            # drawn; with nothing drawn it EXITS the tool. Pressing it repeatedly
            # and staying stuck in a tool that eats every left-click is how the
            # operator ended up unable to select anything at all.
            if self._step != u"start" or self._start is not None:
                self._reset()
                self.cancelled.emit()
                event.accept()
                return
            self._reset()
            self.cancelled.emit()
            try:
                self.canvas.unsetMapTool(self)
            except Exception:
                pass
            event.accept()
            return
        super(DrawGroupTool, self).keyPressEvent(event)

    # -- the state machine -------------------------------------------------
    def _click(self, point, modifiers=Qt.NoModifier):
        lane_heading = self._lane_heading(point)
        label = u"起点" if self._step == u"start" else u"终点"
        pos, note = self._land(point, label)
        if note:
            self.last_snap_notes.append(note)

        if self._step == u"start":
            # store the POSITION the operator clicked -- snapped onto the lane when the
            # snap is on and the click was within snap_pose_max_m; the heading may come
            # from the lane, or not be known until the second click
            self._start = (pos[0], pos[1], lane_heading)
            self._start_fixed = lane_heading is not None
            self._step = u"end"
            self._preview(point)
            return

        if self._step == u"end":
            segment = POSES.heading_between((self._start[0], self._start[1]), pos)
            # 起点航向：起点所在 LC 的航向；没有 LC 就用连线方向
            if not self._start_fixed:
                if segment is None:
                    return
                self._start = (self._start[0], self._start[1], segment)
            if self.mode == u"three":
                # 终点航向由第三点决定，先只记位置
                self._end = (pos[0], pos[1], lane_heading)
                self._step = u"end_heading"
                self._preview(point)
                return
            # 终点航向：终点所在 LC 的航向；没有 LC 就用连线方向
            end_heading = lane_heading
            if end_heading is None:
                end_heading = segment if segment is not None else self._start[2]
            self._end = (pos[0], pos[1], end_heading)
            if modifiers & Qt.ShiftModifier and lane_heading is None:
                self._step = u"end_heading"
                self._preview(point)
                return
            self._step = u"done"
            self._advance()
            return

        if self._step == u"end_heading":
            # 终点 -> 这个点 的连线方向就是终点航向
            phi = POSES.heading_between((self._end[0], self._end[1]),
                                        (point.x(), point.y()))
            if phi is None:
                return
            self._end = (self._end[0], self._end[1], phi)
            self._step = u"done"
            self._advance()
            return

    def _advance(self):
        if self._step == u"done":
            self._finish()

    def _finish(self):
        start, end = self._start, self._end
        # The snap notes describe the group that is being committed; keep them across
        # the reset so the caller can put them in the confirmation message.
        notes = list(self.last_snap_notes)
        self._reset()
        self.last_snap_notes = notes
        try:
            self.canvas.refresh()
        except Exception:
            pass
        # trailer_phi stays in the signal (and in the ledger) as None: older groups
        # carry a value, and the planner reads it as "trailer in line".
        self.group_ready.emit(start, end, None, False)

    def deactivate(self):
        try:
            self._band.reset(Qgis.GeometryType.Line)
            self.canvas.scene().removeItem(self._band)
        except Exception:
            pass
        super(DrawGroupTool, self).deactivate()
