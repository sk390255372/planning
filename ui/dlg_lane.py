# -*- coding: utf-8 -*-
"""车道线连接器：设置 -- the connector's own dialog, not the planner's.

WHY A SEPARATE DIALOG
---------------------
It reused SettingsDialog, which is titled 港口集卡路径规划 and is full of planner
fields (FE layer, worker threads, driving shape, corridor width). Opening the LANE
connector's settings and being shown the planner's is confusing in the way that
matters: it invites changing the wrong thing. The connector has four settings.

and the one that matters most is `points_are_boundary`, because it decides whether
the points are chained as centre lines or paired into centre lines from the two
boundaries of each aisle.
"""
from __future__ import print_function

from qgis.PyQt.QtWidgets import (QCheckBox, QDialog, QDialogButtonBox, QFileDialog,
                                 QFormLayout, QHBoxLayout, QLabel, QLineEdit,
                                 QPushButton, QVBoxLayout)


class LaneSettingsDialog(QDialog):
    """采集点图层（只读显示）／输出路径／采点类型／严格模式。"""

    def __init__(self, cfg, points_name=u"", parent=None):
        super(LaneSettingsDialog, self).__init__(parent)
        self.setWindowTitle(u"车道线连接器：设置")
        self.resize(680, 260)
        self._cfg = cfg

        layout = QVBoxLayout(self)
        form = QFormLayout()
        layout.addLayout(form)

        if points_name:
            form.addRow(u"采集点图层：", QLabel(points_name))

        row = QHBoxLayout()
        self.out_edit = QLineEdit(u"%s" % (cfg.get("lanes") or u""))
        browse = QPushButton(u"浏览…")
        browse.clicked.connect(self._browse)
        row.addWidget(self.out_edit)
        row.addWidget(browse)
        form.addRow(u"输出图层：", row)

        self.points_are_boundary = QCheckBox(
            u"采点采在车道边界上（先连边界，再推中心线写入 LC）")
        self.points_are_boundary.setToolTip(
            u"不勾：采点在车道中心线上，按 NODE_ID/PARENT_ID/CHILD_ID 直接串成车道线。\n"
            u"勾上：采点在车道边界上，需要 BOUND_ID、SIDE 两个字段；\n"
            u"       先按 BOUND_ID 串成边界线，再把同一 LANE_NAME 的 L/R 配对取中线。")
        self.points_are_boundary.setChecked(cfg.flag("points_are_boundary"))
        form.addRow(u"采点类型：", self.points_are_boundary)

        self.strict = QCheckBox(u"严格模式（有问题就一个字也不写）")
        self.strict.setChecked(cfg.flag("strict"))
        form.addRow(u"", self.strict)

        hint = QLabel(u"提示：边界模式要求采集点带 BOUND_ID（同一条边界的编号）、"
                      u"SIDE（L/R）、LANE_NAME（通道名）。")
        hint.setWordWrap(True)
        layout.addWidget(hint)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Ok).setText(u"OK")
        buttons.button(QDialogButtonBox.Cancel).setText(u"Cancel")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _browse(self):
        path, _filter = QFileDialog.getSaveFileName(
            self, u"车道线输出图层", self.out_edit.text() or u"",
            u"GeoPackage (*.gpkg);;Shapefile (*.shp)")
        if path:
            from .dlg_settings import with_extension
            self.out_edit.setText(with_extension(path, u"*.gpkg"))

    def values(self):
        return {
            "lanes": (u"%s" % (self.out_edit.text() or u"",)).strip(),
            "points_are_boundary": bool(self.points_are_boundary.isChecked()),
            "strict": bool(self.strict.isChecked()),
        }

    def apply(self):
        values = self.values()
        for key, value in values.items():
            self._cfg.set(key, value)
        return values


def points_layer_name(cfg):
    """The survey layer's display name, for the read-only first row."""
    try:
        from ..services import lane as LANE
        layer, problem = LANE.points_layer(cfg)
        if problem or layer is None:
            return u"（未找到采集点图层）"
        return u"%s" % (layer.name(),)
    except Exception:                                 # noqa: BLE001
        return u""

