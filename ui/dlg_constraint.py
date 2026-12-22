# -*- coding: utf-8 -*-
"""dlg_constraint -- 约束层: how round, and what counts as a corner.

WHY IT EXISTS
-------------
The button used to generate straight away with whatever sat in the project's
JSON: the operator asked for "点击约束层能让我自定义圆角", because 0.5 m is right
for a yard corner and wrong for a 5 m aisle, and finding ``config_<hash>.json``
to change it is not a workflow.

WHAT IT WRITES
--------------
OK writes the five cushion keys into the project's own settings (the same store
the settings dialog and the sidecar mirror use), so:
  * the next click opens on the numbers that produced the layer on screen;
  * the report can still say which numbers were used, and the layer on disk is
    reproducible from the project file alone.

Cancel changes nothing -- not the settings, not the layer.
"""
from __future__ import print_function

from qgis.PyQt.QtWidgets import (QCheckBox, QComboBox, QDialog, QDialogButtonBox,
                                 QDoubleSpinBox, QFormLayout, QLabel, QVBoxLayout)

from ..services import constraint as CONSTRAINT


class ConstraintDialog(QDialog):
    """圆角半径 / 起始内角 / 最短边 / 内环 / 输出样式, then OK to build."""

    def __init__(self, cfg, parent=None):
        super(ConstraintDialog, self).__init__(parent)
        self.cfg = cfg
        self.setWindowTitle(u"Forward Planner：约束层")
        self.setMinimumWidth(560)

        layout = QVBoxLayout(self)

        intro = QLabel(
            u"把 FE 外环的凸角换成圆弧，生成一个可以直接当 FE 用的多边形图层。"
            u"确认后立即生成，并把本工程的 FE 指向它。")
        intro.setWordWrap(True)
        layout.addWidget(intro)

        form = QFormLayout()

        self.radius = QDoubleSpinBox()
        self.radius.setRange(0.05, 5.00)
        self.radius.setSingleStep(0.10)
        self.radius.setDecimals(2)
        self.radius.setSuffix(u" m")
        self.radius.setValue(float(cfg.get("cushion_m") or CONSTRAINT.CUSHION_M))
        self.radius.setToolTip(
            u"每个尖凸角在障碍外侧加的这个半径的圆弧。\n"
            u"挂车要甩过角落，0.5 m 是默认；过大会吃掉可行驶空间，过小挡不住贴角停车。")
        form.addRow(u"圆角半径", self.radius)

        self.sharp = QDoubleSpinBox()
        self.sharp.setRange(60.0, 179.5)
        self.sharp.setSingleStep(5.0)
        self.sharp.setDecimals(1)
        self.sharp.setSuffix(u"°")
        self.sharp.setValue(float(cfg.get("cushion_sharp_deg")
                                  or CONSTRAINT.SHARP_DEG))
        self.sharp.setToolTip(
            u"只做内角小于这个值的凸角。150° = 任何 30° 以上的折角都做；\n"
            u"120° 只做比较尖的角（老默认，126–145° 的堆场角会留成尖角）。")
        form.addRow(u"只做内角小于", self.sharp)

        self.min_edge = QDoubleSpinBox()
        self.min_edge.setRange(0.0, 20.0)
        self.min_edge.setSingleStep(0.5)
        self.min_edge.setDecimals(1)
        self.min_edge.setSuffix(u" m")
        self.min_edge.setValue(float(cfg.get("cushion_min_edge_m") or 0.0))
        self.min_edge.setToolTip(
            u"0 = 关闭（默认）：边短就把圆弧半径缩到这条边的 45%，照做。\n"
            u"设成 1.0 会退回老行为：短于 1 m 的边不做圆角，灯柱这类小障碍会保持尖角。")
        form.addRow(u"最短边过滤", self.min_edge)

        self.holes = QCheckBox(u"内环（洞）的角也做圆角")
        self.holes.setChecked(cfg.flag("cushion_holes"))
        self.holes.setToolTip(
            u"默认不做：洞的角是凹角，圆角会吃掉洞里的行车空间。")
        form.addRow(u"", self.holes)

        self.style = QComboBox()
        self.style.addItem(u"合成一个面（推荐）", u"union")
        self.style.addItem(u"面 + 独立圆（老做法）", u"disc")
        current = (u"%s" % (cfg.get("cushion_style") or u"union")).strip().lower()
        index = self.style.findData(current)
        self.style.setCurrentIndex(index if index >= 0 else 0)
        self.style.setToolTip(
            u"合成一个面：圆角是真的把角换掉（默认）。\n"
            u"面 + 独立圆：老做法，只在需要单独删掉某个圆时用。")
        form.addRow(u"输出样式", self.style)

        layout.addLayout(form)

        self.hint = QLabel()
        self.hint.setWordWrap(True)
        layout.addWidget(self.hint)

        self.output = QLabel()
        self.output.setWordWrap(True)
        self.output.setStyleSheet(u"color: #555555;")
        layout.addWidget(self.output)

        self.warning = QLabel()
        self.warning.setWordWrap(True)
        self.warning.setStyleSheet(u"color: #b00020;")
        layout.addWidget(self.warning)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok |
                                   QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

        for box in (self.radius, self.sharp, self.min_edge):
            box.valueChanged.connect(self._update_hint)
        self.holes.stateChanged.connect(self._update_hint)
        self.style.currentIndexChanged.connect(self._update_hint)
        self._update_hint()

    # -- live text ---------------------------------------------------------
    def _update_hint(self, *_args):
        radius = float(self.radius.value())
        sharp = float(self.sharp.value())
        min_edge = float(self.min_edge.value())
        parts = [u"半径 %.2f m：每个角在外侧顶出 %.2f m" % (radius, radius),
                 u"只做内角 < %.1f° 的凸角" % sharp]
        if min_edge > 0.0:
            parts.append(u"短于 %.1f m 的边不做圆角（老行为）" % min_edge)
        else:
            parts.append(u"边短时圆弧半径按边长 45% 缩小，不跳过")
        if self.holes.isChecked():
            parts.append(u"内环也做")
        self.hint.setText(u"；".join(parts) + u"。")
        self.output.setText(u"输出：%s" % CONSTRAINT.target_path(self.cfg))

        already, layer_name = CONSTRAINT.looks_like_constraint(self.cfg)
        if already:
            self.warning.setText(
                u"当前 FE「%s」已经是约束层，工具会拒绝。"
                u"要重做，请先把 设置 → FE 指回原始围栏。" % layer_name)
        else:
            self.warning.setText(u"")

    # -- result -----------------------------------------------------------
    def values(self):
        return {
            "cushion_m": float(self.radius.value()),
            "cushion_sharp_deg": float(self.sharp.value()),
            "cushion_min_edge_m": float(self.min_edge.value()),
            "cushion_holes": bool(self.holes.isChecked()),
            "cushion_style": u"%s" % (self.style.currentData() or u"union",),
        }

    def apply(self):
        values = self.values()
        for key, value in values.items():
            self.cfg.set(key, value)
        return values
