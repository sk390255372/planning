# -*- coding: utf-8 -*-
"""dlg_bay_settings -- 入栏规划器（旧版）的设置对话框.

WHY IT EXISTS
-------------
The button used to pop up a READ-ONLY summary (BAY.settings_summary): the
operator saw every number and could change none of them. Everything that
summary lists is editable here, and OK writes it into the project's own
settings (the same store the Forward Planner dialog uses), so the next
校验/生成 uses the new values and the project keeps them.

Cancel changes nothing -- not the settings, not a layer.

The fields that matter on a cloud export:
  * 连接表  -- a layer, or lane_links.json (the export's only connectivity file);
  * 进场/出栏引线 (bay_approach_m) -- 0 = machine-derived (20 m for the truck);
    the Adani first bay sits 14.6 m from the lane start, so 0 skips every 进栏
    and this field is what makes them appear again;
  * 每批写入组数 (bay_group_limit) -- the old planner queues 4 by default.
"""
from __future__ import print_function

import os

from qgis.PyQt.QtWidgets import (QCheckBox, QDialog, QDialogButtonBox,
                                 QDoubleSpinBox, QFileDialog, QFormLayout,
                                 QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                                 QPushButton, QSpinBox, QVBoxLayout)

from .dlg_settings import with_extension


class BaySettingsDialog(QDialog):
    """入栏规划器（旧版）: 图层 + 派生参数 + 运行参数."""

    def __init__(self, cfg, parent=None):
        super(BaySettingsDialog, self).__init__(parent)
        self._cfg = cfg
        self._edits = {}
        self.setWindowTitle(u"入栏规划器：设置")
        self.setMinimumWidth(640)

        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(
            u"图层留空 = 按工程自动发现。连接表可以是一个带 LANE_CODE/OUT_IDS 的图层，"
            u"也可以选云控导出的 lane_links.json。"))

        # ---- 图层 ------------------------------------------------------
        layers = QGroupBox(u"图层")
        form = QFormLayout(layers)
        self._file_row(form, u"lanes", u"车道层（LC）",
                       u"Shapefile/GeoPackage (*.shp *.gpkg);;所有文件 (*)")
        self._file_row(form, u"bays", u"贝位层（BP）",
                       u"Shapefile/GeoPackage (*.shp *.gpkg);;所有文件 (*)")
        self._file_row(form, u"links", u"连接表",
                       u"连接表 (*.json *.gpkg *.shp *.dbf);;所有文件 (*)")
        self._file_row(form, u"fe", u"围栏 FE",
                       u"Shapefile/GeoPackage (*.shp *.gpkg);;所有文件 (*)")
        self._file_row(form, u"out", u"输出图层",
                       u"Shapefile/GeoPackage (*.shp *.gpkg)", save=True)
        layout.addWidget(layers)

        # ---- 派生 ------------------------------------------------------
        derive = QGroupBox(u"派生")
        form2 = QFormLayout(derive)
        self.head_bay_index = QSpinBox()
        self.head_bay_index.setRange(0, 50)
        self.head_bay_index.setSpecialValueText(u"0 = 用默认（第 1 个）")
        self.head_bay_index.setValue(int(cfg.get("head_bay_index") or 0))
        self.head_bay_index.setToolTip(
            u"旧 schema：一排里第几个点算头贝位（1 起）。1 = 第一个。")
        form2.addRow(u"头贝位序号", self.head_bay_index)

        self.bay_approach_m = QDoubleSpinBox()
        self.bay_approach_m.setRange(0.0, 120.0)
        self.bay_approach_m.setSingleStep(1.0)
        self.bay_approach_m.setDecimals(1)
        self.bay_approach_m.setSpecialValueText(u"0 = 按车型自动")
        self.bay_approach_m.setSuffix(u" m")
        try:
            self.bay_approach_m.setValue(float(cfg.get("bay_approach_m") or 0.0))
        except (TypeError, ValueError):
            self.bay_approach_m.setValue(0.0)
        self.bay_approach_m.setToolTip(
            u"进场和出栏的引线长度。0 = 按车型（卡车 20 m）。\n"
            u"贝位离车道起点比它近的会被跳过（报「贝位离车道起点太近」）。")
        form2.addRow(u"进场/出栏引线", self.bay_approach_m)

        self.bay_group_limit = QSpinBox()
        self.bay_group_limit.setRange(0, 10000)
        self.bay_group_limit.setSpecialValueText(u"0 = 全部")
        self.bay_group_limit.setValue(int(cfg.get("bay_group_limit") or 0))
        self.bay_group_limit.setToolTip(
            u"每次「生成入栏组」最多写入多少组（0 = 全部）。")
        form2.addRow(u"每批写入组数", self.bay_group_limit)

        self.skip_lanes = QLineEdit(u"%s" % (cfg.get("bay_skip_lanes") or u""))
        self.skip_lanes.setPlaceholderText(u"例如 1M0102,2M0102,3M0102（逗号分隔，留空 = 不跳）")
        self.skip_lanes.setToolTip(
            u"这些 laneID 的车道整条不生成入栏组（贝位也不参与）。\n"
            u"1M0102 / 2M0102 / 3M0102 的贝号与行车方向相反，先跳过它们。")
        form2.addRow(u"跳过的车道", self.skip_lanes)

        self.turn_standoff_m = QDoubleSpinBox()
        self.turn_standoff_m.setRange(0.0, 60.0)
        self.turn_standoff_m.setSingleStep(1.0)
        self.turn_standoff_m.setDecimals(1)
        self.turn_standoff_m.setSuffix(u" m")
        self.turn_standoff_m.setValue(float(cfg.get("turn_standoff_m") or 0.0))
        form2.addRow(u"转向点回退", self.turn_standoff_m)

        self.map_margin_m = QDoubleSpinBox()
        self.map_margin_m.setRange(0.0, 200.0)
        self.map_margin_m.setSingleStep(5.0)
        self.map_margin_m.setDecimals(1)
        self.map_margin_m.setSuffix(u" m")
        self.map_margin_m.setValue(float(cfg.get("map_margin_m") or 0.0))
        form2.addRow(u"数据范围边距", self.map_margin_m)
        layout.addWidget(derive)

        # ---- 运行 ------------------------------------------------------
        run = QGroupBox(u"运行")
        form3 = QFormLayout(run)
        self.threads = QSpinBox()
        self.threads.setRange(0, 64)
        self.threads.setSpecialValueText(u"0 = 自动")
        self.threads.setValue(int(cfg.get("threads") or 0))
        form3.addRow(u"线程数", self.threads)

        self.dual_pass = QCheckBox(u"双趟（窄/宽两遍并发）")
        self.dual_pass.setChecked(cfg.flag("dual_pass"))
        form3.addRow(u"", self.dual_pass)
        self.fast_box = QCheckBox(u"先试快速框，失败再用全框")
        self.fast_box.setChecked(cfg.flag("fast_box"))
        form3.addRow(u"", self.fast_box)
        layout.addWidget(run)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Ok).setText(u"OK")
        buttons.button(QDialogButtonBox.Cancel).setText(u"Cancel")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _file_row(self, form, key, label, filt, save=False):
        edit = QLineEdit(u"%s" % (self._cfg.get(key) or u""))
        edit.setPlaceholderText(u"（按工程自动）")
        button = QPushButton(u"浏览…")

        def _pick():
            current = (u"%s" % (edit.text() or u"",)).strip()
            if save:
                path, chosen = QFileDialog.getSaveFileName(self, label, current, filt)
                if path:
                    edit.setText(with_extension(path, chosen))
            else:
                path, _chosen = QFileDialog.getOpenFileName(self, label, current, filt)
                if path:
                    edit.setText(path)

        button.clicked.connect(_pick)
        row = QHBoxLayout()
        row.addWidget(edit)
        row.addWidget(button)
        form.addRow(label, row)
        self._edits[key] = edit
        return edit

    def values(self):
        out = {}
        for key, edit in self._edits.items():
            out[key] = (u"%s" % (edit.text() or u"",)).strip()
        out.update({
            "head_bay_index": int(self.head_bay_index.value()),
            "bay_approach_m": float(self.bay_approach_m.value()),
            "bay_group_limit": int(self.bay_group_limit.value()),
            "bay_skip_lanes": (u"%s" % (self.skip_lanes.text() or u"",)).strip(),
            "turn_standoff_m": float(self.turn_standoff_m.value()),
            "map_margin_m": float(self.map_margin_m.value()),
            "threads": int(self.threads.value()),
            "dual_pass": bool(self.dual_pass.isChecked()),
            "fast_box": bool(self.fast_box.isChecked()),
        })
        return out

    def apply(self):
        values = self.values()
        for key, value in values.items():
            self._cfg.set(key, value)
        return values
