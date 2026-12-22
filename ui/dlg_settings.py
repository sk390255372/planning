# -*- coding: utf-8 -*-
"""dlg_settings -- the one dialog: FE, output, threads, driving shape.

The ArcMap build had no dialog at all: Settings popped file pickers and wrote a
JSON file, so the thread count and the shape constraints could only be changed by
hand-editing config_<hash>.json. That is why "why is this run slower than
yesterday" had no answer on screen.

Two things this dialog must keep doing:
  * the FE picker lists ONLY polygon layers. A point or line layer silently means
    "no obstacles" to the planner, which is the most dangerous failure in the
    whole tool -- a path straight through a container looks perfectly valid;
  * the thread count says what it will RESOLVE to. "0 = auto" hides the decision,
    and the decision is the difference between 8x and 1x.
"""
from __future__ import print_function

import os

from qgis.PyQt.QtWidgets import (QCheckBox, QComboBox, QDialog,
                                 QDialogButtonBox, QDoubleSpinBox, QFileDialog,
                                 QFormLayout, QGroupBox, QHBoxLayout, QLabel,
                                 QLineEdit, QPushButton, QSpinBox, QVBoxLayout)

from ..core import config as CFG
from ..core import vehicle as VEHICLE
from ..qgisio import layers as LAYERS
from ..qgisio import read as READ
from ..services import store as STORE

#: Filter order matters: the FIRST one is what the dialog offers by default.
OUTPUT_FILTERS = u"Shapefile (*.shp);;GeoPackage (*.gpkg)"


def start_dir(current_text=u""):
    """Where the save dialog opens.

    Not the process CWD: QGIS is launched from a shortcut, so an empty start path
    opens in C:/Windows/System32 -- which is what the operator saw, and it is
    never where the project is. Order: the folder of the path already in the box,
    then the project's own folder, then Documents.
    """
    existing = os.path.dirname(u"%s" % (current_text or u""))
    if existing and os.path.isdir(existing):
        return existing
    project = STORE.project_path()
    if project:
        folder = os.path.dirname(os.path.abspath(project))
        if os.path.isdir(folder):
            return folder
    try:
        from qgis.PyQt.QtCore import QStandardPaths
        location = QStandardPaths.writableLocation(
            QStandardPaths.DocumentsLocation)
        if location:
            return location
    except Exception:
        pass
    return os.path.expanduser(u"~")


def with_extension(path, selected_filter=u""):
    """Give the typed name the extension the chosen filter implies.

    Qt's save dialog does NOT append one here: a name typed without ".shp" would
    be written as a GDAL dataset with no driver and fail at create time.
    """
    path = u"%s" % (path or u"")
    if not path or os.path.splitext(path)[1]:
        return path
    if u"gpkg" in (selected_filter or u"").lower():
        return path + u".gpkg"
    return path + u".shp"


class SettingsDialog(QDialog):
    def __init__(self, cfg, parent=None):
        super(SettingsDialog, self).__init__(parent)
        self.cfg = cfg
        self.setWindowTitle(u"港口集卡路径规划：设置")
        self.setMinimumWidth(520)

        layout = QVBoxLayout(self)

        # ---- layers -----------------------------------------------------
        box = QGroupBox(u"图层")
        form = QFormLayout(box)
        self.fe_combo = QComboBox()
        self.fe_combo.addItem(u"（按工程自动发现）", u"")
        for layer in LAYERS.project_layers():
            if READ.is_polygon(layer):
                self.fe_combo.addItem(layer.name(), layer.source())
        current = u"%s" % (cfg.get("fe") or u"")
        index = self.fe_combo.findData(current)
        if index >= 0:
            self.fe_combo.setCurrentIndex(index)
        # 车型：三条链用不同的运动学模型与几何参数
        self.vehicle = QComboBox()
        from ..core import vehicle as VEHICLE
        for name, text in VEHICLE.PROFILES:
            self.vehicle.addItem(text, name)
        index = self.vehicle.findData(VEHICLE.profile_of(cfg))
        self.vehicle.setCurrentIndex(index if index >= 0 else 0)
        self.vehicle.setToolTip(
            u"集卡：车头 + 挂车，前轮转向，两个刚体。\n"
            u"集卡（Adani 版）：同样前轮转向，按 STT2500E2-D 图纸 + 厂家答复 ——\n"
            u"          车头 6.09×2.55 m（含前伸支架）、轴距 3.50 m、挂车 14.20×2.55 m、\n"
            u"          牵引销在后轴前 0.485 m、最小转弯半径 7 m（不带挂车）、\n"
            u"          固定鞍座、载重 75 t。\n"
            u"正面吊：单机（无挂车），后轴转向，位姿以前轴为参考原点；\n"
            u"          转向 ±62°、轴距 6.0 m、最小转弯半径 8.0 m（实测）。\n"
            u"平板车：单机，全八转向（前组同向、后组反向）——车体中心走\n"
            u"          4.25 / tan δ 的圆弧，δ=28° 时 R=7.99 m；另有蟹行 ±28°（航向不变）。\n"
            u"          没有原地旋转，也没有倒车；包络 15.50 × 3.15 m（含两侧各 0.10 余量）。\n"
            u"三者用不同的运动学模型与几何参数，切换后立即生效。")
        form.addRow(u"车型", self.vehicle)

        # The one flatbed switch that belongs here rather than on the toolbar:
        # whether the machine may use crab at all. It applies to every flatbed
        # path planned after OK, not just one selected row.
        self.flatbed_full8 = QCheckBox(u"无人平板车只使用全八（禁用蟹行）")
        self.flatbed_full8.setChecked(cfg.flag("flatbed_full8"))
        self.flatbed_full8.setToolTip(
            u"勾选：只走全八转向弧，搜索里不再生成蟹行；\n"
            u"不勾：全八 + 蟹行（混合）。\n"
            u"只对无人平板车有效；集卡/正面吊会禁用这一项。")
        form.addRow(u"", self.flatbed_full8)

        form.addRow(u"障碍多边形（FE）", self.fe_combo)

        row = QHBoxLayout()
        shown = u"%s" % (cfg.get("out") or u"",) or STORE.default_output_path()
        self.out_edit = QLineEdit(shown)
        browse = QPushButton(u"浏览…")
        browse.clicked.connect(self._browse_output)
        row.addWidget(self.out_edit)
        row.addWidget(browse)
        form.addRow(u"输出图层", row)
        layout.addWidget(box)

        # ---- machine ----------------------------------------------------
        box = QGroupBox(u"规划")
        form = QFormLayout(box)
        self.threads = QSpinBox()
        self.threads.setRange(0, 32)
        self.threads.setValue(int(cfg.get("threads") or 0))
        self.threads.setSuffix(u" 线程（0 = 自动）")
        self.threads.valueChanged.connect(self._update_hint)
        form.addRow(u"线程数", self.threads)
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        form.addRow(u"", self.hint)

        self.dual_pass = QCheckBox(u"窄趟/宽趟并发（更吃内存，通常更快）")
        self.dual_pass.setChecked(cfg.flag("dual_pass"))
        form.addRow(u"", self.dual_pass)
        self.fast_box = QCheckBox(u"先试快速框，失败再用全框")
        self.fast_box.setChecked(cfg.flag("fast_box"))
        form.addRow(u"", self.fast_box)
        self.sweep = QCheckBox(u"同时写车身/挂车扫掠多边形（仅供检查，明显更慢）")
        self.sweep.setChecked(cfg.flag("sweep"))
        form.addRow(u"", self.sweep)
        layout.addWidget(box)

        # ---- driving shape ---------------------------------------------
        box = QGroupBox(u"驾驶形状（默认全关：它们只能把“有解”变成“无解”）")
        form = QFormLayout(box)
        self.start_straight = _number(cfg.get("start_straight"), -1.0, 200.0,
                                      special=u"自动")
        self.goal_straight = _number(cfg.get("goal_straight"), 0.0, 200.0)
        self.turn_span = _number(cfg.get("turn_span"), 0.0, 200.0)
        self.turn_radius = _number(cfg.get("turn_radius"), 0.0, 200.0)
        self.start_straight.setToolTip(
            u"出库时要先直行多少米才允许打方向。填「自动」= 按每条查询算：\n"
            u"一直直行到终点与车头齐平（像司机那样开到位再转）。\n"
            u"最短路径会一有机会就拐，这项能逼它晚拐；填大了可能变无解。")
        self.goal_straight.setToolTip(
            u"进终点前多少米内禁止打方向。让车提前摆正、直线驶入，\n"
            u"而不是在最后几米硬拧。0 = 不管。")
        self.turn_span.setToolTip(
            u"过了路口之后还能继续打方向的距离。0 = 由搜索自己摊开一个 90 度弯。\n"
            u"设成 ≥12 m 时，一个 90 度转弯才是正常圆弧，而不是扫一大片。")
        self.guide_half_width = _number(cfg.get("guide_half_width"), 1.0, 60.0)
        self.guide_half_width.setToolTip(
            u"走廊的宽度（半宽，米）。只有路径落在这条带子里才允许走。\n"
            u"8 m = 很宽松（通常裁不掉什么，跑起来和自由搜索一样慢）；\n"
            u"3~4 m = 真正能加速，但走廊必须画准，否则会把解裁掉（回退自由搜索）。")
        self.guide_start_free = _number(cfg.get("guide_start_free"), 0.0, 60.0)
        self.guide_start_free.setToolTip(
            u"起点附近这么多米不裁剪：出库那一下通常不在走廊上。")
        self.guide_goal_free = _number(cfg.get("guide_goal_free"), 0.0, 60.0)
        self.guide_goal_free.setToolTip(
            u"终点附近这么多米不裁剪：入库摆正那一下通常也不在走廊上。")
        self.turn_radius.setToolTip(
            u"单圆弧转弯的半径。0 = 用车型的规划默认半径（集卡 8.0 m、正面吊 8.0 m）。\n"
            u"调大 = 更平缓的转弯线，而且会提前转。")
        form.addRow(u"起步直行（自动 = 按查询算转弯点）", self.start_straight)
        form.addRow(u"进终点前直行", self.goal_straight)
        form.addRow(u"转弯跨度", self.turn_span)
        form.addRow(u"转弯半径（0 = 车型默认）", self.turn_radius)
        form.addRow(u"走廊半宽（米）", self.guide_half_width)
        form.addRow(u"走廊起点自由段（米）", self.guide_start_free)
        form.addRow(u"走廊终点自由段（米）", self.guide_goal_free)
        self.h_trailer = QCheckBox(u"启发函数也算挂车（剪枝更强，答案不变）")
        self.h_trailer.setToolTip(
            u"启发函数里也算上挂车：剪枝更强，算得快些，答案不变。")
        self.h_trailer.setChecked(bool(int(cfg.get("h_trailer") or 0)))
        form.addRow(u"", self.h_trailer)
        self.relax_guide = QCheckBox(
            u"松弛解引导（先不带障碍跑一遍，用它的路径当走廊）")
        self.relax_guide.setToolTip(
            u"先解一个不带障碍、其余规矩不变（挂车折角、停靠朝向都一样）的松弛问题，\n"
            u"几千次展开就有结果；再用它的路径当走廊去解真问题。\n"
            u"实测 Adani 入栏 9 组：不用 1/9，用 4/9（加回退 5/9）。\n"
            u"走廊可能把真解裁掉——裁掉了会自动回退自由搜索，只是白跑一趟。")
        self.relax_guide.setChecked(VEHICLE.relax_guide_default(cfg))
        form.addRow(u"", self.relax_guide)

        layout.addWidget(box)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

        # The state the machine implies (greyed trailer options, sweep label) must be
        # applied when the dialog OPENS, not only after the operator touches the combo:
        # reopening the dialog with 正面吊 selected used to show the trailer options
        # enabled and the truck wording, until the combo was switched away and back.
        self._vehicle_before = VEHICLE.profile_of(cfg)
        self.vehicle.currentIndexChanged.connect(self._sync_vehicle)
        self._sync_vehicle(write_defaults=False)
        self._update_hint()

    def _sync_vehicle(self, *_args, **kwargs):
        """Show only what the selected machine can actually use.

        A reach stacker has no trailer, and a flatbed has neither a trailer nor a
        bicycle "straight lead": its 90 deg turn is a 7.99 m arc with crab travel, so
        start/goal straight and the turn span would silently make a legal manoeuvre
        unsolvable. Leaving them editable is how a setting contradicts the machine.
        """
        from ..core import vehicle as VEHICLE

        profile = self.vehicle.currentData()
        single_body = profile in (VEHICLE.REACH_STACKER, VEHICLE.FLATBED)
        flatbed = (profile == VEHICLE.FLATBED)
        # Write the machine's straight lead into the SPIN BOXES so it is visible and
        # editable. Silently defaulting it in the planner made the dialog lie.
        write_defaults = kwargs.get("write_defaults", True)
        if write_defaults and getattr(self, "_vehicle_before", None) != profile:
            params = VEHICLE.get(profile or VEHICLE.TRUCK)
            for box, key in ((self.start_straight, "start_straight_default"),
                             (self.goal_straight, "goal_straight_default")):
                box.setValue(float(params.get(key) or 0.0))
            # The turning radius is per machine as well (truck 8.0, stacker 8.0,
            # flatbed 7.99 = 4.25/tan28). Leaving the previous machine's number in the
            # box made the flatbed plan 8.0 m arcs because the TRUCK had written it.
            self.turn_radius.setValue(float(params.get("turn_radius") or 0.0))
            self._vehicle_before = profile
        self.h_trailer.setEnabled(not single_body)
        if single_body:
            self.h_trailer.setChecked(False)
        self.flatbed_full8.setEnabled(flatbed)
        # Bicycle-only shape constraints: meaningless for the flatbed, which is told
        # its own radius limit (7.99 m) instead. The radius box is disabled too: the
        # planner takes the machine's own 7.99 m and ignores the config value, so
        # leaving it editable made a user-set 12 m a silent no-op.
        for box in (self.start_straight, self.goal_straight, self.turn_span,
                    self.turn_radius):
            box.setEnabled(not flatbed)
        self.sweep.setText(u"同时写车身扫掠多边形（仅供检查，明显更慢）" if single_body
                           else u"同时写车身/挂车扫掠多边形（仅供检查，明显更慢）")
        if flatbed:
            self.sweep.setToolTip(u"平板车是单刚体：只有车身扫掠。")
            self.turn_radius.setToolTip(
                u"平板车固定用自身的 7.99 m 全八圆弧（等效轴距 4.25 m、δ=28°），"
                u"不可在界面上改小或改大。")
        elif single_body:
            self.sweep.setToolTip(u"正面吊是单刚体：只有车身扫掠，没有挂车扫掠。")
            self.turn_radius.setToolTip(
                u"单圆弧转弯的半径。0 = 用车辆最小半径 8.0 m（实测）。\n"
                u"调大 = 更平缓的转弯线，而且会提前转。")
        else:
            self.sweep.setToolTip(u"")
            self.turn_radius.setToolTip(
                u"单圆弧转弯的半径。0 = 用车型的规划默认半径 8.0 m"
                u"（运动学极限 6.928 m：4.0 m 轴距、30° 满舵）。\n"
                u"调大 = 更平缓的转弯线，而且会提前转。")

    # -- helpers ----------------------------------------------------------
    def _browse_output(self):
        current = u"%s" % (self.out_edit.text() or u"",)
        folder = start_dir(current)
        name = os.path.basename(current) or CFG.DEFAULT_OUTPUT_NAME
        path, selected = QFileDialog.getSaveFileName(
            self, u"选择输出图层", os.path.join(folder, name), OUTPUT_FILTERS)
        if path:
            self.out_edit.setText(with_extension(path, selected))

    def _update_hint(self):
        threads, why = CFG.thread_budget(threads=self.threads.value(),
                                         dual_pass=self.dual_pass.isChecked())
        text = u"实际会用 %d 个线程" % threads
        if why:
            text += u"（%s）" % why
        self.hint.setText(text)

    # -- result -----------------------------------------------------------
    def values(self):
        return {
            "fe": u"%s" % (self.fe_combo.currentData() or u"",),
            "out": (u"%s" % (self.out_edit.text() or u"",)).strip(),
            "threads": int(self.threads.value()),
            "dual_pass": bool(self.dual_pass.isChecked()),
            "fast_box": bool(self.fast_box.isChecked()),
            "sweep": bool(self.sweep.isChecked()),
            "start_straight": float(self.start_straight.value()),
            "goal_straight": float(self.goal_straight.value()),
            "turn_span": float(self.turn_span.value()),
            "turn_radius": float(self.turn_radius.value()),
            "guide_half_width": float(self.guide_half_width.value()),
            "guide_start_free": float(self.guide_start_free.value()),
            "guide_goal_free": float(self.guide_goal_free.value()),
            "h_trailer": 1 if self.h_trailer.isChecked() else 0,
            "relax_guide": bool(self.relax_guide.isChecked()),
            "vehicle_profile": u"%s" % (self.vehicle.currentData() or u"truck",),
            "flatbed_full8": bool(self.flatbed_full8.isChecked()),
        }

    def apply(self):
        values = self.values()
        for key, value in values.items():
            self.cfg.set(key, value)
        return values


def _number(value, low, high, special=None):
    spin = QDoubleSpinBox()
    spin.setRange(low, high)
    if special is not None:
        # Shown instead of the minimum value. -1 is the "compute it per query"
        # sentinel for start_straight, and a spin box that silently clamps it to
        # 0 would quietly turn the feature off.
        spin.setSpecialValueText(special)
    spin.setDecimals(2)
    spin.setSingleStep(0.5)
    try:
        spin.setValue(float(value or 0.0))
    except (TypeError, ValueError):
        spin.setValue(0.0)
    return spin
