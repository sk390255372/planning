# -*- coding: utf-8 -*-
"""toolbar -- what the toolbars contain, and how they are built.

ONE TABLE, and it is the single source of truth for the buttons: order, caption,
tooltip, the plugin method each one calls, and its icon. Adding a feature is
adding rows.

TWO TOOLBARS, NOT THREE
-----------------------
The ArcMap build had four, because each add-in shipped separately. "Forward
Planner Guide" is deliberately NOT here: a corridor is an input to the same Run
(same groups, same FE, same output schema, same search), so it is a mode on the
one Forward Planner toolbar. Two toolbars would mean two places to choose FE and
two output layers to compare by hand.

Button captions keep the original Chinese where the original had Chinese: an
operator coming from ArcMap should find the same words in the same order.
"""
from __future__ import print_function

import os

from qgis.PyQt.QtCore import Qt
from qgis.PyQt.QtGui import QIcon
from qgis.PyQt.QtWidgets import QAction, QLabel, QToolBar

from qgis.core import QgsApplication

#: (key, toolbar, caption, tooltip, plugin-method, theme-icon)
ACTIONS = [
    # ---- Forward Planner：画组 -------------------------------------------
    ("fp.draw_group", u"Forward Planner", u"画组",
     u"两点一组：起点位置、终点位置。开着车道层时会吸附到车道中心线",
     "on_fp_draw_group", u"icons/draw_two.svg"),
    ("fp.draw_three", u"Forward Planner", u"画组（三点）",
     u"三点：起点、终点、再点一下定【终点车头】航向（起点航向取起点所在 LC）",
     "on_fp_draw_three", u"icons/draw_three.svg"),
    # ---- Run + 引导（原来独立的 Forward Planner Guide）-------------------
    ("fp.preview", u"Forward Planner", u"位姿预检",
     u"把每个组的起点/终点按整车尺寸画出来，撞障碍的标红——先看是不是画错了",
     "on_fp_preview", "mActionShowAllLayers.svg"),
    ("fp.run", u"Forward Planner", u"Run",
     u"规划所有待生成的组，写进输出图层",
     "on_fp_run", "mActionPlay.svg"),
    ("fp.replace_lc", u"Forward Planner", u"换入 LC",
     u"把选中的 forward path 几何写入选中的 LC 要素（原地替换，保留 LC 属性）",
     "on_fp_replace_lc", "mActionCaptureLine.svg"),
    ("fp.guide_build", u"Forward Planner", u"建走廊",
     u"为每个待规划的组生成一条 reference corridor，写进 guide_lines 图层",
     "on_guide_build", "mActionAdd.svg"),
    ("fp.guide_toggle", u"Forward Planner", u"引导：关",
     u"切换引导模式：关 / 自动 / 强制。走廊只裁剪搜索范围，失败会自动回退",
     "on_guide_toggle", "mActionReverseLine.svg"),
    # ---- 组队列 ----------------------------------------------------------
    ("fp.guide_compare", u"Forward Planner", u"引导诊断",
     u"同一组跑两遍（自由 vs 引导），比展开节点数——用数字回答走廊到底有没有用",
     "on_guide_compare", "mActionDiff.svg"),
    ("fp.guide_layer", u"Forward Planner", u"走廊图层",
     u"把走廊图层加到工程里，用 QGIS 的添加线要素自己画走廊（比自动的更贴合实际）",
     "on_guide_layer", "mActionNewMemoryLayer.svg"),
    ("fp.paths", u"Forward Planner", u"路径属性",
     u"列出输出图层里每条路径：组号、长度、点数、状态（不用去开属性表）",
     "on_fp_paths", "mActionOpenTable.svg"),
    ("fp.show", u"Forward Planner", u"显示组队列",
     u"列出已保存的组与它们的位姿",
     "on_fp_show", "mActionFormView.svg"),
    ("fp.copy_groups", u"Forward Planner", u"复制组",
     u"把以前规划过的组按原坐标重新放入待规划队列（换 FE 对比时用）",
     "on_fp_copy_groups", "mActionEditCopy.svg"),
    ("fp.clear", u"Forward Planner", u"清除未生成",
     u"只清掉还没生成的组；已生成的留着（重画靠它去重）",
     "on_fp_clear", "mActionEditTable.svg"),
    ("fp.delete", u"Forward Planner", u"删除组",
     u"删掉选中的组（没选中就删最后一组），连它输出图层里的行一起删",
     "on_fp_delete", "mActionFilter.svg"),
    ("fp.purge", u"Forward Planner", u"清空",
     u"一次清掉全部组（或只清已生成的），连同输出行、扫掠行",
     "on_fp_purge", "mActionShowAllLayers.svg"),
    # ---- 设置 / 约束层 / 扫掠 / 帮助 -------------------------------------
    ("fp.settings", u"Forward Planner", u"设置",
     u"选 FE 与输出图层、线程数、驾驶形状、引导模式",
     "on_fp_settings", "mActionOptions.svg"),
    ("fp.constraint", u"Forward Planner", u"约束层",
     u"给 FE 的凸角加垫圆，生成一个可直接当 FE 用的约束层",
     "on_constraint", "mActionCalculateField.svg"),
    ("fp.sweep", u"Forward Planner", u"扫掠开关",
     u"切换是否同时写车身/挂车扫掠多边形（仅供检查，明显更慢）",
     "on_fp_sweep", "mActionMeasure.svg"),
    ("fp.help", u"Forward Planner", u"帮助",
     u"画组、Run、引导的用法与状态码含义",
     "on_fp_help", "mActionHelpContents.svg"),
    # ---- 入栏规划器 MW版（独立工具条，原入栏规划器不动）------------------
    ("mawan.check", u"入栏规划器 MW版", u"数据检查",
     u"只读检查 MW 版的 LC/BP/FE：virtual=1/CLOSE/P 线排除、BP 按 laneID 归属、目标候选统计",
     "on_mawan_check", "mActionCalculateField.svg"),
    ("mawan.generate", u"入栏规划器 MW版", u"生成推点",
     u"按箭头末端找目标、跳过已连通、排除 FE 重叠线；写 MW 推点图层并入 Forward Planner 组队列；重置到第 1 批",
     "on_mawan_generate", "mActionAdd.svg"),
    ("mawan.next", u"入栏规划器 MW版", u"下一批",
     u"跳过已生成/已入队的组，按组上限继续推下一批；不用再跑上次那 20 组",
     "on_mawan_next", "mActionPlay.svg"),
    ("mawan.retry", u"入栏规划器 MW版", u"按失败回退",
     u"把 Run 后未生成的 MW 组起点沿 start_lane 回退，清掉旧走廊，再 Run",
     "on_mawan_retry", "mActionRefresh.svg"),
    ("mawan.audit", u"入栏规划器 MW版", u"推点审计",
     u"黑盒规则审计：只读 mawan_rules.gpkg 与当前地图 V0 车道，不读取 learning map 的 virtual=1",
     "on_mawan_audit", "mActionCalculateField.svg"),
    ("mawan.rules", u"入栏规划器 MW版", u"路口规则",
     u"从 virtual=1 路线导入车道对接规则到 mawan_rules.gpkg；manual 规则不被覆盖",
     "on_mawan_rules", "mActionNewVectorLayer.svg"),
    ("mawan.repair_crs", u"入栏规划器 MW版", u"修复坐标系",
     u"把工程与本工程内无坐标系的图层设成本地米制（PORT_LOCAL_METRIC）",
     "on_mawan_repair_crs", "mActionShowAllLayers.svg"),
    ("mawan.settings", u"入栏规划器 MW版", u"设置",
     u"查看 MW 版自动发现的 LC/BP/FE、目标搜索参数和组上限",
     "on_mawan_settings", "mActionOptions.svg"),
    ("mawan.help", u"入栏规划器 MW版", u"帮助",
     u"MW 版的输入口径、与原入栏规划器的关系和下一步",
     "on_mawan_help", "mActionHelpContents.svg"),
    # ---- 车道线连接器 ----------------------------------------------------
    ("lane.connect", u"车道线连接器", u"生成车道线",
     u"按 NODE_ID / PARENT_ID / CHILD_ID 把采集点连成车道线",
     "on_lane_connect", "mActionCaptureLine.svg"),
    ("lane.validate", u"车道线连接器", u"校验属性",
     u"只检查父/子节点属性是否写错，不写任何文件",
     "on_lane_validate", "mActionCalculateField.svg"),
    ("lane.settings", u"车道线连接器", u"设置",
     u"看看会用哪个采集点图层、车道线写到哪",
     "on_lane_settings", "mActionOptions.svg"),
    ("lane.help", u"车道线连接器", u"帮助",
     u"字段约定与连线规则",
     "on_lane_help", "mActionHelpContents.svg"),
    # ---- 入栏规划器（阶段 2，暂不再改）-----------------------------------
    ("bay.validate", u"入栏规划器", u"校验属性",
     u"检查车道、贝位与连接表的属性是否写错；不写任何文件",
     "on_validate", "mActionCalculateField.svg"),
    ("bay.prepare", u"入栏规划器", u"建连接表",
     u"建/补一张连接表，车道码自动填好；OUT_IDS 由人填",
     "on_prepare_links", "mActionNewVectorLayer.svg"),
    ("bay.generate", u"入栏规划器", u"生成入栏组",
     u"按连接表推出所有机动，写进规划器的组队列",
     "on_generate", "mActionAdd.svg"),
    ("bay.infer", u"入栏规划器", u"反推入栏组",
     u"按贝位目标在单向道路上反推起点/终点",
     "on_infer", "mActionReverseLine.svg"),
    ("bay.settings", u"入栏规划器", u"设置",
     u"查看本工程自动发现的图层与机械设置",
     "on_bay_settings", "mActionOptions.svg"),
    ("bay.repair_crs", u"入栏规划器", u"修复工程坐标系",
     u"把工程与本工程内无坐标系的图层设成本地米制（PORT_LOCAL_METRIC）",
     "on_repair_crs", "mActionShowAllLayers.svg"),
    ("bay.help", u"入栏规划器", u"帮助",
     u"字段约定与用法",
     "on_bay_help", "mActionHelpContents.svg"),
]

#: Toolbars in the order they appear. A toolbar with no actions is not created --
#: an empty QToolBar still draws a handle, and empty handles read as "the plugin
#: is broken".
TOOLBARS = (u"Forward Planner", u"入栏规划器", u"入栏规划器 MW版",
            u"车道线连接器")

ICON_DIR = u":/images/themes/default/"

#: This plugin's own icons. Three toolbars full of near-identical theme glyphs is
#: how the operator ended up asking "哪个是哪个": 画组 / 画组（三点）/
#: 画组（含挂车朝向） all carried mActionCaptureLine.svg.
LOCAL_ICON_DIR = os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), u"icons")


def _icon(name):
    if not name:
        return QIcon()
    local = name if os.path.isabs(name) else os.path.join(LOCAL_ICON_DIR, name)
    if name.lower().endswith(u".svg") and os.path.exists(
            os.path.join(LOCAL_ICON_DIR, os.path.basename(name))):
        icon = QIcon(os.path.join(LOCAL_ICON_DIR, os.path.basename(name)))
        if not icon.isNull():
            return icon
    icon = QIcon(ICON_DIR + name)
    if not icon.isNull():
        return icon
    try:
        return QgsApplication.getThemeIcon(name)
    except Exception:
        return QIcon()


def _labels_enabled():
    """Whether the buttons carry their caption. Default on; a project may turn it
    off when screen space matters more than legibility."""
    try:
        from ..services import store as STORE
        return STORE.config().flag("toolbar_labels")
    except Exception:
        return True


def build(iface, plugin, actions=ACTIONS, toolbars=TOOLBARS):
    """Create the QActions and toolbars. Returns (bars, actions_by_key).

    ``plugin`` supplies the callables (``getattr(plugin, method)``); ``iface``
    only needs ``addToolBar``. Both are injectable so the shell can be built
    without a running QGIS GUI (see tests/test_plugin_shell.py).
    """
    parent = None
    try:
        parent = iface.mainWindow() if iface is not None else None
    except Exception:
        parent = None

    wanted = set()
    for _key, title, _c, _t, _m, _i in actions:
        wanted.add(title)

    bars = {}
    made = {}
    for title in toolbars:
        if title not in wanted:
            continue
        bar = QToolBar(title, parent)
        bar.setObjectName(u"port_planner_%s" % title.replace(u" ", u"_"))
        bar.setWindowTitle(title)
        if _labels_enabled():
            # The caption ON the button. A row of 13 icons with no words is
            # unreadable to anyone who did not write it -- and half of these
            # actions (约束层, 扫掠, 位姿预检) have no obvious pictogram at all.
            bar.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
            label = QLabel(u"  %s  " % title, bar)
            label.setObjectName(u"port_planner_label_%s"
                                % title.replace(u" ", u"_"))
            font = label.font()
            font.setBold(True)
            label.setFont(font)
            label.setToolTip(u"%s 工具条" % title)
            bar.addWidget(label)
            bar.addSeparator()
        if iface is not None:
            iface.addToolBar(bar)
        bars[title] = bar

    for key, title, caption, tip, method, icon_name in actions:
        action = QAction(_icon(icon_name), caption, parent)
        action.setObjectName(u"port_planner_%s" % key)
        action.setText(caption)
        action.setToolTip(tip)
        action.setStatusTip(tip)
        handler = getattr(plugin, method, None)
        if handler is not None:
            action.triggered.connect(handler)
        action.setEnabled(handler is not None)
        if title in bars:
            bars[title].addAction(action)
        made[key] = action
    return bars, made
