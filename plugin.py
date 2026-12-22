# -*- coding: utf-8 -*-
"""plugin -- the QGIS plugin object: toolbars, handlers, and the guard.

Every button goes through ``_run``: call one service function, render its report,
log anything that raised. Only Run is different, because it plans inside a
QgsTask and writes on the main thread.

WHY GUIDE IS A MODE AND NOT A SECOND TOOLBAR
--------------------------------------------
The ArcMap build shipped "Forward Planner" and "Forward Planner Guide" as two
add-ins with two config files, two stores and two output layers, because the guide
work was added later and the author did not want to touch the shipped toolbar.
Functionally they are the same pipeline: same groups, same FE, same output schema,
same search -- the corridor only PRUNES where the search may go (it adds no cost
term, and a group that fails with a corridor is re-planned without one).

Two toolbars therefore meant two places to set FE, two output layers to compare
by hand, and a "which one did I run?" question on every screenshot. Here it is one
toolbar and one setting: 引导模式 off / auto / force.
"""
from __future__ import print_function

import os

import traceback

from qgis.core import QgsApplication

from .services import bay as BAY
from .services import guide as GUIDE
from .services import groups as GROUPS
from .services import lane as LANE_SERVICE
from .services import lc_replace as LC_REPLACE
from .services import plan as PLAN
from .services import report as REPORT
from .services import store as STORE
from .ui import dialogs as DIALOGS
from .ui import toolbar as TOOLBAR
from .ui.dlg_settings import SettingsDialog
from .ui.maptool_draw import DrawGroupTool
from .ui.task_plan import PlanTask, is_available

HELP_TEXT = u"""Forward Planner —— 画组、Run、引导

一、准备
    设置里选两样：
      障碍多边形（FE）      只认多边形；给点或线会被当成"没有障碍"，不会报错
      输出图层              .gpkg（默认）或 .shp
    坐标系必须是本地米制：度会被拒绝，因为容差和车辆尺寸都是米。

二、画组（一组 = 一段线，朝向来自这段线本身）
    画组（两点）    点两下：起点、终点。两端航向各取【该点所在 LC 的航向】，
                    不是两点连线方向——所以点进一条车道、再点出另一条车道，
                    转向就自然画出来了。附近没有 LC 时才退回连线方向。
    画组（三点）    点三下：起点、终点、再点一下定【终点航向】——
                    起点航向取【起点所在 LC 的航向】，终点航向取"终点→第三点"方向。
                    用于进出一个车位方向不同的场合。
    车道只提供【航向】，不会把你的点挪到中心线上——位置永远是你点的那个位置。
    右键 / Esc 取消当前组；重画同一条线会替换它，不会多出一组。
    画完想先确认位姿对不对，点「位姿预检」，红框就是整车放不下的。

三、Run
    只规划"还没生成"的组。已生成的组被标了 written，再点 Run 不会重复。
    状态码：
      0 成功     1 起点撞障碍    2 终点撞障碍
      3 已证明无解（可达集穷尽）   5 不确定（预算耗尽/形状约束太紧）
      6 挂车折角超限（起点挂车朝向画错了）   7 路径成环，已拒收
    3 和 5 不是一回事：3 是结论，5 是"没算完"。

四、引导（原来独立的 Forward Planner Guide，现在是一个模式）
    引导：关    自由搜索（默认）
    引导：自动  有制图走廊就用，没有就自由搜索；走廊失败自动回退
    引导：强制  一定要有走廊
    「建走廊」为每个待规划的组生成一条 reference corridor，写进 guide_lines
    图层；你可以手改几何，或把 QUALITY 改成 authored 让它被优先采用。
    走廊只裁剪搜索范围、不增加代价项，所以它不会把"有解"变"无解"；
    真出问题会自动回退并记 FALLBACK。

五、车辆与场地
    转弯半径、快速箱边距都从车辆几何推出来，换场地不用改；换车才要改。

六、约束层
    点「约束层」先弹对话框，确认后才生成（并把本工程 FE 指过去）：
      圆角半径        每个尖凸角在障碍外侧加多大的圆弧（默认 0.5 m）
      只做内角小于    150° = 任何 30° 以上的折角都做；120° 只做更尖的角
      最短边过滤      0 = 关闭（边短就把半径缩到边的 45%）；1.0 = 老行为（短边不做）
      内环（洞）      默认不做：洞的角做成圆角会吃掉洞里的行车空间
      输出样式        合成一个面（推荐）/ 面 + 独立圆（老做法）
    角落在别的障碍面里面时不做圆角——那里本来就不能行车，加了也不改变可行驶区域。
    输入已经是约束层会被拒绝：要重做先把 设置 → FE 指回原始围栏。
"""

GUIDE_MODES = (u"off", u"auto", u"force")


class PortPlannerPlugin(object):
    def __init__(self, iface=None):
        self.iface = iface
        self.bars = {}
        self.actions = {}
        self.menu = None
        self._tool = None          # the active DrawGroupTool, if any

    # -- lifecycle --------------------------------------------------------
    def initGui(self):                       # noqa: N802 (QGIS API)
        self.bars, self.actions = TOOLBAR.build(self.iface, self)
        self._sync_actions()
        if self.iface is not None:
            try:
                from qgis.PyQt.QtWidgets import QMenu
                self.menu = QMenu(u"港口集卡路径规划")
                for action in self.actions.values():
                    self.menu.addAction(action)
                self.iface.addPluginToMenu(u"港口集卡路径规划",
                                           self.menu.menuAction())
            except Exception:
                self.menu = None
        return self.bars

    def unload(self):
        self._deactivate_tool()
        for bar in (self.bars or {}).values():
            try:
                if self.iface is not None:
                    self.iface.removeToolBarIcon(bar)
                bar.deleteLater()
            except Exception:
                pass
        self.bars = {}
        self.actions = {}
        if self.menu is not None:
            try:
                self.menu.deleteLater()
            except Exception:
                pass
            self.menu = None

    # -- the guard --------------------------------------------------------
    def _run(self, fn, title, fatal=REPORT.ERROR):
        """Call a service, show its report, log whatever raised."""
        try:
            rep = fn()
        except Exception:
            detail = traceback.format_exc()
            STORE.log_error(title, detail)
            DIALOGS.box(u"%s\n\n%s" % (title, detail.strip().splitlines()[-1]),
                        title, self.iface, fatal)
            return None
        if rep is None:
            return None
        level = REPORT.ERROR if rep.errors else (
            REPORT.WARN if rep.warnings else REPORT.INFO)
        DIALOGS.box(rep, title, self.iface, level)
        if rep.errors or rep.warnings:
            rep.log(STORE.errors_log())
        return rep

    # -- 入栏规划器（暂不动）-----------------------------------------------
    def on_validate(self):
        return self._run(lambda: BAY.validate(), u"入栏规划器：属性校验")

    def on_prepare_links(self):
        return self._run(lambda: BAY.prepare_link_table(), u"入栏规划器：建连接表")

    def on_generate(self):
        return self._run(lambda: BAY.generate(), u"入栏规划器：生成入栏组")

    def on_infer(self):
        return self._run(lambda: BAY.infer(), u"入栏规划器：反推入栏组")

    def on_bay_settings(self):
        """入栏规划器：设置 -- an EDITABLE dialog, then the report of what it saved.

        It used to open BAY.settings_summary() -- a read-only popup: every number
        was on screen and none of them could be changed. OK here writes the
        values into the project's own settings (same store as the Forward
        Planner dialog) and the report below confirms what the next 校验/生成
        will use.
        """
        from .ui.dlg_bay_settings import BaySettingsDialog

        cfg = STORE.config()
        dialog = BaySettingsDialog(cfg, self._parent())
        if dialog.exec_() != BaySettingsDialog.Accepted:
            return None
        dialog.apply()
        STORE.save_config(cfg)
        rep = BAY.settings_summary(cfg)
        DIALOGS.box(rep, u"入栏规划器：设置", self.iface, REPORT.INFO)
        return rep

    def on_bay_help(self):
        DIALOGS.show_text(u"入栏规划器：帮助", HELP_TEXT,
                          self.iface.mainWindow() if self.iface else None)
        return None

    def on_repair_crs(self):
        return self._run(lambda: BAY.repair_crs(), u"修复工程坐标系")

    # -- 入栏规划器 MW版（独立工具条；原入栏规划器不动）-------------------
    def on_mawan_check(self):
        from .services import mawan as MAWAN
        return self._run(lambda: MAWAN.check(STORE.config()),
                         u"入栏规划器 MW版：数据检查")

    def on_mawan_generate(self):
        from .services import mawan as MAWAN
        return self._run(lambda: MAWAN.generate(STORE.config()),
                         u"入栏规划器 MW版：生成推点")

    def on_mawan_next(self):
        from .services import mawan as MAWAN
        return self._run(lambda: MAWAN.generate_next(STORE.config()),
                         u"入栏规划器 MW版：下一批")

    def on_mawan_retry(self):
        from .services import mawan as MAWAN
        return self._run(lambda: MAWAN.retry_failed(STORE.config()),
                         u"入栏规划器 MW版：按失败回退")

    def on_mawan_audit(self):
        from .services import mawan_virtual as MAWAN_VIRTUAL
        return self._run(lambda: MAWAN_VIRTUAL.audit_rules(STORE.config()),
                         u"入栏规划器 MW版：规则审计")

    def on_mawan_rules(self):
        from .services import mawan_virtual as MAWAN_VIRTUAL
        cfg = STORE.config()
        rep = self._run(lambda: MAWAN_VIRTUAL.import_rules(cfg),
                        u"入栏规划器 MW版：导入虚拟线规则")
        if rep is not None and not rep.errors:
            parent = self.iface.mainWindow() if self.iface else None
            answer = DIALOGS.ask3(
                u"虚拟线规则已导入。以后「生成推点」用哪种模式？\n\n"
                u"是：rules —— 只用 V1 支持的规则生成，当前 MW 里无 V1 支持的组不再生成。\n"
                u"否：hybrid —— legacy 基线 + 新增 V1 组（过渡，坏基线仍在）。\n"
                u"取消：保持当前设置。",
                u"入栏规划器 MW版：生成模式", parent)
            if answer == DIALOGS.YES:
                cfg.set(u"mawan_rule_mode", u"rules")
            elif answer == DIALOGS.NO:
                cfg.set(u"mawan_rule_mode", u"hybrid")
            else:
                return rep
            STORE.save_config(cfg)
            DIALOGS.box(u"生成模式已设为 %s。" % cfg.get(u"mawan_rule_mode"),
                        u"入栏规划器 MW版：生成模式", parent)
        return rep

    def on_mawan_repair_crs(self):
        from .services import mawan as MAWAN
        return self._run(lambda: MAWAN.repair_crs(STORE.config()),
                         u"入栏规划器 MW版：修复坐标系")

    def on_mawan_settings(self):
        from .services import mawan as MAWAN
        return self._run(lambda: MAWAN.settings_summary(STORE.config()),
                         u"入栏规划器 MW版：设置")

    def on_mawan_help(self):
        from .services import mawan as MAWAN
        DIALOGS.show_text(MAWAN.HELP_TITLE, MAWAN.HELP_TEXT,
                          self.iface.mainWindow() if self.iface else None)
        return None

    # -- Forward Planner：画组 ---------------------------------------------
    def _activate_tool(self, mode):
        """Start a drawing tool; pressing the same button again stops it."""
        self._deactivate_tool()
        if self.iface is None:
            return None
        try:
            canvas = self.iface.mapCanvas()
        except Exception:
            canvas = None
        if canvas is None:
            return None
        tool = DrawGroupTool(canvas, mode=mode)
        tool.group_ready.connect(self._on_group_drawn)
        try:
            self.iface.messageBar().pushInfo(
                u"画组", u"车道来源：%s；航向取所在 LC 的方向，位置用你点的位置。"
                % (getattr(tool, "lane_source", u"无"),))
        except Exception:
            pass
        tool.cancelled.connect(self._on_draw_cancelled)
        canvas.setMapTool(tool)
        self._tool = tool
        try:
            self.iface.messageBar().pushInfo(
                u"画组", u"左键点位置；有车道层时会吸附。右键取消。")
        except Exception:
            pass
        return tool

    def _deactivate_tool(self):
        tool, self._tool = self._tool, None
        if tool is None:
            return
        try:
            tool.deactivate()
        except Exception:
            pass

    def on_fp_draw_group(self):
        self._activate_tool(u"aligned")
        return None

    def on_fp_draw_three(self):
        """三点：起点、终点、终点航向。"""
        return self._activate_tool(u"three")

    def _on_draw_cancelled(self):
        self._deactivate_tool()

    def _on_group_drawn(self, start, end, trailer_phi, replaces):
        """A group was committed by the map tool: store it and say so."""
        try:
            cfg = STORE.config()
            ledger = STORE.ledger(cfg)
            number, total, replaced = ledger.add_group(start, end, trailer_phi)
        except Exception:
            STORE.log_error(u"draw_group", traceback.format_exc())
            DIALOGS.box(u"组没保存下来，看日志：\n%s" % STORE.errors_log(),
                        u"画组", self.iface, REPORT.ERROR)
            return
        message = (u"组 %d %s（共 %d 组）。"
                   % (number, u"已替换" if replaced else u"已保存", total))
        # Say what the snap did. A pose moved by 0.3 m looks identical on screen and is
        # the difference between the vehicle finding the lane and not.
        notes = list(getattr(getattr(self, "_tool", None), "last_snap_notes", []) or [])
        if notes:
            message += u" " + u"；".join(notes) + u"。"
        try:
            self.iface.messageBar().pushInfo(u"画组", message)
        except Exception:
            pass
        self._refresh_preview()

    # -- Forward Planner：Run ---------------------------------------------
    def on_fp_run(self):
        """Plan the pending groups in a QgsTask; write on the main thread."""
        cfg = STORE.config()
        ledger = STORE.ledger(cfg)
        all_groups = ledger.load()
        pending = [g for g in all_groups if not g.get("written")]
        if not pending:
            DIALOGS.box(u"没有待规划的组。先画组，或用「入栏规划器 → 生成入栏组」。",
                        u"Forward Planner：Run", self.iface, REPORT.WARN)
            return None
        if not is_available():
            detail = (u"规划核心 DLL 还没编译：native\\planner_bridge_x64.dll 不存在。\n\n"
                      u"在 Git Bash 里跑：\n"
                      u"  cd qgis/port_planner/native && cmd //c build_x64.bat\n"
                      u"（需要 MSVC x64 工具链）")
            STORE.log_error(u"on_fp_run", detail)
            DIALOGS.box(detail, u"Forward Planner：Run", self.iface, REPORT.ERROR)
            return None

        ledger.renumber_pending(pending, all_groups)
        task = PlanTask(cfg, pending)
        holder = {"task": task}

        def _done(*_args):
            task = holder["task"]
            if task.isCanceled():
                DIALOGS.box(u"已取消。已算完的组没有写入。",
                            u"Forward Planner：Run", self.iface, REPORT.WARN)
                return
            if not task.results:
                DIALOGS.box(task.report.text(), u"Forward Planner：Run",
                            self.iface, REPORT.ERROR)
                return
            rep, summary = PLAN.finish(cfg, ledger, all_groups, pending,
                                       task.results, task.report)
            self._show_written(summary)
            level = REPORT.ERROR if rep.errors else (
                REPORT.WARN if rep.warnings else REPORT.INFO)
            DIALOGS.box(rep, u"Forward Planner：Run", self.iface, level)
            if rep.errors or rep.warnings:
                rep.log(STORE.errors_log())

        task.taskCompleted.connect(_done)
        task.taskTerminated.connect(_done)
        QgsApplication.taskManager().addTask(task)
        return None

    # -- Forward Planner：换入 LC ------------------------------------------
    def on_fp_replace_lc(self):
        if not DIALOGS.ask(
                u"将用选中的 forward path 几何替换选中的 LC 要素。\n\n"
                u"LC 要素原地修改：FID 和全部属性保留；forward path 仍留在输出层。\n"
                u"确定继续？", u"Forward Planner：换入 LC", self._parent()):
            return None
        return self._run(
            lambda: LC_REPLACE.replace_selected(STORE.config(), self.iface),
            u"Forward Planner：换入 LC")

    # -- Forward Planner：组队列 -------------------------------------------
    @staticmethod
    def _needs_zoom(canvas_extent, layer_extent):
        """Only move the map when what was written is not already on screen.

        Re-centring the view on every Run is the sort of "help" that costs the
        operator their context: they are looking at the junction they are working
        on, and the tool yanks the view somewhere else. If the new paths are
        already visible, select them instead -- the flash is the cue.
        """
        if layer_extent is None or layer_extent.isEmpty():
            return False
        if canvas_extent is None or canvas_extent.isEmpty():
            return True
        return not canvas_extent.contains(layer_extent)

    def _show_written(self, summary):
        """Point the map at what was just written.

        The path can be written correctly and still be "invisible": the operator is
        looking at another corner of the yard, or the layer was open before the
        write. Doing nothing leaves them staring at an empty screen and concluding
        that planning failed -- which is exactly what happened with
        forward_paths.shp, which had one 80.88 m path in it.
        """
        layer = (summary or {}).get("layer")
        count = int((summary or {}).get("written") or 0)
        if layer is None or count <= 0:
            return
        try:
            # Deliberately NOT setActiveLayer(): QGIS's rectangle select acts on the
            # current layer only, so making the output layer current silently sends
            # the operator's next selection to a layer that has nothing under the
            # cursor -- "选中 0 元素" while looking straight at the lanes.
            canvas = self.iface.mapCanvas()
            # flash the new rows so they are findable even without moving the map
            ids = set(int(v) for v in (summary or {}).get("path_ids") or [])
            if ids and layer.fields().lookupField(u"PATH_ID") >= 0:
                selected = [feature.id() for feature in layer.getFeatures()
                            if int(feature[u"PATH_ID"] or 0) in ids]
                if selected:
                    layer.selectByIds(selected)
            box = layer.extent()
            if self._needs_zoom(canvas.extent(), box):
                grown = box
                grown.grow(max(box.width(), box.height()) * 0.15 + 20.0)
                canvas.setExtent(grown)
            layer.triggerRepaint()
            canvas.refresh()
            # NO message-bar line here: the Run report already says "写入 N 条路径"
            # and is logged. Pushing a second one produced the operator's "日志连续
            # 输出两条 forward path" -- same event, two entries, one of them a
            # duplicate with a slightly different wording.
        except Exception:                            # noqa: BLE001
            STORE.log_error(u"_show_written", traceback.format_exc())

    def _refresh_preview(self):
        """Keep 位姿预检 in step with the group queue.

        The preview is a VIEW of the queue. Delete a group and its boxes must go
        with it: leaving them behind makes the operator stop trusting the tool.
        Silent and safe -- does nothing when no preview layer is open.
        """
        try:
            from .services import pose_preview as PREVIEW
            return PREVIEW.refresh(STORE.config())
        except Exception:                            # noqa: BLE001
            STORE.log_error(u"_refresh_preview", traceback.format_exc())
            return None

    def on_fp_preview(self):
        """位姿预检: 整车画出来，先分清是画错了还是算不动。"""
        try:
            from .services import pose_preview as PREVIEW
            rep, _layer = PREVIEW.check(STORE.config())
        except Exception as exc:                     # noqa: BLE001
            STORE.log_error(u"on_fp_preview", traceback.format_exc())
            rep = REPORT.Report(u"位姿预检")
            rep.error(u"位姿预检失败：%s" % (exc,))
        DIALOGS.box(rep, u"Forward Planner：位姿预检", self.iface, REPORT.INFO)
        return rep

    def on_fp_paths(self):
        """列出输出图层里的每条路径，省掉开属性表那套操作。"""
        try:
            rep, _rows = PLAN.describe_output(STORE.config())
        except Exception as exc:                     # noqa: BLE001
            STORE.log_error(u"on_fp_paths", traceback.format_exc())
            rep = REPORT.Report(u"路径属性")
            rep.error(u"读取失败：%s" % (exc,))
        DIALOGS.box(rep, u"Forward Planner：路径属性", self.iface, REPORT.INFO)
        return rep

    def on_fp_show(self):
        """组队列: always a window.

        It went through `_run`, whose short-and-clean case pushes to the message
        bar -- fine for "wrote 1 path", useless for a queue listing the operator is
        about to act on. A self-dismissing strip cannot be read while deciding which
        group to delete.
        """
        rep = self._run(lambda: GROUPS.listing()[0], u"Forward Planner：组队列")
        if rep is not None:
            text = u"\n".join(message for _level, message in rep.items)
            DIALOGS.show_text(u"Forward Planner：组队列", text, self._parent())
        return rep

    def on_fp_copy_groups(self):
        """复制组: queue the exact coordinates of groups already planned.

        Re-drawing the poses by hand for an FE-vs-constraint comparison cannot
        reproduce them, and two slightly different questions make the comparison
        meaningless.
        """
        from .ui.dlg_copy import CopyGroupsDialog

        cfg = STORE.config()
        rows = GROUPS.history_rows(cfg)
        if not rows:
            DIALOGS.box(u"队列里还没有任何组，先画一组或用入栏规划器生成。",
                        u"复制组到待规划", self.iface, REPORT.WARN)
            return None
        dialog = CopyGroupsDialog(rows, self._parent())
        if dialog.exec_() != CopyGroupsDialog.Accepted:
            return None
        numbers = dialog.checked_numbers()
        rep = self._run(lambda: GROUPS.copy_to_pending(cfg, numbers),
                        u"复制组到待规划")
        self._refresh_preview()
        return rep

    def on_fp_clear(self):
        rep = self._run(lambda: GROUPS.clear_pending(),
                        u"Forward Planner：清除未生成")
        self._refresh_preview()
        return rep

    def on_fp_delete(self):
        """删除组: tick the groups in a list.

        It used to read the output layer's selection and, when there was none,
        delete the LAST group on the operator's behalf -- a destructive fallback
        with no confirmation. The list makes the set explicit.
        """
        from .ui.dlg_delete import DeleteGroupsDialog

        cfg = STORE.config()
        rows = STORE.ledger(cfg).rows()
        if not rows:
            DIALOGS.box(u"组队列是空的，没有可删的。",
                        u"Forward Planner：删除组", self.iface, REPORT.WARN)
            return None
        preselected = GROUPS.selected_group_nos(self.iface, cfg)
        dialog = DeleteGroupsDialog(rows, preselected, self._parent())
        if dialog.exec_() != DeleteGroupsDialog.Accepted:
            return None
        numbers = dialog.checked_numbers()
        rep = self._run(lambda: GROUPS.delete(cfg, numbers),
                        u"Forward Planner：删除组")
        self._refresh_preview()
        return rep

    def on_fp_purge(self):
        answer = DIALOGS.ask3(
            u"清空组队列。\n\n「是」= 只清已生成的组；「否」= 全部清空；"
            u"「取消」= 什么也不做",
            u"Forward Planner：清空", self._parent())
        if answer == DIALOGS.CANCEL:
            return None
        only_generated = (answer == DIALOGS.YES)
        rep = self._run(lambda: GROUPS.purge(STORE.config(), only_generated),
                        u"Forward Planner：清空")
        self._refresh_preview()
        return rep

    # -- Forward Planner：引导 ---------------------------------------------
    def on_guide_build(self):
        return self._run(lambda: GUIDE.build(STORE.config()),
                         u"Forward Planner：建走廊")

    def on_guide_compare(self):
        """引导诊断：跑两遍比节点数。后台任务，主线程不阻塞。

        It used to call GUIDE.compare() inline. That plans the batch twice, so the
        GUI thread stopped repainting and the window sat there with a spinner --
        "一直转圈不动".
        """
        from .ui.task_guide import GuideCompareTask

        cfg = STORE.config()
        pending = [g for g in STORE.ledger(cfg).load() if not g.get("written")]
        if not pending:
            DIALOGS.box(u"没有待规划的组：先画组。", u"Forward Planner：引导诊断",
                        self.iface, REPORT.WARN)
            return None

        task = GuideCompareTask(cfg, pending)
        holder = {"task": task}

        def _done(*_args):
            task = holder["task"]
            rep = task.report
            if task.isCanceled():
                rep.warn(u"诊断被取消，数字不完整。")
            DIALOGS.box(rep, u"Forward Planner：引导诊断", self.iface,
                        REPORT.ERROR if rep.errors else REPORT.INFO)

        task.taskCompleted.connect(_done)
        task.taskTerminated.connect(_done)
        QgsApplication.taskManager().addTask(task)
        try:
            self.iface.messageBar().pushInfo(
                u"引导诊断",
                u"已开始：同一批组跑两遍（自由 / 引导），进度见任务栏。")
        except Exception:
            pass
        return None

    def on_guide_layer(self):
        """把走廊图层摊到图上，让操作员自己画。"""
        try:
            rep, _layer = GUIDE.open_layer(STORE.config())
        except Exception as exc:                     # noqa: BLE001
            STORE.log_error(u"on_guide_layer", traceback.format_exc())
            rep = REPORT.Report(u"走廊图层")
            rep.error(u"打不开走廊图层：%s" % (exc,))
        DIALOGS.box(rep, u"Forward Planner：走廊图层", self.iface, REPORT.INFO)
        return rep

    def on_guide_toggle(self):
        """off -> auto -> force -> off. One setting, three honest states."""
        cfg = STORE.config()
        modes = list(GUIDE_MODES)
        current = u"%s" % (cfg.get("guide_mode") or u"off")
        try:
            index = modes.index(current)
        except ValueError:
            index = 0
        nxt = modes[(index + 1) % len(modes)]
        cfg.set("guide_mode", nxt)
        STORE.save_config(cfg)
        labels = {u"off": u"关（自由搜索）",
                  u"auto": u"自动（有走廊就用）",
                  u"force": u"强制（一定要有走廊）"}
        rep = REPORT.Report(u"引导模式")
        rep.info(u"现在是：%s。下一次 Run 生效。" % labels.get(nxt, nxt))
        DIALOGS.box(rep, u"Forward Planner：引导", self.iface, REPORT.INFO)
        self._sync_actions()
        return rep

    # -- Forward Planner：设置 / 扫掠 / 约束层 -----------------------------
    def on_fp_settings(self):
        cfg = STORE.config()
        parent = self.iface.mainWindow() if self.iface is not None else None
        dialog = SettingsDialog(cfg, parent)
        if dialog.exec_() != SettingsDialog.Accepted:
            return None
        dialog.apply()
        STORE.save_config(cfg)
        rep = REPORT.Report(u"Forward Planner：设置")
        rep.info(u"已保存：输出 %s；线程 %s；双趟 %s；引导 %s；扫掠 %s"
                 % (u"%s" % (cfg.get("out") or u"（自动）",),
                    cfg.get("threads"),
                    u"开" if cfg.flag("dual_pass") else u"关",
                    cfg.get("guide_mode"),
                    u"开" if cfg.flag("sweep") else u"关"))
        DIALOGS.box(rep, u"Forward Planner：设置", self.iface, REPORT.INFO)
        self._sync_actions()
        return rep

    def on_fp_sweep(self):
        cfg = STORE.config()
        cfg.set("sweep", not cfg.flag("sweep"))
        STORE.save_config(cfg)
        rep = REPORT.Report(u"扫掠开关")
        rep.info(u"车身/挂车扫掠：%s。下一次 Run 生效。"
                 % (u"开" if cfg.flag("sweep") else u"关"))
        DIALOGS.box(rep, u"Forward Planner：扫掠", self.iface, REPORT.INFO)
        self._sync_actions()
        return rep

    def on_constraint(self):
        """约束层: ask for the cushion numbers first, then build.

        The button used to build with whatever the project JSON held -- the
        operator asked to set the radius at the moment of clicking ("点击约束层能让我
        自定义圆角"). Cancel must change nothing, so the build only runs after the
        dialog is accepted, and the values are saved into the project settings.
        """
        from .services import constraint as CONSTRAINT
        from .ui.dlg_constraint import ConstraintDialog
        cfg = STORE.config()
        dialog = ConstraintDialog(cfg, self._parent())
        if dialog.exec_() != ConstraintDialog.Accepted:
            return None
        dialog.apply()
        STORE.save_config(cfg)
        return self._run(lambda: CONSTRAINT.build(cfg),
                         u"Forward Planner：约束层")

    def on_fp_help(self):
        DIALOGS.show_text(u"Forward Planner：帮助", HELP_TEXT,
                          self.iface.mainWindow() if self.iface else None)
        return None

    # -- small UI state ----------------------------------------------------
    def _parent(self):
        """A QWidget for dialogs: the plugin never passes the interface to Qt."""
        try:
            return self.iface.mainWindow() if self.iface is not None else None
        except Exception:
            return None

    def _sync_actions(self):
        """Put the toggle states ON the buttons.

        A button called 扫掠开关 that never says which way it is set makes the
        operator open the log to find out -- which is exactly what happened.
        """
        try:
            cfg = STORE.config()
        except Exception:
            return
        guide = (self.actions or {}).get("fp.guide_toggle")
        if guide is not None:
            mode = u"%s" % (cfg.get("guide_mode") or u"off")
            guide.setText({u"off": u"引导：关", u"auto": u"引导：自动",
                           u"force": u"引导：强制"}.get(mode, u"引导"))
        sweep = (self.actions or {}).get("fp.sweep")
        if sweep is not None:
            sweep.setText(u"扫掠：开" if cfg.flag("sweep") else u"扫掠：关")

    # -- 车道线连接器 ------------------------------------------------------
    def _add_layer(self, path, activate=False):
        """Add a vector layer to the project once, return it (or None).

        Reusing an already-loaded layer keeps repaint/zoom working after a re-run,
        which is the normal case: 生成车道线 is pressed repeatedly.
        """
        from qgis.core import QgsProject, QgsVectorLayer
        import os as _os

        stem = _os.path.splitext(path.split(u"|")[0])[0]
        for layer in QgsProject.instance().mapLayers().values():
            if _os.path.splitext(layer.source().split(u"|")[0])[0] == stem:
                if activate and self.iface is not None:
                    self.iface.setActiveLayer(layer)
                return layer
        name = _os.path.splitext(_os.path.basename(stem))[0]
        layer = QgsVectorLayer(path + u"|layername=" + name, name, "ogr")
        if not layer.isValid():
            return None
        QgsProject.instance().addMapLayer(layer)
        if activate and self.iface is not None:
            self.iface.setActiveLayer(layer)
        return layer

    def on_lane_connect(self):
        """生成车道线，并把结果图层摊到图上.

        Writing the layer without adding it to the project looked like nothing
        happened: the report said four lanes were written and the canvas showed no
        change, so the operator had no way to see whether the points had been
        connected at all.
        """
        cfg = STORE.config()
        rep = self._run(lambda: LANE_SERVICE.connect(cfg),
                        u"车道线连接器：生成车道线")
        # Writing the layer is not the same as SHOWING it: a report that says "wrote
        # four lanes" next to an unchanged canvas reads as "nothing happened".
        target = u"%s" % (cfg.get("lanes") or u"")
        if not rep.errors and target:
            from .services.boundary import boundary_path_for

            # BOTH layers: the centre lines and the boundaries they were derived
            # from. Showing only the centre lines is why "the points are still not
            # connected" kept coming back -- the connected boundaries were written
            # but never put on the canvas.
            for path in (target, boundary_path_for(target)):
                if not os.path.exists(path.split(u"|")[0]):
                    continue
                layer = self._add_layer(path)
                if layer is not None:
                    rep.info(u"已加载「%s」（%d 个要素）"
                             % (layer.name(), layer.featureCount()))
            active = self._add_layer(target, activate=True)
            if active is not None and self.iface is not None:
                self.iface.zoomToActiveLayer()
        return rep

    def on_lane_validate(self):
        return self._run(lambda: LANE_SERVICE.validate(STORE.config()),
                         u"车道线连接器：校验属性")

    def on_lane_settings(self):
        """车道线连接器：设置 -- editable, like the planner's dialog.

        It used to open `settings_summary()`, a REPORT of the current settings, so the
        operator could read that the survey now samples lane boundaries and had no way
        to say so. A dialog whose only button is Close is not a settings dialog.
        """
        from .ui.dlg_lane import LaneSettingsDialog, points_layer_name

        cfg = STORE.config()
        dialog = LaneSettingsDialog(cfg, points_layer_name(cfg), self._parent())
        if dialog.exec_() != LaneSettingsDialog.Accepted:
            return None
        values = dialog.apply()
        STORE.save_config(cfg)
        rep = REPORT.Report(u"车道线连接器：设置")
        rep.info(u"采点类型：%s" % (u"车道边界（推中心线）"
                                  if values.get("points_are_boundary")
                                  else u"车道中心线（直接连）"))
        rep.info(u"严格模式：%s" % (u"开" if values.get("strict") else u"关"))
        rep.info(u"设置已保存。下一步：点「车道线连接器」生成车道线。")
        return rep

    def on_lane_help(self):
        DIALOGS.box(LANE_HELP, u"车道线连接器：帮助", self.iface, REPORT.INFO)
        return None


LANE_HELP = u"""车道线连接器 —— 字段约定

采集点图层（点，一个点一个 NODE_ID）
    NODE_ID     本点编号，唯一
    CHILD_ID    本点流向哪个点（可多个，分号分隔）
    PARENT_ID   哪些点流进本点（可多个）
    LANE_NAME   这一串点属于哪条车道，例如 R1（可留空，生成时按链首点填）

只填一边也行：图是两边的并集，只填 CHILD_ID 也能连出来；
单边声明报成警告，不会丢边。

连成一条线的规则
    从入度为 0 的点开始，只要当前点只有一个出边就继续；
    遇到分叉、汇合、尽头就断开成新的一条线；回到链首记 CLOSED=1。

用之前
    采集点要有坐标系；没有的话先点「入栏规划器 → 修复工程坐标系」。
    生成的车道线是独立图层，重新生成不会影响你已经填好的连接表。
"""
