# -*- coding: utf-8 -*-
"""groups -- the group queue's buttons: show, clear, delete, purge.

The distinction the ArcMap build settled on, and the reason three buttons exist
instead of one:

  * **Clear** forgets only the groups that have NOT been generated. Generated
    groups stay, because they are the ledger a redraw is matched against -- throw
    them away and the next draw of the same line becomes a second group with a
    second output row.
  * **Delete** removes the groups you point at AND their rows in the output (and
    in both sweep layers). That is for "this manoeuvre was a mistake".
  * **Purge** is the clean sheet: everything, or only the generated ones.

Leaving an output row behind after deleting its group is what made a deleted
group look like it was still there. Leaving a SWEEP row behind is worse: it draws
a picture of a manoeuvre that no longer exists, in the very layer the operator
uses to judge whether a path is sound.
"""
from __future__ import print_function

import os

from ..core import convention as K
from ..qgisio import output as OUT
from ..qgisio import write as WRITE
from . import report as REPORT
from . import store as STORE


def listing(cfg=None):
    """(report, rows) for the dock and for 显示组队列."""
    cfg = cfg or STORE.config()
    ledger = STORE.ledger(cfg)
    rows = ledger.rows()
    rep = REPORT.Report(u"组队列")
    if not rows:
        rep.warn(u"队列是空的。画组，或用「入栏规划器 → 生成入栏组」。")
        return rep, []
    pending = [r for r in rows if not r["written"]]
    rep.info(u"共 %d 组：%d 已生成，%d 待生成。"
             % (len(rows), len(rows) - len(pending), len(pending)))
    if pending:
        rep.info(ledger.numbering_note() or u"")
    for row in rows:
        rep.info(u"%d%s  %s  →  %s%s"
                 % (row["group_no"],
                    u" ✓" if row["written"] else u"",
                    _fmt(row["start"]), _fmt(row["end"]),
                    u"  [%s]" % row["bay"] if row["bay"] else u""))
    return rep, rows


def _fmt(pose):
    return u"(%.2f, %.2f, %.0f°)" % (pose[0], pose[1],
                                     pose[2] * 180.0 / 3.141592653589793)


def clear_pending(cfg=None):
    """Forget the groups that were never generated. Generated ones stay."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"清除未生成的组")
    ledger = STORE.ledger(cfg)
    before = len(ledger.load())
    kept = ledger.clear_pending()
    removed = before - kept
    rep.info(u"清掉 %d 组未生成的；保留 %d 组已生成的。" % (removed, kept))
    return rep


def delete(cfg=None, numbers=None, out_path=None):
    """Delete these groups AND their rows in the output and sweep layers."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"删除组")
    ledger = STORE.ledger(cfg)
    if not numbers:
        rows = ledger.rows()
        if not rows:
            rep.warn(u"队列是空的，没有可删的组。")
            return rep
        numbers = [rows[-1]["group_no"]]
        rep.info(u"没有指定组，删除最后一组：%d" % numbers[0])

    removed, doomed = ledger.delete(numbers)
    rep.info(u"队列里删掉 %d 组（GROUP_NO %s）。"
             % (removed, u", ".join(u"%d" % n for n in doomed)))

    path = out_path or u"%s" % (cfg.get("out") or u"")
    rows = 0

    # The output layer and its two sweep siblings are deleted INDEPENDENTLY:
    # nesting the sweep cleanup inside "the output exists" is how a leftover
    # sweep survives whenever the output file was moved or deleted by hand --
    # and a leftover sweep draws a manoeuvre that no longer exists, in the layer
    # used to judge whether a path is sound.
    if path and os.path.exists(path):
        try:
            layer, _created = OUT.ensure_output(path)
            rows += WRITE.delete_by_value(layer, u"GROUP_NO", doomed)
        except Exception:
            STORE.log_error(u"groups.delete.output", u"%s" % (path,))

    if path:
        stem, ext = os.path.splitext(path)
        for suffix in (K.SWEEP_VEHICLE_SUFFIX, K.SWEEP_TRAILER_SUFFIX):
            sweep_path = stem + suffix + ext
            if not os.path.exists(sweep_path):
                continue
            try:
                sweep_layer, _c = OUT.ensure_sweep(path, suffix)
                removed = WRITE.delete_by_value(sweep_layer, u"GROUP_NO", doomed)
                rows += removed
                left = sweep_layer.featureCount()
                rep.info(u"%s：删 %d 行，剩 %d 行"
                         % (os.path.basename(sweep_path), removed, left))
                if left == 0:
                    # An EMPTY sweep layer still draws nothing but stays in the layer
                    # tree and still gets exported, so "clear the groups" looked like
                    # it had done nothing while the old sweep polygons were gone but the
                    # layer was not. Drop it from the project once it is empty.
                    try:
                        from qgis.core import QgsProject
                        QgsProject.instance().removeMapLayer(sweep_layer.id())
                    except Exception:                  # noqa: BLE001
                        pass
                else:
                    rep.warn(u"%s 里还剩 %d 行没有删掉（GROUP_NO 对不上？）"
                             % (os.path.basename(sweep_path), left))
            except Exception as exc:                   # noqa: BLE001
                STORE.log_error(u"groups.delete.sweep", u"%s" % (sweep_path,))
                rep.warn(u"%s 删不掉：%s" % (os.path.basename(sweep_path), exc))

        # The flatbed's mode sidecars are the same rule: a crab run or a stop
        # point left behind draws a manoeuvre that no longer exists, at exactly
        # the pose the operator is about to judge.
        for suffix, kind, fields in (
                (K.CRAB_SUFFIX, u"line", K.CRAB_FIELDS),
                (K.STOPS_SUFFIX, u"point", K.STOP_FIELDS)):
            mark_path = stem + suffix + ext
            if not os.path.exists(mark_path):
                continue
            try:
                mark_layer, _c = OUT.ensure_marks(path, suffix, kind, fields)
                removed = WRITE.delete_by_value(mark_layer, u"GROUP_NO", doomed)
                rows += removed
                left = mark_layer.featureCount()
                rep.info(u"%s：删 %d 行，剩 %d 行"
                         % (os.path.basename(mark_path), removed, left))
                if left == 0:
                    try:
                        from qgis.core import QgsProject
                        QgsProject.instance().removeMapLayer(mark_layer.id())
                    except Exception:                  # noqa: BLE001
                        pass
            except Exception as exc:                   # noqa: BLE001
                STORE.log_error(u"groups.delete.mark", u"%s" % (mark_path,))
                rep.warn(u"%s 删不掉：%s" % (os.path.basename(mark_path), exc))

    # The CORRIDOR rows for those groups go too. A corridor is a band the search is
    # confined to, so one left behind for a group that no longer exists is not inert
    # bookkeeping: it silently narrows the next run of a group drawn in the same place.
    try:
        from . import guide as GUIDE
        guide_layer = GUIDE.guide_layer(cfg)
        if guide_layer is not None:
            removed = WRITE.delete_by_value(guide_layer, u"GROUP_NO", doomed)
            rows += removed
            rep.info(u"走廊图层里删掉 %d 行（剩 %d 行）。"
                     % (removed, guide_layer.featureCount()))
    except Exception as exc:                           # noqa: BLE001
        STORE.log_error(u"groups.delete.guide", u"%s" % (exc,))
        rep.warn(u"走廊图层清不掉：%s" % (exc,))

    # This counts paths + sweeps + corridors together, so name them: "输出图层里删掉
    # 4 行" reads as four PATHS and is alarming when one group was cleared.
    rep.info(u"共删掉 %d 行（路径 + 扫掠 + 走廊）。" % rows)
    return rep


def purge(cfg=None, only_generated=True):
    """Delete every group at once (or only the generated ones) and their rows."""
    cfg = cfg or STORE.config()
    ledger = STORE.ledger(cfg)
    rows = ledger.rows()
    if not rows:
        rep = REPORT.Report(u"清空组队列")
        rep.warn(u"队列已经是空的。")
        return rep
    doomed = [r["group_no"] for r in rows
              if not only_generated or r["written"]]
    if not doomed:
        rep = REPORT.Report(u"清空组队列")
        rep.warn(u"没有已生成的组可清（%d 组还是待生成状态）。" % len(rows))
        return rep
    rep = delete(cfg, doomed)
    rep.title = u"清空组队列"
    rep.info(u"模式：%s" % (u"只清已生成的" if only_generated else u"全部清空"))
    return rep


def selected_group_nos(iface, cfg=None):
    """GROUP_NO of the selected features of the output layer, if any.

    The output layer is found by its PATH, not by ``iface.activeLayer()``: the
    operator is normally looking at the LC layer while this runs, and using the
    active layer there silently answered "no group selected" every time.
    """
    cfg = cfg or STORE.config()
    path = u"%s" % (cfg.get("out") or u"")
    if not path:
        return []
    layer = OUT.project_output(path)
    if layer is None:
        try:
            active = iface.activeLayer() if iface is not None else None
            if active is not None and active.selectedFeatureCount():
                layer = active
        except Exception:                              # noqa: BLE001
            layer = None
    if layer is None:
        layer, _created = OUT.ensure_output(path)
    index = layer.fields().lookupField(u"GROUP_NO")
    if index < 0:
        return []
    numbers = []
    try:
        for feature in layer.selectedFeatures():
            value = feature[index]
            if value is None:
                continue
            numbers.append(int(value))
    except Exception:                                  # noqa: BLE001
        return []
    return sorted(set(numbers))


def history_rows(cfg=None):
    """Every group the queue remembers, written ones included.

    WHY: comparing the same two poses against the raw FE and against the constraint
    layer means re-entering EXACTLY the same coordinates, and drawing them again by
    hand cannot be trusted to reproduce them. The ledger already stores them, so the
    dialog only has to offer them for re-use.
    """
    cfg = cfg or STORE.config()
    rows = []
    for row in STORE.ledger(cfg).load():
        try:
            start = row.get("start") or []
            end = row.get("end") or []
            if len(start) < 3 or len(end) < 3:
                continue
        except AttributeError:
            continue
        rows.append(row)
    return rows


def copy_to_pending(cfg=None, numbers=None):
    """Queue fresh groups with the coordinates of the ones selected."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"复制组到待规划")
    wanted = [int(n) for n in (numbers or [])]
    if not wanted:
        rep.warn(u"没有选择任何组。")
        return rep
    ledger = STORE.ledger(cfg)
    by_number = dict((int(row.get("group_no") or 0), row)
                     for row in ledger.load())
    copied = 0
    for number in wanted:
        row = by_number.get(number)
        if row is None:
            rep.warn(u"组 %s 已经不在队列里，跳过。" % K.text(number))
            continue
        start = [float(v) for v in row["start"]]
        end = [float(v) for v in row["end"]]
        phi = row.get("trailer_phi")
        new_no, total, replaced = ledger.add_group(start, end, phi)
        copied += 1
        rep.info(u"组 %s 的坐标 -> 新组 %s%s"
                 % (K.text(number), K.text(new_no),
                    u"（替换了同坐标的组）" if replaced else u""))
    if copied:
        rep.info(u"%d 组已加入待规划队列（坐标与原来完全一致），可以换一个 FE 再跑。"
                 % copied)
    return rep
