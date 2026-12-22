# -*- coding: utf-8 -*-
"""复制组到待规划: reuse the exact coordinates of groups already planned.

WHY THIS EXISTS
---------------
Comparing the raw FE layer against the constraint layer means planning THE SAME two
poses twice. Drawing them again by hand cannot reproduce them to the millimetre, so
the comparison would be between two slightly different questions -- and the
difference in the answers would be meaningless. The ledger already holds every pose
it has ever queued, so the dialog just offers them back.

Multi-select with a select-all button, because a comparison usually covers a whole
batch, not one query.
"""
from __future__ import print_function

from qgis.PyQt.QtCore import Qt
from qgis.PyQt.QtWidgets import (QAbstractItemView, QCheckBox, QDialog,
                                 QDialogButtonBox, QHBoxLayout, QLabel,
                                 QListWidget, QListWidgetItem, QPushButton,
                                 QVBoxLayout)


def describe(row):
    start = row.get("start") or (0.0, 0.0, 0.0)
    end = row.get("end") or (0.0, 0.0, 0.0)
    state = u"已生成" if row.get("written") else u"待生成"
    return (u"组 %-4s (%.2f, %.2f, %.0f°) → (%.2f, %.2f, %.0f°)   %s"
            % (row.get("group_no"),
               float(start[0]), float(start[1]), 57.2957795 * float(start[2]),
               float(end[0]), float(end[1]), 57.2957795 * float(end[2]),
               state))


class CopyGroupsDialog(QDialog):
    """Tick the groups whose coordinates should be queued again."""

    def __init__(self, rows, parent=None, only_written=True):
        super(CopyGroupsDialog, self).__init__(parent)
        self.setWindowTitle(u"复制组到待规划")
        self.resize(780, 500)
        rows = list(rows or [])
        if only_written:
            planned = [row for row in rows if row.get("written")]
            rows = planned or rows
        self._rows = rows

        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(
            u"勾选要重新规划的组：坐标会原样复制到待规划队列，"
            u"（之后可以换一个 FE 图层再跑，得到的是同一组位姿的对比结果）"))

        self.list = QListWidget(self)
        self.list.setSelectionMode(QAbstractItemView.NoSelection)
        for row in self._rows:
            item = QListWidgetItem(describe(row))
            item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
            item.setCheckState(Qt.Unchecked)
            item.setData(Qt.UserRole, int(row.get("group_no") or 0))
            self.list.addItem(item)
        layout.addWidget(self.list)

        buttons_row = QHBoxLayout()
        self.select_all = QCheckBox(u"全选", self)
        self.select_all.stateChanged.connect(self._toggle_all)
        buttons_row.addWidget(self.select_all)
        buttons_row.addStretch(1)
        self.hint = QLabel(u"", self)
        buttons_row.addWidget(self.hint)
        layout.addLayout(buttons_row)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel,
                                   self)
        buttons.button(QDialogButtonBox.Ok).setText(u"复制勾选的组")
        buttons.button(QDialogButtonBox.Cancel).setText(u"取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

        self.list.itemChanged.connect(self._update_hint)
        self._update_hint()

    def _toggle_all(self, state):
        checked = (state == Qt.Checked)
        for index in range(self.list.count()):
            item = self.list.item(index)
            item.setCheckState(Qt.Checked if checked else Qt.Unchecked)

    def _update_hint(self, *_args):
        count = len(self.checked_numbers())
        self.hint.setText(u"已勾选 %d 组" % count if count else u"还没有勾选")

    def checked_numbers(self):
        out = []
        for index in range(self.list.count()):
            item = self.list.item(index)
            if item.checkState() == Qt.Checked:
                out.append(int(item.data(Qt.UserRole) or 0))
        return out

    def accept(self):
        if not self.checked_numbers():
            self.hint.setText(u"至少勾选一组，或者点取消。")
            return
        super(CopyGroupsDialog, self).accept()
