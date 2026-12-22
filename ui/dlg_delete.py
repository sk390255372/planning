# -*- coding: utf-8 -*-
"""删除组: pick the groups from a list instead of selecting features on the map.

WHY THIS EXISTS
---------------
The button used to read the output layer's selected features, and when nothing was
selected it silently fell back to "delete the last group". That is a destructive
action chosen on the operator's behalf: the report says "没有指定组，删除最后一组：6"
AFTER the group is gone, and the only way to delete a specific group was to select a
feature on the map -- which needs the right layer active, the right tool, and a
straight face while explaining it to someone new.

So: a checkable list. The tick marks are the deleted set, nothing else is touched,
and the groups are described by their poses so the operator recognises them.
"""
from __future__ import print_function

from qgis.PyQt.QtCore import Qt
from qgis.PyQt.QtWidgets import (QAbstractItemView, QDialog, QDialogButtonBox,
                                 QLabel, QListWidget, QListWidgetItem,
                                 QVBoxLayout)


def describe_group(row):
    """One readable line per group: number, poses, and whether it was generated."""
    start = row.get("start") or (0.0, 0.0, 0.0)
    end = row.get("end") or (0.0, 0.0, 0.0)
    state = u"已生成" if row.get("written") else u"待生成"
    trailer = row.get("trailer_phi")
    extra = u"" if trailer is None else u"  挂车 %.0f°" % (
        57.2957795 * float(trailer),)
    return (u"组 %-4s (%.2f, %.2f, %.0f°) → (%.2f, %.2f, %.0f°)   %s%s"
            % (row.get("group_no"),
               float(start[0]), float(start[1]), 57.2957795 * float(start[2]),
               float(end[0]), float(end[1]), 57.2957795 * float(end[2]),
               state, extra))


class DeleteGroupsDialog(QDialog):
    """A tick list of the groups in the queue."""

    def __init__(self, rows, preselected=None, parent=None):
        super(DeleteGroupsDialog, self).__init__(parent)
        self.setWindowTitle(u"Forward Planner：删除组")
        self.resize(760, 460)
        self._rows = list(rows or [])
        preselected = set(int(n) for n in (preselected or []))

        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(u"勾选要删除的组（会同时删掉输出图层和扫掠层里的对应行）："))

        self.list = QListWidget(self)
        self.list.setSelectionMode(QAbstractItemView.NoSelection)
        for row in self._rows:
            item = QListWidgetItem(describe_group(row))
            item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
            checked = int(row.get("group_no") or 0) in preselected
            item.setCheckState(Qt.Checked if checked else Qt.Unchecked)
            item.setData(Qt.UserRole, int(row.get("group_no") or 0))
            self.list.addItem(item)
        layout.addWidget(self.list)

        self.hint = QLabel(u"", self)
        self.hint.setWordWrap(True)
        layout.addWidget(self.hint)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel,
                                   self)
        buttons.button(QDialogButtonBox.Ok).setText(u"删除勾选的组")
        buttons.button(QDialogButtonBox.Cancel).setText(u"取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

        self.list.itemChanged.connect(self._update_hint)
        self._update_hint()

    # -- state ------------------------------------------------------------
    def checked_numbers(self):
        out = []
        for index in range(self.list.count()):
            item = self.list.item(index)
            if item.checkState() == Qt.Checked:
                out.append(int(item.data(Qt.UserRole) or 0))
        return out

    def _update_hint(self, *_args):
        count = len(self.checked_numbers())
        if count:
            self.hint.setText(u"将删除 %d 组。" % count)
        else:
            self.hint.setText(u"还没有勾选。取消不会改动任何东西。")

    def accept(self):
        # Deleting nothing is not a no-op the operator asked for: refuse and stay
        # open rather than closing on an empty selection.
        if not self.checked_numbers():
            self.hint.setText(u"至少勾选一组，或者点取消。")
            return
        super(DeleteGroupsDialog, self).accept()
