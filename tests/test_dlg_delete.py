# -*- coding: utf-8 -*-
"""删除组 dialog: the tick list is the deleted set, and nothing else is.

THE BEHAVIOUR THIS REPLACES
---------------------------
The button read the output layer's selected features; with nothing selected it
deleted the LAST group and said so afterwards. "It deleted a group I did not point
at" is exactly the kind of surprise a destructive action must never produce, so the
tests here are about what the dialog will and will not accept.
"""
from __future__ import print_function

from port_planner.core._skip import SkipTest

try:
    from qgis.PyQt.QtCore import Qt
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.ui.dlg_delete import DeleteGroupsDialog


def _rows():
    return [
        {"group_no": 1, "start": [0.0, 0.0, 0.0], "end": [10.0, 0.0, 0.0],
         "written": True, "trailer_phi": None},
        {"group_no": 2, "start": [0.0, 5.0, 0.5], "end": [10.0, 5.0, 0.5],
         "written": False, "trailer_phi": None},
        {"group_no": 3, "start": [0.0, 9.0, 0.0], "end": [10.0, 9.0, 0.0],
         "written": False, "trailer_phi": 0.26},
    ]


def _dialog(preselected=None):
    qgis_app.ensure_app()
    return DeleteGroupsDialog(_rows(), preselected)


def test_every_group_is_listed_with_its_poses():
    dialog = _dialog()
    assert dialog.list.count() == 3
    text = u" | ".join(dialog.list.item(i).text() for i in range(3))
    assert u"组 1" in text and u"组 3" in text, text
    assert u"已生成" in text and u"待生成" in text, text
    assert u"挂车" in text, text          # the trailer angle is worth showing
    dialog.deleteLater()


def test_nothing_is_ticked_by_default():
    dialog = _dialog()
    assert dialog.checked_numbers() == []
    assert u"还没有勾选" in dialog.hint.text(), dialog.hint.text()
    dialog.deleteLater()


def test_the_preselection_from_the_map_is_honoured():
    """Someone who already selected a feature on the map should not have to tick it
    again -- but the selection is only a default, never applied without a click."""
    dialog = _dialog(preselected=[2])
    assert dialog.checked_numbers() == [2]
    assert u"将删除 1 组" in dialog.hint.text(), dialog.hint.text()
    dialog.deleteLater()


def test_ticking_more_groups_updates_the_count():
    dialog = _dialog()
    for index in (0, 2):
        dialog.list.item(index).setCheckState(Qt.Checked)
    assert dialog.checked_numbers() == [1, 3]
    assert u"将删除 2 组" in dialog.hint.text(), dialog.hint.text()
    dialog.deleteLater()


def test_accepting_with_nothing_ticked_keeps_the_dialog_open():
    """Closing on an empty selection would look like "deleted nothing, fine" -- but
    the operator pressed 删除. Refuse and say so."""
    dialog = _dialog()
    dialog.accept()
    assert dialog.result() != DeleteGroupsDialog.Accepted
    assert u"至少勾选一组" in dialog.hint.text(), dialog.hint.text()
    dialog.deleteLater()


def test_accepting_with_a_tick_closes_the_dialog():
    dialog = _dialog(preselected=[3])
    dialog.accept()
    assert dialog.result() == DeleteGroupsDialog.Accepted
    dialog.deleteLater()
