# -*- coding: utf-8 -*-
"""dialogs -- the few Qt calls the plugin makes, in one place.

Two rules learned from the ArcMap build:

  * ``MessageBox`` return values are not portable (int on one version, str on
    another) and casting them swallowed real answers. ``ask3`` returns 0/1/2 and
    nothing else.
  * a wall of text in a modal box cannot be read, searched or copied. A report is
    shown in a scrollable dialog with the errors first, and the same text is
    appended to the error log.

If ``iface`` is available the message bar is used for the summary, so a
successful run does not require dismissing anything.
"""
from __future__ import print_function

from qgis.PyQt.QtWidgets import QMessageBox

from ..services import report as REPORT

NO, YES, CANCEL = 0, 1, 2

_UNSET = object()


def widget_parent(parent):
    """A QWidget to parent a dialog to, from either an ``iface`` or a widget.

    WHY THIS EXISTS. Every button has ``self.iface`` in hand (a QgisInterface) and
    every Qt constructor wants a QWidget. Passing the interface straight through
    raises a bare

        TypeError: QMessageBox(parent: QWidget = None): argument 1 has
        unexpected type 'QgisInterface'

    from inside Qt, with no mention of which call site did it -- and 清空 hit it.
    Resolving here means a caller may pass either, and the mistake cannot recur
    at the next call site.
    """
    if parent is None:
        return None
    main = getattr(parent, "mainWindow", None)
    if callable(main):
        try:
            return main()
        except Exception:
            return None
    return parent


def summary_of(value):
    """The ONE line a message bar can show, and whether that is even allowed.

    A message bar is a strip of text that disappears on its own. That is right for
    "组 3 已保存" and wrong for anything the operator must read -- the help text,
    or "扫掠：开/关". The first version took ``first_line`` unconditionally, so
    帮助 showed its title only and 扫掠 showed no state at all.
    """
    if hasattr(value, "items"):
        items = list(value.items)
        first = items[0][1] if items else u""
        return first, len(items) > 2
    text = u"%s" % (value or u"")
    lines = [line for line in text.splitlines() if line.strip()]
    return (lines[0] if lines else u""), len(lines) > 2


def box(text, title=u"港口集卡路径规划", iface=None, level=REPORT.INFO,
        parent=None):
    """Show a report (or a string) and return nothing.

    Short and clean -> the message bar, so a successful run costs one glance.
    Anything else -> a readable, scrollable window. "Anything else" includes the
    help text and any report carrying a warning, because those are exactly the
    things a self-dismissing strip loses.
    """
    problems = bool(getattr(text, "errors", None) or
                    getattr(text, "warnings", None))
    summary, too_long = summary_of(text)
    if iface is not None and level == REPORT.INFO and not problems and not too_long:
        try:
            iface.messageBar().pushSuccess(title, summary)
            return
        except Exception:
            pass

    message = text.text() if hasattr(text, "text") else u"%s" % (text or u"")
    if hasattr(text, "text") or too_long or u"\n" in message:
        show_text(title, message, parent)
        return
    _message_box(title, message, level, parent)


def _message_box(title, message, level, parent=None):
    icon = {REPORT.ERROR: QMessageBox.Warning,
            REPORT.WARN: QMessageBox.Warning}.get(level, QMessageBox.Information)
    dialog = QMessageBox(widget_parent(parent))
    dialog.setWindowTitle(title)
    dialog.setIcon(icon)
    dialog.setText(message)
    dialog.exec_()


def build_text_dialog(title, text, parent=None):
    """A read-only, scrollable window -- constructed here, shown by show_text.

    Split so a test can build it and inspect the text without ever calling
    exec_(), which would block the run forever.
    """
    from qgis.PyQt.QtWidgets import (QDialog, QDialogButtonBox, QTextBrowser,
                                     QVBoxLayout)
    dialog = QDialog(widget_parent(parent))
    dialog.setWindowTitle(title)
    dialog.resize(760, 580)
    layout = QVBoxLayout(dialog)
    view = QTextBrowser(dialog)
    view.setPlainText(u"%s" % (text or u"",))
    view.setOpenExternalLinks(False)
    layout.addWidget(view)
    buttons = QDialogButtonBox(QDialogButtonBox.Close, dialog)
    buttons.rejected.connect(dialog.reject)
    buttons.accepted.connect(dialog.accept)
    layout.addWidget(buttons)
    dialog.view = view
    return dialog


def show_text(title, text, parent=None):
    dialog = build_text_dialog(title, text, parent)
    dialog.exec_()


def ask(question, title=u"港口集卡路径规划", parent=None):
    """Yes/No. Returns True only for an explicit Yes."""
    dialog = QMessageBox(widget_parent(parent))
    dialog.setWindowTitle(title)
    dialog.setIcon(QMessageBox.Question)
    dialog.setText(question)
    dialog.setStandardButtons(QMessageBox.Yes | QMessageBox.No)
    dialog.setDefaultButton(QMessageBox.No)
    return dialog.exec_() == QMessageBox.Yes


def ask3(question, title=u"港口集卡路径规划", parent=None):
    """Yes / No / Cancel, as 1 / 0 / 2. Cancel is the default."""
    dialog = QMessageBox(widget_parent(parent))
    dialog.setWindowTitle(title)
    dialog.setIcon(QMessageBox.Question)
    dialog.setText(question)
    dialog.setStandardButtons(QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel)
    dialog.setDefaultButton(QMessageBox.Cancel)
    answer = dialog.exec_()
    if answer == QMessageBox.Yes:
        return YES
    if answer == QMessageBox.No:
        return NO
    return CANCEL
