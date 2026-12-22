# -*- coding: utf-8 -*-
"""The background task behind 「引导诊断」.

WHY IT IS A TASK, NOT A FUNCTION CALL
-------------------------------------
The comparison plans the same groups TWICE (free, then guided). On a real yard
query that is minutes of DLL work, and calling it from the button handler runs it
on the GUI thread: the window stops repainting and the operator sees a spinner that
never moves -- their words, "一直转圈不动". The fix is not a faster comparison, it
is getting it off the GUI thread and reporting progress.

Progress comes from ``Core.plan``'s chunk callback, mapped to 0-50 % for the free
pass and 50-100 % for the guided one, so the bar means something.
"""
from __future__ import print_function

import ctypes

from qgis.core import QgsTask

from ..services import guide as GUIDE
from ..services import report as REPORT


class GuideCompareTask(QgsTask):
    """Plan the pending groups twice and report the difference."""

    def __init__(self, cfg, groups=None, core=None,
                 description=None):
        description = description or u"Forward Planner：引导诊断（跑两遍）"
        super(GuideCompareTask, self).__init__(description, QgsTask.CanCancel)
        self.cfg = cfg
        self.groups = groups
        self.core = core
        self.cancel_flag = ctypes.c_int(0)
        self.rows = []
        self.report = REPORT.Report(u"引导诊断")
        self.error = None

    def run(self):
        try:
            self.report, self.rows = GUIDE.compare(
                self.cfg, self.groups, progress=self._progress,
                cancel=self.cancel_flag, core=self.core)
            return True
        except Exception as exc:                      # never kill the task tree
            self.error = exc
            self.report = REPORT.Report(u"引导诊断")
            self.report.error(u"诊断异常：%s" % (exc,))
            return False

    def _progress(self, done, total):
        if total:
            self.setProgress(max(0.0, min(100.0, 100.0 * float(done) / float(total))))
        if self.isCanceled():
            self.cancel_flag.value = 1
