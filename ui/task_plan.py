# -*- coding: utf-8 -*-
"""task_plan -- run the planner in a QgsTask so the GUI stays alive.

WHY A TASK AND NOT A THREAD OF OUR OWN
--------------------------------------
QGIS already owns a task manager with a progress bar, a cancel button, and the
rule that a finished task resumes on the main thread. The DLL call releases the
GIL (ctypes.CDLL), so the actual planning is genuinely parallel inside the DLL --
the task thread only waits.

THE ONE RULE THIS FILE EXISTS TO ENFORCE
----------------------------------------
Planning happens HERE; writing the layer happens in ``on_done``, i.e. on the main
thread. QGIS layer providers must not be edited from a worker thread, and a write
from inside ``run()`` is a crash that looks like "QGIS closed itself".
"""
from __future__ import print_function

import ctypes

from qgis.core import QgsTask

from ..services import plan as PLAN
from ..services import report as REPORT


class PlanTask(QgsTask):
    """Plan a list of groups. ``results`` and ``report`` are filled in run()."""

    def __init__(self, cfg, groups, description=None, core=None):
        description = description or (u"Forward Planner：规划 %d 组" % len(groups))
        super(PlanTask, self).__init__(description, QgsTask.CanCancel)
        self.cfg = cfg
        self.groups = groups
        self.core = core
        self.cancel_flag = ctypes.c_int(0)
        self.results = {}
        self.report = REPORT.Report(description)
        self.error = None

    # -- worker thread ----------------------------------------------------
    def run(self):
        try:
            results, rep = PLAN.plan_groups(
                self.cfg, self.groups,
                progress=self._progress, cancel=self.cancel_flag,
                core=self.core)
            self.results = results or {}
            self.report = rep
            return bool(self.results) and not rep.errors
        except Exception as exc:                      # never kill the task tree
            self.error = exc
            self.report.error(u"规划任务异常：%s" % (exc,))
            return False

    def _progress(self, done, total):
        if total:
            self.setProgress(100.0 * float(done) / float(total))
        if self.isCanceled():
            self.cancel_flag.value = 1

    # -- main thread ------------------------------------------------------
    def cancel(self):
        """The DLL polls this flag between queries, so cancellation is quick."""
        self.cancel_flag.value = 1
        super(PlanTask, self).cancel()


def is_available():
    """True when the planner DLL is present, i.e. Phase 0 has run."""
    from ..planner import abi
    try:
        return bool(abi.default_dll_path()) and __import__("os").path.isfile(
            abi.default_dll_path())
    except Exception:
        return False
