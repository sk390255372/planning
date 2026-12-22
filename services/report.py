# -*- coding: utf-8 -*-
"""report -- the one shape every tool reports in.

The ArcMap build answered in MessageBox text, which meant (a) nothing could be
tested without a screen and (b) the operator could not see which of four similar
layers was actually read. A report is a list of (level, message) that the UI
renders as a dialog, a dock list, or a log line -- and that a test can assert on.
"""
from __future__ import print_function

import io

INFO = u"info"
WARN = u"warn"
ERROR = u"error"


class Report(object):
    def __init__(self, title=u""):
        self.title = title
        self.items = []

    # -- building ---------------------------------------------------------
    def add(self, level, message):
        message = u"%s" % (message,)
        self.items.append((level, message))
        return self

    def info(self, message):
        return self.add(INFO, message)

    def warn(self, message):
        return self.add(WARN, message)

    def error(self, message):
        return self.add(ERROR, message)

    def extend(self, pairs):
        for level, message in (pairs or []):
            self.add(level, message)
        return self

    # -- reading ----------------------------------------------------------
    def of(self, level):
        return [m for lvl, m in self.items if lvl == level]

    @property
    def errors(self):
        return self.of(ERROR)

    @property
    def warnings(self):
        return self.of(WARN)

    @property
    def ok(self):
        return not self.errors and not self.warnings

    def __len__(self):
        return len(self.items)

    def __iter__(self):
        return iter(self.items)

    # -- rendering --------------------------------------------------------
    def text(self, limit=40):
        lines = []
        if self.title:
            lines.append(self.title)
            lines.append(u"")
        for level in (ERROR, WARN, INFO):
            for message in self.of(level):
                prefix = {ERROR: u"✗ ", WARN: u"! ", INFO: u"· "}[level]
                lines.append(prefix + message)
        if len(self.items) > limit:
            lines.append(u"… 另有 %d 条" % (len(self.items) - limit))
        return u"\n".join(lines)

    def summary(self):
        n_err = len(self.errors)
        n_warn = len(self.warnings)
        if n_err:
            return u"%d 个错误，%d 个警告" % (n_err, n_warn)
        if n_warn:
            return u"没有错误，%d 个警告" % n_warn
        return u"没有问题 ✓"

    def log(self, path):
        """Append the report to a log file (UTF-8, never raises)."""
        try:
            with io.open(path, "a", encoding="utf-8") as fh:
                fh.write(u"---- %s ----\n%s\n" % (self.title, self.text()))
        except Exception:
            pass
