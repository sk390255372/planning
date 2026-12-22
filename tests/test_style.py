# -*- coding: utf-8 -*-
"""A lint pass for the one bug this port kept repeating.

``u"%s" % (value,).strip()`` parses as ``u"%s" % ((value,).strip())``: ``.`` binds
tighter than ``%``, so a tuple gets its ``.strip`` called and the whole expression
raises AttributeError -- or worse, silently formats the tuple.

It bit this codebase four times (field names, config values, lane direction, a
test's own assertion), each time looking like a different bug. So it is a test now:
the whole package is scanned, and a hit names the file and line.

This is not a general lint. It checks exactly the shapes this project has produced.
"""
from __future__ import print_function

import io
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)

#: ``% (x,)`` immediately followed by an attribute access or a call.
#: ``... % (x,)`` immediately followed by ``.attr``. Deliberately loose about what
#: is inside the parentheses: the first version excluded nested parens, so it
#: missed ``% (self.widget.text() or u"",).strip()`` -- a real bug that then
#: shipped to a dialog.
_PATTERN = re.compile(r"%[^%]*,\s*\)\s*\.\w+")

SKIP_DIRS = ("__pycache__", "docs")


def _python_files(root):
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
        for name in filenames:
            if name.endswith(".py"):
                yield os.path.join(dirpath, name)


def test_no_percent_formatting_on_a_tuple_followed_by_an_attribute():
    offenders = []
    for path in _python_files(PLUGIN):
        if os.path.basename(path) == "test_style.py":
            continue          # this file documents the pattern, deliberately
        try:
            text = io.open(path, encoding="utf-8").read()
        except Exception:
            continue
        for lineno, line in enumerate(text.splitlines(), start=1):
            stripped = line.strip()
            if stripped.startswith("#") or stripped.startswith('"""') or \
                    stripped.startswith("''") or stripped.startswith("*"):
                continue
            # A correct call has a closing paren before the attribute:
            #   (u"%s" % (x,)).strip()
            if _PATTERN.search(line) and not re.search(r"\)\s*\)\s*\.", line):
                offenders.append(u"%s:%d  %s"
                                 % (os.path.relpath(path, PLUGIN), lineno,
                                    stripped))
    assert not offenders, (
        u"“%% (x,).attr” 会把 .attr 作用在 tuple 上，必须写成 (\"%%s\" %% (x,)).attr：\n"
        + u"\n".join(offenders[:10]))


def test_no_bare_unicode_or_decode_on_str():
    """Python 2 leftovers that raise NameError/AttributeError on 3.12."""
    bad = []
    for path in _python_files(PLUGIN):
        if os.sep + "tests" + os.sep in path:
            continue
        try:
            text = io.open(path, encoding="utf-8").read()
        except Exception:
            continue
        for lineno, line in enumerate(text.splitlines(), start=1):
            code = line.split("#")[0]
            if re.search(r"\bunicode\s*\(", code) or \
                    re.search(r"isinstance\([^)]*\bunicode\b", code):
                bad.append(u"%s:%d %s" % (os.path.relpath(path, PLUGIN),
                                          lineno, line.strip()))
    assert not bad, u"\n".join(bad[:10])


def test_no_arcpy_anywhere_in_the_plugin():
    bad = []
    for path in _python_files(PLUGIN):
        if os.sep + "tests" + os.sep in path:
            continue
        try:
            text = io.open(path, encoding="utf-8").read()
        except Exception:
            continue
        for lineno, line in enumerate(text.splitlines(), start=1):
            code = line.split("#")[0]
            if re.search(r"(^|[\s;(])(import|from)\s+arcpy\b", code):
                bad.append(u"%s:%d %s" % (os.path.relpath(path, PLUGIN),
                                          lineno, line.strip()))
    assert not bad, u"插件里不该再出现 arcpy：\n" + u"\n".join(bad[:10])
