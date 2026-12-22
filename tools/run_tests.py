# -*- coding: utf-8 -*-
"""Minimal test runner -- stdlib only, on purpose.

The QGIS Python installation has no pytest and installing into it needs admin
rights, so the plugin's tests must not depend on one. Test modules are plain:
``def test_something(): assert ...``. This runner discovers them, runs them in
name order, prints one line each, and exits non-zero on the first failure count.

Usage:
    python tools/run_tests.py [--only PATTERN] [--verbose]

Works under the QGIS Python (3.12) and any other Python 3.8+, which matters
because the core/ tests must run without QGIS at all.
"""
from __future__ import print_function

import importlib.util
import os
import sys
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
TESTS = os.path.join(PLUGIN, "tests")

#: The SAME class the tests import (tests do ``from core._skip import SkipTest``),
#: so ``except SkipTest`` actually catches. Two classes with the same name in
#: different module objects is exactly the kind of silent mismatch this port is
#: trying to avoid.
PARENT = os.path.dirname(PLUGIN)      # the folder the package sits in
for _p in (HERE, TESTS, PARENT):
    if _p not in sys.path:
        sys.path.insert(0, _p)
from port_planner.core._skip import SkipTest             # noqa: E402


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def discover(only=None):
    out = []
    for fname in sorted(os.listdir(TESTS)):
        if not fname.startswith("test_") or not fname.endswith(".py"):
            continue
        if only and only not in fname:
            continue
        out.append(os.path.join(TESTS, fname))
    return out


def main(argv):
    only = None
    verbose = False
    i = 0
    while i < len(argv):
        if argv[i] == "--only":
            only = argv[i + 1]
            i += 2
            continue
        if argv[i] == "--verbose":
            verbose = True
        i += 1

    for path in (PARENT, TESTS):
        if path not in sys.path:
            sys.path.insert(0, path)

    _load(os.path.join(TESTS, "conftest.py"), "conftest")

    passed = failed = skipped = 0
    failures = []
    for path in discover(only):
        modname = os.path.basename(path)[:-3]
        print(u"\n== %s ==" % modname)
        try:
            mod = _load(path, modname)
        except SkipTest as exc:
            skipped += 1
            print(u"  SKIP  whole module (%s)" % (exc,))
            continue
        except Exception:
            failed += 1
            failures.append((modname, u"<import>", traceback.format_exc()))
            print(u"  IMPORT FAILED")
            continue
        for name in sorted(dir(mod)):
            if not name.startswith("test_") or not callable(getattr(mod, name)):
                continue
            fn = getattr(mod, name)
            try:
                fn()
            except SkipTest as exc:
                skipped += 1
                print(u"  SKIP  %s (%s)" % (name, exc))
            except AssertionError:
                failed += 1
                failures.append((modname, name, traceback.format_exc()))
                print(u"  FAIL  %s" % name)
            except Exception:
                failed += 1
                failures.append((modname, name, traceback.format_exc()))
                print(u"  ERROR %s" % name)
            else:
                passed += 1
                if verbose:
                    print(u"  ok    %s" % name)

    print(u"\n%d passed, %d failed, %d skipped" % (passed, failed, skipped))
    if failures:
        print(u"\n---- failures ----")
        for modname, name, tb in failures:
            print(u"\n[%s.%s]\n%s" % (modname, name, tb))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
