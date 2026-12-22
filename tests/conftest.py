"""Test setup: make the PLUGIN PACKAGE importable, and only in one spelling.

The package is imported as ``port_planner`` (its QGIS name), never as ``core`` or
``services``: two spellings of the same file produce two module objects, and then
``except SkipTest`` stops catching, isinstance() stops matching, and module-level
caches stop being shared. That trap is recorded in core/_skip.py.

So ``qgis/`` goes on sys.path (the parent of the package), and the tests'
directory goes on it too, for ``fixtures_geom``.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
PARENT = os.path.dirname(PLUGIN)
WORKSPACE = os.path.dirname(PARENT)

for path in (PARENT, HERE, WORKSPACE):
    if path not in sys.path:
        sys.path.insert(0, path)
