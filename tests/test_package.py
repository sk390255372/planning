# -*- coding: utf-8 -*-
"""The delivered zip: what is in it, and what must NOT be.

The ArcMap build shipped a ``.pyc`` next to a module once and spent a day debugging
code that was not running. So the package is checked, not assumed:

  * the things QGIS needs are present (metadata.txt, the package modules, the C++
    source and its build script);
  * bytecode and object files are absent;
  * the manifest's hashes match the files in the zip, so "which build is this?"
    has an answer.
"""
from __future__ import print_function

import hashlib
import io
import json
import os
import shutil
import sys
import tempfile
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
if os.path.dirname(HERE) not in sys.path:
    sys.path.insert(0, os.path.dirname(HERE))

from port_planner.tools import package_plugin as PACK            # noqa: E402


def _build():
    out = tempfile.mkdtemp(prefix="pp-dist-")
    zip_path, manifest_path, count = PACK.build(out)
    return out, zip_path, manifest_path, count


def test_the_zip_contains_what_qgis_needs():
    out, zip_path, _manifest, _count = _build()
    try:
        names = zipfile.ZipFile(zip_path).namelist()
        package = os.path.basename(PLUGIN)
        for required in ("metadata.txt", "__init__.py", "plugin.py"):
            assert u"%s/%s" % (package, required) in names, (required, names[:5])
        for folder in ("core", "planner", "qgisio", "services", "ui", "native"):
            assert any(name.startswith(u"%s/%s/" % (package, folder))
                       for name in names), folder
        assert u"%s/native/build_x64.bat" % package in names
    finally:
        shutil.rmtree(out, ignore_errors=True)


def test_no_bytecode_or_object_files_ship():
    out, zip_path, _manifest, _count = _build()
    try:
        names = zipfile.ZipFile(zip_path).namelist()
        bad = [n for n in names
               if n.endswith(".pyc") or "/__pycache__/" in n
               or n.endswith(".obj") or n.endswith(".lib")]
        assert not bad, bad[:10]
    finally:
        shutil.rmtree(out, ignore_errors=True)


def test_the_manifest_matches_the_zip():
    out, zip_path, manifest_path, count = _build()
    try:
        manifest = json.loads(io.open(manifest_path, encoding="utf-8").read())
        assert manifest["files"], "an empty manifest is not a manifest"
        assert len(manifest["files"]) == count
        archive = zipfile.ZipFile(zip_path)
        for entry in manifest["files"][:20]:
            data = archive.read(entry["name"])
            assert len(data) == entry["size"], entry["name"]
            digest = hashlib.sha256(data).hexdigest()
            assert digest == entry["sha256"], entry["name"]
        assert manifest["version"] == PACK.version()
    finally:
        shutil.rmtree(out, ignore_errors=True)


def test_the_tests_directory_is_not_shipped():
    out, zip_path, _manifest, _count = _build()
    try:
        names = zipfile.ZipFile(zip_path).namelist()
        assert not [n for n in names if u"/tests/" in n], \
            "the test suite is not part of the deliverable"
    finally:
        shutil.rmtree(out, ignore_errors=True)
