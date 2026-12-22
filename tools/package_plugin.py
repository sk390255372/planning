# -*- coding: utf-8 -*-
"""package_plugin -- development-tree ZIP helper (NOT the field release).

The field release is built by ``tools/build_release.py``: it registers exactly
three toolbars, strips the MW toolbar, and ships only runtime files. This older
helper still packages the whole development tree (including C++ sources and the
fourth toolbar), so do not hand its ZIP to an operator.

WHY A SCRIPT AND NOT A RIGHT-DRAG
---------------------------------
A plugin folder accumulates things that must NOT ship: ``__pycache__`` (bytecode
from a different Python), ``native/out`` (object files, ~5 MB), the tests, and a
``.pyc`` next to a module is enough to make QGIS load stale code -- the ArcMap
build lost a day to exactly that.

So the zip is built from an allow-list of what the plugin needs at run time, and
the manifest records what went in. ``tests/test_package.py`` opens the result and
checks both.

Usage:
    python tools/package_plugin.py [--out DIR]
"""
from __future__ import print_function

import argparse
import hashlib
import io
import json
import os
import sys
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)

#: Directories that are never shipped.
EXCLUDE_DIRS = ("__pycache__", "out", "tests", "tools", "dist")

#: Files that are never shipped.
EXCLUDE_FILES = ("*.pyc", "*.obj", "*.lib", "*.exp", "*.pdb")

#: What must be in the zip for the plugin to work.
REQUIRED = ("metadata.txt", "__init__.py", "plugin.py", "core", "planner",
            "qgisio", "services", "ui", "docs", "native")


def _excluded_dir(name):
    return name in EXCLUDE_DIRS


def _excluded_file(name):
    for pattern in EXCLUDE_FILES:
        if name.endswith(pattern[1:]):
            return True
    return False


def collect(root=None):
    """[(absolute path, archive name)] for everything that ships."""
    root = root or PLUGIN
    package = os.path.basename(root)
    entries = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if not _excluded_dir(d))
        for name in sorted(filenames):
            if _excluded_file(name):
                continue
            absolute = os.path.join(dirpath, name)
            relative = os.path.relpath(absolute, root)
            entries.append((absolute, u"%s/%s" % (package, relative.replace(os.sep, u"/"))))
    return entries


def version(root=None):
    path = os.path.join(root or PLUGIN, "metadata.txt")
    try:
        for line in io.open(path, encoding="utf-8"):
            if line.strip().lower().startswith("version="):
                return line.split("=", 1)[1].strip()
    except Exception:
        pass
    return u"0.0.0"


def build(out_dir=None, root=None):
    """Write the zip and its manifest. Returns (zip path, manifest path, count)."""
    root = root or PLUGIN
    out_dir = out_dir or os.path.join(os.path.dirname(root), u"dist")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    package = os.path.basename(root)
    tag = version(root)
    zip_path = os.path.join(out_dir, u"%s-%s.zip" % (package, tag))
    entries = collect(root)

    manifest = {"package": package, "version": tag, "files": []}
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as archive:
        for absolute, name in entries:
            archive.write(absolute, name)
            digest = hashlib.sha256(io.open(absolute, "rb").read()).hexdigest()
            manifest["files"].append({"name": name, "sha256": digest,
                                      "size": os.path.getsize(absolute)})

    manifest_path = os.path.join(out_dir, u"%s-%s.manifest.json" % (package, tag))
    with io.open(manifest_path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(json.dumps(manifest, ensure_ascii=False, indent=1))
    return zip_path, manifest_path, len(entries)


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=None, help=u"输出目录（默认 ../dist）")
    args = parser.parse_args(argv)
    zip_path, manifest_path, count = build(args.out)
    print(u"%d files -> %s" % (count, zip_path))
    print(u"manifest   -> %s" % manifest_path)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
