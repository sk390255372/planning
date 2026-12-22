# -*- coding: utf-8 -*-
"""build_release -- the three-toolbar ZIP handed to another operator.

WHY A SEPARATE RELEASE BUILD
----------------------------
The source tree is the development tree: it has tests, C++ sources, object
files and a fourth (MW) toolbar. A ZIP built by right-clicking the folder
therefore ships things that must not ship -- ``__pycache__`` from the author's
Python, tests, ``native/out`` -- and, worse, registers a toolbar the field
build is not supposed to show. This script builds from an explicit allow-list,
changes exactly two pieces of text (the toolbar table and ``metadata.txt``),
and then checks the result before declaring success.

THE PACKAGE MUST STAY INSTALLABLE BY QGIS'S OWN ZIP INSTALLER
--------------------------------------------------------------
QGIS looks for the shortest ``metadata.txt`` inside the ZIP and installs its
parent folder. So the archive must contain exactly one root folder,
``port_planner/``, with ``metadata.txt`` directly inside. No top-level helper
files, no nested ``port_planner/port_planner``.

Usage:
    python tools/build_release.py --out ..\\..\\delivery\\port_planner-0.2.0
"""
from __future__ import print_function

import argparse
import datetime
import hashlib
import io
import json
import os
import re
import shutil
import struct
import sys
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
PACKAGE = u"port_planner"
VERSION = u"0.2.0"
QGIS_MIN = u"3.28"
TOOLBARS = (u"Forward Planner", u"入栏规划器", u"车道线连接器")

#: Runtime only. Anything not named here does not ship.
ROOT_FILES = (u"metadata.txt", u"__init__.py", u"plugin.py")
SOURCE_DIRS = (u"core", u"planner", u"qgisio", u"services", u"ui", u"icons")
DOC_FILES = (u"docs/CONVENTIONS.md", u"docs/USAGE.md")
DLL = u"native/planner_bridge_x64.dll"

DESCRIPTION = (
    u"港口无人集卡电子围栏入/出栏路径规划：车道线连接器、入栏规划器、"
    u"Forward Planner（三条工具条）。")
ABOUT = (
    u"<p>由 ArcMap 10.8 的工具条迁移而来的 QGIS 插件，本发布包提供三条工具条。</p>"
    u"<p>链路：<b>车道线连接器</b>（采集点 -> 车道线）→ <b>入栏规划器</b>"
    u"（车道 + 贝位 + 连接表 -> 入栏组）→ <b>Forward Planner</b>（组 -> 路径，"
    u"含引导走廊与换入 LC）。</p>"
    u"<p>规划核心是 C++ Hybrid A*，以 x64 DLL 形式随包提供，不需要编译环境。</p>"
    u"<p>坐标必须是本地米制，Web Mercator 或经纬度都会被拒绝。"
    u"字段约定见插件目录 docs/CONVENTIONS.md。</p>")
CHANGELOG = (
    u"0.2.0：三工具条发布（车道线连接器、入栏规划器、Forward Planner）；"
    u"补入约束层对话框；更新约束层默认参数；未发布的工具条不注册。")


def _read(path):
    with io.open(path, "r", encoding="utf-8") as handle:
        return handle.read()


def _write_text(out_dir, name, text):
    path = os.path.join(out_dir, name)
    with io.open(path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(text)
    return path


def _toolbar_transform(text):
    """Release the three field toolbars, drop MW, and leave no other change."""
    start = text.find(u"TOOLBARS = (")
    if start < 0:
        raise RuntimeError(u"ui/toolbar.py: TOOLBARS table not found")
    end = text.find(u")", start)
    if end < 0:
        raise RuntimeError(u"ui/toolbar.py: TOOLBARS table is not closed")
    replacement = (
        u"TOOLBARS = (u\"Forward Planner\", u\"入栏规划器\", u\"车道线连接器\")\n"
        u"#: SHIPPED BUILD: exactly the three toolbars in the field. The MW variant\n"
        u"#: stays in the source tree but is not registered in this package.\n"
        u"ACTIONS = [row for row in ACTIONS if row[1] in TOOLBARS]")
    text = text[:start] + replacement + text[end + 1:]
    for title in TOOLBARS:
        if title not in text:
            raise RuntimeError(u"toolbar title missing after transform: %s" % title)
    tuple_text = text.split(u"TOOLBARS = (", 1)[1].split(u")", 1)[0]
    if tuple_text.count(u"u\"") != 3:
        raise RuntimeError(u"toolbar transform did not leave exactly three bars")
    return text


def _metadata_transform(text):
    """Replace the four metadata fields the release changes, keep the rest."""
    replaced = {u"description": DESCRIPTION, u"about": ABOUT,
                u"version": VERSION, u"changelog": CHANGELOG}
    lines = text.splitlines()
    out = []
    skipping = False
    seen = set()
    for line in lines:
        key = line.split(u"=", 1)[0].strip().lower() if u"=" in line else u""
        if key in replaced and line.startswith(key + u"="):
            out.append(u"%s=%s" % (key, replaced[key]))
            skipping = True
            seen.add(key)
            continue
        if skipping and (line.startswith(u" ") or line.startswith(u"\t")):
            continue
        skipping = False
        out.append(line)
    missing = set(replaced) - seen
    if missing:
        raise RuntimeError(u"metadata.txt missing fields: %s"
                           % u", ".join(sorted(missing)))
    return u"\n".join(out) + u"\n"


def _init_transform(text):
    text = re.sub(r'(?m)^(\s*return u")\d+\.\d+\.\d+(")$',
                  r"\g<1>0.2.0\g<2>", text)
    if u'return u"0.2.0"' not in text:
        raise RuntimeError(u"__init__.py: version() was not updated")
    text = text.replace(
        u'return u"入栏规划器 + Forward Planner：电子围栏入/出栏路径规划"',
        u'return u"车道线连接器 + 入栏规划器 + Forward Planner：电子围栏入/出栏路径规划"')
    return text


def _strip_mw_from_usage(text):
    """The release does not register MW. Keep its manual out of the package."""
    start = text.find(u"### 入栏规划器 MW版")
    if start < 0:
        return text
    end = text.find(u"## 3. Forward Planner", start)
    if end < 0:
        raise RuntimeError(u"docs/USAGE.md: MW section has no following heading")
    text = text[:start] + text[end:]
    text = text.replace(
        u"一次完整的活儿：**采集点 → 车道线 → 连接表 → 入栏组 → 路径**。\n"
        u"前四步在「入栏规划器」，后面在「Forward Planner」。",
        u"一次完整的活儿：**采集点 → 车道线 → 连接表 → 入栏组 → 路径**。\n"
        u"采集点在「车道线连接器」，中间在「入栏规划器」，后面在「Forward Planner」。")
    return text


def _strip_mw_from_conventions(text):
    start = text.find(u"## MW 虚拟线规则侧车")
    return text[:start].rstrip() + u"\n" if start >= 0 else text


def _readme():
    text = _read(os.path.join(PLUGIN, u"docs", u"README_INSTALL_zh.md"))
    if u"port_planner-0.1.0" in text or u"版本 **0.1.0**" in text:
        raise RuntimeError(u"README_INSTALL_zh.md still names 0.1.0")
    return text


def _dll_info(path):
    with io.open(path, "rb") as handle:
        head = handle.read(512)
    if head[:2] != b"MZ":
        raise RuntimeError(u"planner DLL is not a PE file: %s" % path)
    pe = struct.unpack_from("<I", head, 0x3C)[0]
    if head[pe:pe + 4] != b"PE\x00\x00":
        raise RuntimeError(u"planner DLL has no PE header: %s" % path)
    machine = struct.unpack_from("<H", head, pe + 4)[0]
    if machine != 0x8664:
        raise RuntimeError(u"planner DLL is not x86-64 (machine=0x%X)" % machine)
    return machine


def _sha256(path):
    digest = hashlib.sha256()
    with io.open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _entries():
    """[(archive name, bytes)] for exactly what ships, in stable order."""
    entries = {}
    for name in ROOT_FILES:
        path = os.path.join(PLUGIN, name)
        if not os.path.isfile(path):
            raise RuntimeError(u"missing runtime file: %s" % name)
        entries[name] = io.open(path, "rb").read()

    for folder in SOURCE_DIRS:
        root = os.path.join(PLUGIN, folder)
        if not os.path.isdir(root):
            raise RuntimeError(u"missing runtime folder: %s" % folder)
        for dirpath, dirnames, filenames in os.walk(root):
            dirnames[:] = sorted(d for d in dirnames
                                 if d not in (u"__pycache__", u"tests", u"tools",
                                              u"out", u"src"))
            for filename in sorted(filenames):
                if not filename.endswith((u".py", u".svg")):
                    continue
                path = os.path.join(dirpath, filename)
                relative = os.path.relpath(path, PLUGIN).replace(os.sep, u"/")
                entries[relative] = io.open(path, "rb").read()

    dll_path = os.path.join(PLUGIN, DLL.replace(u"/", os.sep))
    if not os.path.isfile(dll_path):
        raise RuntimeError(u"missing planner DLL: %s" % DLL)
    entries[DLL] = io.open(dll_path, "rb").read()
    for name in DOC_FILES:
        path = os.path.join(PLUGIN, name.replace(u"/", os.sep))
        if not os.path.isfile(path):
            raise RuntimeError(u"missing document: %s" % name)
        entries[name] = io.open(path, "rb").read()

    # Text replacements, only on the three files that need them.
    entries[u"ui/toolbar.py"] = _toolbar_transform(
        entries[u"ui/toolbar.py"].decode("utf-8")).encode("utf-8")
    entries[u"metadata.txt"] = _metadata_transform(
        entries[u"metadata.txt"].decode("utf-8-sig")).encode("utf-8")
    entries[u"__init__.py"] = _init_transform(
        entries[u"__init__.py"].decode("utf-8")).encode("utf-8")
    entries[u"docs/USAGE.md"] = _strip_mw_from_usage(
        entries[u"docs/USAGE.md"].decode("utf-8")).encode("utf-8")
    entries[u"docs/CONVENTIONS.md"] = _strip_mw_from_conventions(
        entries[u"docs/CONVENTIONS.md"].decode("utf-8")).encode("utf-8")
    entries[u"README_INSTALL_zh.md"] = _readme().encode("utf-8")

    built = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
    build_info = (
        u"package=%s\nversion=%s\nqgis_minimum=%s\nbuilt=%s\n"
        u"toolbars=%s\ndll=%s\ndll_sha256=%s\n"
        u"note=Runtime package only; tests, tools, C++ sources and build "
        u"products are not included.\n"
        % (PACKAGE, VERSION, QGIS_MIN, built, u"; ".join(TOOLBARS), DLL,
           _sha256(os.path.join(PLUGIN, DLL.replace(u"/", os.sep)))))
    entries[u"BUILD_INFO.txt"] = build_info.encode("utf-8")

    # No development leftovers, no matter what a future edit adds.
    bad = []
    for name in entries:
        lowered = name.lower()
        if (u"__pycache__" in lowered or lowered.endswith(
                (u".pyc", u".pyo", u".obj", u".lib", u".exp", u".pdb"))
                or u"/tests/" in lowered or u"/tools/" in lowered
                or lowered.startswith(u"tools/") or lowered.startswith(u"tests/")
                or u"/native/src/" in lowered or u"/native/out/" in lowered
                or lowered.endswith(u"build_x64.bat")
                or lowered.endswith(u"install_msvc.bat")):
            bad.append(name)
    if bad:
        raise RuntimeError(u"development files would ship: %s" % bad)

    return [(u"%s/%s" % (PACKAGE, name), entries[name])
            for name in sorted(entries)]


def _check_zip(zip_path, entries):
    names = [name for name, _data in entries]
    root_metadata = [n for n in names if n.endswith(u"/metadata.txt")]
    if root_metadata != [u"%s/metadata.txt" % PACKAGE]:
        raise RuntimeError(u"ZIP must have exactly one metadata.txt at the root: %s"
                           % root_metadata)
    for name, data in entries:
        if not name.startswith(PACKAGE + u"/"):
            raise RuntimeError(u"entry outside package folder: %s" % name)
        if len(data) == 0:
            raise RuntimeError(u"empty file in package: %s" % name)

    with zipfile.ZipFile(zip_path) as archive:
        bad = archive.testzip()
        if bad:
            raise RuntimeError(u"corrupt ZIP member: %s" % bad)
        got = set(archive.namelist())
        if got != set(names):
            raise RuntimeError(u"ZIP members differ from the build list")
        toolbar = archive.read(u"%s/ui/toolbar.py" % PACKAGE).decode("utf-8")
        registered = toolbar.split(u"TOOLBARS = (", 1)[1].split(u")", 1)[0]
        if u"MW版" in registered:
            raise RuntimeError(u"MW toolbar still registered")
        if toolbar.count(u"ACTIONS = [row for row in ACTIONS") != 1:
            raise RuntimeError(u"actions were not filtered to the shipped bars")
        metadata = archive.read(u"%s/metadata.txt" % PACKAGE).decode("utf-8-sig")
        for expected in (u"version=%s" % VERSION,
                         u"name=港口集卡路径规划",
                         u"qgisMinimumVersion=%s" % QGIS_MIN):
            if expected not in metadata:
                raise RuntimeError(u"metadata.txt missing %r" % expected)
        if u"MW" in metadata:
            raise RuntimeError(u"metadata.txt still advertises MW")
        init = archive.read(u"%s/__init__.py" % PACKAGE).decode("utf-8")
        if u'return u"0.2.0"' not in init:
            raise RuntimeError(u"__init__.py version is stale")


def build(out_dir=None):
    out_dir = out_dir or os.path.join(os.path.dirname(PLUGIN), u"dist")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    zip_path = os.path.join(out_dir, u"%s-%s.zip" % (PACKAGE, VERSION))
    entries = _entries()
    _dll_info(os.path.join(PLUGIN, DLL.replace(u"/", os.sep)))

    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED,
                         compresslevel=9) as archive:
        for name, data in entries:
            info = zipfile.ZipInfo(name)
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            archive.writestr(info, data)
    _check_zip(zip_path, entries)

    zip_hash = _sha256(zip_path)
    manifest = {
        "package": PACKAGE,
        "version": VERSION,
        "built_at": datetime.datetime.now().astimezone().isoformat(
            timespec="seconds"),
        "qgis_minimum_version": QGIS_MIN,
        "toolbars": list(TOOLBARS),
        "dll_sha256": _sha256(os.path.join(PLUGIN, DLL.replace(u"/", os.sep))),
        "zip_sha256": zip_hash,
        "files": [{"name": name, "size": len(data),
                   "sha256": hashlib.sha256(data).hexdigest()}
                  for name, data in entries],
    }
    manifest_path = os.path.join(
        out_dir, u"%s-%s.manifest.json" % (PACKAGE, VERSION))
    with io.open(manifest_path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(json.dumps(manifest, ensure_ascii=False, indent=1))

    readme_path = os.path.join(out_dir, u"README_INSTALL_zh.md")
    shutil.copyfile(os.path.join(PLUGIN, u"docs", u"README_INSTALL_zh.md"),
                    readme_path)
    hash_path = os.path.join(out_dir, u"SHA256.txt")
    with io.open(hash_path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(u"%s  %s\n" % (zip_hash, os.path.basename(zip_path)))
    return zip_path, manifest_path, readme_path, hash_path, len(entries)


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=None,
                        help=u"输出目录（默认 qgis/dist）")
    args = parser.parse_args(argv)
    zip_path, manifest, _readme_path, _hash, count = build(args.out)
    print(u"%d files -> %s" % (count, zip_path))
    print(u"manifest  -> %s" % manifest)
    print(u"toolbars  -> %s" % u"; ".join(TOOLBARS))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
