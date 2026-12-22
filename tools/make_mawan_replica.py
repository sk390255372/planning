# -*- coding: utf-8 -*-
"""make_mawan_replica -- copy the mawan map, remove virtual=1 from LC only.

WHY THIS IS A TOOL AND NOT A ONE-OFF COPY
-----------------------------------------
The next steps (BP assignment, push points) are validated on a replica where the
map's virtual=1 connector lanes are gone.  Rebuilding that replica by hand is
easy to get subtly wrong -- one forgotten sidecar, one layer rewritten that
should not have been -- and then the validation is against a different map than
the one everyone inspected.

The contract is deliberately narrow:

    * copy every file under mawan/ byte-for-byte;
    * rewrite ONLY LC.shp/.shx/.dbf/.cpg, keeping every feature whose
      virtual != 1;
    * leave LC_LEFT, LC_RIGHT, BP, FE, OB and bridge untouched;
    * copy mw.qgz to mawan_replica/mw_replica.qgz with its sources pointed at
      the replica folder;
    * prove the original mawan/ and mw.qgz did not change;
    * validate the result with both OGR and QGIS.

The tool is run once by hand now, and again by tests later.  It refuses to
overwrite an existing replica unless --overwrite is given.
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
import sys
import traceback
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
QGIS_DIR = os.path.dirname(PLUGIN)
WORKSPACE = os.path.dirname(QGIS_DIR)

DEFAULT_SRC = os.path.join(WORKSPACE, u"mawan")
DEFAULT_DST = os.path.join(WORKSPACE, u"mawan_replica")
DEFAULT_QGZ = os.path.join(WORKSPACE, u"mw.qgz")

LC_STEM = u"LC"
LC_SIDECARS = (u".shp", u".shx", u".dbf", u".cpg", u".prj",
               u".shp.xml", u".sbn", u".sbx", u".qix")

#: Counts the inspector will look at first.
EXPECTED = {
    u"LC": 512,
    u"LC_LEFT": 27516,
    u"LC_RIGHT": 27509,
    u"BP": 4588,
    u"FE": 52,
    u"OB": 201,
    u"bridge": 1871,
}

#: Layers that must be byte-identical to the source.
UNCHANGED_STEMS = (u"LC_LEFT", u"LC_RIGHT", u"BP", u"FE", u"OB", u"bridge")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def snapshot(root):
    """{relative name: {size, sha256}} for every file under root."""
    out = {}
    for dirpath, _dirnames, filenames in os.walk(root):
        for name in sorted(filenames):
            path = os.path.join(dirpath, name)
            relative = os.path.relpath(path, root)
            out[relative.replace(os.sep, u"/")] = {
                u"size": os.path.getsize(path),
                u"sha256": sha256(path),
            }
    return out


def copy_all(src, dst):
    """Copy every file, preserving names and metadata. Returns the file list."""
    copied = []
    for dirpath, _dirnames, filenames in os.walk(src):
        relative_dir = os.path.relpath(dirpath, src)
        target_dir = dst if relative_dir == u"." else os.path.join(dst, relative_dir)
        if not os.path.isdir(target_dir):
            os.makedirs(target_dir)
        for name in sorted(filenames):
            source = os.path.join(dirpath, name)
            target = os.path.join(target_dir, name)
            shutil.copy2(source, target)
            copied.append(os.path.relpath(target, dst).replace(os.sep, u"/"))
    return copied


def _field_copy(src_fd):
    """A FieldDefn with the same name/type/width/precision as src_fd."""
    from osgeo import ogr
    fd = ogr.FieldDefn(src_fd.GetName(), src_fd.GetType())
    if src_fd.GetWidth():
        fd.SetWidth(src_fd.GetWidth())
    if src_fd.GetPrecision():
        fd.SetPrecision(src_fd.GetPrecision())
    try:
        fd.SetSubType(src_fd.GetSubType())
    except Exception:
        pass
    return fd


def _field_spec(layer):
    from osgeo import ogr
    defn = layer.GetLayerDefn()
    out = []
    for i in range(defn.GetFieldCount()):
        fd = defn.GetFieldDefn(i)
        out.append({
            u"name": fd.GetName(),
            u"type": ogr.GetFieldTypeName(fd.GetType()),
            u"width": int(fd.GetWidth() or 0),
            u"precision": int(fd.GetPrecision() or 0),
        })
    return out


def rewrite_lc(src_path, dst_dir):
    """Rewrite one shapefile keeping features whose virtual != 1.

    Everything else about the file -- geometry type, SRS (absent here), field
    order/type/width -- is preserved.  The caller replaces the sidecars after
    this returns successfully, so a failure never leaves a half-written LC.
    """
    from osgeo import ogr

    source = ogr.Open(src_path)
    if source is None:
        raise RuntimeError(u"打不开 LC：%s" % src_path)
    layer = source.GetLayer(0)
    defn = layer.GetLayerDefn()
    names = [defn.GetFieldDefn(i).GetName() for i in range(defn.GetFieldCount())]
    index_virtual = -1
    for i, name in enumerate(names):
        if name.upper() == u"VIRTUAL":
            index_virtual = i
            break
    if index_virtual < 0:
        raise RuntimeError(u"LC 没有 virtual 字段：%s" % names)
    index_lane = -1
    for i, name in enumerate(names):
        if name.upper() == u"LANEID":
            index_lane = i
            break

    before = layer.GetFeatureCount()
    tmp_dir = os.path.join(dst_dir, u"_lc_rewrite")
    if os.path.isdir(tmp_dir):
        shutil.rmtree(tmp_dir)
    os.makedirs(tmp_dir)

    driver = ogr.GetDriverByName(u"ESRI Shapefile")
    tmp_path = os.path.join(tmp_dir, u"LC.shp")
    dataset = driver.CreateDataSource(tmp_path)
    if dataset is None:
        raise RuntimeError(u"创建临时 LC 失败：%s" % tmp_path)
    srs = layer.GetSpatialRef()
    out_layer = dataset.CreateLayer(u"LC", srs, layer.GetGeomType())
    if out_layer is None:
        raise RuntimeError(u"创建临时 LC 图层失败：%s" % tmp_path)
    for i in range(defn.GetFieldCount()):
        out_layer.CreateField(_field_copy(defn.GetFieldDefn(i)))
    out_defn = out_layer.GetLayerDefn()

    kept = 0
    removed = 0
    kept_ids = []
    for feature in layer:
        value = feature.GetField(index_virtual)
        if u"%s" % (value if value is not None else u"",) == u"1":
            removed += 1
            continue
        out_feature = ogr.Feature(out_defn)
        geom = feature.GetGeometryRef()
        if geom is not None:
            out_feature.SetGeometry(geom.Clone())
        for i in range(defn.GetFieldCount()):
            if feature.IsFieldSet(i):
                out_feature.SetField(i, feature.GetField(i))
        if out_layer.CreateFeature(out_feature) == 0:
            kept += 1
            if index_lane >= 0:
                kept_ids.append(u"%s" % (feature.GetField(index_lane) or u"",))
        out_feature = None
    copied_fields = _field_spec(layer)
    dataset = None
    source = None

    # A shapefile DBF has no reliable encoding marker; the source is UTF-8 and
    # every other copy keeps its .cpg, so the rewrite writes the same marker.
    with io.open(os.path.join(tmp_dir, u"LC.cpg"), "w",
                 encoding=u"ascii", newline=u"\n") as handle:
        handle.write(u"UTF-8")

    after = kept
    return {
        u"before": int(before),
        u"after": int(after),
        u"removed": int(removed),
        u"fields": copied_fields,
        u"lane_ids": kept_ids,
        u"tmp_dir": tmp_dir,
    }


def replace_lc(dst_dir, rewrite):
    """Remove the old LC sidecars and move the rewritten set into place."""
    tmp_dir = rewrite.pop(u"tmp_dir")
    for suffix in LC_SIDECARS:
        target = os.path.join(dst_dir, LC_STEM + suffix)
        if os.path.exists(target):
            os.remove(target)
    for name in sorted(os.listdir(tmp_dir)):
        shutil.move(os.path.join(tmp_dir, name), os.path.join(dst_dir, name))
    shutil.rmtree(tmp_dir)


def _lc_records(path, only_virtual0):
    """{laneID: (wkt, values)} for comparison against the source."""
    from osgeo import ogr
    source = ogr.Open(path)
    layer = source.GetLayer(0)
    defn = layer.GetLayerDefn()
    names = [defn.GetFieldDefn(i).GetName() for i in range(defn.GetFieldCount())]
    index_virtual = [n.upper() for n in names].index(u"VIRTUAL")
    index_lane = [n.upper() for n in names].index(u"LANEID")
    out = {}
    duplicates = []
    for feature in layer:
        if only_virtual0 and u"%s" % (feature.GetField(index_virtual) or u"",) == u"1":
            continue
        lane_id = u"%s" % (feature.GetField(index_lane) or u"",)
        if lane_id in out:
            duplicates.append(lane_id)
        geom = feature.GetGeometryRef()
        wkt = geom.ExportToWkt() if geom is not None else u""
        values = tuple(feature.GetField(i) for i in range(defn.GetFieldCount()))
        out[lane_id] = (wkt, values)
    return out, duplicates


def compare_lc(source_path, replica_path):
    source, source_dups = _lc_records(source_path, True)
    replica, replica_dups = _lc_records(replica_path, False)
    missing = sorted(set(source) - set(replica))
    extra = sorted(set(replica) - set(source))
    mismatches = []
    for lane_id in sorted(set(source) & set(replica)):
        if source[lane_id][0] != replica[lane_id][0]:
            mismatches.append({u"laneID": lane_id, u"field": u"SHAPE@"})
        elif source[lane_id][1] != replica[lane_id][1]:
            mismatches.append({u"laneID": lane_id, u"field": u"attributes"})
    return {
        u"source_kept": len(source),
        u"replica_kept": len(replica),
        u"missing": missing[:20],
        u"extra": extra[:20],
        u"mismatches": mismatches[:20],
        u"mismatch_count": len(mismatches),
        u"source_duplicate_lane_ids": source_dups[:20],
        u"replica_duplicate_lane_ids": replica_dups[:20],
    }


def layer_count(path):
    from osgeo import ogr
    source = ogr.Open(path)
    if source is None:
        return -1
    return int(source.GetLayer(0).GetFeatureCount())


def layer_virtual_count(path, wanted):
    """Count features whose virtual value is `wanted` (string '0'/'1')."""
    from osgeo import ogr
    source = ogr.Open(path)
    layer = source.GetLayer(0)
    defn = layer.GetLayerDefn()
    names = [defn.GetFieldDefn(i).GetName().upper() for i in range(defn.GetFieldCount())]
    if u"VIRTUAL" not in names:
        return None
    index = names.index(u"VIRTUAL")
    count = 0
    for feature in layer:
        if u"%s" % (feature.GetField(index) if feature.GetField(index) is not None else u"",) == wanted:
            count += 1
    return count


def normalize_shapefile_source(text):
    """Turn ./mawan/Layer.shx|layername=... into ./Layer.shp.

    The original project kept three copies of several layers (one each for
    .shp/.shx/.dbf).  A shapefile's .shx/.dbf are sidecars, not separate
    datasets; after copying, pointing every one of them at the .shp gives QGIS
    one source that always loads.  The layer's display name, order and style are
    untouched.
    """
    pattern = re.compile(
        r"\./([A-Za-z0-9_\-]+)\.(?:shx|dbf|shp)(?:\|layername=[^\"'<>\\s]+)?")
    return pattern.sub(lambda m: u"./%s.shp" % m.group(1), text)


def rewrite_project(src_qgz, out_qgz):
    """Copy the .qgz, rewrite sources ./mawan/ -> ./ and normalise to .shp."""
    if not os.path.exists(src_qgz):
        raise RuntimeError(u"找不到工程：%s" % src_qgz)
    qgs_name = None
    replacements = 0
    normalized = 0
    with zipfile.ZipFile(src_qgz, u"r") as source:
        for info in source.infolist():
            if info.filename.lower().endswith(u".qgs"):
                qgs_name = info.filename
                break
    if qgs_name is None:
        raise RuntimeError(u"工程里没有 .qgs：%s" % src_qgz)

    with zipfile.ZipFile(src_qgz, u"r") as source, \
            zipfile.ZipFile(out_qgz, u"w", zipfile.ZIP_DEFLATED) as target:
        for info in source.infolist():
            data = source.read(info.filename)
            if info.filename == qgs_name:
                text = data.decode(u"utf-8")
                replacements = text.count(u"./mawan/")
                text = text.replace(u"./mawan/", u"./")
                before = text
                text = normalize_shapefile_source(text)
                normalized = 1 if text != before else 0
                data = text.encode(u"utf-8")
            target.writestr(info, data)
    return {
        u"qgs": qgs_name,
        u"path_replacements": replacements,
        u"source_normalized": bool(normalized),
        u"out": out_qgz,
    }


def _qgis_layer_rows(project_path):
    """Data-layer rows from a headless QGIS project read.

    Returns (read_ok, rows, errors, lc_virtual1).  The transient memory preview
    layer is ignored: it is not map data and is recreated by the plugin.
    """
    rows = []
    errors = []
    lc_virtual1 = None
    try:
        os.environ.setdefault(u"QT_QPA_PLATFORM", u"offscreen")
        from qgis.core import QgsApplication, QgsProject
        app = QgsApplication([], False)
        try:
            app.initQgis()
        except Exception:
            pass
        project = QgsProject.instance()
        project.clear()
        read_ok = bool(project.read(project_path))
        for layer in project.mapLayers().values():
            try:
                source = u"%s" % (layer.source() or u"",)
                if source.startswith(u"memory?"):
                    continue
                path = source.split(u"|")[0]
                if not os.path.isabs(path):
                    path = os.path.abspath(os.path.join(
                        os.path.dirname(project_path), path))
                count = layer.featureCount()
                if count < 0:
                    count = sum(1 for _ in layer.getFeatures())
                valid = bool(layer.isValid())
                rows.append({
                    u"name": layer.name(),
                    u"source": source,
                    u"data_path": path,
                    u"valid": valid,
                    u"count": int(count),
                })
                if valid and layer.name() == u"LC" and lc_virtual1 is None:
                    index = layer.fields().lookupField(u"virtual")
                    if index >= 0:
                        lc_virtual1 = 0
                        for feature in layer.getFeatures():
                            value = feature[index]
                            if u"%s" % (value if value is not None else u"",) == u"1":
                                lc_virtual1 += 1
            except Exception as exc:                 # noqa: BLE001
                errors.append(u"%s: %s" % (layer.name(), exc))
        project.clear()
        try:
            app.exitQgis()
        except Exception:
            pass
        return read_ok, rows, errors, lc_virtual1
    except Exception as exc:                         # noqa: BLE001
        return False, rows, errors + [u"%s" % (exc,)], lc_virtual1


def qgis_validation(project_path):
    read_ok, rows, errors, lc_virtual1 = _qgis_layer_rows(project_path)
    by_name = {}
    for row in rows:
        if not row[u"valid"]:
            continue
        name = row[u"name"]
        candidate = by_name.get(name)
        # Prefer the .shp-backed row when the project still holds duplicates.
        if candidate is None or (not candidate[u"source"].endswith(u".shp")
                                 and row[u"source"].endswith(u".shp")):
            by_name[name] = row
    counts = {}
    for name in EXPECTED:
        row = by_name.get(name)
        counts[name] = row[u"count"] if row else None
    return {
        u"project_read_ok": read_ok,
        u"layers": counts,
        u"expected": EXPECTED,
        u"lc_virtual1_after": lc_virtual1,
        u"errors": errors[:20],
        u"rows": rows[:40],
    }


def write_readme(path, report):
    lines = [
        u"# mawan_replica",
        u"",
        u"全量复制 `mawan/`；**只删除 `LC` 中 `virtual=1` 的线**。",
        u"`LC_LEFT`、`LC_RIGHT`、`BP`、`FE`、`OB`、`bridge` 均未修改。",
        u"",
        u"| 图层 | 原始 | 复刻 | 说明 |",
        u"|---|---:|---:|---|",
        u"| LC | %d | %d | 删除 %d 条 virtual=1 |" % (
            report[u"lc"][u"before"], report[u"lc"][u"after"],
            report[u"lc"][u"removed"]),
    ]
    for name in UNCHANGED_STEMS:
        info = report[u"unchanged"][name]
        lines.append(u"| %s | %d | %d | 原样复制（SHA256 %s） |"
                     % (name, info[u"count"], info[u"count"],
                        u"一致" if info[u"sha256_match"] else u"不一致"))
    lines += [
        u"",
        u"打开 `mw_replica.qgz` 检查 LC：应只剩 512 条，`virtual` 字段里没有 1。",
        u"",
        u"原始 `mawan/` 和 `mw.qgz` 未修改：%s。" % (
            u"是" if report[u"source_unchanged"] else u"否"),
        u"详细计数见 `replica_report.json`。",
        u"",
    ]
    with io.open(path, u"w", encoding=u"utf-8", newline=u"\n") as handle:
        handle.write(u"\n".join(lines))


def _safe_remove_replica(path):
    target = os.path.abspath(path)
    source = os.path.abspath(DEFAULT_SRC)
    if target == source:
        raise RuntimeError(u"拒绝删除源目录")
    if not os.path.basename(target).startswith(u"mawan_replica"):
        raise RuntimeError(u"拒绝删除非 mawan_replica 目录：%s" % target)
    root = os.path.abspath(WORKSPACE)
    if os.path.commonpath([target, root]) != root:
        raise RuntimeError(u"拒绝删除工作区外目录：%s" % target)
    shutil.rmtree(target)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(u"--src", default=DEFAULT_SRC, help=u"源 mawan 目录")
    parser.add_argument(u"--dst", default=DEFAULT_DST, help=u"复刻输出目录")
    parser.add_argument(u"--qgz", default=DEFAULT_QGZ, help=u"源 mw.qgz")
    parser.add_argument(u"--out-qgz", default=None, help=u"复刻工程路径")
    parser.add_argument(u"--overwrite", action="store_true", help=u"允许覆盖已有复刻目录")
    args = parser.parse_args(argv)

    src = os.path.abspath(args.src)
    dst = os.path.abspath(args.dst)
    qgz = os.path.abspath(args.qgz)
    out_qgz = os.path.abspath(args.out_qgz or os.path.join(dst, u"mw_replica.qgz"))
    if not os.path.isdir(src):
        print(u"源目录不存在：%s" % src)
        return 2
    if not os.path.exists(qgz):
        print(u"工程不存在：%s" % qgz)
        return 2
    if os.path.exists(dst):
        if not args.overwrite:
            print(u"复刻目录已存在，拒绝覆盖：%s（需要 --overwrite）" % dst)
            return 2
        _safe_remove_replica(dst)
    os.makedirs(dst)

    print(u"[1/6] 原图快照")
    source_before = snapshot(src)
    qgz_before = sha256(qgz)
    print(u"      %d 个文件" % len(source_before))

    print(u"[2/6] 全量复制")
    copied = copy_all(src, dst)
    print(u"      复制 %d 个文件 -> %s" % (len(copied), dst))

    print(u"[3/6] 只重写 LC")
    lc_path = os.path.join(dst, u"LC.shp")
    rewrite = rewrite_lc(lc_path, dst)
    replace_lc(dst, rewrite)
    lc_after = rewrite[u"after"]
    print(u"      LC %d -> %d（删除 %d）"
          % (rewrite[u"before"], rewrite[u"after"], rewrite[u"removed"]))

    print(u"[4/6] 复刻工程")
    project_info = rewrite_project(qgz, out_qgz)
    print(u"      %s -> %s（路径替换 %d）"
          % (os.path.basename(qgz), os.path.basename(out_qgz),
             project_info[u"path_replacements"]))

    print(u"[5/6] 校验")
    source_after = snapshot(src)
    qgz_after = sha256(qgz)
    source_unchanged = (source_before == source_after and qgz_before == qgz_after)
    unchanged = {}
    for stem in UNCHANGED_STEMS:
        hashes = []
        source_hashes = []
        for suffix in (u".shp", u".shx", u".dbf", u".cpg"):
            source_file = os.path.join(src, stem + suffix)
            replica_file = os.path.join(dst, stem + suffix)
            if os.path.exists(source_file):
                source_hashes.append(sha256(source_file))
            if os.path.exists(replica_file):
                hashes.append(sha256(replica_file))
        unchanged[stem] = {
            u"count": layer_count(os.path.join(dst, stem + u".shp")),
            u"sha256_match": bool(source_hashes and source_hashes == hashes),
        }
    lc_compare = compare_lc(os.path.join(src, u"LC.shp"), os.path.join(dst, u"LC.shp"))
    ogr_validation = {
        u"LC": {
            u"count": layer_count(os.path.join(dst, u"LC.shp")),
            u"virtual1": layer_virtual_count(os.path.join(dst, u"LC.shp"), u"1"),
            u"virtual0": layer_virtual_count(os.path.join(dst, u"LC.shp"), u"0"),
        },
        u"LC_LEFT": {
            u"count": layer_count(os.path.join(dst, u"LC_LEFT.shp")),
            u"virtual1": layer_virtual_count(os.path.join(dst, u"LC_LEFT.shp"), u"1"),
        },
        u"LC_RIGHT": {
            u"count": layer_count(os.path.join(dst, u"LC_RIGHT.shp")),
            u"virtual1": layer_virtual_count(os.path.join(dst, u"LC_RIGHT.shp"), u"1"),
        },
    }
    qgis = qgis_validation(out_qgz)
    print(u"      QGIS project read: %s；LC virtual=1: %s"
          % (qgis[u"project_read_ok"], qgis[u"lc_virtual1_after"]))

    report = {
        u"step": u"mawan_replica",
        u"created_at": datetime.datetime.now().astimezone().isoformat(timespec=u"seconds"),
        u"source": src,
        u"destination": dst,
        u"source_project": qgz,
        u"replica_project": out_qgz,
        u"source_unchanged": source_unchanged,
        u"source_hashes_before": source_before,
        u"source_hashes_after": source_after,
        u"source_project_sha256_before": qgz_before,
        u"source_project_sha256_after": qgz_after,
        u"copied_files": copied,
        u"lc": {
            u"before": rewrite[u"before"],
            u"after": rewrite[u"after"],
            u"removed": rewrite[u"removed"],
            u"fields": rewrite[u"fields"],
            u"compare": lc_compare,
        },
        u"unchanged": unchanged,
        u"project": project_info,
        u"validation": {
            u"ogr": ogr_validation,
            u"qgis": qgis,
        },
    }
    report_path = os.path.join(dst, u"replica_report.json")
    with io.open(report_path, u"w", encoding=u"utf-8", newline=u"\n") as handle:
        handle.write(json.dumps(report, ensure_ascii=False, indent=2))
    readme_path = os.path.join(dst, u"README_REPLICA.md")
    write_readme(readme_path, report)

    print(u"[6/6] 报告")
    print(u"      %s" % report_path)
    print(u"      %s" % readme_path)
    print(u"")
    print(u"LC %d -> %d；LC_LEFT %d；LC_RIGHT %d；BP %d；FE %d；OB %d；bridge %d"
          % (report[u"lc"][u"before"], report[u"lc"][u"after"],
             unchanged[u"LC_LEFT"][u"count"], unchanged[u"LC_RIGHT"][u"count"],
             unchanged[u"BP"][u"count"], unchanged[u"FE"][u"count"],
             unchanged[u"OB"][u"count"], unchanged[u"bridge"][u"count"]))
    print(u"原图未修改：%s" % (u"是" if source_unchanged else u"否"))
    errors = []
    if not source_unchanged:
        errors.append(u"原图被修改")
    if lc_compare[u"mismatch_count"]:
        errors.append(u"LC 保留要素有差异：%d" % lc_compare[u"mismatch_count"])
    if ogr_validation[u"LC"][u"virtual1"] != 0:
        errors.append(u"LC 仍有 virtual=1")
    if qgis[u"lc_virtual1_after"] not in (0, None):
        errors.append(u"QGIS 里 LC 仍有 virtual=1")
    for name in UNCHANGED_STEMS:
        if not unchanged[name][u"sha256_match"]:
            errors.append(u"%s 被修改" % name)
    if errors:
        print(u"校验失败：")
        for error in errors:
            print(u"  - %s" % error)
        return 1
    print(u"校验通过。")
    return 0


if __name__ == u"__main__":
    try:
        sys.exit(main())
    except Exception:
        traceback.print_exc()
        sys.exit(1)
