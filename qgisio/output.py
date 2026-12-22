# -*- coding: utf-8 -*-
"""output -- the planned-path layer and the two footprint layers.

THREE RULES, EACH ONE A BUG THAT WAS PAID FOR
---------------------------------------------
1. **Upsert by GROUP_NO, never append.** A Run after changing one group must
   replace that group's row and leave the others alone. Appending is how seven
   manoeuvres became thirteen rows.

2. **PATH_ID continues past the maximum already present.** It is the identifier a
   downstream consumer reads, and reusing one collides silently.

3. **Never rewrite the file under an open layer.** Replacing the data source of a
   layer that QGIS already has open leaves the provider holding the old schema:
   the legend keeps working and every field reads from the wrong column. So the
   layer is created once and then only ever edited through its provider.

The sweep layers carry GROUP_NO as well as QUERY_ID, so a delete can remove the
footprint of a group that no longer exists -- otherwise a purged group kept its
swept area drawn on the map, which is the worst possible leftover: a picture of a
manoeuvre that is not there.
"""
from __future__ import print_function

import os

from qgis.core import (QgsFeature, QgsGeometry, QgsPointXY, QgsProject,
                       QgsVectorLayer)

from ..core import convention as K
from . import crs as CRS
from . import write as WRITE


def _suffix(path, suffix):
    root, ext = os.path.splitext(u"%s" % (path,))
    return root + suffix + ext


def default_layer_name(path):
    return os.path.splitext(os.path.basename(u"%s" % (path,)))[0]


def _existing(path, layer_name):
    """The ONE layer object for this file: from the project, or opened once.

    A fresh QgsVectorLayer on a file that is already open in the project is a
    second, independent provider: writes through one are invisible to the other
    until it is reloaded, so a delete can look like it did nothing. Registering
    the new layer keeps exactly one instance per file for the whole session.
    """
    if not path or not os.path.exists(path):
        return None
    project = QgsProject.instance()
    target = os.path.normcase(os.path.abspath(u"%s" % (path,)))
    for layer in project.mapLayers().values():
        try:
            source = u"%s" % (layer.source() or u"",)
        except Exception:
            continue
        if os.path.normcase(os.path.abspath(source.split(u"|")[0])) == target:
            return layer
    layer = WRITE.open_layer(path, layer_name, layer_name)
    if layer is not None and layer.isValid():
        try:
            project.addMapLayer(layer)
        except Exception:
            pass
    return layer


def _default_crs():
    """The CRS a NEW output layer is created with.

    The PROJECT's own CRS when it is metric, not the local-metric marker. The
    marker says "+units=m" and nothing else; a project whose data sits in a
    different metric grid (the Adani local metric, 0..950 m from a UTM origin)
    had every output layer labelled with the marker instead, so QGIS reprojected
    the written path from one grid to the other and drew it nowhere near the
    poses. Wanhai's project CRS IS the marker, so its behaviour is unchanged.
    """
    return CRS.layer_crs()


def _relabel_marker_crs(layer, crs=None):
    """Move a layer created with the local-metric MARKER onto the project CRS.

    Before output layers followed the project's CRS, every output was created with
    the marker (+proj=tmerc +lon_0=0 +k=1 +x_0=0 +y_0=0). A project whose data is
    in another metric grid (the Adani local metric) then had QGIS reproject those
    files and draw them nowhere near the poses. The geometry was written in the
    project's own coordinates all along, so the LABEL is what is wrong. Only the
    marker is relabelled; any other CRS is left exactly as it is.
    """
    from . import crs as CRS
    want = crs or _default_crs()
    try:
        have = layer.crs()
        marker = CRS.local_metric_crs()
        if have != want and CRS.is_metric(want) and have == marker:
            layer.setCrs(want)
            return True
    except Exception:                                  # noqa: BLE001
        pass
    return False


def ensure_layer(path, layer_name, kind, fields, crs=None):
    """(layer, created) -- create the container once, then reuse it forever."""
    layer = _existing(path, layer_name)
    if layer is not None and layer.isValid():
        WRITE.ensure_fields(layer, fields)
        _relabel_marker_crs(layer, crs)
        return layer, False

    # The file may exist while the PROJECT no longer holds it (removed by hand, or a
    # project reload). Recreating it then wipes every row that was there -- which is
    # why "替换 N 行" kept reading 0: each Run started from an empty layer. If the file
    # is on disk, open it and reuse it.
    disk = u"%s" % (path.split(u"|")[0],)
    if disk and os.path.exists(disk):
        reopened = WRITE.open_layer(path, layer_name, layer_name)
        if reopened is not None and reopened.isValid():
            WRITE.ensure_fields(reopened, fields)
            _relabel_marker_crs(reopened, crs)
            return reopened, False

    folder = os.path.dirname(os.path.abspath(u"%s" % (path,)))
    if folder and not os.path.isdir(folder):
        os.makedirs(folder)
    WRITE.create_feature_layer(path, layer_name, kind, fields,
                               crs or _default_crs(), [])
    layer = WRITE.open_layer(path, layer_name, layer_name)
    if layer is None or not layer.isValid():
        raise RuntimeError(u"输出图层创建失败：%s" % path)
    return layer, True


def ensure_output(path, crs=None):
    """The planned-path layer for this output path."""
    return ensure_layer(path, default_layer_name(path), u"line",
                        K.PATH_SCHEMA_FIELDS, crs)


def project_output(path):
    """The project's existing output layer for this path, or None.

    Unlike ensure_output this never creates a file: selection tools need the ONE
    layer object QGIS is showing, not a second provider on the same path.
    """
    if not path:
        return None
    return _existing(u"%s" % (path,), default_layer_name(path))


def ensure_sweep(path, suffix, crs=None):
    """A footprint layer next to the output (``<out>_vehicle_sweep``)."""
    sweep_path = _suffix(path, suffix)
    name = default_layer_name(sweep_path)
    layer, _created = ensure_layer(sweep_path, name, u"multipolygon",
                                   K.SWEEP_FIELDS, crs)
    return layer, sweep_path


def ensure_marks(path, suffix, kind, fields, crs=None):
    """A mode sidecar next to the output (``<out>_crab`` / ``<out>_stops``).

    ``kind`` is "line" for crab runs and "point" for stop poses. Returning the
    path lets the caller report the file and the delete path find it again.
    """
    mark_path = _suffix(path, suffix)
    name = default_layer_name(mark_path)
    layer, _created = ensure_layer(mark_path, name, kind, fields, crs)
    return layer, mark_path


def next_path_id(layer):
    """max(PATH_ID) + 1 among the rows currently in the layer."""
    try:
        ids = [v for v in _ints(layer, u"PATH_ID")]
    except Exception:
        ids = []
    return (max(ids) + 1) if ids else 1


def _ints(layer, name):
    index = layer.fields().lookupField(name)
    if index < 0:
        return []
    out = []
    for feature in layer.getFeatures():
        value = feature[index]
        if value is None or value == u"":
            continue
        try:
            out.append(int(value))
        except (TypeError, ValueError):
            continue
    return out


def path_geometry(points):
    """A QgsGeometry polyline from [(x, y, phi), ...]."""
    if not points or len(points) < 2:
        return None
    return QgsGeometry.fromPolylineXY([QgsPointXY(float(p[0]), float(p[1]))
                                       for p in points])


def sweep_geometry(frames):
    """One multipart polygon from per-frame 4-corner boxes.

    Each frame becomes its own ring: the planner emits an oriented box per
    sampled pose, and the swept area is the union of those boxes as drawn by the
    original -- not a dissolved outline. Dissolving thousands of boxes would cost
    far more than the picture is worth.
    """
    rings = []
    for frame in frames or ():
        if len(frame) < 4:
            continue
        rings.append([QgsPointXY(float(x), float(y)) for x, y in frame])
    if not rings:
        return None
    if len(rings) == 1:
        return QgsGeometry.fromPolygonXY([rings[0]])
    return QgsGeometry.fromMultiPolygonXY([[ring] for ring in rings])


def upsert_paths(layer, records, run_id=u"", start_path_id=None,
                 delete_geometry=True):
    """Replace the rows of these GROUP_NOs with ``records``.

    Each record: dict with GROUP_NO, SRC_OID, PAIR_KEY, CODE_NO, COST, LEN_M,
    POINTS, NODES, ANYTIME, path=[(x, y, phi), ...]. Returns (written, path_ids).
    """
    groups = []
    for record in records:
        try:
            groups.append(int(record[u"GROUP_NO"]))
        except (KeyError, TypeError, ValueError):
            continue
    deleted = WRITE.delete_by_value(layer, u"GROUP_NO", groups)

    next_id = start_path_id if start_path_id is not None else next_path_id(layer)
    names = layer.fields().names()
    features = []
    path_ids = []
    for record in records:
        geom = path_geometry(record.get("path"))
        if geom is None:
            continue
        feature = QgsFeature(layer.fields())
        feature.setGeometry(geom)
        values = {
            u"GROUP_NO": int(record.get(u"GROUP_NO") or 0),
            u"PATH_ID": next_id,
            u"RUN_ID": u"%s" % (run_id or u"",),
            u"SRC_OID": int(record.get(u"SRC_OID") or 0),
            u"PAIR_KEY": u"%s" % (record.get(u"PAIR_KEY") or u"",),
            u"CODE_NO": int(record.get(u"CODE_NO") or 0),
            u"COST": float(record.get(u"COST") or 0.0),
            u"LEN_M": float(record.get(u"LEN_M") or 0.0),
            u"POINTS": int(record.get(u"POINTS") or 0),
            u"NODES": int(record.get(u"NODES") or 0),
            u"ANYTIME": int(record.get(u"ANYTIME") or 0),
            u"CRAB_M": float(record.get(u"CRAB_M") or 0.0),
            u"CRAB_N": int(record.get(u"CRAB_N") or 0),
            u"STOPS": int(record.get(u"STOPS") or 0),
            u"DRIVE_MODE": u"%s" % (record.get(u"DRIVE_MODE") or u"",),
        }
        for key, value in values.items():
            if key in names:
                feature[key] = value
        features.append(feature)
        path_ids.append(next_id)
        # The caller needs the id to stamp the crab/stop sidecars of the same
        # group. Writing it back on the record avoids a zip() that silently
        # misaligns if a record without geometry was skipped above.
        try:
            record[u"PATH_ID"] = next_id
        except Exception:                              # noqa: BLE001
            pass
        next_id += 1

    added = 0
    if features:
        ok, _n = layer.dataProvider().addFeatures(features)
        if ok:
            layer.updateExtents()
            added = len(features)
    return added, path_ids, deleted


def upsert_sweeps(layer, records):
    """records: [{GROUP_NO, QUERY_ID, frames=[...]}] -- one row per group."""
    groups = []
    for record in records:
        try:
            groups.append(int(record[u"GROUP_NO"]))
        except (KeyError, TypeError, ValueError):
            continue
    WRITE.delete_by_value(layer, u"GROUP_NO", groups)

    names = layer.fields().names()
    features = []
    for record in records:
        geom = sweep_geometry(record.get("frames"))
        if geom is None:
            continue
        feature = QgsFeature(layer.fields())
        feature.setGeometry(geom)
        if u"GROUP_NO" in names:
            feature[u"GROUP_NO"] = int(record.get(u"GROUP_NO") or 0)
        if u"QUERY_ID" in names:
            feature[u"QUERY_ID"] = int(record.get(u"QUERY_ID") or 0)
        features.append(feature)
    if not features:
        return 0
    ok, _n = layer.dataProvider().addFeatures(features)
    if ok:
        layer.updateExtents()
        return len(features)
    return 0


def _upsert_marks(layer, records, groups, geometry, values):
    """Delete this run's groups, then add ``records`` through one code path.

    ``geometry(record)`` returns a QgsGeometry or None; ``values(record)`` a
    dict of field name -> value. Groups with no records are still deleted, so a
    re-planned group cannot keep a crab run it no longer has.
    """
    WRITE.delete_by_value(layer, u"GROUP_NO", groups)
    names = set(layer.fields().names())
    features = []
    for record in records:
        geom = geometry(record)
        if geom is None:
            continue
        feature = QgsFeature(layer.fields())
        feature.setGeometry(geom)
        for key, value in values(record).items():
            if key in names:
                feature[key] = value
        features.append(feature)
    if not features:
        return 0
    ok, _n = layer.dataProvider().addFeatures(features)
    if ok:
        layer.updateExtents()
        return len(features)
    return 0


def upsert_crab_runs(layer, records, groups=None):
    """One line per crab run. records: GROUP_NO, PATH_ID, path, CRAB_DEG, ..."""
    groups = list(groups or []) or [int(r.get(u"GROUP_NO") or 0) for r in records]
    return _upsert_marks(
        layer, records, groups,
        lambda record: path_geometry(record.get("path")),
        lambda record: {
            u"GROUP_NO": int(record.get(u"GROUP_NO") or 0),
            u"PATH_ID": int(record.get(u"PATH_ID") or 0),
            u"CRAB_DEG": float(record.get(u"CRAB_DEG") or 0.0),
            u"LEN_M": float(record.get(u"LEN_M") or 0.0),
            u"HEAD_DEG": float(record.get(u"HEAD_DEG") or 0.0),
            u"S0_M": float(record.get(u"S0_M") or 0.0),
            u"S1_M": float(record.get(u"S1_M") or 0.0),
        })


def upsert_stop_points(layer, records, groups=None):
    """One point per stop/re-steer. records: GROUP_NO, PATH_ID, x, y, ..."""
    groups = list(groups or []) or [int(r.get(u"GROUP_NO") or 0) for r in records]
    return _upsert_marks(
        layer, records, groups,
        lambda record: QgsGeometry.fromPointXY(
            QgsPointXY(float(record.get(u"x") or 0.0),
                       float(record.get(u"y") or 0.0))),
        lambda record: {
            u"GROUP_NO": int(record.get(u"GROUP_NO") or 0),
            u"PATH_ID": int(record.get(u"PATH_ID") or 0),
            u"MODE_FROM": u"%s" % (record.get(u"MODE_FROM") or u"",),
            u"MODE_TO": u"%s" % (record.get(u"MODE_TO") or u"",),
            u"ANGLE_DEG": float(record.get(u"ANGLE_DEG") or 0.0),
            u"HEAD_DEG": float(record.get(u"HEAD_DEG") or 0.0),
            u"S_M": float(record.get(u"S_M") or 0.0),
        })


def add_to_project(layer, group=u"港口集卡路径规划"):
    """Show the layer, once. Adding twice would stack a duplicate in the legend."""
    project = QgsProject.instance()
    for existing in project.mapLayers().values():
        if existing.source() == layer.source():
            return existing
    project.addMapLayer(layer)
    return layer


def read_rows(layer):
    """Every row as a plain dict, for reports and tests."""
    names = layer.fields().names()
    out = []
    for feature in layer.getFeatures():
        row = {}
        for name in names:
            row[name] = feature[name]
        out.append(row)
    return out
