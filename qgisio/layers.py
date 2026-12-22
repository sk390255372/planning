# -*- coding: utf-8 -*-
"""layers -- which layer plays which role, and what ground it covers.

The ArcMap version learned that a layer's NAME is the least reliable thing about
it: the lane connector adds the layer under the shapefile's basename, an operator
may rename it in the TOC, and the fixture calls it 车道. So a layer is identified
by its FIELDS first, its basename second, its name last -- and by its geometry
type as a tie-breaker that a shared column name cannot fake (the survey point
layer carries LANE_NAME too).

Order of preference, and why:
  1. a layer IN THE PROJECT, by fields then basename then name;
  2. the same file beside the project's own data (lane_lines.shp often exists on
     disk but was never added to the legend);
  3. the per-project config path, but only when it is not demonstrably from
     another project;
  4. that config path anyway, so the caller can say WHY instead of pretending
     the layer does not exist.
"""
from __future__ import print_function

import os

from qgis.core import (Qgis, QgsProject, QgsVectorLayer, QgsWkbTypes,
                       QgsCoordinateReferenceSystem)

from ..core import convention as K
from . import crs as CRS

ROLE_LANES = u"lanes"
ROLE_BAYS = u"bays"
ROLE_LINKS = u"links"

#: What each role looks like, in the order the scoring uses.
ROLE_SPEC = {
    ROLE_LANES: {
        "done": (u"LANE_NAME",),
        "raw": (u"LANE_ID", u"LANE_NAME"),
        "basename": K.LANE_BASENAME,
        "layer_name": u"车道",
        "geom": u"line",
    },
    ROLE_BAYS: {
        "done": (u"ROW", u"SEQ", u"HEADING", u"LANE_CODE"),
        "raw": (u"SEQ", u"HEADING"),
        "basename": K.BAY_BASENAME,
        "layer_name": u"贝位",
        "geom": u"point",
    },
    ROLE_LINKS: {
        "done": (u"LANE_CODE", u"DIR", u"OUT_IDS"),
        "raw": (u"LANE_CODE", u"DIR", u"OUT_IDS"),
        "basename": K.LINK_TABLE_NAME,
        "layer_name": u"车道连接",
        "geom": u"none",
    },
}

#: Products of this tool. They must never be used to decide what "this project's
#: data area" is: an output layer planned against another yard would drag the box
#: the wrong way, and a preview layer is empty most of the time.
_PRODUCT_HINTS = (u"planned paths", u"forward_paths", u"forwardpaths_preview",
                  u"preview", u"_vehicle_sweep", u"_trailer_sweep", u"guide_lines")


def project_path():
    """The .qgz on disk, or u"" for an unsaved project."""
    name = QgsProject.instance().fileName()
    return u"%s" % (name or u"",)


def project_dir():
    path = project_path()
    return os.path.dirname(os.path.abspath(path)) if path else u""


def layer_uri_name(layer):
    try:
        return u"%s" % (layer.source() or u"",)
    except Exception:
        return u""


def field_names(layer):
    """Upper-cased field names -- shapefile/DBF case is not reliable."""
    try:
        return set((u"%s" % (f.name(),)).upper() for f in layer.fields())
    except Exception:
        return set()


def geom_kind(layer):
    """'line' / 'point' / 'polygon' / 'none' / '' (unknown)."""
    try:
        wkb = layer.wkbType()
    except Exception:
        return u""
    if wkb == QgsWkbTypes.NoGeometry:
        return u"none"
    try:
        kind = QgsWkbTypes.geometryType(wkb)
    except Exception:
        return u""
    if kind == Qgis.GeometryType.Line:
        return u"line"
    if kind == Qgis.GeometryType.Point:
        return u"point"
    if kind == Qgis.GeometryType.Polygon:
        return u"polygon"
    return u""


def bbox(layer):
    """(xmin, ymin, xmax, ymax) or None for an empty layer."""
    try:
        ext = layer.extent()
        if ext is None or ext.isEmpty():
            return None
        return (float(ext.xMinimum()), float(ext.yMinimum()),
                float(ext.xMaximum()), float(ext.yMaximum()))
    except Exception:
        return None


def is_product(layer):
    text = (u"%s %s" % (layer.name() or u"", layer_uri_name(layer))).lower()
    return any(hint in text for hint in _PRODUCT_HINTS)


def project_layers():
    """Every vector layer in the project, in legend order, products excluded."""
    project = QgsProject.instance()
    root = project.layerTreeRoot()
    ordered = []
    seen = set()

    def walk(node):
        for child in node.children():
            if hasattr(child, "layerId"):
                layer = project.mapLayer(child.layerId())
                if layer is not None and child.layerId() not in seen:
                    seen.add(child.layerId())
                    ordered.append(layer)
            else:
                walk(child)

    if root is not None:
        walk(root)
    for layer_id, layer in project.mapLayers().items():
        if layer_id not in seen:
            ordered.append(layer)
    return [lyr for lyr in ordered
            if hasattr(lyr, "fields") and not is_product(lyr)]


def coverage_bbox():
    """The union bbox of the project's own data -- NOT the canvas extent.

    A canvas is often several times larger than the data it shows, so a pose 400 m
    up another yard's corridor still sits "inside" it. Layer extents are the
    honest coverage of the job.
    """
    boxes = [b for b in (bbox(lyr) for lyr in project_layers()) if b]
    if not boxes:
        return None
    return (min(b[0] for b in boxes), min(b[1] for b in boxes),
            max(b[2] for b in boxes), max(b[3] for b in boxes))


def data_folders():
    """Distinct folders the project's data lives in, most specific first."""
    seen = []
    for layer in project_layers():
        try:
            folder = os.path.dirname(os.path.abspath(layer_uri_name(layer)))
        except Exception:
            continue
        if folder and folder not in seen:
            seen.append(folder)
    pdir = project_dir()
    if pdir and pdir not in seen:
        seen.append(pdir)
    return seen


def load(path, name=None):
    """Open a vector layer by path (no geometry for .dbf/.csv tables)."""
    layer = QgsVectorLayer(u"%s" % (path,), name or os.path.basename(path), u"ogr")
    return layer if layer.isValid() else None


def crs_of(layer):
    try:
        return layer.crs()
    except Exception:
        return QgsCoordinateReferenceSystem()


# ---------------------------------------------------------------------------
# Discovery
# ---------------------------------------------------------------------------
def _score(spec, names, basename, layer_name):
    """(score, why) for one candidate. Higher is better."""
    if all(x.upper() in names for x in spec["done"]):
        return 4, u"带有完整属性字段"
    if all(x.upper() in names for x in spec["raw"]):
        return 3, u"带有连接器写出的字段"
    base = (basename or u"").lower()
    if spec["basename"] and spec["basename"] in base:
        return 2, u"数据源文件名匹配"
    if layer_name == spec["layer_name"]:
        return 1, u"图层名是「%s」" % spec["layer_name"]
    return 0, u""


def find(role, cfg_path=u"", candidates=None):
    """Locate the layer for a role.

    Returns (layer, why). ``layer`` is None when nothing fits; ``why`` always
    explains the choice, because "it worked" is not the same as "it read the
    project I am looking at".
    """
    spec = ROLE_SPEC[role]
    scored = []

    def consider(layer, rank, from_map):
        if layer is None:
            return
        kind = geom_kind(layer)
        if spec["geom"] and kind and kind != spec["geom"]:
            return
        names = field_names(layer)
        if not names:
            return
        score, why = _score(spec, names, os.path.basename(layer_uri_name(layer)),
                            layer.name())
        if not score and not from_map:
            return
        scored.append((score, rank, layer, why or u"配置里指定的路径"))
        return

    for layer in (candidates if candidates is not None else project_layers()):
        consider(layer, 3, True)

    for folder in data_folders():
        for suffix in ((u".shp",) if role != ROLE_LINKS else (u".dbf", u".shp")):
            path = os.path.join(folder, spec["basename"] + suffix)
            if os.path.exists(path):
                consider(load(path), 2, False)

    explicit = u"%s" % (cfg_path or u"")
    if explicit and os.path.exists(explicit):
        consider(load(explicit), 1, False)

    if not scored:
        return None, u"没找到"
    scored.sort(key=lambda t: (-t[0], -t[1]))
    _score_value, _rank, layer, why = scored[0]
    return layer, why


def find_role_checked(role, cfg_path=u""):
    """(layer, why, problem) -- discovery plus the checks that make it usable."""
    layer, why = find(role, cfg_path)
    labels = {ROLE_LANES: u"车道图层", ROLE_BAYS: u"贝位图层",
              ROLE_LINKS: u"连接表"}
    label = labels.get(role, role)
    if layer is None:
        return None, why, u"找不到%s" % label
    problem = CRS.crs_problem(crs_of(layer), label)
    return layer, why, problem
