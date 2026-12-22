# -*- coding: utf-8 -*-
"""read -- layer to plain Python, once, at the boundary.

The core modules take lists and dicts; nothing above this file knows about
QgsFeature. That is what keeps the convention testable and what makes the port
reviewable: every arcpy cursor of the original is replaced by exactly one
function here.

Geometry is flattened to ``[(x, y), ...]`` because that is what the derivation
maths wants, and because a QgsPointXY list cannot be accidentally mutated through
a shared QgsGeometry.
"""
from __future__ import print_function

import io
import json
import os

from qgis.core import Qgis

from ..core import convention as K


def _as_parts(geom):
    """A polyline's parts as lists of (x, y). Handles both single and multipart."""
    if geom is None or geom.isEmpty():
        return []
    parts = []
    try:
        if geom.isMultipart():
            for part in geom.asMultiPolyline():
                parts.append([(float(p.x()), float(p.y())) for p in part])
        else:
            parts.append([(float(p.x()), float(p.y())) for p in geom.asPolyline()])
    except Exception:
        # A multipart geometry that reports single (or vice versa) throws here;
        # the fallback costs one call and never silently returns nothing.
        try:
            from qgis.core import QgsGeometry
            parts = []
            for part in QgsGeometry(geom).asMultiPolyline():
                parts.append([(float(p.x()), float(p.y())) for p in part])
        except Exception:
            return []
    return [p for p in parts if p]


def _rings(geom):
    """A polygon's rings as lists of (x, y), closing vertex dropped."""
    if geom is None or geom.isEmpty():
        return []
    out = []
    try:
        if geom.isMultipart():
            polys = geom.asMultiPolygon()
        else:
            polys = [geom.asPolygon()]
    except Exception:
        return []
    for poly in polys:
        for ring in poly:
            pts = [(float(p.x()), float(p.y())) for p in ring]
            if len(pts) > 1 and pts[0] == pts[-1]:
                pts = pts[:-1]
            if len(pts) >= 3:
                out.append(pts)
    return out


def _attr(feature, index, default=u""):
    try:
        value = feature[index]
    except Exception:
        return default
    if value is None:
        return default
    return value


def _index_of(layer, *names):
    """First matching field index (case-insensitive), or -1."""
    fields = layer.fields()
    upper = set((u"%s" % (f.name(),)).upper() for f in fields)
    for name in names:
        if name.upper() in upper:
            for i, f in enumerate(fields):
                if (u"%s" % (f.name(),)).upper() == name.upper():
                    return i
    return -1


# ---------------------------------------------------------------------------
# Lane layer
# ---------------------------------------------------------------------------
def read_lanes(layer):
    """{lane code: {"pts": [(x, y), ...]}} -- GEOMETRY ONLY.

    Design B put nothing on the lane layer except what the lane connector writes.
    The code therefore comes from LANE_NAME, and DIR / IN_IDS / OUT_IDS /
    BAY_ROW are NOT read here -- they live in the link table and are supplied by
    bay_core.merge_lanes. Asking for them raised "指定了不存在的列" on ArcMap and
    the logger swallowed it, so all the operator saw was the tool doing nothing.
    """
    code_idx = _index_of(layer, *(K.LANE_CODE_FIELDS + (K.ID_FIELD,)))
    if code_idx < 0:
        return {}
    # The lane may declare that traffic runs against the drawn direction. Ignoring
    # it would give every reversed one-way the wrong heading, and the whole point of
    # this reader in the drawing tool is the heading.
    reverse_idx = _index_of(layer, u"REVERSE")

    out = {}
    for feature in layer.getFeatures():
        code = K.text(_attr(feature, code_idx))
        if not code:
            continue
        pts = []
        for part in _as_parts(feature.geometry()):
            pts.extend(part)
        if not pts:
            continue
        lane = {"pts": pts}
        if reverse_idx >= 0:
            value = K.text(_attr(feature, reverse_idx)).strip().upper()
            if value in (u"1", u"TRUE", u"YES", u"R", u"REVERSE"):
                lane["dir"] = u"R"
        out[code] = lane
    return out


# ---------------------------------------------------------------------------
# Bay layer
# ---------------------------------------------------------------------------
def read_lane_lines(layer):
    """{code: {"pts": [...]}} from GEOMETRY ALONE -- no attribute requirement.

    WHY THIS EXISTS. read_lanes needs LANE_NAME, because the lane connector writes
    that field. The yards' own drawing does not: the project's `LC` layer is a plain
    polyline layer, so read_lanes returned {} and the drawing tool silently fell
    back to "the segment between the two clicks" -- the operator clicks on a lane,
    expects the lane's heading, and gets the line they drew instead. A missing
    attribute was being reported as "there are no lanes here".

    The code only has to be unique; the feature id is enough, because this reader
    is used for HEADINGS, not for linking.
    """
    out = {}
    for index, feature in enumerate(layer.getFeatures()):
        pts = []
        for part in _as_parts(feature.geometry()):
            pts.extend(part)
        if len(pts) >= 2:
            out[u"#%d" % index] = {"pts": pts}
    return out


def read_bays(layer):
    """[{row, seq, heading, lane_id, pt}] -- HEADING stays in radians."""
    i_row = _index_of(layer, u"ROW")
    i_seq = _index_of(layer, u"SEQ")
    i_head = _index_of(layer, u"HEADING")
    i_code = _index_of(layer, K.ID_FIELD)
    out = []
    for feature in layer.getFeatures():
        geom = feature.geometry()
        if geom is None or geom.isEmpty():
            continue
        try:
            point = geom.asPoint()
        except Exception:
            continue
        try:
            seq = int(_attr(feature, i_seq, 0) or 0)
        except (TypeError, ValueError):
            seq = 0
        heading = _attr(feature, i_head, None)
        try:
            heading = float(heading) if heading is not None else None
        except (TypeError, ValueError):
            heading = None
        out.append({
            "row": K.text(_attr(feature, i_row)),
            "seq": seq,
            "heading": heading,
            "lane_id": K.text(_attr(feature, i_code)),
            "pt": (float(point.x()), float(point.y())),
        })
    return out


# ---------------------------------------------------------------------------
# Mawan LC / BP (the MW bay planner's inputs)
# ---------------------------------------------------------------------------
def read_mawan_lanes(layer):
    """The MW lane layer as plain dicts: every attribute plus its polyline.

    The MW rules are applied in core.mawan, not here: this reader keeps
    virtual=1 and CLOSE rows too, because the data check has to count what was
    ignored and why.  Fields that the export leaves out come back as empty
    strings, exactly like the other readers.
    """
    # The Adani export spells three of these columns its own way: the traffic
    # direction is `dierect` (the Wanhai typo, kept on purpose), and roadID /
    # laneIDEx differ only in case, which _index_of already ignores. Each name is
    # tried in order, so both exports read the same without a conversion step.
    aliases = {
        u"direction": (u"dierect", u"direction"),
    }
    indexes = {}
    for name in (u"laneID", u"name", u"roadID", u"virtual", u"status",
                 u"direction", u"reverse", u"width", u"type", u"travelMode",
                 u"priority", u"laneNo", u"maxSpeed", u"minSpeed",
                 u"laneKeep", u"laneIDEx", u"color"):
        indexes[name] = _index_of(layer, *(aliases.get(name, (name,))))
    out = []
    for feature in layer.getFeatures():
        pts = []
        for part in _as_parts(feature.geometry()):
            pts.extend(part)
        if len(pts) < 2:
            continue
        row = {}
        for name, index in indexes.items():
            row[name] = K.text(_attr(feature, index)) if index >= 0 else u""
        row["pts"] = pts
        out.append(row)
    return out


def read_mawan_bays(layer):
    """[{laneID, name, heading, x, y}] -- heading stays raw (radians)."""
    i_lane = _index_of(layer, u"laneID")
    i_name = _index_of(layer, u"name")
    i_heading = _index_of(layer, u"heading")
    out = []
    for feature in layer.getFeatures():
        geometry = feature.geometry()
        if geometry is None or geometry.isEmpty():
            continue
        try:
            point = geometry.asPoint()
        except Exception:
            continue
        heading = _attr(feature, i_heading, None)
        try:
            heading = float(heading) if heading is not None else None
        except (TypeError, ValueError):
            heading = None
        out.append({
            "laneID": K.text(_attr(feature, i_lane)),
            "name": K.text(_attr(feature, i_name)),
            "heading": heading,
            "x": float(point.x()),
            "y": float(point.y()),
        })
    return out


# ---------------------------------------------------------------------------
# Link table
# ---------------------------------------------------------------------------
def read_links(layer):
    """The link table's rows. Three real columns, plus a free-text note."""
    i_code = _index_of(layer, K.ID_FIELD)
    i_dir = _index_of(layer, u"DIR")
    i_out = _index_of(layer, u"OUT_IDS")
    i_note = _index_of(layer, u"NOTE")
    out = []
    for feature in layer.getFeatures():
        out.append({
            "lane_code": K.text(_attr(feature, i_code)),
            "dir": K.text(_attr(feature, i_dir)),
            "out_ids": K.text(_attr(feature, i_out)),
            "note": K.text(_attr(feature, i_note)),
        })
    return out


def read_links_json(path):
    """The link table as the cloud export ships it: a JSON array of rows.

    Returns the SAME shape read_links() gives the callers
    (lane_code / dir / out_ids / note); the two things this export does
    differently are normalised here, so no caller has to know about them:

      OUT_IDS  is ";"-separated in the JSON ("1A0401;1A0402"), "," in the old
               dbf. Both are legal for bay_core.parse_ids, so the value is
               rewritten in the canonical ";" form and every reader splits it
               the same way.
      DIR      is the TURN CLASS of the lane's outgoing links (L / R / M, spelled
               out in NOTE as "turns ...: R;R") -- NOT the travel direction F/R
               the ArcMap-era table stores. Passing L/M/R through made validate()
               answer "DIR is 'M'; use F or R" and would have driven the 8 "R"
               lanes backwards. Only F/R survive; anything else becomes "" so
               merge_lanes falls back to the lane's own direction (dierect /
               reverse), which is where this export keeps it.
    """
    if not path or not os.path.exists(path):
        return []
    try:
        with io.open(path, "rb") as handle:
            data = json.loads(handle.read().decode("utf-8"))
    except Exception:                                  # noqa: BLE001
        return []
    if isinstance(data, dict):          # tolerate {"rows": [...]} wrappers
        data = data.get("links") or data.get("rows") or data.get("data") or []
    out = []
    for row in data or ():
        if not isinstance(row, dict):
            continue
        code = K.text(row.get(u"LANE_CODE") or row.get(u"lane_code")
                      or row.get(u"laneID") or row.get(u"LANE_ID") or u"")
        raw = row.get(u"OUT_IDS")
        if raw is None:
            raw = row.get(u"out_ids")
        if isinstance(raw, (list, tuple)):
            raw = u";".join(u"%s" % (x,) for x in raw)
        parts = [tok.strip() for tok in
                 (u"%s" % (raw if raw is not None else u"",))
                 .replace(u";", u"|").replace(u",", u"|").split(u"|")
                 if tok.strip()]
        dir_text = (u"%s" % (row.get(u"DIR") or row.get(u"dir") or u"",)).strip().upper()
        out.append({
            "lane_code": code,
            "dir": dir_text if dir_text in (u"F", u"R") else u"",
            "out_ids": u";".join(parts),
            "note": K.text(row.get(u"NOTE") or row.get(u"note") or u""),
        })
    return out


# ---------------------------------------------------------------------------
# Obstacles (FE)
# ---------------------------------------------------------------------------
def read_rings(layer):
    """Every polygon ring of the obstacle layer, as [(x, y), ...].

    Rings stay separate on purpose: the planner builds its own bucket grid from
    individual rings, and merging a multipart polygon into one ring would let a
    vehicle "enter" through a shared edge.
    """
    rings = []
    for feature in layer.getFeatures():
        rings.extend(_rings(feature.geometry()))
    return rings


def read_polygon_parts(layer):
    """[[outer, hole, hole, ...], ...] -- one entry per polygon PART.

    WHY THIS EXISTS, rather than reusing read_rings. A cushion belongs on the
    OUTER ring: on a hole's corner the circle lands in the drivable area and eats
    the aisle, which is the opposite of what the constraint layer is for. Only
    this shape tells the rings of one part apart.
    """
    parts = []
    for feature in layer.getFeatures():
        rings = _rings(feature.geometry())
        if not rings:
            continue
        parts.append(rings)
    return parts


def is_polygon(layer):
    from qgis.core import QgsWkbTypes
    try:
        return QgsWkbTypes.geometryType(layer.wkbType()) == Qgis.GeometryType.Polygon
    except Exception:
        return False


# ---------------------------------------------------------------------------
# Survey points (lane connector)
# ---------------------------------------------------------------------------
def read_points_attrs(layer):
    """[{NODE_ID, PARENT_ID, CHILD_ID, BOUND_ID, SIDE, LANE_NAME, KIND, x, y}].

    The keys are the FIELD NAMES, upper-cased, because that is what
    lane_core.build_lanes reads (`p["NODE_ID"]`, `p.get("CHILD_ID")`...). A
    pretty lower-case shape here just moved the mismatch one layer down -- the
    graph then reported "第 1 个点没有 NODE_ID" while the attribute table was
    plainly full of them.
    """
    i_node = _index_of(layer, u"NODE_ID")
    i_parent = _index_of(layer, u"PARENT_ID")
    i_child = _index_of(layer, u"CHILD_ID")
    i_lane = _index_of(layer, u"LANE_NAME")
    i_kind = _index_of(layer, u"KIND")
    # The survey may sample the LANE BOUNDARY instead of the centre line; when it
    # does, these two fields are what says which wall each point belongs to. Read
    # them always (absent fields come back empty) so one reader serves both flows.
    i_bound = _index_of(layer, u"BOUND_ID")
    i_side = _index_of(layer, u"SIDE")
    out = []
    for feature in layer.getFeatures():
        geom = feature.geometry()
        if geom is None or geom.isEmpty():
            continue
        try:
            point = geom.asPoint()
        except Exception:
            continue
        out.append({
            "BOUND_ID": K.text(_attr(feature, i_bound)),
            "SIDE": K.text(_attr(feature, i_side)),
            "NODE_ID": K.text(_attr(feature, i_node)),
            "PARENT_ID": K.text(_attr(feature, i_parent)),
            "CHILD_ID": K.text(_attr(feature, i_child)),
            "LANE_NAME": K.text(_attr(feature, i_lane)),
            "KIND": K.text(_attr(feature, i_kind)),
            "x": float(point.x()),
            "y": float(point.y()),
        })
    return out


def count(layer):
    try:
        return int(layer.featureCount())
    except Exception:
        return 0


def read_int_field(layer, name):
    """Every value of one integer field, skipping nulls. Used for GROUP_NO."""
    index = _index_of(layer, name)
    if index < 0:
        return []
    out = []
    for feature in layer.getFeatures():
        value = _attr(feature, index, None)
        if value is None:
            continue
        try:
            out.append(int(value))
        except (TypeError, ValueError):
            continue
    return out
