# -*- coding: utf-8 -*-
"""lane_core -- connect surveyed points into lane lines from parent/child tags.

The surveyed points describe the lane topology in ATTRIBUTE space instead of in
digitising order.  Each point carries:

    NODE_ID     unique id of this point
    CHILD_ID    the point(s) this one flows INTO      ("子节点" / 下一个点)
    PARENT_ID   the point(s) that flow INTO this one  ("父节点" / 哪些点连到它)

Either field may be left empty.  The graph is the UNION of everything declared,
so a crew can tag only the upstream point's CHILD_ID and the network is still
complete -- which is how people actually fill the table in the field.  A link
declared on one side only is reported as an asymmetry warning, never dropped.

Delimiters inside a multi-value field:  ;  ,  |  or whitespace.
So CHILD_ID = "N03;N04" means this node forks into N03 and N04.

The lane geometry falls out of the graph by walking maximal directed chains:

    * a chain starts at a node with in-degree 0 (a true start of a lane),
    * it continues while the current node has exactly ONE outgoing edge,
    * at a fork or a merge (out-degree != 1) the chain ENDS, and each outgoing
      edge there becomes the head of a new lane.

That is the standard way a lane network is segmented, and it makes the output
independent of the order the points happen to sit in the attribute table.

build_lanes() is pure -- lists in, dicts out -- so it runs in a plain
interpreter with no ArcGIS and no QGIS.

MIGRATION NOTE (QGIS port).  This file is now the PURE HALF ONLY.  The original
had an "arcpy half" below it (_arcpy/_resolve_target/_shp_workspace/
_resolve_points_schema/points_layer_problem/read_points/write_lanes/
connect_layer) that read a survey layer and wrote a shapefile through arcpy.
That half is deleted here on purpose: the QGIS side reads points with
QgsVectorLayer and writes lines with ogr in qgisio.read / qgisio.write, and the
plugin must contain no arcpy reference at all (acceptance item A7).
"""
from __future__ import print_function

import math
import os
import re

# ---------------------------------------------------------------------------
# schema
# ---------------------------------------------------------------------------

FIELD_NODE = "NODE_ID"
FIELD_PARENT = "PARENT_ID"
FIELD_CHILD = "CHILD_ID"
FIELD_LANE = "LANE_NAME"
FIELD_KIND = "KIND"

#: shapefile TEXT fields top out at 254 bytes
SHP_TEXT_MAX = 254

_REF_SPLIT = re.compile(r"[;,|\s]+")
_DIGITS = re.compile(r"(\d+)")

try:                                                      # Python 2 (ArcMap)
    _STRING_TYPES = (str, unicode)
except NameError:                                         # pragma: no cover
    _STRING_TYPES = (str,)


class LaneError(Exception):
    """Raised for conditions that make the output meaningless."""


# ---------------------------------------------------------------------------
# pure graph half
# ---------------------------------------------------------------------------

def parse_refs(value):
    """Split a multi-value id field into a list of ids.

    Accepts None, a number, a delimited string, or a list/tuple of those.
    Ids may not contain whitespace (it is a delimiter).
    """
    if value is None:
        return []
    if isinstance(value, (list, tuple, set)):
        out = []
        for item in value:
            out.extend(parse_refs(item))
        return out
    if isinstance(value, float) and value != value:      # NaN from a table
        return []
    text = u"%s" % (value,)
    out = []
    for part in _REF_SPLIT.split(text.strip()):
        if part:
            out.append(part)
    return out


def _natural_key(nid):
    """Sort 'N2' before 'N10' -- plain string sort would do the opposite."""
    parts = _DIGITS.split(nid)
    key = []
    for i, part in enumerate(parts):
        if i % 2:
            key.append((0, int(part), u""))
        elif part:
            key.append((1, 0, part))
    return tuple(key)


def _length(coords):
    total = 0.0
    for i in range(1, len(coords)):
        dx = coords[i][0] - coords[i - 1][0]
        dy = coords[i][1] - coords[i - 1][1]
        total += math.sqrt(dx * dx + dy * dy)
    return total


def build_lanes(points, strict=False):
    """Build lane lines from tagged points.

    ``points`` is a sequence of dicts with at least NODE_ID, x and y; the
    optional keys are PARENT_ID, CHILD_ID, LANE_NAME, KIND.  Values may be
    unicode or str.

    Returns a dict::

        {
          "lanes":  [ {LANE_ID, FROM_NODE, TO_NODE, N_NODES, LEN_M,
                       CLOSED, LANE_NAME, NODE_LIST, coords}, ... ],
          "issues": [ {"level": "error"|"warn", "code": ..., "message": ...} ],
          "stats":  {n_nodes, n_edges, n_lanes, n_roots, n_isolated, ...},
        }

    ``strict=True`` turns every warning into a raised LaneError.
    """
    issues = []

    def note(level, code, message):
        issues.append({"level": level, "code": code, "message": message})
        if strict:
            raise LaneError(message)

    nodes = {}
    order = []

    for idx, p in enumerate(points):
        raw = p.get(FIELD_NODE)
        nid = u"" if raw is None else u"%s" % (raw,)
        nid = nid.strip()
        if not nid:
            note("error", "missing_node_id",
                 u"第 %d 个点没有 NODE_ID，已跳过。" % (idx + 1,))
            continue
        if nid in nodes:
            note("error", "duplicate_node_id",
                 u"NODE_ID '%s' 重复出现，只保留第一个。" % (nid,))
            continue
        nodes[nid] = p
        order.append(nid)

    if not nodes:
        raise LaneError(u"点图层里没有可用的 NODE_ID，无法建图。")

    # --- edges: union of CHILD_ID and PARENT_ID declarations ----------------
    declared = {}          # (a, b) -> set of sides that declared it
    edge_order = []
    missing_refs = {}

    def add_edge(a, b, side):
        if a == b:
            note("warn", "self_loop",
                 u"点 '%s' 自己连自己，已忽略。" % (a,))
            return
        for end, end_side in ((b, side), (a, side)):
            if end not in nodes:
                missing_refs.setdefault(end, []).append(
                    u"%s (%s)" % (a if end is b else b, end_side))
        if a not in nodes or b not in nodes:
            return
        key = (a, b)
        if key not in declared:
            declared[key] = set()
            edge_order.append(key)
        declared[key].add(side)

    for nid in order:
        p = nodes[nid]
        for child in parse_refs(p.get(FIELD_CHILD)):
            add_edge(nid, child, "child")
        for parent in parse_refs(p.get(FIELD_PARENT)):
            add_edge(parent, nid, "parent")

    for ref in sorted(missing_refs, key=_natural_key):
        note("error", "unknown_ref",
             u"有 %d 处引用了不存在的点 '%s'（来自 %s），该连线已忽略。"
             % (len(missing_refs[ref]), ref, u", ".join(missing_refs[ref])))

    # One-sided declarations.  Not an error -- this is the normal case when the
    # crew only fills CHILD_ID -- but a typo also shows up here, so it is said
    # out loud instead of being swallowed.
    asym = 0
    for (a, b) in edge_order:
        sides = declared[(a, b)]
        if len(sides) == 1:
            asym += 1
    if asym:
        note("warn", "asymmetric_links",
             u"有 %d 条连线只在一端声明（另一端留空）。已按声明方向补齐；"
             u"若不是有意为之，请检查 CHILD_ID / PARENT_ID。" % (asym,))

    # --- adjacency ----------------------------------------------------------
    out_edges = {}
    in_edges = {}
    for nid in order:
        out_edges[nid] = []
        in_edges[nid] = []
    for (a, b) in edge_order:
        if b not in out_edges[a]:
            out_edges[a].append(b)
        if a not in in_edges[b]:
            in_edges[b].append(a)
    # Sort the adjacency lists so that LANE_ID numbering does not depend on the
    # order the rows happen to sit in the attribute table.
    for nid in order:
        out_edges[nid].sort(key=_natural_key)
        in_edges[nid].sort(key=_natural_key)

    isolated = [n for n in order if not out_edges[n] and not in_edges[n]]
    if isolated:
        note("warn", "isolated_nodes",
             u"有 %d 个点没有任何连线（%s%s），不会产生车道线。"
             % (len(isolated), u", ".join(isolated[:5]),
                u"..." if len(isolated) > 5 else u""))

    roots = [n for n in order if not in_edges[n] and out_edges[n]]

    # --- walk maximal directed chains --------------------------------------
    used = set()
    lanes = []

    def walk(a, b):
        """Follow the chain that starts with edge a->b. Returns (chain, closed)."""
        chain = [a, b]
        used.add((a, b))
        closed = False
        cur = b
        while True:
            outs = out_edges.get(cur) or []
            if len(outs) != 1:
                break                       # fork, merge or dead end -> stop
            nxt = outs[0]
            if (cur, nxt) in used:
                break                       # downstream already claimed
            if nxt == chain[0]:
                used.add((cur, nxt))
                chain.append(nxt)
                closed = True               # came back to the start: a loop
                break
            if nxt in chain:
                break                       # self-intersecting data; leave it
            used.add((cur, nxt))
            chain.append(nxt)
            cur = nxt
        return chain, closed

    # Pass 1: real lane heads (in-degree 0) so a lane is never cut in half just
    # because the attribute table happened to list its middle first.
    for nid in sorted(roots, key=_natural_key):
        for target in out_edges[nid]:
            if (nid, target) not in used:
                lanes.append(walk(nid, target))
    # Pass 2: everything else -- forks/merges left over, and pure loops.
    for nid in sorted(order, key=_natural_key):
        for target in out_edges[nid]:
            if (nid, target) not in used:
                lanes.append(walk(nid, target))

    # --- lane records -------------------------------------------------------
    records = []
    for i, (chain, closed) in enumerate(lanes):
        coords = []
        for nid in chain:
            p = nodes[nid]
            coords.append((float(p["x"]), float(p["y"])))
        first = nodes[chain[0]]
        name = first.get(FIELD_LANE)
        name = u"" if name is None else u"%s" % (name,)
        records.append({
            "LANE_ID": u"L%03d" % (i + 1,),
            "LANE_NAME": name.strip(),
            "FROM_NODE": chain[0],
            "TO_NODE": chain[-1],
            "N_NODES": len(chain),
            "LEN_M": _length(coords),
            "CLOSED": 1 if closed else 0,
            "NODE_LIST": u";".join(chain)[:SHP_TEXT_MAX],
            "coords": coords,
        })

    stats = {
        "n_nodes": len(nodes),
        "n_edges": len(edge_order),
        "n_lanes": len(records),
        "n_roots": len(roots),
        "n_isolated": len(isolated),
        "n_asymmetric": asym,
        "n_missing_refs": len(missing_refs),
        "total_len": sum(r["LEN_M"] for r in records),
    }
    return {"lanes": records, "issues": issues, "stats": stats}


# ---------------------------------------------------------------------------
# arcpy half -- REMOVED in the QGIS port
# ---------------------------------------------------------------------------
# The original module carried read_points / write_lanes / connect_layer /
# points_layer_problem here, all built on arcpy cursors and arcpy.Polyline.
# They are re-implemented against QGIS:
#
#     read points   -> qgisio.read.read_points_attrs(layer)   (NODE_ID/PARENT_ID/
#                      CHILD_ID/LANE_NAME/KIND as plain dicts)
#     write lines   -> qgisio.write.write_lanes(path, result) (GPKG or SHP, one
#                      feature per lane, the same eight fields)
#     orchestration -> qgisio.lanes_connect.connect(layer, out_path, strict)
#
# Keeping this module import-free is what lets the graph be unit-tested with no
# QGIS application running at all (tests/test_core_lane.py).


def format_report(result, max_issues=8):
    """One human-readable block, used by the button box and the CLI."""
    s = result["stats"]
    lines = [
        u"点 %d 个，连线 %d 条，生成车道线 %d 条，总长 %.1f m"
        % (s["n_nodes"], s["n_edges"], s["n_lanes"], s["total_len"]),
    ]
    if s.get("written") is not None:
        lines.append(u"已写入：%s（%d 个要素）"
                     % (result.get("out_path", u"?"), s["written"]))
    errors = [i for i in result["issues"] if i["level"] == "error"]
    warns = [i for i in result["issues"] if i["level"] == "warn"]
    for i in (errors + warns)[:max_issues]:
        lines.append(u"[%s] %s" % (i["level"].upper(), i["message"]))
    extra = len(errors) + len(warns) - max_issues
    if extra > 0:
        lines.append(u"... 另有 %d 条提示" % (extra,))
    return u"\n".join(lines)
