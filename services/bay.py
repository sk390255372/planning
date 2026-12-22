# -*- coding: utf-8 -*-
"""bay -- 入栏规划器's six buttons, as plain functions.

The ArcMap version did all of this inside the add-in, with arcpy cursors and
MessageBox. Here the buttons are thin: they call one function, render the report,
and nothing else. That is what lets the six behaviours be tested without a GUI.

The convention being enforced (design B), in one line each:

    车道层   只带连接器写的 LANE_NAME + 线几何
    连接表   LANE_CODE / DIR / OUT_IDS   <- 唯一需要人填的东西
    贝位层   ROW / SEQ / HEADING(弧度) / LANE_CODE

IN_IDS is never typed: it is derived from OUT_IDS, so the two can never disagree.
BAY_ROW is never typed either: it comes back from the bay layer.
"""
from __future__ import print_function

import math
import os

from ..core import bay_core as C
from ..core import bay_infer as INFER
from ..core import convention as K
from ..core import ledger as LEDGER
from ..qgisio import layers as LAYERS
from ..qgisio import read as READ
from ..qgisio import write as WRITE
from . import report as REPORT
from . import store as STORE


# ---------------------------------------------------------------------------
# Context
# ---------------------------------------------------------------------------
def _ctx(cfg=None):
    cfg = cfg or STORE.config()
    return cfg, STORE.project_path()


def _cfg_path(cfg, key):
    return u"%s" % (cfg.get(key) or u"")


# ---------------------------------------------------------------------------
# Layer discovery + the checks that make it safe to read
# ---------------------------------------------------------------------------
def find_inputs(cfg=None):
    """Locate lanes / bays / links and prove they belong to this project.

    Returns (dict of layers, dict of "why", report). The report carries the
    provenance line FIRST, because "it worked" is not the same as "it read the
    project I am looking at" -- that was the hidden half of the off-map bug.
    """
    cfg, project = _ctx(cfg)
    rep = REPORT.Report(u"入栏规划器：数据检查")
    coverage = LAYERS.coverage_bbox()
    found = {}
    why = {}

    for role, label in ((LAYERS.ROLE_LANES, u"车道图层"),
                        (LAYERS.ROLE_BAYS, u"贝位图层"),
                        (LAYERS.ROLE_LINKS, u"连接表")):
        layer, reason = LAYERS.find(role, _cfg_path(cfg, role))
        found[role], why[role] = layer, reason
        if layer is None:
            rep.error(u"找不到%s。车道层要带 LANE_NAME（连接器的产出），"
                      u"贝位层要带 ROW/SEQ/HEADING/LANE_CODE，"
                      u"连接表要带 LANE_CODE/DIR/OUT_IDS。" % label)
            continue
        problem = _layer_problem(layer, label, coverage, role)
        if problem:
            rep.error(problem)

    lanes_layer = found.get(LAYERS.ROLE_LANES)
    bays_layer = found.get(LAYERS.ROLE_BAYS)
    if lanes_layer is not None and bays_layer is not None:
        problem = _pair_problem(lanes_layer, bays_layer)
        if problem:
            rep.error(problem)

    if rep.errors:
        return found, why, rep

    src = u"车道「%s」(%s) · 连接表「%s」(%s) · 贝位「%s」(%s)" % (
        lanes_layer.name(), why[LAYERS.ROLE_LANES],
        found[LAYERS.ROLE_LINKS].name(), why[LAYERS.ROLE_LINKS],
        bays_layer.name(), why[LAYERS.ROLE_BAYS])
    if coverage:
        src += u" · 数据范围 x %.0f..%.0f, y %.0f..%.0f" % (
            coverage[0], coverage[2], coverage[1], coverage[3])
    rep.items.insert(0, (REPORT.INFO, src))
    return found, why, rep


def _layer_problem(layer, label, coverage, role):
    from ..qgisio import crs as CRS
    problem = CRS.crs_problem(LAYERS.crs_of(layer), label)
    if problem:
        return problem
    if role == LAYERS.ROLE_LINKS:
        return None                       # a table has no extent
    box = LAYERS.bbox(layer)
    if coverage is not None and box is not None and not C.bbox_intersects(
            box, coverage, C.MAP_BBOX_MIN_OVERLAP_M):
        return (u"%s「%s」不在当前工程的数据范围内"
                u"（它 x %.0f..%.0f, y %.0f..%.0f；工程 x %.0f..%.0f, y %.0f..%.0f）。"
                u"多半是配置里还留着上一张图的路径。"
                % (label, layer.name(), box[0], box[2], box[1], box[3],
                   coverage[0], coverage[2], coverage[1], coverage[3]))
    return None


def _pair_problem(lanes_layer, bays_layer):
    from ..qgisio import crs as CRS
    lb, bb = LAYERS.bbox(lanes_layer), LAYERS.bbox(bays_layer)
    if lb and bb and not C.bbox_intersects(lb, bb, 1.0):
        return (u"车道层和贝位层不重叠：车道 x %.0f..%.0f, y %.0f..%.0f；"
                u"贝位 x %.0f..%.0f, y %.0f..%.0f"
                % (lb[0], lb[2], lb[1], lb[3], bb[0], bb[2], bb[1], bb[3]))
    problem = CRS.cross_crs_problem(LAYERS.crs_of(lanes_layer), u"车道层",
                                    LAYERS.crs_of(bays_layer), u"贝位层")
    return problem


# ---------------------------------------------------------------------------
# Reading
# ---------------------------------------------------------------------------
def read_inputs(found):
    """(lanes, bays, link_rows, lane_rows) from the discovered layers."""
    lane_rows = READ.read_lanes(found[LAYERS.ROLE_LANES])
    bays = READ.read_bays(found[LAYERS.ROLE_BAYS])
    link_rows = READ.read_links(found[LAYERS.ROLE_LINKS])
    lanes = C.merge_lanes(lane_rows, link_rows, bays)
    return lanes, bays, link_rows, lane_rows


def fence_rings(cfg=None):
    """The obstacle rings, for the heading checks. Missing FE is not an error."""
    cfg, _project = _ctx(cfg)
    path = _cfg_path(cfg, u"fe")
    layer = None
    if path and os.path.exists(path):
        layer = WRITE.open_layer(path, STORE.output_layer_name(path), u"FE")
    if layer is None or not layer.isValid():
        for candidate in LAYERS.project_layers():
            if READ.is_polygon(candidate):
                layer = candidate
                break
    if layer is None:
        return []
    return READ.read_rings(layer)


def _validate_lane_id(cfg, lanes_layer, bays_layer):
    """属性校验 for the lane-id schema (cloud export): LC + BP + lane_links.json.

    No ROW/SEQ is demanded here on purpose. The manoeuvres of this schema come
    from the bay's own laneID and its order ALONG the lane
    (bay_manoeuvres.derive_with_links), so the ArcMap-era requirements --
    ROW/SEQ on the bays, a LANE_CODE/DIR/OUT_IDS layer -- do not apply, and
    demanding them is what made this button say 找不到连接表 on a yard the
    lane-id flow derives from.

    The checks that DO apply are the ones that make the derivation wrong if
    ignored: a bay whose laneID is not a lane, a bay without a heading, a lane
    with no OUT_IDS, an OUT_IDS naming a lane that does not exist.
    """
    from . import bay_manoeuvres as MANOEUVRES

    rep = REPORT.Report(u"入栏规划器：属性校验")
    rep.info(u"车道「%s」· 贝位「%s」" % (lanes_layer.name(), bays_layer.name()))

    lane_ids = []
    for feature in lanes_layer.getFeatures():
        index = lanes_layer.fields().lookupField(u"laneID")
        text = u"%s" % (feature[index] if index >= 0 else u"",)
        if text.strip():
            lane_ids.append(text.strip())
    seen = set()
    duplicates = sorted(set(x for x in lane_ids if x in seen or seen.add(x)))
    lanes = set(lane_ids)
    if duplicates:
        rep.error(u"LC 有重复 laneID：%s" % u"、".join(duplicates[:20]))

    bays = READ.read_mawan_bays(bays_layer)
    no_lane = [b for b in bays if not (b.get(u"laneID") or u"").strip()]
    unknown = [b for b in bays
               if (b.get(u"laneID") or u"").strip()
               and (b.get(u"laneID") or u"").strip() not in lanes]
    no_heading = [b for b in bays if b.get(u"heading") is None]
    if not lanes:
        rep.error(u"LC 里没有 laneID 非空的车道。")
    if not bays:
        rep.error(u"BP 里没有读到贝位点。")
    if no_lane:
        rep.error(u"%d 个贝位没有 laneID：%s"
                  % (len(no_lane),
                     u"、".join((b.get(u"name") or u"?")[:20] for b in no_lane[:10])))
    if unknown:
        rep.error(u"%d 个贝位的 laneID 在 LC 里找不到：%s"
                  % (len(unknown),
                     u"、".join(u"%s@%s" % (b.get(u"name"), b.get(u"laneID"))
                               for b in unknown[:10])))
    if no_heading:
        rep.error(u"%d 个贝位没有 heading：%s"
                  % (len(no_heading),
                     u"、".join((b.get(u"name") or u"?")[:20] for b in no_heading[:10])))

    link_src, link_why = _link_source(cfg)
    links = MANOEUVRES.read_links(link_src)
    if not links:
        # Not an error any more: 生成入栏组 falls back to geometric links when
        # the table is missing (with a warning of its own), so this is a
        # "your connections will be guessed" note, not a stop.
        rep.warn(u"找不到连接表：%s。连接表可以是一个带 laneID/OUT_IDS 的图层，"
                 u"也可以是工程旁的 lane_links.json（云控导出）；"
                 u"现在生成时只能按车道几何自动补全。" % link_why)
    else:
        rep.info(u"连接表：%s（%d 条车道）" % (link_why, len(links)))
        blank = sorted(k for k in links if not links.get(k))
        ghost = sorted(set(t for outs in links.values() for t in outs if t not in lanes))
        if blank:
            rep.warn(u"%d 条车道 OUT_IDS 是空的：%s"
                     % (len(blank), u"、".join(blank[:20])))
        if ghost:
            rep.error(u"OUT_IDS 里 %d 个车道码在 LC 里找不到：%s"
                      % (len(ghost), u"、".join(ghost[:20])))
        missing = sorted(x for x in lanes if x not in links)
        if missing:
            rep.warn(u"%d 条车道不在连接表里（这些车道推不出转弯）：%s"
                     % (len(missing), u"、".join(missing[:20])))

    lanes_with_bays = sorted(
        set((b.get(u"laneID") or u"").strip() for b in bays) & lanes)
    rep.info(u"车道 %d 条，贝位 %d 个；有贝位的车道 %d 条（%d 条没贝位）。"
             % (len(lanes), len(bays), len(lanes_with_bays),
                len(lanes) - len(lanes_with_bays)))
    head = int(cfg.get(u"head_bay_index") or 0)
    if head:
        rep.info(u"注意：头贝位索引 head_bay_index=%d 只用于旧 schema；"
                 u"本 schema 的第一/第二/尾贝按沿车道顺序取。" % head)
    return rep


# ---------------------------------------------------------------------------
# Button 1: 校验属性
# ---------------------------------------------------------------------------
def validate(cfg=None):
    """Read everything and report every problem the convention can detect."""
    cfg, project = _ctx(cfg)
    # TWO SCHEMAS. The cloud export carries laneID on LC and on BP, and its
    # connectivity table exists only as lane_links.json -- it has no ROW/SEQ on the
    # bays and no link-table LAYER at all, so find_inputs() (which demands both)
    # reported 找不到连接表 on data that the lane-id flow derives from daily. When the
    # lane-id schema is what the project has, validate THAT one; the ArcMap-era
    # checks stay exactly as they were for the yards that still use them.
    lanes_layer, bays_layer = find_lane_id_layers()
    if lanes_layer is not None and bays_layer is not None:
        return _validate_lane_id(cfg, lanes_layer, bays_layer)
    found, why, rep = find_inputs(cfg)
    if rep.errors:
        return rep

    lanes, bays, link_rows, lane_rows = read_inputs(found)
    if not lanes:
        rep.error(u"车道层里没有读到任何车道（LANE_NAME 是不是空的？）")
        return rep
    if not bays:
        rep.error(u"贝位层里没有读到任何贝位点")
        return rep

    rep.title = u"入栏规划器：属性校验"
    rep.extend(C.validate(lanes, bays, link_rows, lane_rows.keys()))

    rings = fence_rings(cfg)
    if rings:
        try:
            rep.extend(C.bay_heading_warnings(bays, rings))
        except Exception:
            pass
    else:
        rep.warn(u"没有找到围栏（FE）图层，贝位朝向与围栏的对照检查已跳过。")

    rows_with_bays = sorted(set(b["row"] for b in bays if b["row"]))
    head_index = int(cfg.get("head_bay_index") or C.HEAD_BAY_INDEX)
    rep.info(u"车道 %d 条，贝位 %d 个（%d 排），连接行 %d 条；头贝位取第 %d 个。"
             % (len(lanes), len(bays), len(rows_with_bays), len(link_rows),
                head_index))
    return rep


# ---------------------------------------------------------------------------
# Button 2: 建连接表
# ---------------------------------------------------------------------------
def prepare_link_table(cfg=None, out_path=None):
    """Create or complete the link table, filling LANE_CODE from LANE_NAME.

    The table is the ONLY thing a person types, so this button exists to make
    sure they never type the part that is mechanical: every lane the lane layer
    has must appear, and its code is copied, not retyped.
    """
    cfg, project = _ctx(cfg)
    rep = REPORT.Report(u"入栏规划器：建连接表")

    lane_layer = LAYERS.find(LAYERS.ROLE_LANES, _cfg_path(cfg, u"lanes"))[0]
    if lane_layer is None:
        rep.error(u"先要有车道图层。车道层是车道线连接器的产出，带 LANE_NAME。"
                  u"先用「车道线连接器」把采集点连成车道线。")
        return rep
    lane_rows = READ.read_lanes(lane_layer)
    if not lane_rows:
        rep.error(u"车道图层「%s」里没有读到线（或 LANE_NAME 是空的）。"
                  % lane_layer.name())
        return rep

    target = out_path or _cfg_path(cfg, u"links")
    existing = None
    if target and os.path.exists(target):
        existing = WRITE.open_layer(target, K.LINK_TABLE_NAME, K.LINK_TABLE_NAME)
    if existing is None:
        # No stored path: complete the table the project already shows, rather
        # than silently creating a second one beside it.
        discovered, _why = LAYERS.find(LAYERS.ROLE_LINKS, _cfg_path(cfg, u"links"))
        if discovered is not None:
            source = _source_path(discovered)
            if source and os.path.exists(source):
                target = source
                existing = discovered
    if existing is None:
        target = target or _default_link_path(cfg)
    have = set()
    if existing is not None:
        rows = READ.read_links(existing)
        have = set(r["lane_code"] for r in rows if r["lane_code"])
        rep.info(u"连接表已存在：%s（%d 行）" % (target, len(rows)))

    new = [code for code in sorted(lane_rows) if code not in have]
    if not new:
        rep.info(u"车道层里的每条线表里都有，没有要补的行。")
        return rep

    if existing is not None:
        # ADD rows to the table that is already open, never rewrite the file.
        #
        # Rewriting a data source underneath a QGIS layer leaves its provider
        # holding the OLD schema: the legend keeps working, but every field now
        # reads from the wrong column -- LANE_CODE silently becomes OUT_IDS. That
        # is the same class of failure as reading another project's layers, and
        # it is invisible until someone reads the values.
        rows = [{"LANE_CODE": code, "DIR": K.DIR_FORWARD, "OUT_IDS": u"",
                 "NOTE": u""} for code in new]
        added = WRITE.add_features(existing, [(None, row) for row in rows])
        rep.info(u"在现有连接表 %s 里补了 %d 行（原有 OUT_IDS 一行未动）。"
                 % (target, added))
    else:
        rows = [(code, K.DIR_FORWARD, u"", u"") for code in new]
        written = WRITE.create_table(target, K.LINK_TABLE_NAME, K.LINK_FIELDS, rows)
        rep.info(u"新建连接表 %s：%d 行，车道码已按车道层填好。" % (target, written))
        _add_to_project(target)

    rep.warn(u"新增的 %d 行 OUT_IDS 还是空的：请填「这条线能进哪些线」，"
             u"分号分隔，例如 R1;R2。IN_IDS 不用填，它是反向自动推的。" % len(new))
    rep.info(u"重新生成车道线不会影响这张表（它是独立表，不是车道层的一部分）。")
    return rep


def _add_to_project(path):
    """Show the table in the legend, so the operator can type into it."""
    try:
        from qgis.core import QgsProject
        project = QgsProject.instance()
        for layer in project.mapLayers().values():
            if u"%s" % (layer.source() or u"",) == u"%s" % (path,):
                return layer
        layer = WRITE.open_layer(path, K.LINK_TABLE_NAME, K.LINK_TABLE_NAME)
        if layer is not None and layer.isValid():
            project.addMapLayer(layer)
            return layer
    except Exception:
        pass
    return None


def _default_link_path(cfg):
    """Where a new link table goes: beside the project, named for the convention."""
    project = STORE.project_path()
    base = os.path.dirname(os.path.abspath(project)) if project else os.getcwd()
    return os.path.join(base, u"%s.gpkg" % K.LINK_TABLE_NAME)


# ---------------------------------------------------------------------------
# Buttons 3/4: 生成入栏组 / 反推入栏组
# ---------------------------------------------------------------------------
def find_lane_id_layers():
    """(lanes layer, bays layer) when the project carries the real wanhai schema.

    WHY NOT `find_inputs`: that resolver insists on the LINK TABLE, and with the
    current export there is none -- it returned nothing usable, the caller fell back
    to the ArcMap path, and the operator saw "a bay point has a blank ROW" while the
    BP layer plainly had laneID and heading. The schema is self-describing, so it is
    detected from the layers themselves instead of from a file list.
    """
    from qgis.core import QgsProject

    lanes = []
    bays = []
    for layer in QgsProject.instance().mapLayers().values():
        if layer is None or not layer.isValid():
            continue
        names = set(field.name() for field in layer.fields())
        if u"laneID" not in names:
            continue
        if u"heading" in names and u"length" in names:
            bays.append(layer)
        elif u"laneNo" in names or u"dierect" in names:
            lanes.append(layer)
    if lanes and bays:
        # The BIGGEST layer of each kind. LC_LEFT / LC_RIGHT carry the same
        # laneID/laneNo columns and sit in the same project; taking the last one
        # the dict happened to yield picked a 6-lane side layer as "the lanes",
        # and then every bay (and every OUT_IDS) looked like it named a lane that
        # does not exist.
        lanes.sort(key=lambda l: l.featureCount(), reverse=True)
        bays.sort(key=lambda l: l.featureCount(), reverse=True)
        return lanes[0], bays[0]
    return None, None


def find_link_layer():
    """The hand-filled connectivity table, wherever it is loaded from.

    It is OPTIONAL for the schema check but not for the manoeuvre: without OUT_IDS the
    derivation can only make a truck continue along its own lane, which is the
    straight line the operator rejected. A lane with no OUT_IDS is reported instead of
    being turned into a straight-line group.
    """
    from qgis.core import QgsProject

    for layer in QgsProject.instance().mapLayers().values():
        if layer is None or not layer.isValid():
            continue
        names = set(field.name() for field in layer.fields())
        # BOTH spellings: the table the plugin's own 「建立连接表」 button writes uses
        # LANE_CODE (the ArcMap-era name), while a hand-made one may use laneID. Matching
        # only one of them is why the operator got "找不到连接表" with the table loaded
        # and visible in the layer panel.
        if u"OUT_IDS" in names and (u"laneID" in names or u"LANE_CODE" in names):
            return layer
    return None


def _link_source(cfg=None):
    """(source, why) for the connectivity table -- a LAYER or a lane_links.json.

    The project layer comes first (the ArcMap-era table, or a lane_links.gpkg
    dropped into the project). When there is none, the cloud export's
    lane_links.json is used: the cfg 'links' path when that names a .json, else
    lane_links.json beside the project, else in the map's data folders. It is
    the SAME table -- one row per lane, LANE_CODE / OUT_IDS -- so
    bay_manoeuvres.read_links takes either form.

    Returns (None, why) when neither exists, so the caller can say which places
    were looked in instead of just 'not found'.
    """
    layer = find_link_layer()
    if layer is not None:
        return layer, u"图层「%s」" % layer.name()
    cfg = cfg or STORE.config()
    explicit = u"%s" % (cfg.get(u"links") or u"", )
    candidates = []
    if explicit.strip().lower().endswith(u".json"):
        candidates.append(explicit.strip())
    project = STORE.project_path()
    if project:
        candidates.append(os.path.join(os.path.dirname(os.path.abspath(project)),
                                       u"lane_links.json"))
    try:
        for folder in LAYERS.data_folders():
            candidates.append(os.path.join(folder, u"lane_links.json"))
    except Exception:                                  # noqa: BLE001
        pass
    for path in candidates:
        if path and path.lower().endswith(u".json") and os.path.exists(path):
            return path, u"JSON「%s」" % os.path.basename(path)
    return None, u"工程里没有 lane_links 图层，也没找到 lane_links.json"


def _lane_id_schema(found):
    """True when the bays carry `laneID`, i.e. the real wanhai schema.

    Two schemas are in use. The ArcMap-era one needs a LINK TABLE (LANE_CODE/DIR/
    OUT_IDS) to say which lanes a bay row is served by; the current export puts
    `laneID` on every bay point, so the bay already says which lane it belongs to and
    the link table is not just optional, it is meaningless. Detecting this keeps the
    old yards working and stops the new ones from being refused for a missing file
    they do not need.
    """
    try:
        bays_layer = found[LAYERS.ROLE_BAYS]
    except Exception:                             # noqa: BLE001
        return False
    names = [field.name() for field in bays_layer.fields()]
    return u"laneID" in names and u"heading" in names


def _skip_lanes(cfg):
    """The lane ids bay_skip_lanes says to leave out (comma/semicolon/space)."""
    raw = u"%s" % (cfg.get("bay_skip_lanes") or u"")
    out = set()
    for token in (raw.replace(u";", u",").replace(u"\u3001", u",")
                     .replace(u" ", u",").split(u",")):
        token = token.strip()
        if token:
            out.add(token)
    return out


def _geometry_points(geometry):
    """[(x, y), ...] from a line geometry, single OR multipart; [] when unreadable."""
    if geometry is None or geometry.isEmpty():
        return []
    try:
        if geometry.isMultipart():
            return [(p.x(), p.y()) for part in geometry.asMultiPolyline()
                    for p in part]
        return [(p.x(), p.y()) for p in geometry.asPolyline()]
    except Exception:                                  # noqa: BLE001
        return []


def _geometry_point(geometry):
    """(x, y) of a point, single OR the first of a multipart; None when unreadable."""
    if geometry is None or geometry.isEmpty():
        return None
    try:
        point = geometry.asPoint()
        if point is not None and not point.isEmpty():
            return (point.x(), point.y())
    except Exception:                                  # noqa: BLE001
        pass
    try:
        for point in geometry.asMultiPoint():
            return (point.x(), point.y())
    except Exception:                                  # noqa: BLE001
        pass
    return None


def _generate_by_lane_id(cfg, rep, lanes_layer, bays_layer, label):
    """The real-schema flow: BP.laneID -> first/last bay -> group queue."""
    from . import bay_manoeuvres as MANOEUVRES

    # NOTE: not read_inputs() -- that one also reads the LINK table, which this
    # schema does not have. Reading it crashed with `NoneType has no attribute
    # fields` the first time the new branch ran on the fixture.
    lanes = []
    index_lid = lanes_layer.fields().lookupField(u"laneID")
    index_name = lanes_layer.fields().lookupField(u"name")
    for feature in lanes_layer.getFeatures():
        # asPolyline() raises on a MultiLineString ("cannot be converted to a
        # polyline") -- and the cloud export's LC is MultiLineString. One
        # multipart lane used to abort the whole button.
        points = _geometry_points(feature.geometry())
        if len(points) < 2:
            continue
        lanes.append({
            "laneID": u"%s" % (feature[index_lid] if index_lid >= 0 else u"",),
            "name": u"%s" % (feature[index_name] if index_name >= 0 else u"",),
            "points": points})
    bays = []
    index_lane = bays_layer.fields().lookupField(u"laneID")
    index_name = bays_layer.fields().lookupField(u"name")
    index_head = bays_layer.fields().lookupField(u"heading")
    for feature in bays_layer.getFeatures():
        point = _geometry_point(feature.geometry())
        if point is None:
            continue
        bays.append({
            "name": u"%s" % (feature[index_name] if index_name >= 0 else u"",),
            "laneID": u"%s" % (feature[index_lane] if index_lane >= 0 else u"",),
            "heading": float(feature[index_head] or 0.0) if index_head >= 0 else 0.0,
            "x": point[0], "y": point[1],
        })
    # bay_skip_lanes: whole lanes to leave out of this run. Added for the three M
    # blocks (1M0102 / 2M0102 / 3M0102), whose bay numbers run OPPOSITE to the
    # drive direction: their "first" bay by along is the highest number and it
    # sits at 0.0 m from the lane start. The operator said to skip them for now.
    skip_lanes = _skip_lanes(cfg)
    if skip_lanes:
        hit = sorted(set(b["laneID"] for b in bays) & skip_lanes)
        if hit:
            before = len(bays)
            bays = [b for b in bays if b["laneID"] not in skip_lanes]
            rep.info(u"按 bay_skip_lanes 跳过 %d 条车道：%s（去掉 %d 个贝位）。"
                     % (len(hit), u"、".join(hit), before - len(bays)))
    link_src, link_why = _link_source(cfg)
    links = MANOEUVRES.read_links(link_src)
    if not links:
        # No table AT ALL. The blank-table fallback below already exists; the
        # MW planner derives its connectivity from the lane geometry outright,
        # and refusing the whole button because a file is missing is what made
        # "delete lane_links.json -> can it still generate?" a real question.
        # So guess, say so, and let the operator decide whether to trust it.
        guessed = MANOEUVRES.geometric_links(lanes)
        if not guessed:
            rep.error(u"找不到连接表：%s；按车道几何也补不出连接"
                      u"（没有垂直相交、40 m 内的车道）。"
                      u"连接表可以是一个带 laneID/OUT_IDS 的图层，也可以是工程旁的 "
                      u"lane_links.json（云控导出）。" % link_why)
            return rep
        rep.warn(u"找不到连接表（%s）：已按车道几何自动补全 %d 条连接"
                 u"（垂直车道、40 m 内）。正式工程请补 lane_links.json 或连接表，"
                 u"自动补全只是让按钮还能用。" % (link_why, len(guessed)))
        links = guessed
    else:
        rep.info(u"连接表：%s（%d 条车道有 OUT_IDS）。"
                 % (link_why, sum(1 for outs in links.values() if outs)))
    filled = dict((lane, outs) for lane, outs in links.items() if outs)
    if len(filled) < len(links) // 2 + 1:
        # the table exists but is (mostly) blank. Falling back keeps the button usable;
        # silence would not, so it is reported.
        guessed = MANOEUVRES.geometric_links(lanes)
        for lane, outs in guessed.items():
            # NOT setdefault: the blank table arrives as lane -> [] and setdefault
            # keeps that empty list, so the merge did nothing and the yard still
            # reported "推不出任何机动".
            if not links.get(lane):
                links[lane] = outs
        if guessed:
            rep.warn(u"连接表的 OUT_IDS 基本是空的，已按车道几何自动补全 %d 条"
                     u"（垂直车道、40 m 内）。真实项目请人工确认或修改连接表。"
                     % len(guessed))
    # The machine decides the approach length and whether a lane is usable at all, so
    # it has to be an input to the DERIVATION, not a filter afterwards.
    from ..core import vehicle as VEHICLE
    profile = VEHICLE.get(cfg)
    rings = []
    try:
        from . import plan as PLAN
        rings, _fe, _problem = PLAN.obstacles(cfg)
    except Exception:                              # noqa: BLE001
        rings = []
    # The approach runway defaults to the MACHINE (lead_for: 1.8 body lengths,
    # 2.5 wheelbases, at least 20 m), which is right for the Wanhai yard. The
    # cloud export puts the FIRST bay about 15 m from the lane start, so the
    # default skipped every 进栏 on the Adani map ("贝位离车道起点太近"). An
    # explicit bay_approach_m overrides the machine value for such a yard; 0
    # keeps the old behaviour.
    try:
        approach = float(cfg.get(u"bay_approach_m") or 0.0)
    except (TypeError, ValueError):
        approach = 0.0
    groups = MANOEUVRES.derive_with_links(lanes, bays, links,
                                          lead_m=(approach or None),
                                          vehicle=profile, rings=rings)
    if approach > 0.0:
        rep.info(u"进场/出栏引线 %.1f m（bay_approach_m）。" % approach)
    else:
        rep.info(u"进场/出栏引线按车型算 %.1f m（bay_approach_m=0）。"
                 % MANOEUVRES.lead_for(profile))
    lonely = sorted(set(bay["laneID"] for bay in bays)
                    - set(lane for lane, outs in links.items() if outs))
    # The skip list is set ON the function (derive_with_links.skipped), not on
    # the module -- getattr(MANOEUVRES, "skipped") was always None, so every
    # refused entry used to be dropped without a word.
    rejected = getattr(MANOEUVRES.derive_with_links, "skipped", None) or []
    for item in rejected[:6]:
        rep.warn(u"跳过 %s %s：%s" % (item["laneID"], item["bay"], item["reason"]))
    if rejected:
        rep.warn(u"共跳过 %d 组几何上不可行的进场（逆行或进场段放不下）。"
                 u"若是「贝位离车道起点太近」，把 bay_approach_m 调小"
                 u"（当前 %s）再生成。" % (len(rejected),
                                          (u"%.1f m" % approach) if approach > 0.0
                                          else u"按车型 %s" % MANOEUVRES.lead_for(profile)))
    if lonely:
        pass
    if not groups:
        rep.error(u"推不出任何机动：检查贝位的 laneID 是否能在 LC 里找到对应车道。")
        return rep
    try:
        limit = int(cfg.get("bay_group_limit") or 0)
    except (TypeError, ValueError):
        limit = 0
    # The real-schema yards derive hundreds of manoeuvres per run (24 lanes with bays
    # gave 72), and the operator verifies with a handful. So this flow defaults to 4
    # when nothing is configured; the ArcMap-era fixtures stay at "all", which is what
    # their recorded-reference test expects.
    if not limit:
        limit = 4
    added = MANOEUVRES.write_to_ledger(cfg, groups, limit=limit or None)
    rep.info(u"按 BP.laneID 分组：%d 条车道有贝位，派生 %d 组机动。"
             % (len(set(bay["laneID"] for bay in bays)), len(groups)))
    if limit and len(groups) > limit:
        rep.info(u"按设置只写入前 %d 组（小批量验证用）。" % limit)
    elif len(groups) > 20:
        rep.info(u"想先小批量验证就把 bay_group_limit 设成 4。")
    for item in added:
        rep.info(u"组 %-4s %-10s 车道 %-8s 贝位 %s"
                 % (item["group_no"], item["kind"], item["laneID"], item["bay"]))
    rep.info(u"写入组队列 %d 组；下一步：建走廊 -> Run。" % len(added))
    return rep


def generate(cfg=None, label=u"生成入栏组"):
    """Derive every manoeuvre and merge it into this project's group queue."""
    cfg, project = _ctx(cfg)
    lanes_layer, bays_layer = find_lane_id_layers()
    if lanes_layer is not None and bays_layer is not None:
        rep = REPORT.Report(u"入栏规划器：%s" % label)
        return _generate_by_lane_id(cfg, rep, lanes_layer, bays_layer, label)

    rep = validate(cfg)
    rep.title = u"入栏规划器：%s" % label
    if rep.errors:
        rep.info(u"先修好上面的错误，再生成组。")
        return rep

    found, _why, _r = find_inputs(cfg)
    if rep.errors:
        return rep
    lanes, bays, _links, _lane_rows = read_inputs(found)

    head_index = int(cfg.get("head_bay_index") or C.HEAD_BAY_INDEX)
    groups, skipped = C.derive_groups(lanes, bays, head_index)
    for reason in skipped:
        rep.warn(reason)
    groups, filtered = _apply_filters(cfg, groups)
    # A yard derives hundreds of manoeuvres; the operator verifies with a handful.
    # The cap is applied at WRITE time so the report can say how many were derived
    # and how many were queued -- silently queueing 4 of 72 would look like a bug.
    try:
        limit = int(cfg.get("bay_group_limit") or 0)
    except (TypeError, ValueError):
        limit = 0
    derived = len(groups)
    if limit > 0 and derived > limit:
        groups = groups[:limit]
        rep.info(u"派生 %d 组，按设置只写入前 %d 组（小批量验证用）。"
                 % (derived, limit))
    elif derived > 20:
        rep.info(u"派生 %d 组。想先小批量验证就把 bay_group_limit 设成 4，"
                 u"只写入前 4 组。" % derived)
    if filtered:
        rep.info(u"按配置过滤掉 %d 组（generate_from / generate_to / only_pairs）。"
                 % filtered)
    if not groups:
        rep.error(u"推不出任何机动。检查连接表的 OUT_IDS 是不是填了 —— "
                  u"那是「这条线能进哪些线」。")
        return rep
    return _write_groups(cfg, project, groups, rep,
                         sources={u"lanes": _cfg_path(cfg, u"lanes") or
                                           _source_path(found[LAYERS.ROLE_LANES]),
                                  u"bays": _source_path(found[LAYERS.ROLE_BAYS]),
                                  u"links": _source_path(found[LAYERS.ROLE_LINKS])})


def infer(cfg=None):
    """反推: given a bay row, work the start pose back along the one-way lanes."""
    cfg, project = _ctx(cfg)
    rep = validate(cfg)
    rep.title = u"入栏规划器：反推入栏组"
    if rep.errors:
        return rep

    found, _why, _r = find_inputs(cfg)
    if rep.errors:
        return rep
    lanes, bays, _links, _lane_rows = read_inputs(found)

    rows_text = u"%s" % (cfg.get("infer_rows") or u"")
    rows = C.parse_ids(rows_text) or sorted(set(b["row"] for b in bays if b["row"]))
    standoff = float(cfg.get("turn_standoff_m") or C.STANDOFF_M)
    groups, skipped = INFER.infer_rows(lanes, bays, rows, standoff)
    for reason in skipped:
        rep.warn(reason)
    groups, filtered = _apply_filters(cfg, groups)
    # A yard derives hundreds of manoeuvres; the operator verifies with a handful.
    # The cap is applied at WRITE time so the report can say how many were derived
    # and how many were queued -- silently queueing 4 of 72 would look like a bug.
    try:
        limit = int(cfg.get("bay_group_limit") or 0)
    except (TypeError, ValueError):
        limit = 0
    derived = len(groups)
    if limit > 0 and derived > limit:
        groups = groups[:limit]
        rep.info(u"派生 %d 组，按设置只写入前 %d 组（小批量验证用）。"
                 % (derived, limit))
    elif derived > 20:
        rep.info(u"派生 %d 组。想先小批量验证就把 bay_group_limit 设成 4，"
                 u"只写入前 4 组。" % derived)
    if not groups:
        rep.error(u"反推不出任何机动（排：%s）。" % u"、".join(rows))
        return rep
    return _write_groups(cfg, project, groups, rep,
                         sources={u"lanes": _source_path(found[LAYERS.ROLE_LANES]),
                                  u"bays": _source_path(found[LAYERS.ROLE_BAYS])})


def _source_path(layer):
    try:
        return u"%s" % (layer.source() or u"",)
    except Exception:
        return u""


def _apply_filters(cfg, groups):
    """generate_from / generate_to / only_pairs -- which manoeuvres to write."""
    frm = set(C.parse_ids(u"%s" % (cfg.get("generate_from") or u"")))
    to = set(C.parse_ids(u"%s" % (cfg.get("generate_to") or u"")))
    only = set(C.parse_ids(u"%s" % (cfg.get("only_pairs") or u"")))
    out = []
    for g in groups:
        if frm and g.get("src") not in frm:
            continue
        if to and g.get("dst") not in to:
            continue
        if only and C.group_key(g) not in only:
            continue
        out.append(g)
    return out, len(groups) - len(out)


def _write_groups(cfg, project, groups, rep, sources):
    """Guard, then merge -- the two steps that keep a wrong pose out of the queue."""
    if not project:
        rep.error(u"这张工程还没有保存过，无法定位组队列文件。请先另存为 .qgz。")
        return rep
    coverage = LAYERS.coverage_bbox()
    margin = float(cfg.get("map_margin_m") or C.MAP_POSE_MARGIN_M)
    inside, outside = [], []
    for g in groups:
        if coverage is None or not C.group_off_map(g, coverage, margin):
            inside.append(g)
        else:
            outside.append(g)
    for g in outside[:6]:
        rep.error(u"组 %s 的位姿在工程数据范围外（起点 %s，终点 %s）"
                  % (C.group_key(g),
                     _fmt(g["start"]), _fmt(g["end"])))
    if outside:
        rep.error(u"共 %d 组越界，未写入。多半是配置里还留着上一张图的图层路径。"
                  % len(outside))
        return rep
    if not inside:
        rep.error(u"没有可写入的组。")
        return rep

    path = STORE.ledger(cfg, project).path
    added, mine, kept = LEDGER.merge_bay_groups(path, project, inside,
                                                sources=sources)
    rep.info(u"写入组队列：新增/更新 %d 组（保留手画组 %d，替换旧推导组 %d）"
             % (len(added), len(kept), len(mine)))
    rep.info(u"队列文件：%s" % path)
    rep.info(u"接着用 Forward Planner 的「Run」把这些组规划成路径。")
    return rep


def _fmt(pose):
    return u"(%.2f, %.2f, %.1f°)" % (pose[0], pose[1],
                                     math.degrees(pose[2]) if len(pose) > 2 else 0.0)


# ---------------------------------------------------------------------------
# Buttons 5/6: 设置 / 帮助
# ---------------------------------------------------------------------------
def settings_summary(cfg=None):
    cfg, project = _ctx(cfg)
    rep = REPORT.Report(u"入栏规划器：设置")
    rep.info(u"工程：%s" % (project or u"（未保存）"))
    for key, label in ((u"lanes", u"车道层"), (u"bays", u"贝位层"),
                       (u"links", u"连接表"), (u"fe", u"围栏 FE"),
                       (u"out", u"输出图层")):
        path = _cfg_path(cfg, key)
        if path and os.path.exists(path):
            rep.info(u"%s：%s" % (label, path))
        elif path:
            rep.warn(u"%s：%s（文件不存在，将按工程自动发现）" % (label, path))
        else:
            rep.info(u"%s：（自动发现）" % label)
    rep.info(u"头贝位序号：%s；转向点回退：%s m；数据范围边距：%s m"
             % (cfg.get("head_bay_index"), cfg.get("turn_standoff_m"),
                cfg.get("map_margin_m")))
    link_src, link_why = _link_source(cfg)
    rep.info(u"连接表：%s" % link_why)
    try:
        approach = float(cfg.get("bay_approach_m") or 0.0)
    except (TypeError, ValueError):
        approach = 0.0
    rep.info(u"进场/出栏引线：%s"
             % ((u"%.1f m（bay_approach_m）" % approach) if approach > 0.0
                else u"按车型自动（bay_approach_m=0）"))
    _skip = sorted(_skip_lanes(cfg))
    rep.info(u"跳过的车道：%s" % (u"、".join(_skip) if _skip else u"（无）"))
    rep.info(u"线程数：%s（0 = 自动）；双趟：%s；快速框：%s"
             % (cfg.get("threads"), cfg.get("dual_pass"), cfg.get("fast_box")))
    for problem in cfg.problems():
        rep.warn(problem)
    return rep


def repair_crs(cfg=None):
    """Set the project and its CRS-less layers to the local metric CRS."""
    from ..qgisio import crs as CRS
    rep = REPORT.Report(u"入栏规划器：修复工程坐标系")
    changed = CRS.ensure_project_crs()
    if changed:
        for line in changed:
            rep.info(line)
        rep.info(u"改完请重新保存工程（.qgz），否则下次打开仍是旧坐标系。")
    else:
        rep.info(u"工程坐标系已经是米制，未改动。")
    return rep
