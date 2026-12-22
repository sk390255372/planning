# -*- coding: utf-8 -*-
"""lane -- 车道线连接器: survey points to lane centrelines, by attribute.

WHY IT IS ATTRIBUTE-DRIVEN AND NOT GEOMETRIC
--------------------------------------------
Yard lanes are not a connected network in the geometric sense: they run parallel to
the stacks and never touch each other, so "which lane leads to which" cannot be
read off the geometry. The crew therefore tags it in the attribute table, and this
button is the thing that turns those tags into lines:

    NODE_ID     this point
    CHILD_ID    the point(s) this one flows INTO
    PARENT_ID   the point(s) that flow INTO this one

The graph is the UNION of both directions, so a crew that fills only CHILD_ID still
gets a complete network; a one-sided link is a warning, never a dropped edge. A
chain runs while a node has exactly ONE outgoing edge, and ENDS at a fork, a merge,
a dead end or a return to its own head -- which is also how a closed loop is
detected (CLOSED=1).

WHY THE OUTPUT IS A SEPARATE LAYER, NOT A FIELD ON THE POINTS
-------------------------------------------------------------
The Bay Planner reads LANE_NAME off a LINE layer. Regenerating lanes must therefore
produce a new line layer; anything typed on the point table would either be lost
or would have to be copied, and copying is where a stale code survives.
"""
from __future__ import print_function

import os

from ..core import convention as K
from ..core import lane_core as LANE
from ..qgisio import layers as LAYERS
from ..qgisio import read as READ
from ..qgisio import write as WRITE
from . import report as REPORT
from . import store as STORE


def points_layer(cfg=None):
    """(layer, problem): the survey point layer this project connects."""
    cfg = cfg or STORE.config()
    path = u"%s" % (cfg.get("points") or u"")
    if path and os.path.exists(path):
        # The layer name inside a GPKG is the file STEM, not the file name: asking
        # for "asym.gpkg|layername=asym.gpkg" returns an invalid layer, and every
        # caller then reports "找不到采集点图层" while the file is plainly there.
        name = os.path.splitext(os.path.basename(path))[0]
        layer = WRITE.open_layer(path, name, u"采集点")
        if layer is not None and layer.isValid():
            return layer, None

    best = None
    for candidate in LAYERS.project_layers():
        names = LAYERS.field_names(candidate)
        if all(name in names for name in K.POINT_FIELDS):
            if LAYERS.geom_kind(candidate) != u"point":
                continue
            best = candidate
            break
    if best is None:
        return None, (u"找不到采集点图层：需要点图层，带 NODE_ID / PARENT_ID / "
                      u"CHILD_ID。选中它之后再到「设置」里指定也行。")
    return best, None


def default_out_path(cfg, points):
    """Beside the points layer, named for the convention."""
    try:
        source = u"%s" % (points.source() or u"",)
        folder = os.path.dirname(os.path.abspath(source.split(u"|")[0]))
    except Exception:
        folder = os.path.dirname(os.path.abspath(STORE.project_path() or os.getcwd()))
    return os.path.join(folder, u"%s.gpkg" % K.LANE_BASENAME)


def connect(cfg=None, out_path=None):
    """Build the lane lines and write them to a new layer."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"车道线连接器：生成车道线")

    layer, problem = points_layer(cfg)
    if problem:
        rep.error(problem)
        return rep

    points = READ.read_points_attrs(layer)
    if not points:
        rep.error(u"采集点图层「%s」里没有点。" % layer.name())
        return rep

    if cfg.flag("points_are_boundary"):
        return _connect_boundaries(cfg, rep, points, out_path)

    strict = cfg.flag("strict")
    try:
        result = LANE.build_lanes(points, strict=strict)
    except LANE.LaneError as exc:
        rep.error(u"%s" % (exc,))
        return rep

    issues = result.get("issues") or []
    for issue in issues:
        if issue["level"] == "error":
            rep.error(issue["message"])
        else:
            rep.warn(issue["message"])
    if rep.errors:
        rep.info(u"先修好上面的错误，再生成车道线（现在一个字也没写）。")
        return rep

    lines = result["lanes"]
    if not lines:
        rep.error(u"属性表里没有形成任何连线：检查 CHILD_ID / PARENT_ID 是否填了"
                  u"对方点的 NODE_ID。")
        return rep

    target = out_path or u"%s" % (cfg.get("lanes") or u"") or \
        default_out_path(cfg, layer)
    if os.path.splitext(target)[1].lower() not in (u".gpkg", u".shp"):
        target = os.path.splitext(target)[0] + u".gpkg"

    try:
        written = _write(target, lines, LAYERS.crs_of(layer))
    except Exception as exc:
        STORE.log_error(u"lane.connect", u"%s" % (exc,))
        rep.error(u"写不出车道线图层：%s" % (exc,))
        return rep

    rep.info(u"点 %d 个，连线 %d 条，生成车道线 %d 条，总长 %.1f m。"
             % (result["stats"]["n_nodes"], result["stats"]["n_edges"],
                len(lines), result["stats"]["total_len"]))
    rep.info(u"写入 %s（%d 个要素）" % (target, written))
    _show(target)
    rep.info(u"下一步：用「入栏规划器 → 建连接表」为这些车道建连接表，"
             u"然后填 OUT_IDS。")
    return rep


def _write(target, lines, crs):
    """One feature per lane, geometry from the chain's coordinates."""
    from osgeo import ogr
    fields = K.LANE_OUT_FIELDS
    is_gpkg = os.path.splitext(target)[1].lower() == u".gpkg"
    layer_name = os.path.splitext(os.path.basename(target))[0]
    driver = ogr.GetDriverByName(u"GPKG" if is_gpkg else u"ESRI Shapefile")
    if os.path.exists(target) and is_gpkg:
        source = driver.Open(target, 1)
        for i in range(source.GetLayerCount()):
            if source.GetLayerByIndex(i).GetName() == layer_name:
                source.DeleteLayer(i)
                break
        source = None
    if not is_gpkg and os.path.exists(target):
        try:
            os.remove(target)
        except Exception:
            pass
    ds = driver.CreateDataSource(u"%s" % (target,))
    if ds is None:
        raise RuntimeError(u"无法创建 %s" % target)
    srs = None
    try:
        from osgeo import osr
        wkt = crs.toWkt() if crs is not None and crs.isValid() else u""
        if wkt:
            srs = osr.SpatialReference()
            srs.ImportFromWkt(wkt)
            srs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    except Exception:
        srs = None
    out = ds.CreateLayer(layer_name, srs, ogr.wkbLineString)
    kinds = {u"TEXT": ogr.OFTString, u"INT": ogr.OFTInteger,
             u"DOUBLE": ogr.OFTReal}
    for name, kind, width in fields:
        definition = ogr.FieldDefn(u"%s" % (name,), kinds.get(kind, ogr.OFTString))
        if kind == u"TEXT" and width:
            definition.SetWidth(int(width))
        out.CreateField(definition)

    count = 0
    for lane in lines:
        coords = lane.get("coords") or []
        if len(coords) < 2:
            continue
        geometry = ogr.Geometry(ogr.wkbLineString)
        for x, y in coords:
            geometry.AddPoint_2D(float(x), float(y))
        feature = ogr.Feature(out.GetLayerDefn())
        feature.SetGeometry(geometry)
        for name, _kind, _width in fields:
            value = lane.get(name)
            if value is None:
                continue
            feature.SetField(u"%s" % (name,), value)
        if out.CreateFeature(feature) == 0:
            count += 1
        feature = None
    ds = None
    return count


def _show(target):
    """Put the new layer in the legend, once."""
    try:
        from qgis.core import QgsProject, QgsVectorLayer
        project = QgsProject.instance()
        for layer in project.mapLayers().values():
            if os.path.normcase(os.path.abspath(u"%s" % (layer.source() or u"",))) \
                    == os.path.normcase(os.path.abspath(target)):
                return layer
        name = os.path.splitext(os.path.basename(target))[0]
        uri = u"%s|layername=%s" % (target, name) if target.endswith(".gpkg") \
            else u"%s" % (target,)
        layer = QgsVectorLayer(uri, name, u"ogr")
        if layer.isValid():
            project.addMapLayer(layer)
            return layer
    except Exception:
        pass
    return None


def validate(cfg=None):
    """Dry run: report the problems without writing a single file."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"车道线连接器：校验属性")
    layer, problem = points_layer(cfg)
    if problem:
        rep.error(problem)
        return rep
    points = READ.read_points_attrs(layer)
    if not points:
        rep.error(u"采集点图层「%s」里没有点。" % layer.name())
        return rep

    try:
        result = LANE.build_lanes(points, strict=False)
    except LANE.LaneError as exc:
        rep.error(u"%s" % (exc,))
        return rep
    for issue in result.get("issues") or []:
        if issue["level"] == "error":
            rep.error(issue["message"])
        else:
            rep.warn(issue["message"])
    stats = result["stats"]
    rep.info(u"采集点「%s」：点 %d 个，连线 %d 条，将生成车道线 %d 条，"
             u"其中闭环 %d 条，总长 %.1f m。"
             % (layer.name(), stats["n_nodes"], stats["n_edges"],
                stats["n_lanes"],
                sum(1 for lane in result["lanes"] if lane.get("CLOSED")),
                stats["total_len"]))
    if not rep.errors:
        rep.info(u"属性没有问题，可以点「生成车道线」。")
    return rep


def settings_summary(cfg=None):
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"车道线连接器：设置")
    layer, problem = points_layer(cfg)
    if layer is None:
        rep.warn(problem)
    else:
        rep.info(u"采集点图层：%s（%s）"
                 % (layer.name(), LAYERS.layer_uri_name(layer)))
        rep.info(u"将写到：%s" % default_out_path(cfg, layer))
    rep.info(u"严格模式：%s（打开后任何警告都会中止生成）"
             % (u"开" if cfg.get("strict") else u"关"))
    return rep


def _connect_boundaries(cfg, rep, points, out_path):
    """The boundary-point flow: chains per BOUND_ID, then the midline of each aisle.

    Kept in one place and reported the same way as the centre-line flow, because the
    operator presses the same button either way and should not have to learn a second
    set of messages.
    """
    from . import boundary as BOUNDARY

    target = out_path or u"%s" % (cfg.get("lanes") or u"")
    if not target:
        layer, _problem = points_layer(cfg)
        target = default_out_path(cfg, layer)
    try:
        lanes, issues = BOUNDARY.write_lc(points, target)
    except BOUNDARY.BoundaryError as exc:
        rep.error(u"%s" % (exc,))
        return rep
    for message in issues:
        rep.warn(u"%s" % (message,))
    if not lanes:
        rep.error(u"没有推出任何中心线：检查 BOUND_ID / SIDE / LANE_NAME 是否填全，"
                  u"以及每条通道是否两侧都有边界。")
        return rep
    for lane in lanes:
        rep.info(u"通道 %-4s 中心线 %d 个点，长 %.1f m"
                 % (lane[u"LANE_NAME"], lane[u"N_NODES"], lane[u"LEN_M"]))
    rep.info(u"写入 %d 条中心线 -> %s（字段与中心线模式一致，下游不用改）"
             % (len(lanes), target))
    count, bound_target = getattr(BOUNDARY.write_lc, "last_boundaries", (0, u""))
    if count and bound_target:
        rep.info(u"边界线 %d 条 -> %s（采点连成的边界也留下来了，可单独核对）"
                 % (count, bound_target))
    rep.info(u"这些线是根据两侧边界推出来的，不是采点直接连出来的。")
    return rep
