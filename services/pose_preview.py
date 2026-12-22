# -*- coding: utf-8 -*-
"""位姿预检: draw the RIG at every group's start and goal, and say what it hits.

WHY THIS EXISTS
---------------
"规划失败：终点位姿撞障碍" cannot be acted on from a report alone. The goal point
may be two metres from the nearest fence and the plan still refuses, because the
check collides the whole rig -- a 6.37 m tractor and a 14.14 m trailer -- and at
that heading the body sweeps into something. From a message the operator cannot
tell whether they drew the pose wrong or the planner is wrong, and that is exactly
the question this tool answers: it draws both boxes where they were drawn, colours
each one red or green, and names the ring that was hit.

THE GEOMETRY IS COPIED FROM THE DLL, DELIBERATELY
-------------------------------------------------
Boxes are built from the same PlannerParams constants the planner uses
(``planner_core.h``: tractorOBB / trailerOBB / trailerAligned / trailerAtHeading).
A preview that drew a *slightly* different box would be worse than no preview: it
would disagree with the planner and send the operator looking for a bug in their
drawing. Every number below carries the C++ line it mirrors.

The goal's trailer is ALWAYS aligned, because that is what the planner does
(``const Trailer gTrailer = trailerAligned(goal, P)``): a goal fold is not part of
the goal test, so drawing a folded trailer there would be a lie.
"""
from __future__ import print_function

import math
import os

from ..core import convention as K
from . import report as REPORT
from . import store as STORE

#: Mirror of PlannerParams (planner_core.h) for the TRUCK. Lengths in metres.
#: A reach stacker is a single body, so the trailer pair below simply is not used --
#: the preview only draws the bodies the selected machine actually has. Showing a
#: trailer for a rear-steered single body is not a cosmetic bug: it reports collisions
#: against a body that does not exist.
TRACTOR = {
    "length": 6.369,
    "width": 2.80,
    "rear_to_rear_axis": 0.932,
    "length_safety": 0.20,
    "width_safety": 0.20,
}
TRAILER = {
    "length": 14.136,
    "width": 2.72,
    "rear_to_rear_axis": 3.45,
    "length_safety": 0.20,
    "width_safety": 0.20,
}
D1 = 0.459      # saddle offset, tractor rear axle -> hinge
L1 = 9.83       # hinge -> trailer rear axle

#: Field names of the preview layer. Short on purpose: it may be written to a
#: shapefile, where names are limited to ten characters.
PREVIEW_FIELDS = (
    (u"GROUP_NO", u"INTEGER", 0),
    (u"WHICH", u"TEXT", 12),      # 起点 / 终点
    (u"BODY", u"TEXT", 12),       # 车头 / 挂车
    (u"COLLIDES", u"INTEGER", 0),
    (u"OVERLAP", u"REAL", 0),     # m2 of the box inside the FE
    (u"FOLD_DEG", u"REAL", 0),    # articulation angle at that pose
)


def tractor_box(pose, params=None):
    """Four corners of the tractor OBB. Mirrors tractorOBB + obbCorners.

    ``params`` is the selected machine's profile. The constants below are the truck's
    own numbers, so the preview cannot drift away from the planner when those numbers
    are edited in one place only -- which is exactly what "6.37 m tractor" hardcoded
    in two files means in practice.
    """
    src = params or TRACTOR
    length = float(src.get("length", TRACTOR["length"]))
    width = float(src.get("width", TRACTOR["width"]))
    rear_axle = float(src.get("rear_axle_to_rear", TRACTOR["rear_to_rear_axis"]))
    length_safety = float(src.get("safety", TRACTOR["length_safety"]))
    width_safety = float(src.get("safety", TRACTOR["width_safety"]))
    front = length - rear_axle + length_safety
    rear = rear_axle + length_safety
    half_width = width * 0.5 + width_safety
    return _corners(pose, front, rear, half_width)


def trailer_pose(pose, trailer_phi=None, params=None):
    """The trailer's centre pose. Mirrors trailerAligned / trailerAtHeading."""
    src = params or {}
    d1 = float(src.get("trailer_hinge_offset", D1))
    hinge_x = pose[0] + d1 * math.cos(pose[2])
    hinge_y = pose[1] + d1 * math.sin(pose[2])
    phi = pose[2] if trailer_phi is None else float(trailer_phi)
    l1 = float(src.get("trailer_hinge_to_axle", L1))
    return (hinge_x - l1 * math.cos(phi), hinge_y - l1 * math.sin(phi), phi)


def trailer_box(pose, trailer_phi=None, params=None):
    """Four corners of the trailer OBB. Mirrors trailerOBB + obbCorners."""
    src = params or {}
    truck = params or TRAILER
    length = float(truck.get("trailer_length", TRAILER["length"]))
    width = float(truck.get("trailer_width", TRAILER["width"]))
    rear_axle = float(truck.get("trailer_rear_axle_to_rear",
                                TRAILER["rear_to_rear_axis"]))
    length_safety = float(truck.get("safety", TRAILER["length_safety"]))
    width_safety = float(truck.get("safety", TRAILER["width_safety"]))
    front = length - rear_axle + length_safety
    rear = rear_axle + length_safety
    half_width = width * 0.5 + width_safety
    return _corners(trailer_pose(pose, trailer_phi, params), front, rear, half_width)


def _corners(pose, front, rear, half_width):
    lx = (front, front, -rear, -rear)
    ly = (half_width, -half_width, -half_width, half_width)
    ct = math.cos(pose[2])
    st = math.sin(pose[2])
    return [(pose[0] + lx[i] * ct - ly[i] * st,
             pose[1] + lx[i] * st + ly[i] * ct) for i in range(4)]


def fold_deg(pose, trailer_phi):
    """Articulation angle, in degrees. Mirrors articulationAngle."""
    if trailer_phi is None:
        return 0.0
    diff = (float(trailer_phi) - pose[2] + math.pi) % (2.0 * math.pi) - math.pi
    return abs(math.degrees(diff))


def _geometry(corners):
    from qgis.core import QgsGeometry, QgsPointXY
    return QgsGeometry.fromPolygonXY(
        [[QgsPointXY(float(x), float(y)) for x, y in corners]])


def _overlap(box, rings):
    """(m2 of the box inside the FE, index of the ring it hits most)."""
    from qgis.core import QgsGeometry, QgsPointXY
    total = 0.0
    worst = None
    worst_area = 0.0
    for index, ring in enumerate(rings):
        fence = QgsGeometry.fromPolygonXY(
            [[QgsPointXY(float(x), float(y)) for x, y in ring]])
        if not box.intersects(fence):
            continue
        island = box.intersection(fence)
        if island.isEmpty():
            continue
        area = island.area()
        total += area
        if area > worst_area:
            worst_area = area
            worst = index
    return total, worst


#: Tag on the preview layer so it can be found again. Memory layers have no useful
#: source string, and matching on the LAYER NAME would break the moment the
#: operator renames it -- or the moment two previews exist because every click
#: added another one.
LAYER_NAME = u"位姿预检"
_TAG = u"port_planner_preview"


def _find_layer():
    from qgis.core import QgsProject
    for layer in QgsProject.instance().mapLayers().values():
        if layer.customProperty(_TAG):
            return layer
    return None


def _new_layer(crs):
    from qgis.core import QgsVectorLayer
    layer = QgsVectorLayer(
        u"Polygon?crs=%s&field=GROUP_NO:integer&field=WHICH:string(12)"
        u"&field=BODY:string(12)&field=COLLIDES:integer"
        u"&field=OVERLAP:double&field=FOLD_DEG:double"
        % crs.authid(), LAYER_NAME, u"memory")
    layer.setCustomProperty(_TAG, True)
    return layer if layer.isValid() else None


def _style(layer):
    """Red = collides, green = clear, so it reads at a glance."""
    from qgis.core import (QgsCategorizedSymbolRenderer, QgsRendererCategory,
                           QgsSymbol)
    from qgis.PyQt.QtGui import QColor
    red = QgsSymbol.defaultSymbol(layer.geometryType())
    red.setColor(QColor(220, 60, 60, 110))
    green = QgsSymbol.defaultSymbol(layer.geometryType())
    green.setColor(QColor(60, 180, 90, 90))
    layer.setRenderer(QgsCategorizedSymbolRenderer(
        u"COLLIDES",
        [QgsRendererCategory(0, green, u"放得下"),
         QgsRendererCategory(1, red, u"撞障碍")]))


def _fill(layer, groups, rings, rep=None):
    """(feature count, colliding count) for these groups. Clears the layer first."""
    from qgis.core import QgsFeature

    layer.dataProvider().truncate()
    features = []
    bad = 0
    for group in groups:
        group_no = int(group.get("group_no") or 0)
        poses = [(u"起点", group.get("start"), group.get("trailer_phi")),
                 (u"终点", group.get("end"), None)]
        for which, pose, tphi in poses:
            if not pose or len(pose) < 3:
                continue
            # The bodies the SELECTED machine has. A reach stacker is one rigid
            # body: drawing a trailer for it reported collisions against a body that
            # does not exist (and a fold angle that means nothing).
            for body, corners in _boxes_for(pose, tphi):
                box = _geometry(corners)
                overlap, ring_index = _overlap(box, rings)
                collides = 1 if overlap > 1e-9 else 0
                if collides:
                    bad += 1
                feature = QgsFeature(layer.fields())
                feature.setGeometry(box)
                feature[u"GROUP_NO"] = group_no
                feature[u"WHICH"] = which
                feature[u"BODY"] = body
                feature[u"COLLIDES"] = collides
                feature[u"OVERLAP"] = round(overlap, 3)
                feature[u"FOLD_DEG"] = round(fold_deg(pose, tphi), 2)
                features.append(feature)
                if collides and rep is not None:
                    _explain(rep, group_no, which, body, pose, rings, overlap,
                             ring_index, tphi)
    if features:
        layer.dataProvider().addFeatures(features)
        layer.updateExtents()
    return len(features), bad


def _explain(rep, group_no, which, body, pose, rings, overlap, ring_index, tphi):
    from . import plan as PLAN
    _count, nearest = PLAN.explain_collision(pose, rings)
    ring_text = (u"，主要压在环 #%d" % ring_index) if ring_index is not None else u""
    rep.warn(u"组 %d %s的%s撞了：点位离最近环边 %.2f m，"
             u"但车体有 %.2f m² 落在障碍里%s。"
             % (group_no, K.text(which), body,
                nearest if nearest is not None else 0.0, overlap, ring_text))
    if body == u"挂车" and tphi is not None:
        rep.warn(u"  这一组的挂车朝向是 %.1f°，折角 %.1f°（上限 72°）。"
                 % (math.degrees(tphi), fold_deg(pose, tphi)))


def refresh(cfg=None, groups=None):
    """Redraw the existing preview from the current ledger, silently.

    The preview is a VIEW of the group queue: delete a group and its boxes must go
    with it. Leaving them behind is worse than not drawing them -- the operator
    deletes a pose, sees the red box still there, and stops believing the tool.
    Returns None when no preview layer is open (nothing to refresh).
    """
    layer = _find_layer()
    if layer is None:
        return None
    # The same refusal check() makes, made HERE too: this refresh runs silently
    # after every 画组, and without it a project in degrees (the GeoJSON export,
    # EPSG:4326) got its vehicle drawn in METRES on lon/lat coordinates -- a
    # 14.20 m trailer became 14.20 degrees, some 1600 km of pink across the
    # canvas. Empty the layer instead of drawing a picture that means nothing.
    from ..qgisio import crs as CRS
    if CRS.project_crs_problem():
        try:
            layer.dataProvider().truncate()
            layer.triggerRepaint()
        except Exception:                              # noqa: BLE001
            pass
        return None
    from . import plan as PLAN
    cfg = cfg or STORE.config()
    rings, _fe, problem = PLAN.obstacles(cfg)
    if problem:
        return None
    if groups is None:
        groups = STORE.ledger(cfg).load()
    count, bad = _fill(layer, groups, rings)
    layer.triggerRepaint()
    return {"boxes": count, "collides": bad, "groups": len(groups)}


def check(cfg=None, groups=None):
    """Build (or rebuild) the preview layer and its report. Returns (report, layer)."""
    from qgis.core import QgsProject
    from ..qgisio import crs as CRS
    from . import plan as PLAN

    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"位姿预检")

    rings, fe, problem = PLAN.obstacles(cfg)
    if problem:
        rep.error(problem)
        return rep, None
    problem_crs = CRS.project_crs_problem()
    if problem_crs:
        rep.error(problem_crs)
        return rep, None

    if groups is None:
        groups = STORE.ledger(cfg).load()
    if not groups:
        layer = _find_layer()
        if layer is not None:
            layer.dataProvider().truncate()
            layer.triggerRepaint()
        rep.info(u"组队列是空的，位姿预检图层已清空。先画组。")
        return rep, layer

    crs = QgsProject.instance().crs()
    layer = _find_layer()
    if layer is None or not layer.isValid():
        layer = _new_layer(crs)
        if layer is None:
            rep.error(u"无法创建预览图层。")
            return rep, None
        QgsProject.instance().addMapLayer(layer)

    boxes, bad = _fill(layer, groups, rings, rep=rep)
    _style(layer)
    layer.triggerRepaint()

    # The line was hardcoded to the truck, so a reach-stacker check reported
    # "车头 7.48 m + 挂车 14.14 m" while it had actually tested one 11.5 m body --
    # the numbers and the test disagreed, which is worse than either being wrong.
    from ..core import vehicle as VEHICLE
    params = VEHICLE.get(cfg)
    if params.get("envelope_length"):
        shape = u"车身包络 %.2f × %.2f m" % (params["envelope_length"],
                                            params["envelope_width"])
    elif params.get("model") == u"rear_steer":
        shape = u"车身 %.2f × %.2f m" % (params["length"], params["width"])
    else:
        # The MACHINE's own lengths: the truck_adani profile is 6.09 + 14.20,
        # not the 7.48 + 14.14 of the default truck the text used to print.
        shape = u"车头 %.2f m + 挂车 %.2f m" % (
            params.get("length", TRACTOR["length"]),
            params.get("trailer_length", TRAILER["length"]))
    rep.info(u"%d 组 / %d 个车体框（%s），其中 %d 个撞障碍。"
             % (len(groups), boxes, shape, bad))
    if not bad:
        rep.info(u"所有位姿的整车都放得下 —— 那规划失败就不是画图的问题，"
                 u"是搜索/预算的问题（看 Run 报告里的 code：3 = 已证明无解，"
                 u"5 = 预算耗尽）。")
    else:
        rep.info(u"红色框就是画错/放不下的位姿。挪一下起点或终点再画一次，"
                 u"或用「位姿预检」反复看，直到全变绿。")
    return rep, layer


def body_box(pose, params):
    """Corners of a single rigid body (rear-steered or flatbed machine)."""
    if params.get("envelope_length"):
        # The flatbed is PADDED as an envelope (15.50 x 3.15) and centred on the pose,
        # so its box is the half-envelope on every side. Building it from length plus a
        # rear offset would pad the tail twice and leave the nose unpadded.
        half_len = float(params["envelope_length"]) * 0.5
        half_width = float(params.get("half_width")
                           or params["width"] * 0.5)
        front = rear = half_len
    else:
        rear = params.get("rear_overhang", params["length"] / 2.0) + params["safety"]
        front = max(params["length"] - rear, 0.1)
        half_width = params["width"] * 0.5 + params["safety"]
    x, y, phi = pose
    cos_p, sin_p = math.cos(phi), math.sin(phi)
    corners = []
    for forward, side in ((front, -half_width), (front, half_width),
                          (-rear, half_width), (-rear, -half_width)):
        corners.append((x + forward * cos_p - side * sin_p,
                        y + forward * sin_p + side * cos_p))
    return corners


def _boxes_for(pose, trailer_phi=None):
    """[(body name, corners)] for the SELECTED machine.

    A reach stacker is one rigid body. Drawing a trailer for it -- which the preview
    did -- reports collisions against a body the machine does not have, and a fold
    angle that means nothing.
    """
    from ..core import vehicle as VEHICLE

    try:
        cfg = STORE.config()
    except Exception:                                  # noqa: BLE001
        cfg = None
    params = VEHICLE.get(cfg) if cfg is not None else VEHICLE.VEHICLES[VEHICLE.TRUCK]
    if params.get("model") != u"tractor_trailer":
        return [(u"车身", body_box(pose, params))]
    return [(u"车头", tractor_box(pose, params)),
            (u"挂车", trailer_box(pose, trailer_phi, params))]
