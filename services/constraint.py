# -*- coding: utf-8 -*-
"""constraint -- the FE with a circular cushion on every sharp convex corner.

WHAT IT IS FOR
--------------
The planner's collision test uses the vehicle's oriented box, so a goal pose that
tucks right into a corner is "free" geometrically and still impossible to drive
into: the rig has to swing its tail through the corner. Adding a small circle at
each sharp corner turns that into a collision the search can see.

WHAT WAS PAID FOR, AND IS KEPT HERE
-----------------------------------
* **Metres.** The ArcMap version computed the radius in layer units and produced a
  "0.5 m" cushion that was 0.5 ft on a feet map. A non-metric CRS is refused now.
* **Only convex corners.** A cushion on a concave corner sits INSIDE the yard and
  eats the driving space -- it makes routes impossible, which reads as "the
  planner got worse".
* **Only corners whose cushion lies mostly OUTSIDE the ring.** A cushion centred on
  a corner of a hole has nothing protruding; the original measured 76 of 344
  cushions like that on the production layer.
* **Small.** 0.5 m measured flat from 0.5 to 1.0 m (same path, same clearance), so
  the small one is used: a bigger cushion costs reachable space and buys nothing.
* **Every sharp corner, including the ones on short edges.** The arc shrinks to
  45% of the shorter adjacent edge rather than being skipped; a whole small obstacle
  (a 0.87 m lamppost on the fence) came out as a sharp box when the old 1 m edge
  floor dropped its only corners. See MIN_EDGE_M.
"""
from __future__ import print_function

import math
import os

from ..core import convention as K
from ..qgisio import crs as CRS
from ..qgisio import layers as LAYERS
from ..qgisio import output as OUT
from ..qgisio import read as READ
from ..qgisio import write as WRITE
from . import plan as PLAN
from . import report as REPORT
from . import store as STORE

#: Cushion radius in metres. Measured flat from 0.5 to 1.0, so the small one.
CUSHION_M = 0.5

#: Only corners sharper (interior angle) than this get a cushion. A corner nearly
#: flat does not trap a trailer, and cushioning it eats the aisle.
#:
#: WAS 120. Raised to 150 after the operator pointed at a yard corner with a 144
#: degree interior angle and said "这个角没有圆形余量". They are right about the
#: physics: the tail swing is not zero at a 30-40 degree bend, only smaller, and the
#: layer is judged by eye against the fence, so a corner that LOOKS like a corner
#: must be rounded. Measured on the 52-face Mawanjika FE: 120 -> 150 costs 27 extra
#: cushions, +14 m2 of obstacle area on 486,455 m2 (+0.003%) and +672 vertices --
#: cheap enough that the operator's eye wins. ``cushion_sharp_deg`` overrides it.
SHARP_DEG = 150.0

#: How many circle vertices. 16 is smooth at this radius and keeps the ring count
#: (and therefore every collision test) cheap.
CIRCLE_SEGMENTS = 16

#: Two cushions closer than this are the SAME corner seen from two different
#: polygons. Adjacent yard blocks are separate features that share a vertex, and
#: the first version cushioned each one: 105 features produced 384 circles, many of
#: them drawn on top of each other (visible as pairs of overlapping rings).
#: 1.5 radius keeps a genuinely distinct corner, which is at least a body width
#: away, while collapsing the double ones.
DEDUPE_M = 1.5 * CUSHION_M

#: An optional "ignore edges shorter than this" filter. 0 (the default) means OFF:
#: the arc radius is already clamped to 45% of each adjacent edge, so a short edge
#: produces a proportionally small arc instead of being dropped.
#:
#: WAS 1.0, and that default was wrong in a way the operator found: a whole small
#: obstacle -- a 0.87 x 0.67 m head-lamppost on the yard fence, every one of its
#: edges below a metre -- came out as a sharp little box in the constraint layer,
#: because ALL of its 90 degree corners were "short edges". 11 of the 52 faces on
#: the Mawanjika FE were left with sharp corners that way (8 lampposts, 2 small
#: yards, the railway strip). The filter is still here for a map whose FE is full
#: of survey jitter, but it has to be asked for.
MIN_EDGE_M = 0.0

#: An arc whose radius comes out below this is invisible at any working zoom and
#: only adds vertices, so a corner that clamps down to it is left alone.
MIN_ARC_M = 0.05

CONSTRAINT_FIELDS = ((u"SOURCE", u"TEXT", 64),)


def _number(value, fallback, allow_zero=False):
    """A float from config, or the fallback.

    ``allow_zero`` exists because 0 is a MEANINGFUL value for the minimum edge
    length ("do not filter at all"), and the first version treated it as "unset"
    -- so the setting silently did nothing and the number of cushions never
    changed.
    """
    try:
        value = float(value)
    except (TypeError, ValueError):
        return fallback
    if value > 0.0:
        return value
    return 0.0 if (allow_zero and value == 0.0) else fallback


def _rings_of(layer):
    return READ.read_rings(layer)


def _signed_area(ring):
    total = 0.0
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        total += x1 * y2 - x2 * y1
    return total / 2.0


def _turn_deg(prev, cur, nxt):
    """Interior turn at ``cur``: >0 left, <0 right, magnitude in degrees."""
    a1 = math.atan2(cur[1] - prev[1], cur[0] - prev[0])
    a2 = math.atan2(nxt[1] - cur[1], nxt[0] - cur[0])
    delta = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))
    return math.degrees(delta)


def _sharp_corners(ring, ccw, min_edge_m=0.0, tiny=None, sharp_deg=SHARP_DEG):
    """[(x, y)] for corners sharper than ``sharp_deg``.

    A convex corner turns the SAME way as the ring's winding; a concave one turns
    the other way. For a CCW ring a convex corner is a left turn.

    ``min_edge_m`` drops corners on slivers: two 0.5 m circles 0.3 m apart are pure
    noise, and noise in the obstacle layer forbids aisles for no reason. It defaults
    to 0 (off) -- see MIN_EDGE_M for why the 1 m default was wrong.
    ``tiny`` is an optional one-element list that counts how many were dropped.
    """
    out = []
    n = len(ring)
    if n < 3:
        return out
    for i in range(n):
        prev = ring[(i - 1) % n]
        cur = ring[i]
        nxt = ring[(i + 1) % n]
        if min_edge_m:
            if math.hypot(cur[0] - prev[0], cur[1] - prev[1]) < min_edge_m or \
                    math.hypot(nxt[0] - cur[0], nxt[1] - cur[1]) < min_edge_m:
                if tiny is not None:
                    tiny[0] += 1
                continue
        turn = _turn_deg(prev, cur, nxt)
        convex = (turn > 0) if ccw else (turn < 0)
        if not convex:
            continue
        if abs(turn) < 180.0 - sharp_deg:
            continue
        out.append(cur)
    return out


def _distance_to_ring(point, ring):
    """Shortest distance from a point to a ring's edges (0 if it is on one)."""
    best = None
    n = len(ring)
    for i in range(n):
        ax, ay = ring[i]
        bx, by = ring[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        if l2 <= 0.0:
            continue
        t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / l2
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        dist = math.hypot(point[0] - (ax + t * dx), point[1] - (ay + t * dy))
        if best is None or dist < best:
            best = dist
    return best if best is not None else 0.0


def vertices_inside(rounded, original):
    """Vertices of the rounded ring that fell strictly INSIDE the original face.

    This is the requirement stated in one line: "把圆跟 FE 重叠的那段圆弧去掉".
    A vertex on the boundary is fine (that is a tangent point, A or B); a vertex
    strictly inside means a piece of the cushion was left overlapping the
    obstacle, which is exactly the redundant geometry the operator asked us not to
    produce.
    """
    bad = 0
    for point in rounded:
        if _point_in_ring(point, original) and \
                _distance_to_ring(point, original) > 1e-6:
            bad += 1
    return bad


def _unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length <= 0.0:
        return None, 0.0
    return (dx / length, dy / length), length


def _filled(rings):
    """A QgsGeometry for one part: outer ring minus its holes."""
    from qgis.core import QgsGeometry, QgsPointXY
    return QgsGeometry.fromPolygonXY(
        [[QgsPointXY(float(x), float(y)) for x, y in ring] for ring in rings])


#: A face is redundant when this fraction of it is covered by another face.
#: Not 1.0, because ``contains()`` answers False when the small face merely TOUCHES
#: the container's boundary -- and in the Wanhai data several 0.325 m2 squares sit
#: exactly on an edge of the block they are inside, so strict containment missed
#: them and they came back as a stray rectangle inside the face.
REDUNDANT_COVER = 0.995


def _drop_contained(parts, stats):
    """Remove parts that are (almost) entirely inside another part.

    The export carries small squares inside big blocks -- 0.325 m2 inside 13,000 m2.
    Hitting one is hitting the block, so they add nothing but cost, and they show up
    in the constraint layer as a stray rectangle inside a face.

    Coverage is measured by AREA, not by ``contains()``: a small face whose edge
    coincides with the container's boundary is inside it for any practical purpose
    but is not "contained" in the strict sense. The check uses the full geometry
    (outer minus holes), so a face standing inside another face's HOLE -- which is
    drivable, so the face is a real obstacle -- is kept.
    """
    geoms = [_filled(rings) for rings in parts]
    boxes = [g.boundingBox() if not g.isEmpty() else None for g in geoms]
    areas = [g.area() if not g.isEmpty() else 0.0 for g in geoms]
    keep = []
    touching = 0
    for i, part in enumerate(parts):
        if geoms[i].isEmpty():
            keep.append(part)
            continue
        redundant = False
        for j, other in enumerate(geoms):
            if i == j or other.isEmpty():
                continue
            if areas[j] <= areas[i] + 1e-9 or boxes[j] is None or boxes[i] is None:
                continue
            if not boxes[j].contains(boxes[i]):
                continue
            if other.contains(geoms[i]):
                redundant = True
                break
            covered = other.intersection(geoms[i]).area()
            if areas[i] > 0.0 and covered / areas[i] >= REDUNDANT_COVER:
                touching += 1
                redundant = True
                break
        if redundant:
            stats["dropped"] = stats.get("dropped", 0) + 1
        else:
            keep.append(part)
    stats["touching"] = touching
    return keep


def _leftover_redundant(rings_list):
    """Parts that are still covered by another part -- a self-check on the output."""
    geoms = [_filled(rings) for rings in rings_list]
    boxes = [None if g.isEmpty() else g.boundingBox() for g in geoms]
    areas = [0.0 if g.isEmpty() else g.area() for g in geoms]
    leftovers = 0
    for i, mine in enumerate(geoms):
        if mine.isEmpty() or areas[i] <= 0.0:
            continue
        for j, other in enumerate(geoms):
            if i == j or other.isEmpty() or areas[j] <= areas[i] + 1e-9:
                continue
            if boxes[j] is None or boxes[i] is None or not boxes[j].contains(boxes[i]):
                continue
            covered = other.intersection(mine).area()
            if covered / areas[i] >= REDUNDANT_COVER:
                leftovers += 1
                break
    return leftovers


def _coverage(parts):
    """``covered(point, skip_index)`` -- "another face already blocks this point?".

    Used to decide a corner that sits inside a DIFFERENT obstacle needs no cushion:
    the lobe would grow into space no vehicle can enter, so it changes no collision
    result and only adds vertices. The head-lamppost straddling the yard edge is
    the case that asked for it -- its two inside corners produced lobes inside the
    yard, and the operator wanted exactly two cushions, not four.

    Holes are drivable, so a point inside another face's HOLE is NOT covered: a
    post standing in a yard's hole is a real obstacle with real corners.
    """
    boxes = []
    for part in parts:
        outer = part[0]
        xs = [p[0] for p in outer]
        ys = [p[1] for p in outer]
        boxes.append((outer, list(part[1:]), (min(xs), min(ys), max(xs), max(ys))))

    def covered(point, skip_index=-1):
        x, y = point
        for index, (outer, holes, box) in enumerate(boxes):
            if index == skip_index:
                continue
            if x < box[0] or x > box[2] or y < box[1] or y > box[3]:
                continue
            if not _point_in_ring(point, outer):
                continue
            if any(_point_in_ring(point, hole) for hole in holes):
                continue
            return True
        return False
    return covered


def _cushion_ring(ring, radius, min_edge, ccw, stats, sharp_deg=SHARP_DEG,
                  covered=None):
    """The OUTER ring with every sharp convex corner replaced by a cushion arc.

    WHAT THIS REPLACES, AND WHY IT MATTERS
    --------------------------------------
    The first version copied the FE and dropped a separate circle on each corner.
    For collision that is the same union, but the LAYER still contained the sharp
    corner (in the copied polygon) with a circle sitting on top of it -- the
    operator looks at it and sees that the right angle inside the circle was never
    removed, which is exactly what they reported.

    Here the corner is actually cut out: the boundary runs along the incoming edge
    to A (radius r short of the vertex), around the OUTSIDE of the circle to B, and
    on along the outgoing edge. One ring, no vertex left at the corner, and the
    shape is the union of the polygon with the disc -- the same collision result as
    the cushions, drawn as one geometry.

    The arc goes the LONG way round (2*pi minus the exterior angle) because that is
    the part of the disc outside the polygon. The short way would be a fillet,
    which CUTS the corner off and lets the rig clip it.

    SHORT EDGES SHRINK THE ARC, THEY DO NOT CANCEL IT. ``r`` is clamped to 45% of
    each adjacent edge, so two neighbouring arcs can never eat each other along an
    edge; a corner on a 0.4 m edge therefore gets a 0.18 m arc instead of nothing.
    That is what makes a small obstacle (a head-lamppost) come out rounded instead
    of as a sharp box. ``min_edge`` stays as an explicit filter for jittery survey
    data; only an arc below MIN_ARC_M is skipped outright.

    A CORNER THAT SITS INSIDE ANOTHER OBSTACLE GETS NO CUSHION. ``covered(point)``
    answers "is this point already blocked by a different face?". The head-lamppost
    straddles the yard edge: its two inside corners grew lobes INTO the yard, in
    space no vehicle can occupy anyway -- the operator drew exactly two of them by
    hand to show what they wanted. Both the corner and the lobe's apex must be
    covered, so a lobe that pokes out into free space is still built.
    """
    n = len(ring)
    if n < 3 or radius <= 0.0:
        return list(ring)

    out = []
    for i in range(n):
        prev = ring[(i - 1) % n]
        cur = ring[i]
        nxt = ring[(i + 1) % n]
        u1, len1 = _unit(cur, prev)
        u2, len2 = _unit(cur, nxt)
        if u1 is None or u2 is None:
            out.append(cur)
            continue
        turn = _turn_deg(prev, cur, nxt)
        convex = (turn > 0) if ccw else (turn < 0)
        if not convex or abs(turn) <= 180.0 - sharp_deg:
            out.append(cur)
            continue
        if min_edge and (len1 < min_edge or len2 < min_edge):
            stats["tiny"] = stats.get("tiny", 0) + 1
            out.append(cur)
            continue

        # never eat more than 45% of an edge, or two corners overlap
        r = min(radius, 0.45 * len1, 0.45 * len2)
        if r < MIN_ARC_M:
            stats["tiny"] = stats.get("tiny", 0) + 1
            out.append(cur)
            continue
        if r < radius - 1e-9:
            stats["shrunk"] = stats.get("shrunk", 0) + 1

        a = (cur[0] + u1[0] * r, cur[1] + u1[1] * r)
        b = (cur[0] + u2[0] * r, cur[1] + u2[1] * r)
        angle_a = math.atan2(a[1] - cur[1], a[0] - cur[0])
        angle_b = math.atan2(b[1] - cur[1], b[0] - cur[0])
        if ccw:
            sweep = (angle_b - angle_a) % (2.0 * math.pi)
        else:
            sweep = -((angle_a - angle_b) % (2.0 * math.pi))
        steps = max(3, int(abs(sweep) / (2.0 * math.pi) * CIRCLE_SEGMENTS * 2) + 1)

        if covered is not None:
            middle = angle_a + sweep / 2.0
            apex = (cur[0] + r * math.cos(middle),
                    cur[1] + r * math.sin(middle))
            if covered(cur) and covered(apex):
                stats["buried"] = stats.get("buried", 0) + 1
                out.append(cur)
                continue

        out.append(a)
        for step in range(1, steps):
            angle = angle_a + sweep * step / float(steps)
            out.append((cur[0] + r * math.cos(angle),
                        cur[1] + r * math.sin(angle)))
        out.append(b)
        stats["corners"] = stats.get("corners", 0) + 1
    return out


def _circle(cx, cy, radius, segments=None):
    n = segments or CIRCLE_SEGMENTS
    return [(cx + radius * math.cos(2.0 * math.pi * i / n),
             cy + radius * math.sin(2.0 * math.pi * i / n)) for i in range(n)]


def _mostly_outside(circle, ring):
    """True when most of the cushion's vertices fall outside the FE ring."""
    inside = 0
    for point in circle:
        if _point_in_ring(point, ring):
            inside += 1
    return inside * 2 < len(circle)


def _point_in_ring(point, ring):
    """Ray casting. Used only to decide whether a cushion protrudes."""
    x, y = point
    n = len(ring)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > y) != (yj > y)) and \
                (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def build(cfg=None, out_path=None, set_as_fe=True):
    """Write the constraint layer and report what it did.

    OUTER RINGS ONLY, and the corner is REPLACED, not decorated. A hole's corner is
    a concave corner of the polygon: a cushion there sits in the drivable area and
    eats the aisle. And a circle parked on top of a copied polygon leaves the sharp
    right angle inside the circle -- the operator sees that immediately, and they
    are right: the layer is supposed to be the FE with its corners rounded.

    So the default (``cushion_style`` = "union") emits ONE polygon per FE polygon,
    with each sharp convex corner cut out and an arc inserted. ``"disc"`` keeps the
    old separate-circle behaviour for anyone who wants to delete cushions
    individually.

    ``set_as_fe`` points the project's FE at the new layer, which is what the
    ArcMap button did. The report says so, because silently swapping the obstacle
    layer must never be quiet.
    """
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"约束层")

    rings, fe_layer, problem = PLAN.obstacles(cfg)
    if problem:
        rep.error(problem)
        return rep
    crs = LAYERS.crs_of(fe_layer)
    if not CRS.is_metric(crs):
        rep.error(u"FE 的坐标系不是米制，垫圆半径会算错。先把工程坐标系统一成本地米制。")
        return rep

    radius = _number(cfg.get("cushion_m"), CUSHION_M)
    min_edge = _number(cfg.get("cushion_min_edge_m"), MIN_EDGE_M, allow_zero=True)
    sharp_deg = _number(cfg.get("cushion_sharp_deg"), SHARP_DEG)
    holes_too = cfg.flag("cushion_holes")
    style = (u"%s" % (cfg.get("cushion_style") or u"union")).strip().lower()

    # Building ON TOP of a previous constraint layer must not compound. A disc
    # layer can be undone (its SOURCE='fe' rows are the original rings); a union
    # layer cannot, because the original corner no longer exists anywhere in it.
    names = set((u"%s" % (f.name(),)).upper() for f in fe_layer.fields())
    parts = []
    recovered = False
    if u"SOURCE" in names:
        source_index = fe_layer.fields().lookupField(u"SOURCE")
        kinds = set()
        for feature in fe_layer.getFeatures():
            kinds.add((u"%s" % (feature[source_index],)).strip().lower())
            value = (u"%s" % (feature[source_index],)).strip().lower()
            if value == u"fe":
                rings_of_feature = READ._rings(feature.geometry())
                if rings_of_feature:
                    parts.append(rings_of_feature)
        if u"fe" in kinds:
            recovered = True
        elif u"constraint" in kinds:
            rep.error(u"输入的 FE 已经是约束层（外环已经改成圆角），原始尖角不在里面了。"
                      u"请把设置里的 FE 指回原始围栏，再点「约束层」。")
            return rep
    if not parts:
        parts = READ.read_polygon_parts(fe_layer)
    if not parts:
        rep.error(u"FE 里没有多边形。")
        return rep
    if recovered:
        rep.info(u"输入的 FE 是上一版「圆 + 面」约束层：已取回 SOURCE=fe 的原始围栏重算。")

    input_count = len(parts)
    if cfg.flag("drop_contained"):
        _dropped_stats = {}
        parts = _drop_contained(parts, _dropped_stats)
        dropped = _dropped_stats.get("dropped", 0)
        touching = _dropped_stats.get("touching", 0)
    else:
        dropped = 0
        touching = 0

    path = out_path or _default_path(cfg, fe_layer)
    layer, _created = OUT.ensure_layer(path, _layer_name(path), u"polygon",
                                       CONSTRAINT_FIELDS, crs)

    WRITE.delete_by_value(layer, u"SOURCE", [u"fe", u"cushion", u"constraint"])
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    features = []
    names = layer.fields().names()
    holes_kept = 0
    stats = {}
    written = []          # ring lists actually written, for the self-check
    placed = []           # disc style only: where cushions already are
    coverage = _coverage(parts)

    for index, part in enumerate(parts):
        outer = part[0]
        holes = part[1:] if not holes_too else []
        ccw = _signed_area(outer) > 0.0
        if style == u"disc":
            _append_disc_style(features, layer, outer, ccw, radius, min_edge,
                               stats, placed, sharp_deg,
                               covered=lambda point: coverage(point, index))
            continue
        rounded = _cushion_ring(outer, radius, min_edge, ccw, stats, sharp_deg,
                                covered=lambda point: coverage(point, index))
        inside = vertices_inside(rounded, outer)
        if inside:
            stats["inside"] = stats.get("inside", 0) + inside
        rings_out = [rounded] + list(holes)
        written.append(rings_out)
        holes_kept += len(holes)
        geometry = QgsGeometry.fromPolygonXY(
            [[QgsPointXY(float(x), float(y)) for x, y in ring]
             for ring in rings_out])
        feature = QgsFeature(layer.fields())
        feature.setGeometry(geometry)
        if u"SOURCE" in names:
            feature[u"SOURCE"] = u"constraint"
        features.append(feature)

    if features:
        layer.dataProvider().addFeatures(features)
        layer.updateExtents()
    OUT.add_to_project(layer)

    corners = stats.get("corners", 0)
    tiny = stats.get("tiny", 0)
    rep.info(u"输入 %d 个面（%s；FE 来源：%s）。"
             % (input_count, os.path.basename(fe_layer.source() or u""),
                PLAN.fe_origin(cfg, fe_layer)))
    if dropped:
        rep.info(u"跳过 %d 个冗余面（被别的面覆盖 ≥%.1f%%，撞它本来就已经撞到那个面，"
                 u"碰撞结果不变）；其中 %d 个是边界相接、只能按面积判定的。"
                 % (dropped, REDUNDANT_COVER * 100.0, touching))
    if style == u"disc":
        rep.info(u"%d 个面；垫圆 %d 个；短边/未凸出跳过 %d 个。共 %d 个多边形 -> %s"
                 % (len(parts), corners, tiny, len(features),
                    os.path.basename(path)))
    else:
        shrunk = stats.get("shrunk", 0)
        buried = stats.get("buried", 0)
        rep.info(u"%d 个面：外环改成圆角（%d 个角，半径 %.2f m，只做内角 < %.0f° "
                 u"的凸角），内环 %s（%d 条）。"
                 % (len(parts), corners, radius, sharp_deg,
                    u"也做了" if holes_too else u"保持原样", holes_kept))
        rep.info(u"其中 %d 个角因为相邻边短，弧半径按边长 45%% 缩小后再画（不是跳过）。"
                 u"只有弧半径 < %.2f m 的 %d 个角、以及凹角才不动。"
                 u"输出 %d 个多边形（与 FE 同数，角是真的被换成圆弧了）-> %s"
                 % (shrunk, MIN_ARC_M, tiny, len(features),
                    os.path.basename(path)))
        if buried:
            rep.info(u"另有 %d 个角落在别的障碍面里面（比如灯柱压在堆场边上），"
                     u"那里本来就不能行车，不做圆角 —— 加了也不改变可行驶区域。" % buried)
        if min_edge:
            rep.info(u"注意：设置里开了「短于 %.1f m 的边不做圆角」过滤，"
                     u"这类角会保持尖角。" % min_edge)
        inside = stats.get("inside", 0)
        if inside:
            rep.error(u"自检失败：有 %d 个圆角顶点落在原面内部 —— "
                      u"与 FE 重叠的弧段没有被去掉。" % inside)
        else:
            rep.info(u"自检：圆角顶点全部落在原面之外或边界上，"
                     u"与 FE 重叠的弧段已并入边界（没有多出来的圆）。")
        leftover = _leftover_redundant(written)
        if leftover:
            rep.warn(u"自检：输出里还有 %d 个面被别的面覆盖 ≥%.1f%%，"
                     u"说明冗余判定漏了它们（图上会看到多余的矩形）。"
                     % (leftover, REDUNDANT_COVER * 100.0))
        else:
            rep.info(u"自检：输出里没有任何一个面被别的面覆盖，图层里不会有"
                     u"“面中面”的方框。")
    if set_as_fe:
        cfg.set("fe", path)
        STORE.save_config(cfg)
        rep.info(u"已把本工程的 FE 指向约束层；想还原就把设置里的 FE 改回原来的图层。")
    return rep


def _append_disc_style(features, layer, outer, ccw, radius, min_edge, stats,
                       placed=None, sharp_deg=SHARP_DEG, covered=None):
    """The old behaviour: one feature per circle, on top of a copied polygon."""
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    names = layer.fields().names()

    def _add(ring, source):
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolygonXY(
            [[QgsPointXY(float(x), float(y)) for x, y in ring]]))
        if u"SOURCE" in names:
            feature[u"SOURCE"] = source
        features.append(feature)

    placed = placed if placed is not None else []
    _add(outer, u"fe")
    dedupe = 1.5 * radius
    for corner in _sharp_corners(outer, ccw, min_edge_m=min_edge, tiny=[0],
                                 sharp_deg=sharp_deg):
        if covered is not None and covered(corner):
            stats["buried"] = stats.get("buried", 0) + 1
            continue
        if any((corner[0] - px) ** 2 + (corner[1] - py) ** 2 < dedupe ** 2
               for px, py in placed):
            stats["dupes"] = stats.get("dupes", 0) + 1
            continue
        circle = _circle(corner[0], corner[1], radius)
        if _mostly_outside(circle, outer):
            placed.append(corner)
            _add(circle, u"cushion")
            stats["corners"] = stats.get("corners", 0) + 1


def _default_path(cfg, fe_layer):
    out = u"%s" % (cfg.get("out") or u"")
    folder = os.path.dirname(os.path.abspath(out)) if out else \
        (STORE.project_path() and os.path.dirname(
            os.path.abspath(STORE.project_path()))) or os.getcwd()
    return os.path.join(folder, u"constraint.gpkg")


def target_path(cfg):
    """Where this project's constraint layer will be written.

    The dialog shows it before the operator presses OK -- "which file did that go
    into" is otherwise only answerable from the report afterwards.
    """
    return _default_path(cfg, None)


def looks_like_constraint(cfg):
    """(True, layer name) when the project's FE is already a rounded layer.

    The dialog warns BEFORE OK, because the build refuses such an input ("原始尖角
    已经不在里面了") and that message otherwise arrives after the click, when the
    operator has already committed to the action.

    Never raises: an unreachable FE or a layer without SOURCE is the build's
    business, and a pre-check that throws would take the dialog down with it.
    """
    try:
        layer, _problem = PLAN.fe_layer(cfg)
    except Exception:                                  # noqa: BLE001
        return False, u""
    if layer is None:
        return False, u""
    try:
        keys = set((u"%s" % (f.name(),)).upper() for f in layer.fields())
        if u"SOURCE" not in keys:
            return False, layer.name()
        index = layer.fields().lookupField(u"SOURCE")
        for feature in layer.getFeatures():
            if (u"%s" % (feature[index],)).strip().lower() == u"constraint":
                return True, layer.name()
    except Exception:                                  # noqa: BLE001
        return False, layer.name()
    return False, layer.name()


def _layer_name(path):
    return os.path.splitext(os.path.basename(u"%s" % (path,)))[0]
