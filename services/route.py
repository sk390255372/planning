# -*- coding: utf-8 -*-
"""route -- build a corridor by routing along the lane network.

WHY A STRAIGHT LINE IS THE WRONG DEFAULT
----------------------------------------
建走廊 could only produce ``start -> end`` as a straight line, and the measurement
on real data shows both halves of the problem at once:

    nodes 7,913,922 -> 265,363   (pruned 97%)
    code  0 -> 3                (and the solution was cut away)

The band pruned almost everything and destroyed the answer, because a straight line
through a yard goes through containers. What the corridor has to follow is the
DRIVABLE network, and this project already has one: the LC layer, 1030 centre lines.

So a corridor is routed: snap the two poses onto the lane network, Dijkstra along it,
and the corridor is the chain of lanes between them plus a stub at each end. It is
"good" in the sense the ArcMap build meant: derived from the map, not a sketch.

GEOMETRY, NOT ATTRIBUTE LINKAGE
-------------------------------
Lanes are joined by their ENDPOINTS (within a tolerance), not by sLaneID / eLaneID.
Those export fields are not documented anywhere verifiable, and a wrong guess about
which one means "successor" would route through the yard's walls in silence.
Endpoints that touch are unambiguous.

WHEN ROUTING FAILS, SAY WHY
---------------------------
"建走廊 still gives me a straight line" is impossible to answer from the output, so
``route_ex`` returns a reason -- no network, a distant snap, or a disconnected graph
-- and 建走廊 prints it per group.
"""
from __future__ import print_function

import heapq
import math

from ..qgisio import layers as LAYERS
from ..qgisio import read as READ

#: Lane endpoints this close are the same junction.
#:
#: 0.5 m (the rounding a GIS export does) was too tight for a real HD map: lanes are
#: trimmed half a metre short at an intersection, so the graph came apart into
#: dozens of components and half the groups could not be routed. 2.0 m still cannot
#: join two parallel lanes (they are a lane width, ~3.5 m, apart).
JOIN_M = 2.0

#: A route longer than this is not a corridor for one manoeuvre.
MAX_ROUTE_M = 3000.0

#: Layers that are NOT the lane network. LC_LEFT / LC_RIGHT are offset copies of the
#: centre lines: a corridor routed along one sits a lane width to the side, half
#: inside the stacks. The operator's rule is simply "load LC".
_NOT_A_LANE = (u"BOUNDARY", u"SIWEI", u"OFFSET", u"EDGE", u"BOUND_",
               u"LEFT", u"RIGHT")


def _key(point):
    return (round(point[0] / JOIN_M), round(point[1] / JOIN_M))


def _segments(lanes):
    """[(ax, ay, bx, by, code, along_from_start, total_len, start_key, end_key)].

    ``along_from_start`` is how far into the lane this segment begins, so a
    projection onto it gives a distance from either end.
    """
    out = []
    for code, lane in (lanes or {}).items():
        pts = lane.get("pts") or []
        if len(pts) < 2:
            continue
        total = 0.0
        lengths = []
        for i in range(1, len(pts)):
            seg = math.hypot(pts[i][0] - pts[i - 1][0],
                             pts[i][1] - pts[i - 1][1])
            lengths.append(seg)
            total += seg
        if total <= 0.0:
            continue
        start_key, end_key = _key(pts[0]), _key(pts[-1])
        along = 0.0
        for i in range(1, len(pts)):
            out.append((pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1],
                        code, along, total, start_key, end_key))
            along += lengths[i - 1]
    return out


def _grid(segments, cell=20.0):
    """{(i, j): [segment indices]} so a node only looks at nearby lanes."""
    cells = {}
    for index, (ax, ay, bx, by, _c, _a, _t, _s, _e) in enumerate(segments):
        i0, j0 = int(math.floor(min(ax, bx) / cell)), int(math.floor(min(ay, by) / cell))
        i1, j1 = int(math.floor(max(ax, bx) / cell)), int(math.floor(max(ay, by) / cell))
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                cells.setdefault((i, j), []).append(index)
    return cells, cell


def _project(point, segment):
    """(distance, along) from a point to a segment."""
    ax, ay, bx, by, _code, along, _total, _s, _e = segment
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 <= 0.0:
        return math.hypot(point[0] - ax, point[1] - ay), along
    t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2
    t = max(0.0, min(1.0, t))
    px, py = ax + t * dx, ay + t * dy
    return math.hypot(point[0] - px, point[1] - py), along + t * math.sqrt(length2)


def build_graph(lanes, join_m=None):
    """(nodes, adjacency) from {code: {"pts": [...]}}.

    Junctions come from two facts, because an HD map uses both:

    * two lane ENDPOINTS that coincide (a normal junction), and
    * an endpoint that lands ON another lane's interior (a T junction, where the
      side lane was trimmed to stop at the through lane).

    Only the first was handled at first, and the real network came out in **94
    disconnected pieces** -- routing between two poses in different pieces then
    failed, 建走廊 fell back to a straight line, and the operator saw "还是直线" with
    no explanation. Projection edges are what joins the pieces: 94 -> 15.
    """
    join_m = JOIN_M if join_m is None else float(join_m)
    nodes = {}
    lanes_clean = {}
    for code, lane in (lanes or {}).items():
        pts = lane.get("pts") or []
        if len(pts) < 2:
            continue
        total = 0.0
        for i in range(1, len(pts)):
            total += math.hypot(pts[i][0] - pts[i - 1][0],
                                pts[i][1] - pts[i - 1][1])
        if total <= 0.0:
            continue
        reverse = (lane.get("dir") or u"F") == u"R"
        path = list(reversed(pts)) if reverse else list(pts)
        lanes_clean[code] = {"start": _key(pts[0]), "end": _key(pts[-1]),
                             "total": total, "path": path, "reverse": reverse}
        nodes[_key(pts[0])] = pts[0]
        nodes[_key(pts[-1])] = pts[-1]

    adjacency = {}
    for code, lane in lanes_clean.items():
        # BOTH directions. The export's `reverse` column is 0 on 1024 of 1030 lanes
        # in the real data, so "dir" carries no usable one-way information -- and a
        # directed graph built from drawing order came out strongly disconnected:
        # half of thirty random pose pairs had no path even though the undirected
        # network is a single component. A corridor is a band, not a traffic rule;
        # refusing to route loses the corridor entirely, which is worse.
        a, b = lane["start"], lane["end"]
        adjacency.setdefault(a, []).append((b, lane["total"], code, lane["path"]))
        adjacency.setdefault(b, []).append((a, lane["total"], code,
                                            list(reversed(lane["path"]))))

    bridged = bridge_dead_ends(nodes, adjacency)

    segments = _segments(lanes)
    cells, cell = _grid(segments)
    for node, point in nodes.items():
        i, j = int(math.floor(point[0] / cell)), int(math.floor(point[1] / cell))
        best = None
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                for index in cells.get((i + di, j + dj), ()):
                    segment = segments[index]
                    dist, along = _project(point, segment)
                    if dist <= join_m and (best is None or dist < best[0]):
                        best = (dist, along, segment)
        if best is None:
            continue
        _dist, along, segment = best
        code = segment[4]
        lane = lanes_clean.get(code)
        if lane is None or node in (lane["start"], lane["end"]):
            continue
        toward_end = list(lane["path"])
        toward_start = list(reversed(lane["path"]))
        adjacency.setdefault(node, []).append(
            (lane["end"] if not lane["reverse"] else lane["start"],
             max(lane["total"] - along, 1e-3), code, toward_end))
        adjacency.setdefault(node, []).append(
            (lane["start"] if not lane["reverse"] else lane["end"],
             max(along, 1e-3), code, toward_start))

    connect_components(nodes, adjacency)
    return nodes, adjacency


#: Dead ends this close to another dead end are the same junction in a network that
#: was trimmed per lane. Used ONLY for dead ends, so two parallel through lanes can
#: never be joined by it.
DEAD_END_M = 10.0


def bridge_dead_ends(nodes, adjacency, limit=None):
    """Join dangling lane ends to the nearest other end within DEAD_END_M.

    A map exported lane-by-lane leaves junctions as *gaps*: both lanes stop short,
    their endpoints never coincide, and the graph falls apart. Projection joins an
    endpoint that lands on another lane's interior; this joins the other case -- two
    ends that simply stop near each other.

    Restricted to degree-1 nodes: a through lane's ends are not dangling, so this
    cannot invent a junction in the middle of a road.
    """
    limit = DEAD_END_M if limit is None else float(limit)
    degree = {}
    for node, edges in adjacency.items():
        degree[node] = degree.get(node, 0) + len(edges)
        for neighbour, _len, _code, _path in edges:
            degree[neighbour] = degree.get(neighbour, 0) + 1
    dead = [node for node in nodes if degree.get(node, 0) <= 1]
    if len(dead) < 2:
        return 0
    bridged = 0
    for i, a in enumerate(dead):
        best = None
        pa = nodes[a]
        for b in dead[i + 1:]:
            if b == a:
                continue
            pb = nodes[b]
            dist = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
            if dist <= limit and (best is None or dist < best[0]):
                best = (dist, b)
        if best is None:
            continue
        dist, b = best
        pb = nodes[b]
        stub = [(pa[0], pa[1]), (pb[0], pb[1])]
        adjacency.setdefault(a, []).append((b, dist, u"<bridge>", stub))
        adjacency.setdefault(b, []).append((a, dist, u"<bridge>",
                                            list(reversed(stub))))
        bridged += 1
    return bridged


#: Two components further apart than this stay separate: they are different parts of
#: the terminal, not a junction the export truncated.
MAX_COMPONENT_GAP_M = 80.0


def connect_components(nodes, adjacency, max_gap=None):
    """Bridge separate components of the network with straight stubs.

    After projection joints and dead-end bridging the real LC network still came out
    in TWO big pieces, and a random pose pair failed to route half the time -- which
    is exactly the "还是直线" the operator kept seeing, now with a reason attached.
    Two pieces in one yard are a truncation artefact, not geography, so the closest
    pair of nodes between components is joined with a virtual connector.

    The connector is a straight stub, so a corridor routed through it is only
    approximately right; that is the same trade the projection edges make, and the
    run still falls back when a corridor cuts the solution.
    """
    max_gap = MAX_COMPONENT_GAP_M if max_gap is None else float(max_gap)
    added = 0
    for _round in range(20):
        groups = _components_of(nodes, adjacency)
        if len(groups) <= 1:
            break
        groups.sort(key=len, reverse=True)
        main = set(groups[0])
        best = None
        for other in groups[1:]:
            for a in other:
                pa = nodes[a]
                for b in main:
                    pb = nodes[b]
                    dist = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                    if best is None or dist < best[0]:
                        best = (dist, a, b)
        if best is None or best[0] > max_gap:
            break
        dist, a, b = best
        pa, pb = nodes[a], nodes[b]
        stub = [(pa[0], pa[1]), (pb[0], pb[1])]
        adjacency.setdefault(a, []).append((b, dist, u"<join>", stub))
        adjacency.setdefault(b, []).append((a, dist, u"<join>",
                                            list(reversed(stub))))
        added += 1
    return added


def _components_of(nodes, adjacency):
    """Lists of node keys, one per connected component (undirected)."""
    undirected = {}
    for node, edges in adjacency.items():
        undirected.setdefault(node, set())
        for neighbour, _len, _code, _path in edges:
            undirected[node].add(neighbour)
            undirected.setdefault(neighbour, set()).add(node)
    for node in nodes:
        undirected.setdefault(node, set())
    seen = set()
    groups = []
    for node in undirected:
        if node in seen:
            continue
        stack = [node]
        seen.add(node)
        group = []
        while stack:
            current = stack.pop()
            group.append(current)
            for neighbour in undirected.get(current, ()):  # noqa: E1136
                if neighbour not in seen:
                    seen.add(neighbour)
                    stack.append(neighbour)
        groups.append(group)
    return groups


def components(adjacency):
    """How many disconnected pieces the network has. Zero means "no lanes"."""
    seen = set()
    count = 0
    undirected = {}
    for node, edges in adjacency.items():
        undirected.setdefault(node, set())
        for neighbour, _len, _code, _path in edges:
            undirected[node].add(neighbour)
            undirected.setdefault(neighbour, set()).add(node)
    for node in undirected:
        if node in seen:
            continue
        count += 1
        stack = [node]
        seen.add(node)
        while stack:
            current = stack.pop()
            for neighbour in undirected.get(current, ()):  # noqa: E1136
                if neighbour not in seen:
                    seen.add(neighbour)
                    stack.append(neighbour)
    return count


def _nearest_node(nodes, point):
    best = None
    for key, xy in nodes.items():
        dist = math.hypot(xy[0] - point[0], xy[1] - point[1])
        if best is None or dist < best[0]:
            best = (dist, key)
    return best


def _dijkstra(adjacency, source, target):
    """The chain of lane paths from source to target, or None."""
    distances = {source: 0.0}
    previous = {}
    heap = [(0.0, source)]
    seen = set()
    while heap:
        cost, node = heapq.heappop(heap)
        if node in seen:
            continue
        seen.add(node)
        if node == target:
            break
        if cost > MAX_ROUTE_M:
            continue
        for neighbour, length, _code, path in adjacency.get(node, []):
            if neighbour in seen:
                continue
            candidate = cost + length
            if candidate < distances.get(neighbour, float("inf")):
                distances[neighbour] = candidate
                previous[neighbour] = (node, path)
                heapq.heappush(heap, (candidate, neighbour))
    if target not in distances:
        return None
    chain = []
    node = target
    while node in previous:
        parent, path = previous[node]
        chain.append(path)
        node = parent
    if not chain:
        return None
    chain.reverse()
    return chain


def route_ex(lanes, start, end):
    """(corridor or None, reason). The reason is for the report, never silent."""
    if not lanes:
        return None, u"没有车道网络"
    nodes, adjacency = build_graph(lanes)
    if not nodes:
        return None, u"车道没有端点（几何是空的？）"
    start_point = (float(start[0]), float(start[1]))
    end_point = (float(end[0]), float(end[1]))
    near_start = _nearest_node(nodes, start_point)
    near_end = _nearest_node(nodes, end_point)
    if near_start is None or near_end is None:
        return None, u"找不到最近的车道端点"

    chain = _dijkstra(adjacency, near_start[1], near_end[1])
    if chain is None:
        return None, (u"车道网不连通：起点最近的端点 %.1f m、终点 %.1f m，"
                      u"但两者之间没有通路（整张网被切成 %d 块）"
                      % (near_start[0], near_end[0], components(adjacency)))

    corridor = [start_point]
    for path in chain:
        for point in path:
            if math.hypot(point[0] - corridor[-1][0],
                           point[1] - corridor[-1][1]) < 1e-6:
                continue
            corridor.append((float(point[0]), float(point[1])))
    if math.hypot(end_point[0] - corridor[-1][0],
                  end_point[1] - corridor[-1][1]) > 1e-6:
        corridor.append(end_point)
    if len(corridor) < 2:
        return None, u"路由只返回 %d 个点" % len(corridor)
    return corridor, u""


def route(lanes, start, end):
    """[(x, y), ...] along the lane network, or None."""
    corridor, _reason = route_ex(lanes, start, end)
    return corridor


def lane_layer(cfg=None, candidates=None):
    """The lane network to route on: the centre lines, and nothing else."""
    from . import store as STORE
    cfg = cfg or STORE.config()
    best = None
    for layer in (candidates if candidates is not None else LAYERS.project_layers()):
        try:
            if LAYERS.geom_kind(layer) != u"line":
                continue
            count = layer.featureCount()
        except Exception:
            continue
        if count <= 0:
            continue
        name = (u"%s" % (layer.name() or u"")).upper()
        if any(bad in name for bad in _NOT_A_LANE):
            continue
        if name == u"LC":
            score = 5
        elif u"LANE" in name or u"车道" in name:
            score = 4
        elif u"LC" in name:
            score = 2
        else:
            continue
        key = (score, count)
        if best is None or key > best[0]:
            best = (key, layer)
    return best[1] if best else None


def lanes_for_routing(cfg=None):
    """({code: {...}}, layer_name) from the lane layer, attribute-free."""
    layer = lane_layer(cfg)
    if layer is None:
        return {}, u""
    try:
        lanes = READ.read_lanes(layer)
    except Exception:
        lanes = {}
    if not lanes:
        try:
            lanes = READ.read_lane_lines(layer)
        except Exception:
            lanes = {}
    return lanes, (u"%s" % (layer.name() or u""))


def _lane_direction(lanes, point, max_dist=30.0):
    """(heading, distance) of the nearest lane to this point, or (None, dist)."""
    best = None
    best_dist = None
    for lane in (lanes or {}).values():
        pts = lane.get("pts") or []
        if len(pts) < 2:
            continue
        for i in range(1, len(pts)):
            ax, ay = pts[i - 1]
            bx, by = pts[i]
            dx, dy = bx - ax, by - ay
            length2 = dx * dx + dy * dy
            if length2 <= 0.0:
                continue
            t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2
            t = max(0.0, min(1.0, t))
            px, py = ax + t * dx, ay + t * dy
            dist = math.hypot(point[0] - px, point[1] - py)
            if best_dist is None or dist < best_dist:
                best_dist = dist
                heading = math.atan2(dy, dx)
                if (lane.get("dir") or u"F") == u"R":
                    heading = math.atan2(-dy, -dx)
                best = heading
    if best is None or best_dist is None or best_dist > max_dist:
        return None, best_dist
    return best, best_dist


def _line_cross(p1, heading1, p2, heading2):
    """Where the two axes meet, or None when they are parallel."""
    d1 = (math.cos(heading1), math.sin(heading1))
    d2 = (math.cos(heading2), math.sin(heading2))
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-6:
        return None
    t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
    return (p1[0] + d1[0] * t, p1[1] + d1[1] * t)


def _lanes_near(lanes, point, max_dist=6.0):
    """[(distance, heading, lane)] for every lane whose line passes near ``point``."""
    out = []
    for lane in (lanes or {}).values():
        pts = lane.get("pts") or []
        for index in range(1, len(pts)):
            ax, ay = pts[index - 1]
            bx, by = pts[index]
            dx, dy = bx - ax, by - ay
            length2 = dx * dx + dy * dy
            if length2 <= 0.0:
                continue
            t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2
            t = max(0.0, min(1.0, t))
            dist = math.hypot(point[0] - (ax + t * dx), point[1] - (ay + t * dy))
            if dist <= max_dist:
                out.append((dist, math.atan2(dy, dx), lane))
    out.sort(key=lambda item: item[0])
    return out


def _lane_pair(lanes, start, end):
    """(start heading, end heading) for the best pair of DISTINCT lanes.

    Best = both poses close to their lane, the two lanes not parallel, and the corner
    not absurdly far. Returns None when no usable pair exists.
    """
    near_start = _lanes_near(lanes, start)
    near_end = _lanes_near(lanes, end)
    if not near_start or not near_end:
        return None
    best = None
    for d1, h1, lane1 in near_start[:4]:
        for d2, h2, lane2 in near_end[:4]:
            if lane1 is lane2:
                continue
            turn = abs(((h1 - h2 + math.pi) % (2 * math.pi)) - math.pi)
            if math.degrees(turn) < min_turn_deg_for_pair:
                continue
            score = d1 + d2 + turn
            if best is None or score < best[0]:
                best = (score, h1, h2)
    if best is None:
        return None
    return best[1], best[2]


min_turn_deg_for_pair = 20.0


def fillet_corner(points, radius=8.0, steps=8):
    """Replace the sharp corner of a two-leg corridor with an ARC.

    A corridor whose corner is a right angle asks the vehicle to turn on the spot. It
    cannot, so the guided search leaves the band at the corner and the operator sees a
    bulge sticking out of the corridor -- the corridor then looks wrong even though it
    is doing its job. Rounding the corner with the machine's own turn radius puts the
    band where the vehicle can actually go.
    """
    if len(points) != 3 or radius <= 0.0:
        return list(points)
    (ax, ay), (bx, by), (cx, cy) = points[0], points[1], points[2]
    v1 = (ax - bx, ay - by)
    v2 = (cx - bx, cy - by)
    l1 = math.hypot(*v1)
    l2 = math.hypot(*v2)
    if l1 < 1e-9 or l2 < 1e-9:
        return list(points)
    u1 = (v1[0] / l1, v1[1] / l1)
    u2 = (v2[0] / l2, v2[1] / l2)
    cos_angle = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
    angle = math.acos(cos_angle)
    if angle < 1e-6 or abs(angle - math.pi) < 1e-6:
        return list(points)
    tangent = radius / math.tan(angle / 2.0)
    tangent = min(tangent, l1 * 0.9, l2 * 0.9)
    if tangent <= 1e-6:
        return list(points)
    p1 = (bx + u1[0] * tangent, by + u1[1] * tangent)
    p2 = (bx + u2[0] * tangent, by + u2[1] * tangent)
    # arc centre: along the bisector, at distance radius / sin(angle/2) from the corner
    bis = (u1[0] + u2[0], u1[1] + u2[1])
    blen = math.hypot(*bis)
    if blen < 1e-9:
        return list(points)
    bis = (bis[0] / blen, bis[1] / blen)
    dist = radius / math.sin(angle / 2.0)
    centre = (bx + bis[0] * dist, by + bis[1] * dist)
    a1 = math.atan2(p1[1] - centre[1], p1[0] - centre[0])
    a2 = math.atan2(p2[1] - centre[1], p2[0] - centre[0])
    delta = ((a2 - a1 + math.pi) % (2 * math.pi)) - math.pi
    arc = [points[0]]
    for index in range(1, steps):
        angle_i = a1 + delta * index / float(steps)
        arc.append((centre[0] + radius * math.cos(angle_i),
                    centre[1] + radius * math.sin(angle_i)))
    arc.append(points[2])
    return arc


def axial_corridor(lanes, start, end, max_corner_m=400.0, min_turn_deg=20.0,
                   turn_radius=8.0):
    """Two straight legs: along the start's lane out, along the end's lane in.

    WHY THIS SHAPE. The routed corridor follows the lane graph, and the free-space
    corridor takes the shortest clear line -- which in an open yard is a diagonal
    nobody drives. The operator's own sketch was the answer: leave along the start's
    LC, turn once, come in along the end's LC. In a yard laid out as perpendicular
    aisles that is exactly how the rig moves, and the measurement agreed -- the
    diagonal corridor made the guided pass fail (code 3) and cost a wasted attempt.

    Returns [(x, y), ...] or None when the two axes are nearly parallel (no turn),
    or the corner is unreasonably far away.
    """
    if not lanes:
        return None
    start_point = (float(start[0]), float(start[1]))
    end_point = (float(end[0]), float(end[1]))
    # Pick the lane pair the two poses actually SIT ON, and require the two lanes to
    # be different. Taking "the nearest lane" independently made both poses snap to
    # the same lane (a bay and its exit are a few metres apart), the headings then came
    # out identical, no corner existed, and the corridor fell back to a straight line
    # -- which is exactly the wrong shape for a turn out of a bay.
    pair = _lane_pair(lanes, start_point, end_point)
    if pair is None:
        return None
    start_heading, end_heading = pair
    if start_heading is None or end_heading is None:
        return None
    turn = abs(((start_heading - end_heading + math.pi) % (2 * math.pi)) - math.pi)
    if math.degrees(turn) < min_turn_deg:
        return None
    corner = _line_cross(start_point, start_heading, end_point, end_heading)
    if corner is None:
        return None
    if math.hypot(corner[0] - start_point[0], corner[1] - start_point[1]) > max_corner_m:
        return None
    if math.hypot(corner[0] - end_point[0], corner[1] - end_point[1]) > max_corner_m:
        return None
    return fillet_corner([start_point, corner, end_point],
                         radius=float(turn_radius or 0.0))


def corridor_for(lanes, start, end):
    """A routed corridor between two poses, or None."""
    return route(lanes, start, end)


def corridor_for_ex(lanes, start, end):
    """(corridor, reason) -- the version 建走廊 reports from."""
    return route_ex(lanes, start, end)


# ---------------------------------------------------------------------------
# Free-space fallback
# ---------------------------------------------------------------------------
def free_space_corridor(rings, start, end, cell=2.0, margin=60.0,
                        max_cells=400):
    """A drivable polyline found on a coarse grid, used when lanes cannot route.

    WHY. The lane network is the right source -- it encodes where vehicles actually
    go -- but a real export leaves junctions as gaps, and after projection joins,
    dead-end bridging and component joining the graph STILL would not carry a route
    between some pairs (verified with a BFS: reachable by "components" bookkeeping,
    unreachable in fact). Chasing that to the end would have left the operator on
    the straight line again.

    So the fallback does not depend on the lane graph at all: mark the cells that
    are inside the FE, BFS from the start to the goal on an 8-connected grid, and
    simplify the result. It costs a fraction of a second on a 400x400 window and it
    produces a corridor that is inside the drivable space BY CONSTRUCTION -- which
    is the one property the straight line lacks.
    """
    import collections

    if not rings:
        return None
    # window: around the two poses only. Clipping it to the fence extent looked
    # tidy and broke the common case -- a pose outside the fence (a gate, a yard
    # entrance) collapsed the window onto the wall band and no path existed.
    wx0 = min(start[0], end[0]) - margin
    wx1 = max(start[0], end[0]) + margin
    wy0 = min(start[1], end[1]) - margin
    wy1 = max(start[1], end[1]) + margin
    if wx1 <= wx0 or wy1 <= wy0:
        return None
    step = max(cell, (wx1 - wx0) / max_cells, (wy1 - wy0) / max_cells)
    nx = int((wx1 - wx0) / step) + 1
    ny = int((wy1 - wy0) / step) + 1

    def cell_of(point):
        i = int((point[0] - wx0) / step)
        j = int((point[1] - wy0) / step)
        return (max(0, min(nx - 1, i)), max(0, min(ny - 1, j)))

    blocked = [[False] * ny for _ in range(nx)]
    for i in range(nx):
        x = wx0 + i * step
        for j in range(ny):
            y = wy0 + j * step
            for ring in rings:
                if _inside((x, y), ring):
                    blocked[i][j] = True
                    break

    # DILATE by one cell before searching. A cell was blocked only when its CENTRE
    # fell inside a fence, so a path could hug a corner within half a cell and then
    # be clipped by simplification -- one sample inside the fence, which the
    # corridor check rejects. One cell of clearance (2 m by default) keeps the
    # corridor off the stacks without eating the aisle: the aisles here are 10 m.
    def _search(grid):
        start_cell = cell_of(start)
        goal_cell = cell_of(end)
        for cell in (start_cell, goal_cell):
            grid[cell[0]][cell[1]] = False      # the poses themselves are legal
        moves = ((1, 0), (-1, 0), (0, 1), (0, -1),
                 (1, 1), (1, -1), (-1, 1), (-1, -1))
        queue = collections.deque([start_cell])
        came = {start_cell: None}
        while queue:
            cell = queue.popleft()
            if cell == goal_cell:
                return came, goal_cell
            for di, dj in moves:
                nxt = (cell[0] + di, cell[1] + dj)
                if not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny):
                    continue
                if nxt in came or grid[nxt[0]][nxt[1]]:
                    continue
                came[nxt] = cell
                queue.append(nxt)
        return None, goal_cell

    # First with one cell of clearance, so the corridor does not hug a corner (which
    # simplification would then clip). If that closes a genuinely narrow aisle -- a
    # 4 m gate is two cells, and dilating both sides seals it -- try again without.
    dilated = [row[:] for row in blocked]
    for i in range(nx):
        for j in range(ny):
            if not blocked[i][j]:
                continue
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    ii, jj = i + di, j + dj
                    if 0 <= ii < nx and 0 <= jj < ny:
                        dilated[ii][jj] = True
    def _path_from(came, goal_cell):
        if came is None:
            return None
        cells = []
        node = goal_cell
        while node is not None:
            cells.append(node)
            node = came[node]
        cells.reverse()
        path = [(float(start[0]), float(start[1]))]
        for i, j in cells[1:-1]:
            point = (wx0 + i * step, wy0 + j * step)
            if math.hypot(point[0] - path[-1][0], point[1] - path[-1][1]) >= 2.0:
                path.append(point)
        path.append((float(end[0]), float(end[1])))
        return path if len(path) >= 3 else None

    # BOTH grids, then take the shorter route. Searching only the dilated one made
    # the router go AROUND a wall instead of through a 4 m gate (dilation seals a
    # two-cell gap); searching only the plain one cuts corners. Comparing the two
    # results gets the gate when it exists and the clearance when it does not.
    with_clearance = _path_from(*_search([row[:] for row in dilated]))
    plain = _path_from(*_search([row[:] for row in blocked]))

    def _len(points):
        total = 0.0
        for k in range(1, len(points)):
            total += math.hypot(points[k][0] - points[k - 1][0],
                                points[k][1] - points[k - 1][1])
        return total

    if with_clearance and plain:
        return with_clearance if _len(with_clearance) <= 1.3 * _len(plain) else plain
    return with_clearance or plain


def _inside(point, ring):
    x, y = point
    inside = False
    n = len(ring)
    j = n - 1
    for i in range(n):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > y) != (yj > y)) and \
                (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside
