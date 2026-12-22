# -*- coding: utf-8 -*-
"""bay_manoeuvres -- derive 入栏/出栏 groups from LC + BP, using the real schema.

THE SCHEMA IS wanhai's, NOT AN INVENTED ONE
-------------------------------------------
    LC   line, laneID                 the lane centre line
    BP   point, laneID, heading       the bay, sitting ON its lane's centre line

A bay belongs to a lane through `BP.laneID`. Within a lane, bays are ordered ALONG
the lane, so the first bay is 第一贝位 and the last is 尾贝 -- no index constant has
to be configured per yard, which is what made the old `head_bay_index` fragile.

THE THREE MANOEUVRES (what the yard actually needs)
---------------------------------------------------
    enter the FIRST bay      lane -> bay 1, aligned to the bay heading
    enter the SECOND bay     lane -> bay 2, same
    leave from the LAST bay  bay N -> back onto the lane, aligned to the lane

The poses are ON the lane centre line (the bay points already are), and the approach
leg is the lane itself, so the planner has no reason to swing into the neighbouring
lane -- that "borrowing" is what the operator wants measured.
"""
from __future__ import print_function

import math

#: How far back along the lane the approach starts, in metres.
LEAD_M = 20.0

#: Which bays of a lane get an entry manoeuvre (first, second).
ENTRY_BAYS = (1, 2)


def _as_float(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _lane_geometry(lanes):
    """{laneID: (start, end, heading)} from the LC rows."""
    out = {}
    for lane in lanes or ():
        lane_id = u"%s" % (lane.get("laneID") or lane.get("name") or u"")
        points = lane.get("points") or lane.get("coords") or []
        if len(points) < 2 or not lane_id:
            continue
        (x0, y0), (x1, y1) = points[0], points[-1]
        out[lane_id] = ((_as_float(x0), _as_float(y0)),
                        (_as_float(x1), _as_float(y1)),
                        math.atan2(y1 - y0, x1 - x0))
    return out


def _along(lane, distance):
    """Point ``distance`` metres from the lane start, and the lane heading."""
    start, end, heading = lane
    length = math.hypot(end[0] - start[0], end[1] - start[1]) or 1.0
    ux = (end[0] - start[0]) / length
    uy = (end[1] - start[1]) / length
    distance = max(0.0, min(length, distance))
    return (start[0] + ux * distance, start[1] + uy * distance), heading, length


def _project(lane, point):
    """Distance along the lane of the nearest point to ``point``."""
    start, end, _heading = lane
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    if length2 <= 0.0:
        return 0.0
    t = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length2
    return max(0.0, min(1.0, t)) * math.sqrt(length2)


def derive(lanes, bays, lead_m=LEAD_M):
    """[{laneID, kind, start, end, bay}] for the manoeuvres of one yard.

    ``start`` and ``end`` are [x, y, heading] poses, ready for the group queue.
    """
    geometry = _lane_geometry(lanes)
    by_lane = {}
    for bay in bays or ():
        lane_id = u"%s" % (bay.get("laneID") or u"")
        if lane_id not in geometry:
            continue
        heading = _as_float(bay.get("heading"))
        point = (bay.get("x"), bay.get("y"))
        if point[0] is None or point[1] is None:
            continue
        by_lane.setdefault(lane_id, []).append({
            "name": u"%s" % (bay.get("name") or u""),
            "point": (_as_float(point[0]), _as_float(point[1])),
            "heading": heading,
            "along": _project(geometry[lane_id], (_as_float(point[0]),
                                                  _as_float(point[1]))),
        })

    groups = []
    for lane_id, rows in sorted(by_lane.items()):
        rows.sort(key=lambda row: row["along"])
        lane = geometry[lane_id]
        _start, _end, lane_heading = lane
        first = rows[0]
        # approach: on the lane, ``lead_m`` before the bay, facing the bay
        approach, _h, length = _along(lane, first["along"] - lead_m)
        for rank in ENTRY_BAYS:
            if len(rows) < rank:
                continue
            bay = rows[rank - 1]
            groups.append({
                "laneID": lane_id,
                "kind": u"enter_%d" % rank,
                "bay": bay["name"],
                "start": [approach[0], approach[1], lane_heading],
                "end": [bay["point"][0], bay["point"][1], bay["heading"]],
            })
        last = rows[-1]
        exit_pose, _h, _l = _along(lane, min(length, last["along"] + lead_m))
        groups.append({
            "laneID": lane_id,
            "kind": u"exit_last",
            "bay": last["name"],
            "start": [last["point"][0], last["point"][1], last["heading"]],
            "end": [exit_pose[0], exit_pose[1], lane_heading],
        })
    return groups


def offset_from_lane(lanes, pose):
    """Distance from a pose to the nearest lane centre line, in metres.

    The measure the operator asked for: a pose that is not on a lane forces the
    planner to borrow the neighbouring one.
    """
    geometry = _lane_geometry(lanes)
    best = None
    for start, end, _heading in geometry.values():
        dx, dy = end[0] - start[0], end[1] - start[1]
        length2 = dx * dx + dy * dy
        if length2 <= 0.0:
            continue
        t = ((pose[0] - start[0]) * dx + (pose[1] - start[1]) * dy) / length2
        t = max(0.0, min(1.0, t))
        px, py = start[0] + t * dx, start[1] + t * dy
        dist = math.hypot(pose[0] - px, pose[1] - py)
        best = dist if best is None else min(best, dist)
    return best


def write_to_ledger(cfg, groups, limit=None):
    """Merge the derived manoeuvres into the group queue, at most ``limit`` of them.

    A full yard derives hundreds of groups (the fixture alone gives 72) and a batch
    that size is not how this gets verified: the operator wants four or five, runs
    them, and looks at the paths. ``limit`` exists so that "try a few" does not mean
    "edit the output by hand afterwards". It is applied to the DERIVED list in lane
    order, so the same few groups come back every time.
    """
    from . import store as STORE

    ledger = STORE.ledger(cfg)
    taken = 0
    added = []
    for group in groups:
        if limit is not None and taken >= int(limit):
            break
        start = [float(v) for v in group["start"]]
        end = [float(v) for v in group["end"]]
        number, _total, _replaced = ledger.add_group(start, end)
        added.append({"group_no": number, "kind": group["kind"],
                      "laneID": group["laneID"], "bay": group["bay"]})
        taken += 1
    return added


def _junction(lane, near):
    """The point of ``lane`` closest to ``near`` -- where the turn happens."""
    start, end, _heading = lane
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy or 1.0
    t = ((near[0] - start[0]) * dx + (near[1] - start[1]) * dy) / length2
    t = max(0.0, min(1.0, t))
    return (start[0] + t * dx, start[1] + t * dy)


def _pose_away(lane, junction, lead_m):
    """A pose ``lead_m`` from the junction, HEADING AWAY FROM IT.

    The first version used the lane's own direction (south-to-north for a vertical
    lane), so an exit that ended SOUTH of the junction came out facing north -- i.e.
    driving back into the intersection. A forward-only rig cannot do that, and the
    planner returned code 3/5 for all four groups with the poses looking harmless on
    paper. The heading has to follow the direction of travel AFTER the turn, which is
    "away from the junction", whichever side that is.
    """
    start, end, _heading = lane
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy) or 1.0
    ux, uy = dx / length, dy / length
    for sign in (1.0, -1.0):
        px = junction[0] + ux * lead_m * sign
        py = junction[1] + uy * lead_m * sign
        if 0.0 <= (px - start[0]) * ux + (py - start[1]) * uy <= length:
            heading = math.atan2(py - junction[1], px - junction[0])
            return [px, py, heading]
    # lane shorter than the lead: use whatever is available, still heading away
    px = junction[0] + ux * min(lead_m, length / 2.0)
    py = junction[1] + uy * min(lead_m, length / 2.0)
    return [px, py, math.atan2(py - junction[1], px - junction[0])]


def face_towards(pose, target, tolerance=0.5):
    """Flip a pose's heading if it points AWAY from where the vehicle must go.

    The lane's stored direction cannot be trusted: every LC row in the real export
    carries `dierect = FORWARD` and `reverse = 0`, so the drawing order says nothing
    about which way traffic runs. A start pose that inherits that direction pointed
    south while the route went north, and the only path a forward-only machine can
    find is a U-turn -- which is the bulge in the middle of the driveway that the
    operator kept seeing. The heading is therefore taken from the ROUTE.
    """
    dx = target[0] - pose[0]
    dy = target[1] - pose[1]
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return list(pose)
    want = math.atan2(dy, dx)
    delta = abs(((want - pose[2] + math.pi) % (2 * math.pi)) - math.pi)
    if delta > math.pi / 2.0 + tolerance:
        return [pose[0], pose[1], (pose[2] + math.pi) % (2 * math.pi)]
    return list(pose)


def _pose_towards(lane, junction, lead_m):
    """A pose ``lead_m`` before the junction, HEADS TOWARDS IT (the approach leg)."""
    start, end, _heading = lane
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy) or 1.0
    ux, uy = dx / length, dy / length
    for sign in (-1.0, 1.0):
        px = junction[0] + ux * lead_m * sign
        py = junction[1] + uy * lead_m * sign
        if 0.0 <= (px - start[0]) * ux + (py - start[1]) * uy <= length:
            heading = math.atan2(junction[1] - py, junction[0] - px)
            return [px, py, heading]
    px = junction[0] - ux * min(lead_m, length / 2.0)
    py = junction[1] - uy * min(lead_m, length / 2.0)
    return [px, py, math.atan2(junction[1] - py, junction[0] - px)]


def _pose_on_lane(lane, near, lead_m):
    """A pose on ``lane`` ``lead_m`` metres from the point closest to ``near``,
    facing the lane's direction."""
    start, end, heading = lane
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy) or 1.0
    t = (((near[0] - start[0]) * dx + (near[1] - start[1]) * dy)
         / (length * length))
    along = max(0.0, min(length, t * length))
    step = lead_m if along + lead_m <= length else -lead_m
    point, lane_heading, _l = _along(lane, along + step)
    return [point[0], point[1], lane_heading]


def lead_for(vehicle, minimum=LEAD_M):
    """How much runway the approach and the exit need, in metres.

    IT DEPENDS ON THE MACHINE. A 20 m lead is right for a 7.5 m tractor; a reach
    stacker is 11.5 m long on a 7 m wheelbase, and it needs room to get its body
    straight before it stops. Deriving the poses for a tractor and then rejecting the
    ones a stacker cannot do is the wrong order -- the length feeds the geometry.
    """
    if not vehicle:
        return minimum
    length = float(vehicle.get("length") or 0.0)
    wheelbase = float(vehicle.get("wheelbase") or 0.0)
    # 1.8 body lengths: a rig needs that much to get straight after a turn before it
    # may stop, and the wheelbase term keeps a long-wheelbase machine honest.
    return max(minimum, length * 1.8, wheelbase * 2.5)


def clearance_to(point, rings):
    """Distance from a point to the nearest obstacle edge, in metres."""
    best = None
    for ring in rings or ():
        for index in range(len(ring)):
            ax, ay = ring[index]
            bx, by = ring[(index + 1) % len(ring)]
            dx, dy = bx - ax, by - ay
            length2 = dx * dx + dy * dy
            if length2 <= 0.0:
                continue
            t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2
            t = max(0.0, min(1.0, t))
            px, py = ax + t * dx, ay + t * dy
            dist = math.hypot(point[0] - px, point[1] - py)
            if best is None or dist < best:
                best = dist
    return best


def lane_fits(lane_row, vehicle, margin=0.6):
    """(ok, reason) -- can this machine work inside this lane at all?"""
    if not vehicle:
        return True, u""
    width = float(vehicle.get("width") or 0.0)
    lane_width = float((lane_row or {}).get("width") or 0.0)
    if width <= 0.0 or lane_width <= 0.0:
        return True, u""
    if lane_width < width + margin:
        return False, (u"车道宽 %.2f m，小于车宽 %.2f m + 余量 %.2f m"
                       % (lane_width, width, margin))
    return True, u""


def derive_with_links(lanes, bays, links, lead_m=None, vehicle=None, rings=None):
    """Manoeuvres that TURN, using the hand-specified lane connectivity.

    THE SHAPE THE OPERATOR DREW. Leaving the tail bay does not mean "continue along
    the same lane": the truck drives to the junction and turns onto the connected
    lane. That only becomes derisable when the connectivity exists, which is why the
    link table (laneID -> OUT_IDS) is the input here. With the start and the end on
    two different, crossing lanes, the corridor is the two-leg turn the operator
    expects.
    """
    if lead_m is None:
        lead_m = lead_for(vehicle)
    widths = {}
    for lane in lanes or ():
        lane_id = u"%s" % (lane.get("laneID") or lane.get("name") or u"")
        if lane_id:
            widths[lane_id] = lane.get("width")
    geometry = _lane_geometry(lanes)
    forwards = {}
    for lane_id, outs in (links or {}).items():
        forwards[lane_id] = [out for out in outs if out in geometry]
    backwards = {}
    for lane_id, outs in forwards.items():
        for out in outs:
            backwards.setdefault(out, []).append(lane_id)

    by_lane = {}
    for bay in bays or ():
        lane_id = u"%s" % (bay.get("laneID") or u"")
        if lane_id not in geometry:
            continue
        point = (_as_float(bay.get("x")), _as_float(bay.get("y")))
        by_lane.setdefault(lane_id, []).append({
            "name": u"%s" % (bay.get("name") or u""),
            "point": point,
            "heading": _as_float(bay.get("heading")),
            "along": _project(geometry[lane_id], point),
        })

    groups = []
    skipped = []
    half_width = float((vehicle or {}).get("width") or 0.0) / 2.0
    safety = float((vehicle or {}).get("safety") or 0.0)
    for lane_id, rows in sorted(by_lane.items()):
        # CAN THIS MACHINE REACH THIS BAY AT ALL? Not "which lane number is it" --
        # just geometry: the body needs half its width plus the safety margin of air on
        # the tight side. A 4.19 m machine therefore cannot use a bay the truck fits,
        # and it says so instead of planning for two minutes and failing.
        if rings and half_width > 0.0:
            tight = min(clearance_to(row["point"], rings) for row in rows)
            need = half_width + safety
            if tight is not None and tight < need:
                skipped.append({"laneID": lane_id, "bay": rows[0]["name"],
                                "reason": (u"贝位离障碍 %.2f m，车宽需要 %.2f m "
                                           u"(半宽 %.2f + 余量 %.2f)"
                                           % (tight, need, half_width, safety))})
                continue
        ok, why = lane_fits({"width": widths.get(lane_id)}, vehicle)
        if not ok:
            skipped.append({"laneID": lane_id, "bay": rows[0]["name"],
                            "reason": why})
            continue
        rows.sort(key=lambda row: row["along"])
        lane = geometry[lane_id]
        last = rows[-1]
        # --- exit: tail bay -> EVERY connected lane ---
        # (was forwards[...][:1]: only the FIRST out-edge produced a group, so a
        # lane with 4-6 recorded connections showed just one 出栏 group and the
        # operator rightly asked "every connection should make a group".)
        for target in forwards.get(lane_id, []):
            groups.append({
                "laneID": lane_id,
                "kind": u"exit_last",
                "bay": last["name"],
                "start": [last["point"][0], last["point"][1], last["heading"]],
                "end": face_towards(
                    _pose_away(geometry[target],
                               _junction(geometry[target], last["point"]),
                               lead_m),
                    (last["point"][0], last["point"][1])),
                "turn_to": target,
            })
        # --- enter: from EVERY incoming lane -> first / second bay ---
        # (was backwards[...][:1] -- one source lane per bay lane. All the
        # recorded in-edges now get their own 进栏 group, one per (source, bay).)
        sources = backwards.get(lane_id, [])
        for rank in ENTRY_BAYS:
            if len(rows) < rank:
                continue
            bay = rows[rank - 1]
            # Direction check: after the turn the truck travels along the bay's
            # lane in the direction of the bay heading. If a connection approaches
            # from the FAR end, entering means driving the whole lane against its
            # own heading -- a U-turn at the stop. This depends on the BAY, not on
            # which source lane we came from, so it is checked once per bay.
            lane_heading = math.atan2(lane[1][1] - lane[0][1],
                                      lane[1][0] - lane[0][0])
            delta = abs(((bay["heading"] - lane_heading + math.pi)
                         % (2 * math.pi)) - math.pi)
            approach_from_start = bay["along"] > lead_m
            if delta > math.pi / 4 or not approach_from_start:
                skipped.append({
                    "laneID": lane_id, "bay": bay["name"],
                    "reason": (u"进场需要逆行（贝位朝 %.0f°，车道朝 %.0f°）"
                               % (math.degrees(bay["heading"]),
                                  math.degrees(lane_heading)))
                    if delta > math.pi / 4 else
                    (u"贝位离车道起点太近（%.1f m），放不下进场段"
                     % bay["along"])})
                continue
            for source in sources:
                start = _pose_towards(geometry[source],
                                      _junction(geometry[source], bay["point"]),
                                      lead_m)
                groups.append({
                    "laneID": lane_id,
                    "kind": u"enter_%d" % rank,
                    "bay": bay["name"],
                    "start": face_towards(start, bay["point"]),
                    "end": [bay["point"][0], bay["point"][1], bay["heading"]],
                    "turn_from": source,
                })
    derive_with_links.skipped = skipped
    return groups


def read_links(source):
    """{laneID: [OUT_IDS...]} from the hand-filled link table.

    The source is the table's LAYER, or a path to the cloud export's
    lane_links.json -- the same table, one row per lane, only in JSON. The
    JSON spells OUT_IDS with ";" and its DIR is the turn class (L/R/M), not the
    travel direction; read_links_json() normalises both, so the two forms
    arrive here as the same rows.

    Both separators are split (";" from the JSON and from parse_ids, "," from
    the dbf the plugin's own button writes). Splitting on ',' alone turned
    "1A0401;1A0402" into ONE unknown id, and every group that came from the
    JSON was then silently dropped.
    """
    from ..core.bay_core import parse_ids

    out = {}
    if source is None:
        return out
    if isinstance(source, str):
        from ..qgisio import read as READ
        for row in READ.read_links_json(source):
            if row.get("lane_code"):
                out[row["lane_code"]] = parse_ids(row.get("out_ids"))
        return out
    layer = source
    index_lane = layer.fields().lookupField(u"laneID")
    if index_lane < 0:
        index_lane = layer.fields().lookupField(u"LANE_CODE")
    if index_lane < 0:
        index_lane = layer.fields().lookupField(u"LANE_NAME")
    index_out = layer.fields().lookupField(u"OUT_IDS")
    if index_lane < 0 or index_out < 0:
        return out
    for feature in layer.getFeatures():
        lane_id = u"%s" % (feature[index_lane] or u"",)
        raw = u"%s" % (feature[index_out] or u"",)
        if lane_id:
            out[lane_id] = parse_ids(raw)
    return out


def geometric_links(lanes, max_gap=40.0, per_lane=2):
    """Connectivity derived from the lane geometry, for when OUT_IDS is blank.

    The link table is the operator's to fill, but an EMPTY one must not stop the run:
    the fixture's table came out of 「建立连接表」 with every OUT_IDS blank, and the
    planner then reported "推不出任何机动" on a yard where the lanes plainly cross.
    So a blank table falls back to geometry -- lanes that MEET at a junction
    (nearest ends within max_gap) and are not parallel -- and the report says so,
    because a guess must be visible.

    The junction test used to be "one lane horizontal, the other vertical" by
    |y0-y1| < 1e-6. That is only true for an axis-aligned drawing: the Adani
    yard's lanes run at 129.5 and 39.5 degrees, every lane failed the test, and
    the fallback answered "no perpendicular lanes within 40 m" on a yard full
    of junctions. The heading difference does the same job at any rotation.
    """
    geometry = _lane_geometry(lanes)
    out = {}
    for lane_id, (start, end, heading) in geometry.items():
        partners = []
        for other, (ostart, oend, oheading) in geometry.items():
            if other == lane_id:
                continue
            turn = abs(((heading - oheading + math.pi / 2.0) % math.pi)
                       - math.pi / 2.0)
            if turn < math.radians(20.0):       # parallel: it runs beside, no junction
                continue
            gap = min(math.hypot(a[0] - b[0], a[1] - b[1])
                      for a in (start, end) for b in (ostart, oend))
            if gap <= max_gap:
                partners.append((gap, other))
        if partners:
            out[lane_id] = [other for _gap, other in sorted(partners)[:per_lane]]
    return out
