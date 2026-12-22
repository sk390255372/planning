# -*- coding: utf-8 -*-
"""poses -- the geometry behind "click here, and here is the heading".

Drawing a group on the map is a click sequence, and every click sequence has to
answer the same three questions:

  * which way does this line point?   -> heading_between
  * is the click near a lane?         -> project_onto_polyline / snap_to_lanes
  * which way does the LANE go?       -> lane_heading_at

Kept out of the map tool because a map tool cannot be tested without a canvas,
and these three answers are exactly what breaks when snapping or a DIR field is
misread. The tool calls them; the tests call them.
"""
from __future__ import print_function

import math


def heading_between(a, b):
    """Heading from point a to point b in radians, or None when they coincide.

    A drawn line has no arrow: the second click only says which way the rig faces,
    so a zero-length line is a mis-click, not a heading.
    """
    dx = float(b[0]) - float(a[0])
    dy = float(b[1]) - float(a[1])
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return None
    return math.atan2(dy, dx)


def normalise(phi):
    """Wrap an angle into (-pi, pi]."""
    return math.atan2(math.sin(phi), math.cos(phi))


def project_onto_polyline(pts, x, y):
    """(distance, heading, projected point) to the nearest segment, or None.

    ``pts`` is [(x, y), ...] and does NOT repeat its closing vertex. The heading
    is the segment's own direction -- which is why the caller has to apply the
    lane's DIR afterwards: a lane digitised north-to-south but driven south-to-
    north has the same geometry and the opposite heading.
    """
    if not pts or len(pts) < 2:
        return None
    best = None
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        if l2 <= 0.0:
            continue
        t = ((x - ax) * dx + (y - ay) * dy) / l2
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        px = ax + t * dx
        py = ay + t * dy
        d = math.hypot(x - px, y - py)
        if best is None or d < best[0]:
            best = (d, math.atan2(dy, dx), (px, py))
    return best


def lane_heading(segment_heading, lane=None):
    """The heading a vehicle travels on this lane, given the segment direction.

    DIR is 'F' (along the digitised direction) or 'R' (against it). A lane with no
    DIR is treated as forward -- the Forward Planner can be used without a link
    table, and assuming reverse would silently flip half the headings.
    """
    if lane is None:
        return segment_heading
    if (u"%s" % (lane.get("dir") or u"F",)).strip().upper() == u"R":
        return normalise(segment_heading + math.pi)
    return segment_heading


def snap_to_lanes(lanes, x, y, max_dist):
    """(lane code, pose, distance) of the nearest lane centreline within max_dist.

    ``lanes`` is {code: {"pts": [...], "dir": "F"/"R"}} -- what qgisio.read gives.
    Returns None when nothing is close enough, which is the signal to fall back to
    "click again for the direction".
    """
    best = None
    for code, lane in (lanes or {}).items():
        hit = project_onto_polyline(lane.get("pts") or [], x, y)
        if hit is None:
            continue
        dist, seg_heading, point = hit
        if dist > max_dist:
            continue
        if best is None or dist < best[2]:
            heading = lane_heading(seg_heading, lane)
            best = (code, (point[0], point[1], heading), dist)
    return best


def snap_pose_to_lanes(lanes, x, y, phi, max_dist):
    """(pose, distance, lane code) with the POSITION projected onto the nearest lane.

    The opposite of ``snap_to_lanes``: that one keeps the click and takes only the
    lane's heading, because the first version of the drawing tool silently MOVED poses
    and the operator could not get the line they drew. This one moves the position,
    which is what the downstream vehicle needs: a pose that is on the lane, because
    its map matching looks the start up ON the centreline.

    It is OPT-IN and it reports how far it moved. A click further than ``max_dist``
    from every lane is NOT snapped -- pulling a point two metres onto a lane is how a
    mis-click becomes a pose nobody asked for.
    """
    hit = snap_to_lanes(lanes, x, y, max_dist)
    if hit is None:
        return None
    code, lane_pose, dist = hit
    return ((lane_pose[0], lane_pose[1], float(phi)), dist, code)


def trailer_heading(tractor_heading, drawn_point, end_point):
    """Absolute trailer heading from a click that only gives a direction.

    The operator clicks a point in the direction the trailer points, measured from
    the goal position (the same way the ArcMap tool worked: position is the goal
    itself, the second click is a direction). Returns None for a mis-click.
    """
    phi = heading_between(end_point, drawn_point)
    if phi is None:
        return None
    return normalise(phi)


def fold_angle(tractor_heading, trailer_heading):
    """Absolute articulation angle in radians, always >= 0.

    The planner's limit is 72 degrees; drawing a trailer at 90 degrees to the
    tractor is a mis-click, and reporting the angle lets the tool say so before
    the DLL answers code 6.
    """
    delta = normalise(trailer_heading - tractor_heading)
    if delta > math.pi / 2.0:
        delta = math.pi - delta
    elif delta < -math.pi / 2.0:
        delta = -math.pi - delta
    return abs(delta)


def describe_pose(pose):
    return u"(%.2f, %.2f, %.1f°)" % (pose[0], pose[1],
                                     math.degrees(pose[2]) if len(pose) > 2 else 0.0)
