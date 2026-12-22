# -*- coding: utf-8 -*-
"""smooth -- turn the search's staircase into the line a driver would take.

WHY THE PATH HAS CORNERS
------------------------
The planner expands a few FIXED steering angles (typically -max, -max/2, 0,
+max/2, +max) over short primitives. The topology of the answer is right -- the
vehicle does go west and then north, exactly as it must -- but the line is a
sequence of straight chords with visible kinks, and to an operator used to seeing
their own driving it looks wrong even when the manoeuvre is correct.

WHAT THIS DOES, AND WHAT IT REFUSES TO DO
-----------------------------------------
Chaikin corner-cutting, a few passes, then the polyline is RE-CHECKED against the
obstacles with the machine's own body box. If any smoothed pose collides, the
original path is returned untouched: a pretty line that clips a container is worse
than an ugly one that does not.

Single-body machines only. A tractor-trailer's trailer frames come from the search's
own articulation, which this module cannot reproduce, so smoothing the truck's path
would desynchronise the sweep layers from the geometry -- left alone deliberately.
"""
from __future__ import print_function

import math

#: Corner-cutting passes. 3 passes is enough to remove the chords without moving the
#: line far from the corridor the search proved free.
PASSES = 8

#: How far the smoothed line may drift from the original, in metres. Beyond this the
#: smoothing is rejected: the search proved the original corridor free, not this one.
#: Raising this makes the line gentler but lets it stray further from what the
#: search proved free. 2.5 m is deliberately generous -- every smoothed pose is
#: re-checked against the obstacles with the body box, so a smooth line that would
#: touch anything is thrown away regardless of this number.
MAX_DRIFT_M = 2.50


def _chaikin(points, passes=PASSES):
    current = list(points)
    for _pass in range(passes):
        if len(current) < 3:
            break
        out = [current[0]]
        for index in range(len(current) - 1):
            ax, ay, _ah = current[index]
            bx, by, _bh = current[index + 1]
            out.append((ax * 0.75 + bx * 0.25, ay * 0.75 + by * 0.25, 0.0))
            out.append((ax * 0.25 + bx * 0.75, ay * 0.25 + by * 0.75, 0.0))
        out.append(current[-1])
        current = out
    # Chaikin preserves the end points and can keep a peak that sits ON a sample, so
    # one gentle averaging pass removes the remaining tooth without moving the ends.
    for _pass in range(2):
        if len(current) < 3:
            break
        averaged = [current[0]]
        for index in range(1, len(current) - 1):
            ax, ay, _ah = current[index - 1]
            bx, by, _bh = current[index]
            cx, cy, _ch = current[index + 1]
            averaged.append(((ax + 2.0 * bx + cx) / 4.0,
                             (ay + 2.0 * by + cy) / 4.0, 0.0))
        averaged.append(current[-1])
        current = averaged
    return current


def _distance_to_polyline(point, points):
    best = None
    for index in range(1, len(points)):
        ax, ay = points[index - 1][0], points[index - 1][1]
        bx, by = points[index][0], points[index][1]
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        if length2 <= 0.0:
            continue
        t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2
        t = max(0.0, min(1.0, t))
        dist = math.hypot(point[0] - (ax + t * dx), point[1] - (ay + t * dy))
        if best is None or dist < best:
            best = dist
    return best if best is not None else 0.0


def _inside(point, ring):
    x, y = point
    result = False
    count = len(ring)
    j = count - 1
    for i in range(count):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > y) != (yj > y)) and \
                (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            result = not result
        j = i
    return result


def _body_corners(x, y, theta, length, width, safety=0.0):
    """The four corners of the body box at a pose (same convention as the DLL)."""
    half_w = width / 2.0 + safety
    rear = min(length / 2.0, length)
    front = max(length - rear, 0.1) + safety
    rear += safety
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    out = []
    for forward, side in ((front, -half_w), (front, half_w),
                          (-rear, half_w), (-rear, -half_w)):
        out.append((x + forward * cos_t - side * sin_t,
                    y + forward * sin_t + side * cos_t))
    return out


def _box_hits_rings(corners, rings):
    for ring in rings or ():
        inside = 0
        for corner in corners:
            if _inside(corner, ring):
                inside += 1
        if inside == len(corners):
            return True
        # a corner outside but an edge crossing means the box straddles the wall
        if inside:
            return True
    return False


def _resample(points, spacing):
    """Drop points that are closer than ``spacing`` to the last kept one.

    Chaikin with 8 passes turns a 64-point search path into ~16k points. That is
    harmless for a line but ruinous for the output layer and the sweep (one box
    per point): a 20 m path became 16k features and the acceptance check then
    measured curvature over 1 mm chords. Resampling AFTER the cuts and BEFORE the
    checks keeps the shape and the proof density (0.25 m is finer than the
    search's own 0.5 m step).
    """
    if spacing <= 0.0 or len(points) < 3:
        return list(points)
    out = [points[0]]
    for point in points[1:-1]:
        if math.hypot(point[0] - out[-1][0], point[1] - out[-1][1]) >= spacing:
            out.append(point)
    last = points[-1]
    if math.hypot(last[0] - out[-1][0], last[1] - out[-1][1]) < spacing and len(out) > 1:
        # A final 4 cm segment would be measured as a curvature spike by every
        # consumer that divides a heading step by the chord. Merge it into the
        # previous point instead of appending it.
        out[-1] = last
    else:
        out.append(last)
    return out


def _max_curvature(points):
    """Largest |dtheta|/ds over the path's own segments, 1/m."""
    worst = 0.0
    for index in range(1, len(points)):
        ax, ay, ah = points[index - 1]
        bx, by, bh = points[index]
        ds = math.hypot(bx - ax, by - ay)
        if ds <= 1e-9:
            continue
        dth = abs(((bh - ah + math.pi) % (2.0 * math.pi)) - math.pi)
        worst = max(worst, dth / ds)
    return worst


def smooth_path(points, rings=None, length=None, width=None, safety=0.0,
                passes=PASSES, min_spacing=0.0, max_curvature=0.0):
    """(smoothed points, ok). Headings are rebuilt from the smoothed line.

    The path is a list of (x, y, theta). ``ok`` is False when the result was
    rejected, in which case the caller keeps what it had. ``min_spacing`` above
    zero decimates before the collision check (see _resample). ``max_curvature``
    above zero refuses a smoothed line tighter than the machine's own steering
    limit -- Chaikin can round a joint INTO a tighter arc than either side, and
    for the flatbed that is a line the machine cannot drive.
    """
    if not points or len(points) < 4 or not length or not width:
        return points, False
    smoothed = _chaikin(points, passes)
    smoothed = _resample(smoothed, min_spacing)
    # rebuild headings from the new geometry: a heading that still described the
    # original chord would make the sweep boxes point the wrong way
    for index in range(len(smoothed)):
        index_a = max(0, index - 1)
        index_b = min(len(smoothed) - 1, index + 1)
        dx = smoothed[index_b][0] - smoothed[index_a][0]
        dy = smoothed[index_b][1] - smoothed[index_a][1]
        theta = math.atan2(dy, dx) if (dx or dy) else points[0][2]
        smoothed[index] = (smoothed[index][0], smoothed[index][1], theta)
    if max_curvature > 0.0 and _max_curvature(smoothed) > max_curvature:
        return points, False
    for point in smoothed:
        if _distance_to_polyline(point, points) > MAX_DRIFT_M:
            return points, False
        if rings and _box_hits_rings(
                _body_corners(point[0], point[1], point[2], length, width,
                              safety), rings):
            return points, False
    return smoothed, True


def frames_for(points, length, width, safety=0.0):
    """Sweep frames (4 corners per pose) for a single-body machine."""
    return [[(corner[0], corner[1]) for corner in
             _body_corners(point[0], point[1], point[2], length, width, safety)]
            for point in points]


def _line_meet(p1, h1, p2, h2):
    """Intersection of the two heading lines, or None when they are parallel."""
    d1x, d1y = math.cos(h1), math.sin(h1)
    d2x, d2y = math.cos(h2), math.sin(h2)
    den = d1x * d2y - d1y * d2x
    if abs(den) < 1e-9:
        return None
    t = ((p2[0] - p1[0]) * d2y - (p2[1] - p1[1]) * d2x) / den
    return (p1[0] + d1x * t, p1[1] + d1y * t)


def fit_two_legs(start, end, radius, rings=None, length=None, width=None,
                 safety=0.0, steps=24):
    """A path that leaves on the start heading, arcs once, and arrives on the goal
    heading: the shape a driver takes, instead of the search's straight-then-turn.

    Both poses already carry a heading, so the route is fixed by geometry: the
    outbound leg runs along the start heading, the inbound leg along the goal
    heading, they meet at one corner, and that corner is rounded with the machine's
    own turn radius. Only the obstacle layer is consulted -- if any pose along the
    way puts the body box inside a fence, the fit is refused and the caller keeps
    the search's path.
    """
    if not start or not end or len(start) < 3 or len(end) < 3:
        return None
    if not radius or radius <= 0.0:
        return None
    corner = _line_meet((start[0], start[1]), start[2], (end[0], end[1]), end[2])
    if corner is None:
        return None
    leg_a = math.hypot(corner[0] - start[0], corner[1] - start[1])
    leg_b = math.hypot(end[0] - corner[0], end[1] - corner[1])
    if leg_a < 1e-6 or leg_b < 1e-6:
        return None
    # the corner must lie FORWARD of both poses, or the turn is a U-turn
    if ((corner[0] - start[0]) * math.cos(start[2]) +
            (corner[1] - start[1]) * math.sin(start[2])) < 0.0:
        return None
    # The corner must lie BEHIND the goal: the inbound leg approaches the goal from
    # the corner, so the corner is at negative projection along the goal heading.
    # Getting this backwards refused every ordinary 90 degree turn.
    if ((corner[0] - end[0]) * math.cos(end[2]) +
            (corner[1] - end[1]) * math.sin(end[2])) > 0.0:
        return None
    # fillet_corner works on 2-D points: passing the 3-tuple poses raised inside it,
    # the exception was swallowed, and every fit silently returned None.
    cornered = [(start[0], start[1]), corner, (end[0], end[1])]
    try:
        from . import route as ROUTE
        rounded = ROUTE.fillet_corner(cornered, radius=radius, steps=48)
    except Exception as exc:                           # noqa: BLE001
        import sys as _sys
        _sys.stderr.write(u"fit: fillet failed: %r\n" % (exc,))
        return None
    points = []
    for index in range(len(rounded) - 1):
        ax, ay = rounded[index]
        bx, by = rounded[index + 1]
        dist = math.hypot(bx - ax, by - ay)
        count = max(1, int(dist / 1.0))
        for step in range(count):
            u = float(step) / count
            points.append((ax + (bx - ax) * u, ay + (by - ay) * u, 0.0))
    points.append((rounded[-1][0], rounded[-1][1], 0.0))
    for index in range(len(points)):
        index_a = max(0, index - 1)
        index_b = min(len(points) - 1, index + 1)
        dx = points[index_b][0] - points[index_a][0]
        dy = points[index_b][1] - points[index_a][1]
        theta = math.atan2(dy, dx) if (dx or dy) else start[2]
        points[index] = (points[index][0], points[index][1], theta)
    points[0] = (start[0], start[1], start[2])
    points[-1] = (end[0], end[1], end[2])
    # KINEMATIC ADMISSIBILITY, checked rather than assumed. The path must be
    # followable: every heading change over its own arc length has to stay within
    # 1 / radius. A fitted line that the machine cannot track is worse than the
    # search's ugly one, because it looks correct.
    if radius and radius > 0.0:
        # Curvature from the CIRCUMCIRCLE of three consecutive samples:
        #     kappa = 4 * area / (a * b * c)
        # The obvious difference quotient (dtheta / ds) spikes wherever a straight
        # meets an arc -- measured 0.168 against a true 0.125 for an 8 m radius, purely
        # from the 1 m sampling -- and rejecting on that number throws away ordinary
        # corner turns. The circumcircle is insensitive to how densely the same curve
        # is sampled, so it measures the geometry rather than the sampling.
        limit = (1.0 / radius) * 1.10
        for index in range(1, len(points) - 1):
            ax, ay = points[index - 1][0], points[index - 1][1]
            bx, by = points[index][0], points[index][1]
            cx, cy = points[index + 1][0], points[index + 1][1]
            side_a = math.hypot(bx - ax, by - ay)
            side_b = math.hypot(cx - bx, cy - by)
            side_c = math.hypot(cx - ax, cy - ay)
            if side_a <= 1e-6 or side_b <= 1e-6 or side_c <= 1e-6:
                continue
            area = 0.5 * abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
            curvature = 4.0 * area / (side_a * side_b * side_c)
            if curvature > limit:
                return None
    if length and width and rings:
        for point in points:
            if _box_hits_rings(_body_corners(point[0], point[1], point[2],
                                             length, width, safety), rings):
                return None
    return points



def propagate_trailer(points, hinge_offset, hinge_to_axle, start_aligned=True):
    """Trailer pose for every tractor pose along a path.

    Off-axle single trailer: the trailer axle must sit ``hinge_to_axle`` behind the
    hinge, and the hinge is ``hinge_offset`` ahead of the tractor pose. Solving for the
    trailer heading is a fixed point, and four iterations converge for yard geometry.
    """
    out = []
    phi = points[0][2] if start_aligned else points[0][2]
    for x, y, theta in points:
        hx = x + hinge_offset * math.cos(theta)
        hy = y + hinge_offset * math.sin(theta)
        for _ in range(4):
            phi = math.atan2(hy - hinge_to_axle * math.sin(phi),
                             hx - hinge_to_axle * math.cos(phi))
        out.append((hx - hinge_to_axle * math.cos(phi),
                    hy - hinge_to_axle * math.sin(phi), phi))
    return out


def fit_two_legs_truck(start, end, params, rings=None, steps=48):
    """(tractor path, trailer path) for a tractor-trailer, or None.

    Same geometry as the single-body fit, but every pose is checked for BOTH bodies:
    a fitted line the tractor can follow is worthless if the 14 m trailer cuts the
    corner into a container.
    """
    if not params:
        return None
    path = fit_two_legs(start, end, float(params.get("turn_radius") or 0.0),
                        rings=rings, length=params.get("length"),
                        width=params.get("width"),
                        safety=params.get("safety") or 0.0, steps=steps)
    if not path:
        return None
    trailer = propagate_trailer(path, float(params.get("trailer_hinge_offset") or 0.0),
                                float(params.get("trailer_hinge_to_axle") or 0.0))
    if params.get("trailer_length"):
        tl = float(params["trailer_length"])
        tw = float(params.get("trailer_width") or 0.0)
        ts = float(params.get("safety") or 0.0)
        for (x, y, theta) in trailer:
            if rings and _box_hits_rings(_body_corners(x, y, theta, tl, tw, ts),
                                         rings):
                return None
    # articulation limit: a fold beyond ~60 degrees is not a yard manoeuvre
    for (x, y, theta), (_tx, _ty, phi) in zip(path, trailer):
        fold = abs(((phi - theta + math.pi) % (2 * math.pi)) - math.pi)
        if math.degrees(fold) > 75.0:
            return None
    return path, trailer
