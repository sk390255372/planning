# -*- coding: utf-8 -*-
"""goalsnap -- the "摆正" step: turn a drawn end heading to sit against the fence.

WHY THIS EXISTS (the original's own note)
-----------------------------------------
A parked rig is parallel to whatever it is parked against, and the drawn end line
is a sketch rather than a survey. A couple of degrees off is normal, and without
this it comes back as "no path" on a goal that is perfectly reachable.

TWO GATES, AND BOTH ARE NEEDED
------------------------------
``max_dist`` asks whether there is an edge to park against at all; ``max_shift``
asks whether the drawn heading is close enough to it to be the same intention.
Distance alone cannot tell a real edge from an artefact -- a corner of a container
50 m away has a direction too, and rotating the goal onto it would be inventing a
manoeuvre nobody drew.

Both were measured, not chosen: 20 m and 5 degrees. The ArcMap build left a note
that the "a few degrees off causes no-path" premise was never actually measured,
which is exactly why the rotation is CAPPED rather than the function removed.

The heading's *axis* is corrected, not its sense: a drawn line has no arrow, so
the direction it was drawn in is kept and the heading is rotated by the smallest
amount that makes it parallel (mod pi). Reversing a goal's sense would ask a
forward-only planner for a U-turn at the goal.

The edge closest to the point is used rather than the closest polygon: a long thin
fence has edges running several ways, and only the one the end point actually sits
against says anything about the parking direction.
"""
from __future__ import print_function

import math

#: How far a goal may be from the fence edge it aligns to.
GOAL_SNAP_MAX_DIST = 20.0

#: How far the drawn heading may be rotated. 5 degrees.
GOAL_SNAP_MAX_SHIFT = math.radians(5.0)


def nearest_edge_heading(x, y, rings):
    """Direction of the fence edge closest to (x, y).

    Returns (phi, dist), or (None, None) when there is nothing to measure
    against. ``rings`` is a list of [(x, y), ...] rings, open (no repeated
    closing vertex); the last vertex is joined back to the first.
    """
    best_phi = None
    best_d2 = None
    for ring in rings or ():
        n = len(ring)
        if n < 2:
            continue
        for i in range(n):
            ax, ay = ring[i]
            bx, by = ring[(i + 1) % n]
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            if l2 <= 0.0:
                continue
            t = ((x - ax) * dx + (y - ay) * dy) / l2
            if t < 0.0:
                t = 0.0
            elif t > 1.0:
                t = 1.0
            d2 = (x - (ax + t * dx)) ** 2 + (y - (ay + t * dy)) ** 2
            if best_d2 is None or d2 < best_d2:
                best_d2 = d2
                best_phi = math.atan2(dy, dx)
    if best_phi is None:
        return None, None
    return best_phi, math.sqrt(best_d2)


def snap_goal_heading(x, y, phi, rings, max_dist=None, max_shift=None):
    """Rotate ``phi`` onto the nearest fence edge, keeping its sense.

    Returns (phi, dist, snapped, shift):
        phi      the heading to use (unchanged when nothing was snapped)
        dist     distance to that edge, or None when there was no edge at all
        snapped  True only when ``phi`` actually changed
        shift    the rotation the alignment asked for, in radians; returned even
                 when it was refused, so the caller can say by how much
    """
    if max_dist is None:
        max_dist = GOAL_SNAP_MAX_DIST
    if max_shift is None:
        max_shift = GOAL_SNAP_MAX_SHIFT

    edge_phi, dist = nearest_edge_heading(x, y, rings)
    if edge_phi is None:
        return phi, None, False, None

    # Rotate onto the edge's AXIS, keeping the drawn sense.
    if math.cos(phi - edge_phi) < 0.0:
        edge_phi += math.pi
    edge_phi = math.atan2(math.sin(edge_phi), math.cos(edge_phi))
    shift = math.atan2(math.sin(edge_phi - phi), math.cos(edge_phi - phi))

    if dist > max_dist or abs(shift) > max_shift:
        return phi, dist, False, shift
    return edge_phi, dist, True, shift


def describe(x, y, phi, rings):
    """One line for the log/dialog: did it snap, and if not, why not."""
    new_phi, dist, snapped, shift = snap_goal_heading(x, y, phi, rings)
    if dist is None:
        return u"终点摆正：没有可对齐的围栏边，朝向保持原样。"
    if snapped:
        return (u"终点摆正：朝向转了 %.2f°（离围栏边 %.1f m）。"
                % (math.degrees(shift), dist))
    if dist > GOAL_SNAP_MAX_DIST:
        return (u"终点摆正：最近的围栏边在 %.1f m 外（上限 %.0f m），朝向保持原样。"
                % (dist, GOAL_SNAP_MAX_DIST))
    return (u"终点摆正：需要转 %.1f°（上限 %.0f°），太大，朝向保持原样。"
            % (math.degrees(abs(shift or 0.0)), math.degrees(GOAL_SNAP_MAX_SHIFT)))
