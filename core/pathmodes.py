# -*- coding: utf-8 -*-
"""pathmodes -- what a planned line actually asks the machine to do.

WHY THIS EXISTS
---------------
For a full-eight flatbed the travel direction and the body heading are two
different things:

    ARC  : the heading changes and the path follows it. Over one 0.5 m step the
           chord lies half a heading step off the tangent, so |travel - heading|
           is at most ~1.8 deg at full lock.
    CRAB : the heading does NOT change; the machine travels along heading+alpha.

The planner prices both and the DLL path carries (x, y, heading), but the output
layer used to write x,y only. A crab section then looked exactly like an arc,
and the machine's operator had no way to see where it must stop and re-steer.
This module is the one place that turns a path into:

    crab_runs : contiguous sections travelled in crab mode, with their length,
                crab angle, heading and arc-length span
    stops     : the poses where the mode changes (plus a start-of-path stop when
                the first section is crab), i.e. where the machine must halt and
                re-steer all wheels

It is pure Python on purpose: the report, the path attributes and the sidecar
layers all use it, and it must be testable without QGIS or the DLL.

THRESHOLD
---------
The planner's crab steps are 14 and 28 deg. An arc's chord angle is at most
~1.8 deg at the flatbed's full lock. 3 deg sits between the two with a factor of
at least four of margin either way, so a threshold can classify without knowing
which machine produced the path. Anything at or below it is an arc.
"""
from __future__ import print_function

import math

#: Travel-versus-heading angle above which a step counts as crab travel, deg.
CRAB_THRESHOLD_DEG = 3.0

#: A crab run is a section travelled at ONE wheel angle. Changing the crab angle
#: while the body is translating sideways is another stop (all wheels re-steer),
#: so a jump bigger than this ends the run and starts a new one. The planner's
#: crab steps are 14 and 28 deg, so 5 deg separates them with margin and does not
#: split one step's noise.
CRAB_ANGLE_TOL_DEG = 5.0

MODE_ARC = u"ARC"
MODE_CRAB = u"CRAB"
MODE_START = u"START"


def wrap(angle):
    """Wrap to (-pi, pi]."""
    return ((angle + math.pi) % (2.0 * math.pi)) - math.pi


def segment_angles(path):
    """[(crab_deg, length_m, travel_rad, heading_mid_rad), ...] per step.

    The heading is taken at the MIDPOINT of the step. That is the direction a
    chord of a circular arc has, so a pure full-eight arc reads as ~0 deg rather
    than +-half a heading step, and a crab step reads as its alpha exactly.
    """
    out = []
    for index in range(1, len(path or [])):
        ax, ay, ah = path[index - 1][0], path[index - 1][1], path[index - 1][2]
        bx, by, bh = path[index][0], path[index][1], path[index][2]
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            out.append((0.0, 0.0, ah, ah))
            continue
        travel = math.atan2(dy, dx)
        mid = ah + 0.5 * wrap(bh - ah)
        out.append((math.degrees(wrap(travel - mid)), length, travel, mid))
    return out


def _empty():
    return {"crab_runs": [], "stops": [], "crab_m": 0.0, "crab_n": 0,
            "stops_n": 0, "arc_m": 0.0, "length_m": 0.0}


def analyse(path, threshold_deg=CRAB_THRESHOLD_DEG):
    """Classify a path into arc/crab sections. See the module docstring.

    ``path`` is [(x, y, heading), ...]. The returned dict is JSON-friendly:
    every entry is plain numbers/strings/lists, so a caller may cache it.
    """
    result = _empty()
    if not path or len(path) < 2:
        return result
    steps = segment_angles(path)
    result["length_m"] = sum(step[1] for step in steps)

    # Segment i (0-based) runs from path[i] to path[i+1]. A crab run is a
    # maximal set of consecutive crab segments at the SAME wheel angle; a
    # change of angle is a stop, not one long run.
    runs = []
    index = 0
    while index < len(steps):
        crab = steps[index][0]
        if abs(crab) <= float(threshold_deg):
            index += 1
            continue
        first = index
        angle = crab
        index += 1
        while index < len(steps):
            nxt = steps[index][0]
            if abs(nxt) <= float(threshold_deg):
                break
            if abs(nxt - angle) > CRAB_ANGLE_TOL_DEG:
                break
            angle = nxt
            index += 1
        runs.append((first, index - 1))

    # prefix arc length at each POINT: prefix[i] = distance from point 0 to point i
    prefix = [0.0]
    for step in steps:
        prefix.append(prefix[-1] + step[1])

    def _is_crab_segment(segment_index):
        return (0 <= segment_index < len(steps) and
                abs(steps[segment_index][0]) > float(threshold_deg))

    for first, last in runs:
        span = steps[first:last + 1]
        length = sum(step[1] for step in span)
        crab_deg = sum(step[0] for step in span) / len(span)
        i0 = first            # point index where this run starts
        i1 = last + 1         # point index where it ends
        heading = math.degrees(wrap(path[i0][2]))
        result["crab_runs"].append({
            "i0": i0, "i1": i1,
            "crab_deg": crab_deg,
            "length_m": length,
            "start_s": prefix[i0],
            "end_s": prefix[i1],
            "heading_deg": heading,
        })
        result["crab_m"] += length
        result["crab_n"] += 1

        # A mode switch is a stop: the machine cannot change from arc to crab
        # while moving. A crab run that starts at the very first point still
        # needs one (the wheels are re-steered before it moves); one that ends at
        # the goal does not (the goal pose is already a stop).
        if i0 == 0:
            result["stops"].append({
                "i": 0, "s_m": 0.0, "heading_deg": heading,
                "mode_from": MODE_START, "mode_to": MODE_CRAB,
                "angle_from": 0.0, "angle_to": crab_deg})
        elif _is_crab_segment(i0 - 1):
            # Two crab sections at different angles: one CRAB -> CRAB stop.
            result["stops"].append({
                "i": i0, "s_m": prefix[i0],
                "heading_deg": math.degrees(wrap(path[i0][2])),
                "mode_from": MODE_CRAB, "mode_to": MODE_CRAB,
                "angle_from": steps[i0 - 1][0], "angle_to": crab_deg})
        else:
            result["stops"].append({
                "i": i0, "s_m": prefix[i0],
                "heading_deg": math.degrees(wrap(path[i0][2])),
                "mode_from": MODE_ARC, "mode_to": MODE_CRAB,
                "angle_from": 0.0, "angle_to": crab_deg})
        # The next segment (if any) is the first of the following run when it is
        # still crab; that run emits its own CRAB -> ... stop, so do not emit a
        # duplicate CRAB -> ARC at the same pose.
        if i1 < len(path) - 1 and not _is_crab_segment(i1):
            result["stops"].append({
                "i": i1, "s_m": prefix[i1],
                "heading_deg": math.degrees(wrap(path[i1][2])),
                "mode_from": MODE_CRAB, "mode_to": MODE_ARC,
                "angle_from": crab_deg, "angle_to": 0.0})

    result["stops_n"] = len(result["stops"])
    result["arc_m"] = result["length_m"] - result["crab_m"]
    return result
