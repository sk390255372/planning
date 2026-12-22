# -*- coding: utf-8 -*-
"""Bay Planner: the attribute convention, and the checks that police it.

    The convention
    --------------
Every lane carries four fields. They are what turns "a pile of parallel lane
lines" into something a tool can plan from, WITHOUT needing the lanes to touch
each other -- which is the whole point, because surveyed lanes run parallel to
the yards and never join up.

On the LANE layer:

    LANE_CODE text   the code a person uses for the lane           R1
    DIR       text   F = drive along the digitised direction
                     R = drive against it                          R
    IN_IDS    text   lanes that may ENTER this one, ';' separated   T1;T2
    OUT_IDS   text   lanes this one may enter, ';' separated       R1;R2
    BAY_ROW   text   the bay row this lane serves; BLANK = it is
                     not a bay lane                                YC.A

The identity field is called LANE_CODE, NOT LANE_ID, and that is deliberate:
the lane connector's output already has a LANE_ID, and it is a running number
(L001, L002 ...) that means nothing to anybody. The connector puts the usable
code in LANE_NAME (R1, T1 ...). A convention that collided with the existing
field would have silently keyed every reference off the wrong column, so this
one gets its own name and tools/make_bay_fixture.py fills it from LANE_NAME.

On the BAY layer (points):

    ROW       text   which row the point belongs to                YC.A
    SEQ       long   1, 2, 3 ... along the DRIVE direction         1
    HEADING   double the heading the rig parks on, radians         1.5708
    LANE_CODE text   the lane that serves it                       R1

SEQ runs the way the rig drives, not the way the line is digitised -- on a
DIR=R lane those are opposite, and the head bay is the first one the rig meets.

Why DIR exists: a lane digitised south-to-north is driven north-to-south when
it is entered from the shared lane above it. Without DIR the planner would aim
every start pose the wrong way.

Why the head bay matters: bays are reached by driving up the row, so only the
FIRST bay of a row needs a turning path of its own, and the SECOND one is the
last that may need a different approach. Everything past it is reached by
carrying straight on from the second. That is the operator's rule, and it is
what keeps the work list small: two manoeuvres per entering lane per bay row,
not one per bay.

Nothing here imports arcpy, so it can be tested and reasoned about on its own.

`from __future__ import division` is NOT decoration. This module projects points
onto lines, and the projection parameter is a quotient of squared distances.
Under Python 2's integer division `364900 / 792100` is **0**, so a caller that
passes integer coordinates -- which the fixtures and any hand-written test
naturally do -- silently gets the distance to the wrong end of the segment. The
real data comes off shapefiles as floats and was never affected, which is
exactly what made it worth pinning down rather than shrugging at: the bug only
shows up in the tests, and the tests are what we trust.
"""
from __future__ import division, print_function

import math

#: Field names, in the order they are added to the shapefile.
#: LANE_CODE does not collide with the connector's own LANE_ID on purpose --
#: see the note at the top.
ID_FIELD = "LANE_CODE"

LANE_FIELDS = (
    ("LANE_CODE", "TEXT", 32),
    ("DIR", "TEXT", 1),
    ("IN_IDS", "TEXT", 254),
    ("OUT_IDS", "TEXT", 254),
    ("BAY_ROW", "TEXT", 32),
)

BAY_FIELDS = (
    ("ROW", "TEXT", 32),
    ("SEQ", "LONG", 0),
    ("HEADING", "DOUBLE", 0),
    ("LANE_CODE", "TEXT", 32),
)

#: The link table -- design B. This is the ONLY thing a person has to type, and
#: it is kept away from the lane layer so that regenerating the lanes cannot
#: destroy it. Three real columns plus a free-text note.
LINK_FIELDS = (
    ("LANE_CODE", "TEXT", 32),
    ("DIR", "TEXT", 1),
    ("OUT_IDS", "TEXT", 254),
    ("NOTE", "TEXT", 128),
)

LINK_TABLE_NAME = "lane_links.dbf"

DIR_FORWARD = "F"
DIR_REVERSE = "R"

#: Characters that separate ids inside a multi-value field. The lane connector
#: already accepts all of these for its parent/child fields, so the same typing
#: habits work here.
ID_SPLIT = u";,| \t"

#: How far back along the entering lane the start pose is put, in metres.
#: The rig's reference point is the tractor's REAR AXLE: the trailer trails
#: L1 - d1 + trailer_rear_axle_to_rear = 9.83 - 0.459 + 3.45 = 12.821 m behind
#: it and the tractor reaches length - rear_to_rear_axis = 6.369 - 0.932 =
#: 5.437 m ahead, so the whole rig spans 18.258 m.
#: 23 m leaves the trailer clear of the turn with a little room to spare.
RIG_SPAN_M = 18.258
STANDOFF_M = 23.0

#: How far the trailer reaches BEHIND the tractor's rear axle:
#: L1 - d1 + trailer_rear_axle_to_rear = 9.83 - 0.459 + 3.45 = 12.821. This is
#: the only hard
#: requirement on a start pose -- the trailer has to be on the lane, or the
#: planner is handed a rig that is already off the road.
TRAILER_BEHIND_M = 12.821

#: How far INTO a plain target lane the goal is put, measured from that lane's
#: entry end along its own drive direction.
#:
#: Zero -- the entry end itself -- is where a junction is, and a goal sitting in
#: a junction is expensive: measured on the trial, the same manoeuvre with its
#: goal at the entry end took 36.9 s and 2.31 M nodes, and with the goal moved
#: 23 m in it took 9.4 s and 0.80 M nodes. The planner was also having to shift
#: the goal 21.86 m to reach anything, against 9.94 m afterwards, which is what
#: "the goal is in the wrong place" looks like from the outside.
#:
#: This is the mirror of STANDOFF_M: the rig waits 23 m BEFORE the turn and
#: finishes 23 m AFTER it, so neither end of the manoeuvre is in the junction.
GOAL_INTO_M = 23.0

#: The FLOOR under GOAL_INTO_M: the rig's own length, because "the rig has
#: entered this lane" means the whole rig is on it.
#:
#: Nothing may place a goal at a lane's entry end. That end is the junction, and
#: a manoeuvre whose goal sits in the junction is the manoeuvre that loops: on
#: the trial's top-left corner (T1 west -> L1 south, lanes meeting at a right
#: angle with a 10 m gap to the fence) joining the two lane ends gives 60.5 m of
#: path against 46.5 m when the goal is 23 m into L1. The loop is not the
#: planner being silly, it is the only way to turn a 19 m rig through 90 degrees
#: in 10 m -- so the fix is to stop asking for it.
#:
#: GOAL_INTO_M is a preference and may be shortened when a project's lanes are
#: too short to hold it. This is not: below it the manoeuvre is SKIPPED and
#: reported, because a pose at the entry end is worse than no pose at all.
GOAL_MIN_INTO_M = RIG_SPAN_M

#: Which point of a bay row is its HEAD bay, 1-based. One: the first point.
#:
#: It was 4 for a while, because the rows were built with the first three slots
#: in them and those slots sit inside the turn off the entry lane. That put the
#: workaround in the wrong place. A bay point nobody can park on is not a bay
#: point, so the ROWS no longer contain them (tools/make_bay_fixture.py,
#: BAY_SKIP_POINTS) and the head bay is simply the first one that exists.
#:
#: Kept configurable as "head_bay_index" for a project whose survey data does
#: carry unusable leading points.
HEAD_BAY_INDEX = 1

#: How close an entering lane's exit point has to be to the target lane's
#: ENTRY end before the pair is believable. The trial's lanes sit 10 m apart at
#: the corners; a real yard's are tens of metres. Kept loose on purpose -- this
#: is a check that catches a wrong DIR or a mis-typed id, not a tolerance the
#: planner depends on.
ENTRY_JOIN_M = 60.0

#: A turn whose headings are more opposed than this is a U-turn, and a one-way
#: lane network has no U-turns in it. Measured on the trial: every intended
#: manoeuvre is a left turn at about 90 deg.
WRONG_WAY_DEG = 135.0


def parse_ids(text):
    """Split a multi-value id field. No id, or a blank field, gives []."""
    out = []
    if not text:
        return out
    # PORT NOTE: the original was
    #     for ch in (text if isinstance(text, unicode) else text.decode(...)):
    # which raises NameError on Python 3 for any non-str input, because `unicode`
    # no longer exists and a py3 `str` has no .decode(). Shapefile TEXT fields
    # reach here as str, so decoding bytes first is the only case left.
    if isinstance(text, bytes):
        text = text.decode("utf-8", "replace")
    buf = u""
    for ch in text:
        if ch in ID_SPLIT:
            if buf:
                out.append(buf)
            buf = u""
        else:
            buf += ch
    if buf:
        out.append(buf)
    return out


def join_ids(ids):
    return u";".join(ids)


def point_to_polyline(p, pts):
    """Perpendicular distance from a point to a polyline."""
    best = None
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        vx, vy = b[0] - a[0], b[1] - a[1]
        L2 = vx * vx + vy * vy
        if L2 < 1e-12:
            d = math.hypot(p[0] - a[0], p[1] - a[1])
        else:
            t = ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / L2
            t = max(0.0, min(1.0, t))
            d = math.hypot(p[0] - (a[0] + t * vx), p[1] - (a[1] + t * vy))
        if best is None or d < best:
            best = d
    return best


def arc_length_of_projection(lane, point):
    """How far along the lane's DRIVE direction the nearest point to `point` is.

    This is where a driver actually turns. On the trial, the shared lanes T and
    B run 890 m past the middle lanes, so the turn into R1 happens roughly
    400 m along T -- nowhere near T's end. Parking the start pose at the lane's
    end, which is what this used to do, put it half a kilometre from the turn.
    """
    pts = lane["pts"]
    if len(pts) < 2:
        return None
    if (lane.get("dir") or DIR_FORWARD).upper() == DIR_REVERSE:
        pts = list(reversed(pts))
    best = None
    acc = 0.0
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        vx, vy = b[0] - a[0], b[1] - a[1]
        seg = math.hypot(vx, vy)
        if seg < 1e-12:
            continue
        t = ((point[0] - a[0]) * vx + (point[1] - a[1]) * vy) / (seg * seg)
        t = max(0.0, min(1.0, t))
        foot = (a[0] + t * vx, a[1] + t * vy)
        d = math.hypot(point[0] - foot[0], point[1] - foot[1])
        if best is None or d < best[0]:
            best = (d, acc + t * seg)
        acc += seg
    return None if best is None else best[1]


def polyline_distance(pts_a, pts_b):
    """Shortest distance between two polylines.

    This, not "where does the target lane begin", is what "do these two lanes
    meet" means. A vehicle joins a long lane PART WAY ALONG it: entering B1
    from R1 happens at x=410, while B1's own entry end is 430 m away at its
    western tip. Measuring to that end flagged every middle-lane-to-B pair as
    430 m apart when the two lines are 10 m apart. The lanes are straight here,
    so checking every vertex of one against the other's segments is exact.
    """
    best = None
    for p in pts_a:
        d = point_to_polyline(p, pts_b)
        if d is not None and (best is None or d < best):
            best = d
    for p in pts_b:
        d = point_to_polyline(p, pts_a)
        if d is not None and (best is None or d < best):
            best = d
    return best


def ends_along_drive(lane):
    """(entry point, exit point) in the order the rig meets them.

    This is what makes DIR load bearing. A one-way lane is entered at ONE end
    and left at the other; without DIR the two are the digitised ends, which is
    backwards on every reverse lane.
    """
    pts = lane["pts"]
    if len(pts) < 2:
        return None, None
    if (lane.get("dir") or DIR_FORWARD).upper() == DIR_REVERSE:
        return pts[-1], pts[0]
    return pts[0], pts[-1]


def exit_heading(lane):
    """Heading at the exit end, i.e. the direction the rig is pointing when it
    leaves the lane and starts the turn."""
    entry, exit_ = ends_along_drive(lane)
    if exit_ is None:
        return None
    pts = lane["pts"]
    if (lane.get("dir") or DIR_FORWARD).upper() == DIR_REVERSE:
        a, b = pts[1], pts[0]
    else:
        a, b = pts[-2], pts[-1]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def entry_heading(lane):
    """Heading the rig is pointing when it has just entered the lane."""
    entry, exit_ = ends_along_drive(lane)
    if entry is None:
        return None
    pts = lane["pts"]
    if (lane.get("dir") or DIR_FORWARD).upper() == DIR_REVERSE:
        a, b = pts[-1], pts[-2]
    else:
        a, b = pts[0], pts[1]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _turn_deg(from_lane, to_lane):
    """How much the rig turns going from `from_lane`'s exit into `to_lane`.

    0 = straight through, 90 = a right angle, 180 = straight back the way it
    came. Returns None when either heading is unavailable.
    """
    h1 = exit_heading(from_lane)
    h2 = entry_heading(to_lane)
    if h1 is None or h2 is None:
        return None
    d = (h2 - h1 + math.pi) % (2.0 * math.pi) - math.pi
    return abs(math.degrees(d))


def drive_direction(lane):
    """(dx, dy) unit vector of travel, honouring DIR.

    The digitised direction is first vertex -> last, which is how the lane
    connector writes them and what tests/test_lane_connector.py pins.
    """
    pts = lane["pts"]
    dx, dy = pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1]
    d = math.hypot(dx, dy)
    if d < 1e-9:
        return 0.0, 0.0
    dx, dy = dx / d, dy / d
    if (lane.get("dir") or DIR_FORWARD).upper() == DIR_REVERSE:
        return -dx, -dy
    return dx, dy


def pose_along(lane, metres_from_entry):
    """Pose at `metres_from_entry` along the lane's drive direction.

    Returns (x, y, heading) with heading in radians. Clamped to the lane, and
    returns None when the lane is too short to carry a rig at all.
    """
    pts = lane["pts"]
    dx, dy = drive_direction(lane)
    if dx == 0.0 and dy == 0.0:
        return None
    ordered = list(pts) if (lane.get("dir") or DIR_FORWARD).upper() != DIR_REVERSE \
        else list(reversed(pts))
    if metres_from_entry < 0.0:
        return None
    acc = 0.0
    for i in range(len(ordered) - 1):
        a, b = ordered[i], ordered[i + 1]
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg < 1e-9:
            continue
        if acc + seg >= metres_from_entry:
            t = (metres_from_entry - acc) / seg
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            return (x, y, math.atan2(dy, dx))
        acc += seg
    return None


def turn_start_pose(entry_lane, target_lane, standoff=STANDOFF_M):
    """Where the rig waits before turning into `target_lane`.

    Measured from the TURN POINT, not from the entry lane's end.

    This used to back off from the lane's far end, and the geometry check
    caught why that is wrong: the trial's shared lanes T and B run 890 m past
    the middle lanes, so a vehicle on T turns into R1 about 400 m along T. A
    pose at T's end is half a kilometre from the turn it is supposed to make.
    The turn point is the point on the entry lane nearest the target's ENTRY
    end.

    HOW FAR BACK is a preference, not a constraint, and it is capped by what
    the lane can actually give:

        usable = distance from the lane's start to the turn point
                 minus TRAILER_BEHIND_M, because the trailer trails 12.821 m
                 behind the tractor's rear axle and has to be ON the lane
        back   = min(standoff, usable)

    The hard requirement is only the trailer's 12.821 m. 23 m is what makes the
    start pose look like ordinary straight running rather than the middle of a
    turn -- useful for the planner, but a lane shorter than 23 m can still host
    a perfectly good manoeuvre. Treating the preference as a requirement is
    what threw those manoeuvres away with "not enough room to back off".

    Returns None only when the lane genuinely cannot hold the rig behind the
    turn point; the caller reports that rather than inventing a pose.
    """
    target_entry, _unused = ends_along_drive(target_lane)
    if target_entry is None:
        return None
    if drive_direction(entry_lane) == (0.0, 0.0):
        return None
    # The junction, not target_entry: see junction_of. target_entry is where the
    # survey started drawing the lane, which on a lane that runs past several
    # destinations is nowhere near this turn, and on this fixture differs by
    # 10 m between two otherwise identical corners.
    cross = junction_of(entry_lane, target_lane)
    s = arc_length_of_projection(entry_lane, cross or target_entry)
    if s is None:
        return None
    usable = s - TRAILER_BEHIND_M
    if usable <= 0.0:
        return None
    return pose_along(entry_lane, s - min(float(standoff), usable))



def _closest_on_lane(lane, point):
    """The point on the lane's centreline nearest `point`, as map coordinates."""
    pts = lane["pts"]
    best = None
    for i in range(1, len(pts)):
        (x0, y0), (x1, y1) = pts[i - 1], pts[i]
        vx, vy = x1 - x0, y1 - y0
        L2 = vx * vx + vy * vy
        if L2 < 1e-12:
            continue
        t = ((point[0] - x0) * vx + (point[1] - y0) * vy) / L2
        t = max(0.0, min(1.0, t))
        fx, fy = x0 + t * vx, y0 + t * vy
        d = math.hypot(point[0] - fx, point[1] - fy)
        if best is None or d < best[0]:
            best = (d, (fx, fy))
    return best[1] if best else None


def junction_of(entry_lane, target_lane):
    """Where the two lanes cross, as a map point.

    The surveyed lanes are independent lines that CROSS at a junction; they do
    not share a node, and neither is guaranteed to start or stop there. So the
    junction is taken from the geometry -- the closest approach between the two
    centrelines -- and not from either lane's end.

    That distinction is what makes the rule portable. The trial's lanes were all
    drawn from the fence outward, so L1 and S1 stopped exactly at a junction
    while T1 and B1 ran 10 m past one, and the SAME rule then produced a start
    23 m from the corner on one side and 33 m from it on the other. Measured as
    a pose pair that is the difference between planning in 2230 nodes and not
    planning at all. Nothing about the operator's drawing should decide it.
    """
    if not target_lane.get("pts") or not entry_lane.get("pts"):
        return None
    best = None
    for pt in (target_lane["pts"][0], target_lane["pts"][-1]):
        foot = _closest_on_lane(entry_lane, pt)
        if foot is None:
            continue
        # refine once from the foot, which is exact for perpendicular lanes
        foot2 = _closest_on_lane(target_lane, foot)
        if foot2 is None:
            continue
        d = math.hypot(foot2[0] - foot[0], foot2[1] - foot[1])
        if best is None or d < best[0]:
            best = (d, foot2)
    return best[1] if best else None


#: Edges shorter than this are ignored when asking "which fence is this bay
#: parked against".  A constraint layer is the FE plus 32-gon cushion circles at
#: the corners; each cushion segment is ~0.1 m long and its bearing is whatever
#: that piece of the circle happens to point at, so it would win the "nearest
#: edge" contest for any bay near a corner and report a bogus fence angle.
#: Real fence segments are metres long; 1 m keeps every real edge and drops the
#: cushions.
MIN_FENCE_EDGE_M = 1.0


def nearest_fence_edge(rings, pt, min_edge_m=MIN_FENCE_EDGE_M):
    """(distance, direction_rad) of the fence edge nearest `pt`.

    Distance is to the edge SEGMENT, and the direction is that segment's own
    bearing, so a stepped fence reports the local wall the rig would park
    against rather than the block's overall orientation.

    Segments shorter than `min_edge_m` are skipped: on a constraint layer they
    are cushion-circle facets, not fence, and their arbitrary bearings would
    otherwise produce false "parked at a skew" warnings.
    """
    best = None
    for ring in rings:
        for i in range(1, len(ring)):
            (x0, y0), (x1, y1) = ring[i - 1], ring[i]
            vx, vy = x1 - x0, y1 - y0
            L2 = vx * vx + vy * vy
            if L2 < 1e-12 or math.sqrt(L2) < min_edge_m:
                continue
            t = ((pt[0] - x0) * vx + (pt[1] - y0) * vy) / L2
            t = max(0.0, min(1.0, t))
            d = math.hypot(pt[0] - (x0 + t * vx), pt[1] - (y0 + t * vy))
            if best is None or d < best[0]:
                best = (d, math.atan2(vy, vx))
    return best


def bay_lane_heading_warnings(lanes, bays, opposite_deg=135.0):
    """Bays whose HEADING points against the lane's direction of travel.

    The Forward Planner is FORWARD-ONLY: every manoeuvre goes from the start
    pose to the goal pose without reversing. A goal whose heading is ~180 deg
    from the direction the rig arrives on is therefore asking for a U-turn (or
    a reverse-in) inside one manoeuvre. On bay_angled the V_W lane is digitised
    south but driven north (DIR=R), while its bays carry HEADING = south; the
    H2>V_W groups (G3/G4) then exhaust the whole search budget (code 5) while
    the same goal with the heading flipped plans in seconds.

    Warning, not error: a project might mean a reverse-in manoeuvre and plan it
    elsewhere. But it should not be discovered only after a multi-minute search.
    One warning per (row, lane), not per bay, so a 60-bay row does not flood the
    report.
    """
    out = []
    if not lanes or not bays:
        return out
    tol = math.radians(max(0.0, float(opposite_deg)))
    seen = set()
    for b in bays:
        hd = b.get("heading")
        if hd is None:
            continue
        lane = lanes.get((b.get("lane_id") or u"").strip())
        if not lane:
            continue
        dd = drive_direction(lane)
        if abs(dd[0]) < 1e-9 and abs(dd[1]) < 1e-9:
            continue
        lane_hdg = math.atan2(dd[1], dd[0])
        diff = hd - lane_hdg
        diff = (diff + math.pi) % (2.0 * math.pi) - math.pi
        if abs(diff) < tol:
            continue
        key = ((b.get("row") or u""), (b.get("lane_id") or u""))
        if key in seen:
            continue
        seen.add(key)
        out.append((u"warn",
                    u"%s 的贝位 HEADING %.1f° 与车道 %s 的行驶方向 %.1f° 几乎相反"
                    u"（差 %.0f°）。Forward Planner 只前进，这个终点等于要求"
                    u"在单个机动里掉头/倒车，通常会 code 5 或绕圈。请确认 "
                    u"HEADING 是不是应该沿行驶方向（或 DIR 是否写反）。"
                    % (key[0] or u"?", math.degrees(hd), key[1],
                       math.degrees(lane_hdg), math.degrees(abs(diff)))))
    return out


def bay_heading_warnings(bays, rings, near_m=6.0, tol_deg=10.0):
    """Bays parked at a SKEW to the fence they sit against.

    There are exactly two safe ways to leave a 19 m rig beside a wall it must not
    touch:

      * PARALLEL to it -- the flank ends up half a rig-width away;
      * PERPENDICULAR, nose in or out -- the front or the back is the closest
        thing, and the rest of the rig runs away from the wall.

    Anything in between puts a corner into the wall. On the variant map, bays at
    -64 deg against axis-aligned blocks collided on every group (code 2); the
    same bays at -90 deg planned. The operator's real yard sits at -52.8 deg
    because THEIR fence runs at -52.8 deg there -- the rule is the RELATIONSHIP,
    not the number.

    Only bays actually near the fence are checked: a bay 18 m in has room to be
    parked at any angle, and warning about those turned 27% of the real yard's
    1071 bays into noise.

    Warnings, not errors: a rough fence outline can legitimately deviate, and the
    planner is still the final judge of what fits.
    """
    out = []
    if not rings:
        return out
    tol = math.radians(max(0.0, float(tol_deg)))
    for b in bays:
        hd = b.get("heading")
        pt = b.get("pt")
        if hd is None or pt is None:
            continue
        got = nearest_fence_edge(rings, pt)
        if got is None:
            continue
        dist, edge = got
        if dist > near_m:
            continue                       # far enough in for any angle
        diff = hd - edge
        while diff > math.pi:
            diff -= 2.0 * math.pi
        while diff < -math.pi:
            diff += 2.0 * math.pi
        # distance from the nearest of {0 deg, 90 deg}: 0 means parallel to the
        # fence, 90 means nose-in/out, and both are safe
        folded = abs(diff) % math.pi
        if folded > math.pi / 2.0:
            folded = math.pi - folded
        off_parallel = folded
        off_ortho = abs(math.pi / 2.0 - folded)
        if min(off_parallel, off_ortho) > tol:
            out.append((u"warn",
                        u"%s SEQ %r 的 HEADING %.1f° 与最近的围栏边 %.1f° 既不平行也"
                        u"不垂直（差 %.1f°，围栏距离 %.2f m）：贴围栏停车会有一个角插进"
                        u"围栏，停不进去"
                        % (b.get("row") or u"?", b.get("seq"), math.degrees(hd),
                           math.degrees(edge), math.degrees(min(off_parallel,
                                                                off_ortho)),
                           dist)))
    return out


def heads_of_row(bays, index=None):
    """The head bay and the second bay of a row.

    NOT the first point of the row. The first few positions are inside the turn
    a rig makes coming off the entry lane -- the real yard's own numbering shows
    it: every row there starts at 2 and skips the first slot. The operator's
    rule is that the head bay is the FOURTH or FIFTH point, so the head is
    whichever bay sits at that index and the "second" one is the next after it.

    `index` is 1-based, so index=4 means "the 4th point of the row". Default
    comes from HEAD_BAY_INDEX and can be overridden per project in the config.

    Returns (head, second), either of which is None when the row is too short.
    """
    if index is None:
        index = HEAD_BAY_INDEX
    if not bays or index < 1:
        return None, None
    ordered = sorted(bays, key=lambda b: b["seq"])
    head = ordered[index - 1] if len(ordered) >= index else None
    second = ordered[index] if len(ordered) > index else None
    return head, second


def merge_lanes(lane_rows, link_rows, bay_rows):
    """Combine the three layers into the dict validate() and the generator use.

    Design B: the attributes live in a SEPARATE TABLE keyed by lane code, not on
    the lane layer.

    Why. The lane layer is the lane connector's output and it is REGENERATED
    routinely -- change a surveyed point, click again, and the connector writes
    a brand new shapefile. Anything stored on the lanes dies with them. On the
    real yard that is 960 lanes' worth of hand-typed connections lost in one
    click.

    So:

        lane layer   (connector output)   read only, disposable
            LANE_NAME  the chain code, which is the key
        link table   (hand kept)          survives every regeneration
            LANE_CODE  DIR  OUT_IDS  [NOTE]
        bay layer    (surveyed points)
            ROW  SEQ  HEADING  LANE_CODE

    Two columns of the old design are gone, and each removal deletes a way to
    get it wrong:

      * IN_IDS is the INVERSE of OUT_IDS, so it is computed here. The old
        design made both hand-typed and then cross-checked them; with one
        direction there is nothing to disagree.
      * BAY_ROW is implied by the bay layer -- a lane serves the row its own
        bays name. Storing it again on the lane was a second place to type it.

    `lane_rows` is {code: {"pts": [...]}}, `link_rows` is a list of dicts with
    lane_code/dir/out_ids, `bay_rows` is a list of bay dicts.
    """
    links = {}
    for r in link_rows:
        code = (r.get("lane_code") or u"").strip()
        if code:
            links[code] = r
    bays_by_lane = {}
    for b in bay_rows:
        bays_by_lane.setdefault((b.get("lane_id") or u"").strip(), []).append(b)

    out = {}
    for code in lane_rows:
        lk = links.get(code) or {}
        outs = (lk.get("out_ids") or u"").strip()
        rows = sorted(set((b.get("row") or u"").strip()
                          for b in bays_by_lane.get(code, [])))
        bay_row = u";".join(r for r in rows if r)
        out[code] = {
            "pts": lane_rows[code]["pts"],
            "dir": (lk.get("dir") or u"").strip() or DIR_FORWARD,
            "out_ids": outs,
            "bay_row": bay_row,
            "in_ids": u"",                  # filled in below
            "note": (lk.get("note") or u"").strip(),
        }

    # IN_IDS is the inverse of OUT_IDS. Doing it here, once, is the whole point
    # of the design. Sorted, so the derived value is stable run to run --
    # tests compare these strings.
    _rev = {}
    for code in out:
        for ref in parse_ids(out[code]["out_ids"]):
            if ref in out:
                _rev.setdefault(ref, []).append(code)
    for code in out:
        out[code]["in_ids"] = join_ids(sorted(_rev.get(code, [])))
    return out


def derive_groups(lanes, bays, head_index=None):
    """Turn the merged lanes into the list of manoeuvres to plan.

    For every (entry lane, target lane) pair the link table declares:

      * target is a BAY lane -> TWO manoeuvres, ending at the head bay (SEQ 1)
        and at the SECOND bay (SEQ 2). Past the second bay the rig simply
        carries straight on up the row, which is the operator's rule and the
        reason a 63-bay row costs two plans rather than sixty-three.
      * target is any other lane -> ONE manoeuvre, ending where the rig has just
        entered that lane, i.e. at its ENTRY end facing along its own direction.
        Not at the far end: the goal is "I am now on this lane", not "I have
        driven to the end of it".

    The start pose is turn_start_pose(), which backs off along the ENTRY lane
    from the point nearest the target -- not from the entry lane's end, which on
    a shared lane that runs past several destinations is nowhere near the turn.

    Returns (groups, skipped). `groups` entries are
        {"src", "dst", "case", "start": (x,y,th), "end": (x,y,th), "bay_row",
         "seq"}
    `skipped` is [(src, dst, case, reason)] -- reported, never silently dropped.
    """
    groups, skipped = [], []
    for src in sorted(lanes):
        for dst in parse_ids(lanes[src].get("out_ids")):
            if dst not in lanes:
                continue                      # validate() already flagged it
            start = turn_start_pose(lanes[src], lanes[dst])
            if start is None:
                skipped.append((src, dst, u"-",
                                u"%s 上没有放得下整车的转向点（回退 %.0f m 不够）"
                                % (src, STANDOFF_M)))
                continue
            # BAY_ROW is a ';'-separated list. A crossroads lane has a row on
            # EACH side of it (V_W serves both the SW and the NW block), so the
            # lane declares "V_W_A;V_W_B". Comparing that whole string against a
            # single bay row matched nothing and every side-lane group was
            # skipped with "0 points on row V_W_A;V_W_B".
            rows = parse_ids(lanes[dst].get("bay_row"))
            row = u";".join(rows)
            if rows:
                rb = [b for b in bays
                      if (b.get("row") or u"").strip() in rows
                      and (b.get("lane_id") or u"").strip() == dst]
                # order by row then seq so "head" and "second" are taken from
                # the first row consistently rather than interleaved
                rb.sort(key=lambda b: ((b.get("row") or u""), b.get("seq") or 0))

                # A bay is only reachable if it lies AHEAD along the target lane's
                # drive direction from the junction. Dropping this check produced
                # groups that could never be planned: on the crossroads map
                # H3>V_W asked for a bay 250 m BEHIND the junction on a northbound
                # lane, so the rig would have had to drive the wrong way up a
                # one-way lane. The planner spent 330 s and returned code 5, which
                # reads like a hard manoeuvre rather than an impossible one.
                try:
                    _j = junction_of(lanes[src], lanes[dst])
                    _sj = (arc_length_of_projection(lanes[dst], _j)
                           if _j else None)
                    if _sj is not None:
                        _ahead = []
                        for _b in rb:
                            _sb = (arc_length_of_projection(lanes[dst], _b["pt"])
                                   if _b.get("pt") else None)
                            if _sb is None or _sb >= _sj - 0.5:
                                _ahead.append(_b)
                        if not _ahead:
                            skipped.append((src, dst, u"-",
                                            u"%s 上的贝位都在路口【后方】，"
                                            u"沿行驶方向到不了" % dst))
                            continue
                        rb = _ahead
                except Exception:
                    pass
                head, second = heads_of_row(rb, head_index)
                for case, b in ((u"head", head), (u"second", second)):
                    if b is None:
                        skipped.append((src, dst, case,
                                        u"贝位排 %s 上只有 %d 个点" % (row, len(rb))))
                        continue
                    if b.get("heading") is None:
                        skipped.append((src, dst, case,
                                        u"%s SEQ %d 没有 HEADING"
                                        % (row, b.get("seq"))))
                        continue
                    groups.append({
                        "src": src, "dst": dst, "case": case,
                        "start": start,
                        "end": (b["pt"][0], b["pt"][1], float(b["heading"])),
                        "bay_row": row, "seq": b.get("seq")})
            else:
                # NOT the entry end: that is the junction, and a goal in a
                # junction costs several times what one 23 m in does. See
                # GOAL_INTO_M.
                end_pt, _exit = ends_along_drive(lanes[dst])
                th = entry_heading(lanes[dst])
                if end_pt is None or th is None:
                    skipped.append((src, dst, u"lane", u"%s 没有几何" % dst))
                    continue
                # 23 m PAST THE JUNCTION along the target lane, not 23 m past
                # wherever the survey stopped drawing it.
                cross = junction_of(lanes[src], lanes[dst])
                s_j = arc_length_of_projection(lanes[dst], cross) if cross else 0.0
                if s_j is None:
                    s_j = 0.0
                pos = pose_along(lanes[dst], s_j + GOAL_INTO_M)
                if pos is None:
                    # Shorter than the preferred inset: step down to the floor,
                    # the rig's own length -- still inside the lane, still clear
                    # of the junction.
                    pos = pose_along(lanes[dst], s_j + GOAL_MIN_INTO_M)
                if pos is None:
                    # Even the floor does not fit. Do NOT invent a pose at the
                    # lane's entry end: that is the junction, and a goal in the
                    # junction is the case this rule exists to prevent. Report
                    # it, so a project whose lanes are too short shows up as
                    # skips instead of as paths that loop around every corner.
                    skipped.append((src, dst, u"lane",
                                    u"%s 太短：放不下整车长度 %.2f m 的目标位姿"
                                    % (dst, GOAL_MIN_INTO_M)))
                    continue
                groups.append({
                    "src": src, "dst": dst, "case": u"lane",
                    "start": start, "end": (pos[0], pos[1], pos[2]),
                    "bay_row": u"", "seq": None})
    # --- drop manoeuvres that repeat a pose pair ---------------------------
    #
    # Two lane records drawn on the same physical line (the same route digitised
    # twice, a copy-paste that kept the geometry, a genuine two-way aisle) each
    # declare their own links, so every pair they share produces the same start
    # and end pose twice. Planning it twice costs double the search and writes
    # two rows where the operator sees one curve. Measured on the dead-end
    # fixture with V_W duplicated as V_W_BIDI: 5 groups derived, 4 distinct.
    #
    # Rounded to a centimetre: the poses come from the same geometry, so they
    # are equal to far better than that, and the rounding cannot merge two
    # genuinely different bays (they are a whole bay spacing apart).
    _seen = {}
    _kept = []
    for _g in groups:
        try:
            _k = (round(float(_g["start"][0]), 2), round(float(_g["start"][1]), 2),
                  round(float(_g["end"][0]), 2), round(float(_g["end"][1]), 2))
        except (KeyError, IndexError, TypeError, ValueError):
            _kept.append(_g)
            continue
        if _k in _seen:
            # Four fields, matching every other skipped entry: (src, dst, case,
            # reason). The Bay Planner formats them with "%s -> %s %s: %s", so a
            # two-tuple here raised TypeError while it was building its report.
            skipped.append((_g.get("src"), _g.get("dst"), _g.get("case"),
                            u"same start and end pose as %s" % _seen[_k]))
            continue
        _seen[_k] = u"%s>%s#%s" % (_g.get("src"), _g.get("dst"), _g.get("case"))
        _kept.append(_g)
    groups = _kept

    return groups, skipped


def group_key(g):
    """A stable identity for one derived manoeuvre.

    Stored alongside the group so that re-deriving REPLACES what this tool made
    last time and leaves every hand-drawn group alone. The Forward Planner's own
    matcher only looks at start/end coordinates, which cannot tell a regenerated
    group from a hand-drawn one that happens to land nearby.
    """
    key = u"%s>%s#%s" % (g["src"], g["dst"], g["case"])
    # Inferred V16 groups need the bay row in their identity: different rows
    # can share a bay LANE_CODE (YC.A and YC.B both use V02_03).  Only inferred
    # groups opt in, so the legacy keys/tests are unchanged.
    if g.get(u"infer"):
        key += u"@%s:%s" % (g.get(u"bay_row") or u"", g.get(u"seq"))
    return key


def group_goal_heading_problem(lanes, group, opposite_deg=135.0):
    """Why a bay manoeuvre cannot be planned by the forward-only planner.

    The goal of a bay manoeuvre is the bay point with its HEADING. If that
    heading is ~180 deg from the target lane's direction of travel, the rig would
    have to finish facing the way it came -- a U-turn or a reverse-in. The
    Forward Planner plans forward-only, so it cannot do that in one manoeuvre:
    the search explores until the expansion budget is gone and returns code 5.
    Measured on bay_angled G3: original heading never returned within 180 s;
    the same poses with the goal heading flipped 180 deg planned in 3.8 s.

    Returning a reason here lets the Bay Planner leave such a group OUT of the
    queue, instead of putting the operator through a multi-minute search that
    cannot succeed. A warning in validate() says the same thing earlier.
    """
    if not lanes or not group:
        return None
    if (group.get("case") or u"") not in (u"head", u"second"):
        return None                       # lane goals are entry headings
    lane = lanes.get((group.get("dst") or u"").strip())
    if not lane:
        return None
    dd = drive_direction(lane)
    if abs(dd[0]) < 1e-9 and abs(dd[1]) < 1e-9:
        return None
    try:
        hd = float(group["end"][2])
    except (KeyError, IndexError, TypeError, ValueError):
        return None
    lane_hdg = math.atan2(dd[1], dd[0])
    diff = (hd - lane_hdg + math.pi) % (2.0 * math.pi) - math.pi
    if abs(diff) < math.radians(max(0.0, float(opposite_deg))):
        return None
    return (u"目标贝位 %s 的 HEADING %.0f° 与车道 %s 的行驶方向 %.0f° 几乎相反"
            u"（差 %.0f°）。Forward Planner 只前进，这个终点等于要求掉头/倒车，"
            u"规划不出来；请确认 HEADING 是否应沿行驶方向（或 DIR 是否写反）。"
            % (group.get("bay_row") or u"?", math.degrees(hd),
               group.get("dst") or u"?", math.degrees(lane_hdg),
               math.degrees(abs(diff))))


def overlapping_lanes(lanes):
    """Pairs of lanes whose centrelines are the same line.

    A duplicate lane is legal data but it silently doubles every manoeuvre that
    touches it, so validate() says so rather than letting the operator wonder why
    a 4-bay yard needed 5 plans. Sampled midpoints are enough: a real duplicate
    is a copy, not a near miss, and a near miss that close would be a drawing
    error worth knowing about anyway.
    """
    out = []
    items = sorted(lanes.items())
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            a, b = items[i], items[j]
            try:
                la = a[1].get("len") or 0.0
                lb = b[1].get("len") or 0.0
            except AttributeError:
                continue
            if abs(la - lb) > 0.05:
                continue
            try:
                pa = _midpoint(a[1])
                pb = _midpoint(b[1])
            except Exception:
                continue
            if pa is None or pb is None:
                continue
            if abs(pa[0] - pb[0]) < 0.05 and abs(pa[1] - pb[1]) < 0.05:
                out.append((a[0], b[0]))
    return out


def _midpoint(lane):
    pts = lane.get("pts") or []
    if not pts:
        return None
    m = pts[len(pts) // 2]
    return (m[0], m[1])


# --- "does this belong to THIS map" ---------------------------------------
#
# Every map-specific failure this workspace has hit looks the same from the
# outside: the tool reported success, and the poses it produced were in another
# project's coordinates. The cause was always a path (a shared setting, a stale
# config, a layer found by a name another map also uses) that named data which
# does not belong to the map on screen.
#
# A bounding box is not proof of ownership, but it is a cheap, honest answer to
# "is this anywhere near what the map contains", and together with the map hash
# stamped on generated groups it catches the whole class. A pose that falls
# outside the union of the map's own layer boxes by more than a couple of
# forklift lengths is not a manoeuvre on this map.

#: How far outside the map's own data a pose may be and still be believable.
#: The planner's own poses sit up to STANDOFF_M (23 m) outside the obstacle
#: boxes, so this must be larger than that; 25 m still catches the bay_angled
#: bug (goal y=680 on a map whose data ends at y=648) and a goal 400 m up
#: another yard's corridor.
MAP_POSE_MARGIN_M = 25.0

#: Two layer boxes must overlap by at least this much (in map units, normally
#: metres) on EACH axis to be considered the same job. A shapefile that merely
#: shares one corner with the map is not this map's data.
MAP_BBOX_MIN_OVERLAP_M = 5.0


def bbox_union(boxes):
    """Smallest box containing every (xmin, ymin, xmax, ymax) in `boxes`."""
    boxes = [b for b in boxes if b and b[2] >= b[0] and b[3] >= b[1]]
    if not boxes:
        return None
    return (min(b[0] for b in boxes), min(b[1] for b in boxes),
            max(b[2] for b in boxes), max(b[3] for b in boxes))


def bbox_of_points(points):
    """(xmin, ymin, xmax, ymax) of an iterable of (x, y); None when empty."""
    xs = []
    ys = []
    for p in points or []:
        try:
            xs.append(float(p[0]))
            ys.append(float(p[1]))
        except (TypeError, ValueError, IndexError):
            continue
    if not xs:
        return None
    return (min(xs), min(ys), max(xs), max(ys))


def bbox_intersects(a, b, pad=0.0):
    """True when two boxes overlap, allowing `pad` of separation.

    A vertical lane, or a bay row of points all sharing one x, has a
    zero-width box; the old strict test rejected it as outside the map.
    """
    if not a or not b:
        return False
    gap = max(0.0, float(pad))
    return (min(a[2], b[2]) - max(a[0], b[0]) >= -gap
            and min(a[3], b[3]) - max(a[1], b[1]) >= -gap)


def bbox_contains(bbox, x, y, margin=0.0):
    if not bbox:
        return True                      # unknown coverage accepts everything
    return (bbox[0] - margin <= x <= bbox[2] + margin
            and bbox[1] - margin <= y <= bbox[3] + margin)


def pose_off_map(x, y, bbox, margin=MAP_POSE_MARGIN_M):
    """Why (x, y) cannot belong to a map with coverage `bbox`, or None."""
    if bbox is None:
        return None
    if bbox_contains(bbox, x, y, margin):
        return None
    return (u"(%.1f, %.1f) is outside this map's data area "
            u"x %.0f..%.0f, y %.0f..%.0f (margin %.0f m)"
            % (x, y, bbox[0], bbox[2], bbox[1], bbox[3], margin))


def group_off_map(group, bbox, margin=MAP_POSE_MARGIN_M):
    """Why this derived group cannot be a manoeuvre on this map, or None.

    Both poses are checked: a start in another yard is just as wrong as a goal
    there, and the start is what the planner uses to decide where the rig
    already is.
    """
    if group is None:
        return u"no group"
    try:
        sx, sy = float(group["start"][0]), float(group["start"][1])
        ex, ey = float(group["end"][0]), float(group["end"][1])
    except (KeyError, IndexError, TypeError, ValueError):
        return u"pose is not three numbers"
    for label, (x, y) in ((u"start", (sx, sy)), (u"end", (ex, ey))):
        why = pose_off_map(x, y, bbox, margin)
        if why:
            return u"%s %s" % (label, why)
    return None


def validate(lanes, bays, link_rows=None, lane_codes=None):
    """Everything that has to be true before a single group is generated.

    Returns a list of (level, message). Levels are 'error' and 'warn'. Errors
    mean the run must stop: a dangling id or a half-written pair would produce
    groups that look plausible and are wrong, which is exactly the failure mode
    this workspace keeps getting bitten by.

    `lanes` is what merge_lanes() returns:
        {code: {"pts": [...], "dir": "F", "in_ids": "...", "out_ids": "...",
                "bay_row": "", "note": ""}}
    `bays` is [{"row": "YC.A", "seq": 1, "heading": 1.57, "lane_id": "R101"}]

    `link_rows` and `lane_codes` are the design-B extras: the raw link table and
    the connector's lane codes. They are what let this function notice a link
    row pointing at a lane that no longer exists, and lanes that no link row
    mentions at all -- neither of which is visible once the two have been
    merged.
    """
    out = []
    ids = set(lanes)

    # --- the link table and the lane layer still line up ------------------
    #
    # This is the check design B makes possible and design A could not: the
    # table outlives the lane layer, so after a regeneration it can hold codes
    # the map no longer has, and the map can hold lanes it says nothing about.
    if link_rows is not None and lane_codes is not None:
        known = set(lane_codes)
        for r in link_rows:
            code = (r.get("lane_code") or u"").strip()
            if not code:
                out.append(("error", u"连接表里有一行的 LANE_CODE 是空的"))
            elif code not in known:
                out.append(("error",
                            u"连接表里的 %s 在车道层里不存在 —— 车道线重新生成"
                            u"过？改掉这一行，或删掉它" % code))
        named = set((r.get("lane_code") or u"").strip() for r in link_rows)
        silent = sorted(known - named)
        if silent:
            out.append(("warn",
                        u"%d 条车道没有连接行，它们既不能被进入也不会出线：%s"
                        % (len(silent), u", ".join(silent[:12])
                           + (u" …" if len(silent) > 12 else u""))))

    # --- every referenced lane exists -------------------------------------
    for lid in sorted(ids):
        L = lanes[lid]
        for field in ("in_ids", "out_ids"):
            for ref in parse_ids(L.get(field)):
                if ref not in ids:
                    out.append(("error",
                                u"%s.%s names %r, which is not a lane"
                                % (lid, field.upper(), ref)))
        # BAY_ROW is a ';'-separated LIST, not one row. The operator's lane table
        # declares things like "NS02;YC.A2" -- one lane serving two rows -- and
        # comparing the whole string against a single bay row called every such
        # lane an error on the real map.
        br = parse_ids(L.get("bay_row"))
        missing = [r for r in br
                   if not any((b.get("row") or u"") == r for b in bays)]
        if missing:
            out.append(("error",
                        u"%s declares BAY_ROW=%r but no bay carries %r"
                        % (lid, L.get("bay_row"), missing)))

    # --- IN and OUT agree --------------------------------------------------
    #
    # Both fields exist because they are typed by hand and one direction is
    # easier to see than the other depending on how you read the yard. That
    # convenience is only safe if the two are cross-checked; a one-sided entry
    # is the most likely mistake and the least likely to be noticed.
    for lid in sorted(ids):
        for ref in parse_ids(lanes[lid].get("out_ids")):
            if ref in ids and lid not in parse_ids(lanes[ref].get("in_ids")):
                out.append(("error",
                            u"%s.OUT_IDS names %s, but %s.IN_IDS does not name "
                            u"%s" % (lid, ref, ref, lid)))
    for lid in sorted(ids):
        for ref in parse_ids(lanes[lid].get("in_ids")):
            if ref in ids and lid not in parse_ids(lanes[ref].get("out_ids")):
                out.append(("error",
                            u"%s.IN_IDS names %s, but %s.OUT_IDS does not name "
                            u"%s" % (lid, ref, ref, lid)))

    # --- DIR is one of the two legal values -------------------------------
    for lid in sorted(ids):
        d = (lanes[lid].get("dir") or DIR_FORWARD).upper()
        if d not in (DIR_FORWARD, DIR_REVERSE):
            out.append(("error", u"%s.DIR is %r; use F or R" % (lid, d)))

    # --- rows are well formed ---------------------------------------------
    by_row = {}
    for b in bays:
        by_row.setdefault((b.get("row") or u"").strip(), []).append(b)
    for row in sorted(by_row):
        if not row:
            out.append(("error", u"a bay point has a blank ROW"))
            continue
        seqs = sorted(b["seq"] for b in by_row[row])
        if seqs[0] != 1:
            out.append(("warn",
                        u"row %s starts at SEQ %d, not 1" % (row, seqs[0])))
        dup = [s for i, s in enumerate(seqs) if i and s == seqs[i - 1]]
        if dup:
            out.append(("error", u"row %s repeats SEQ %r" % (row, sorted(set(dup)))))
        lanes_in_row = set((b.get("lane_id") or u"") for b in by_row[row])
        if len(lanes_in_row) != 1:
            out.append(("error",
                        u"row %s is served by %d lanes: %r"
                        % (row, len(lanes_in_row), sorted(lanes_in_row))))
        elif u"" in lanes_in_row:
            out.append(("error", u"row %s has a bay with a blank LANE_ID" % row))

        # the row's lane must claim the row
        only = list(lanes_in_row)[0]
        if only in lanes:
            # ... and the lane's claim is a list too; the row has to be IN it.
            if row not in parse_ids(lanes[only].get("bay_row")):
                out.append(("error",
                            u"row %s is served by %s, but %s.BAY_ROW is %r"
                            % (row, only, only,
                               lanes[only].get("bay_row"))))
        else:
            # A WARNING, not an error: the bay row cannot be planned because no
            # such lane exists, but that costs the operator six rows out of 1071
            # on the real map -- aborting the whole run for it means nothing can
            # be generated until the survey is corrected. The rows are dropped by
            # the derivation anyway; say so and carry on.
            out.append(("warn", u"row %s is served by %r, which is not a lane; "
                                 u"the row cannot be planned until that lane "
                                 u"exists" % (row, only)))

    # --- SEQ agrees with the DRIVE order ----------------------------------
    #
    # The head bay is SEQ 1 and the whole two-case rule rests on driving up the
    # row from it, so SEQ must run the way the rig DRIVES -- not the way the
    # line happens to be digitised. On a DIR=R lane those are opposite, and
    # comparing against the digitised order would warn on every reversed bay
    # lane: noise that trains people to ignore the check.
    for row in sorted(by_row):
        pts = [b for b in by_row[row] if b.get("pt")]
        if len(pts) < 3:
            continue
        row_lane = (by_row[row][0].get("lane_id") or u"")
        rl = lanes.get(row_lane)
        if not rl:
            continue
        dx, dy = drive_direction(rl)
        if dx == 0.0 and dy == 0.0:
            continue
        ordered = sorted(pts, key=lambda b: b["seq"])
        proj = [(b["pt"][0] * dx + b["pt"][1] * dy) for b in ordered]
        if proj != sorted(proj):
            out.append(("warn",
                        u"row %s: SEQ order disagrees with the DRIVE order of "
                        u"%s -- the head bay is SEQ 1; check the row"
                        % (row, row_lane)))

    # --- the pair is geometrically believable -----------------------------
    #
    # Two checks that catch what the attributes alone cannot see:
    #
    #   1. the target lane's ENTRY end has to lie near the ENTERING lane. Which
    #      end is the entry end depends on DIR, so a DIR typed the wrong way
    #      round fails here -- and so does an OUT_IDS naming a lane on the far
    #      side of the yard.
    #   2. the turn has to be a turn, not a U-turn. Port lanes are one-way, so
    #      a manoeuvre whose headings are nearly opposed is a wrong-way move
    #      however the ids were typed.
    #
    # Note the distance is between the two POLYLINES, not to the target's entry
    # end. A vehicle joins a long lane part way along it, so the entry end can
    # be hundreds of metres from the junction while the lanes themselves are
    # 10 m apart. Measuring to the end first made every T -> R1 pair look 410 m
    # wrong (which exposed the bug in the pose) and then every R1 -> B pair look
    # 430 m wrong. Both were the measurement, not the model.
    for lid in sorted(ids):
        for ref in parse_ids(lanes[lid].get("out_ids")):
            if ref not in ids:
                continue
            d = polyline_distance(lanes[lid]["pts"], lanes[ref]["pts"])
            if d is not None and d > ENTRY_JOIN_M:
                out.append(("warn",
                            u"%s -> %s: the two lines are %.0f m apart, past the "
                            u"%.0f m this check allows; check DIR on both and "
                            u"whether they really meet"
                            % (lid, ref, d, ENTRY_JOIN_M)))
            t = _turn_deg(lanes[lid], lanes[ref])
            if t is not None and t > WRONG_WAY_DEG:
                out.append(("warn",
                            u"%s -> %s turns %.0f deg: that is a U-turn, and a "
                            u"one-way lane network has none -- check DIR"
                            % (lid, ref, t)))

    # A duplicate lane is not an error -- the manoeuvres it declares are each
    # perfectly plannable -- but it multiplies the work, so say so.
    try:
        for _a, _b in overlapping_lanes(lanes):
            out.append((u"warn",
                        u"车道 %s 与 %s 几何完全重合"
                        u"，重复的机动会被去重"
                        % (_a, _b)))
    except Exception:
        pass

    return out


def errors(report):
    return [m for lvl, m in report if lvl == "error"]


def warnings(report):
    return [m for lvl, m in report if lvl == "warn"]
