# -*- coding: utf-8 -*-
"""push_sim -- the bridge between a planned push-point path and the WH simulation.

WHAT THIS MODULE IS
-------------------
The WH simulation (Gazebo IGV stack) is driven by a ``/cloud_path_task``
message.  Its own capture tool saves that message as JSON with this shape:

    {header, task_id, load_weight, path_id, task_type, map_orien,
     target_pose: CloudPathPoint, path_info: [CloudPathPoint, ...]}

and ``replay_cloud_path.py`` replaying exactly that JSON drives the vehicle.
So the export half of the loop is: plugin path [(x, y, heading), ...] -> that
JSON (``build_cloud_task``).  Everything here is pure Python and has no ROS or
QGIS import: the ROS side (tools/sim_loop/sim_run_bundle.py) only copies the
numbers into messages, and the tests cover the numbers.

FIELD CONVENTIONS (mirrored from the sim's map_route_planner / publish_scenario)
------------------------------------------------------------------------------
* ARC points:   theta = hgd = vehicle heading, trajectory_type 5 (HALF),
               travel_mode 0 (HALF).
* CRAB points:  hgd = body heading (the path's own heading), theta = travel
               direction, except at the first and last point of a crab run
               where theta returns to the body heading.  trajectory_type 3
               (OBLIQUE), travel_mode 2 (CRAB).
* The plugin Forward Planner only plans forward motion for the flatbed, so
  reverse / is_reverse are always 0 / False.
* The crab runs are NOT re-detected here with a second algorithm: they come
  from core.pathmodes.analyse, the same classification the output layer uses
  for its crab/stop sidecars.
"""
from __future__ import print_function

import hashlib
import json
import math
import os
import re

from ..core import mawan as C
from ..core import pathmodes as PM

SIM_BUNDLE_SCHEMA = u"port_planner.sim_bundle/1"

#: CloudPathPoint.trajectory_type values (common_msgs/TrajectoryType).
TRAJECTORY_HALF = 5
TRAJECTORY_OBLIQUE = 3
#: CloudPathPoint.travel_mode: 0 HALF / 1 EIGHT / 2 CRAB.
TRAVEL_HALF = 0
TRAVEL_CRAB = 2

DEFAULT_SPEED = 1.0
DEFAULT_LANE_WIDTH = 3.6

#: Files of a sim map directory whose content defines the map version.
MAP_FILES = (u"LC.json", u"BP.json", u"FE.json", u"OB.json",
             u"bridge.json", u"LC_LEFT.json", u"LC_RIGHT.json")


def _wrap(angle):
    return ((angle + math.pi) % (2.0 * math.pi)) - math.pi


def _sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        while True:
            block = handle.read(1 << 20)
            if not block:
                break
            digest.update(block)
    return digest.hexdigest()


def map_fingerprint(map_dir):
    """{file: sha256} for the sim map JSONs that are present; plus the digest.

    Returns {"files": {name: sha256}, "digest": sha256 of "name:digest" lines,
    "missing": [names]}.  The same fingerprint goes into the bundle and into
    every attempt record, so a result run against a different map version can
    be told apart afterwards.
    """
    files = {}
    missing = []
    for name in MAP_FILES:
        path = os.path.join(map_dir, name)
        if os.path.isfile(path):
            files[name] = _sha256_file(path)
        else:
            missing.append(name)
    digest = hashlib.sha256(
        u"\n".join(u"%s:%s" % (name, files[name])
                   for name in sorted(files)).encode("utf-8")).hexdigest()
    return {"files": files, "digest": digest, "missing": missing}


# ---------------------------------------------------------------------------
# path -> CloudPathTask JSON
# ---------------------------------------------------------------------------
def _points_of(near):
    if not near:
        return None
    return near.get("pts") or None


def _nearest_lane(point, src_pts, dst_pts):
    """(lane_side, lane_index) for one point: nearest of the two lane lines."""
    best = None
    for side, index, pts in ((u"src", 0, src_pts), (u"dst", 1, dst_pts)):
        if not pts:
            continue
        projected = C._project(pts, point)
        if projected is None:
            continue
        if best is None or projected[0] < best[0]:
            best = (projected[0], side, index)
    if best is None:
        return u"", 0
    return best[1], best[2]


def build_cloud_task(job, path, path_id, speed=DEFAULT_SPEED,
                     width=DEFAULT_LANE_WIDTH, src_lane=None, dst_lane=None,
                     stamp_sec=None, stamp_nanosec=0):
    """One planned path -> the dict replay_cloud_path.py / the runner accept.

    job: {"job_id": str, "src": str, "dst": str, ...}.  src_lane / dst_lane are
    the model lane dicts (with "pts"); they only decide the informational
    lane_id / lane_index of each point.  Raises ValueError on an unusable path.
    """
    points = [(float(p[0]), float(p[1]), float(p[2])) for p in path or ()]
    if len(points) < 2:
        raise ValueError(u"path has fewer than 2 points")
    analysis = PM.analyse(points)
    crab = [False] * len(points)
    crab_start = set()
    crab_end = set()
    for run in analysis.get("crab_runs") or ():
        i0, i1 = int(run["i0"]), int(run["i1"])
        crab_start.add(i0)
        crab_end.add(i1)
        for i in range(max(0, i0), min(len(points) - 1, i1) + 1):
            crab[i] = True
    src_pts = _points_of(src_lane)
    dst_pts = _points_of(dst_lane)
    src_id = u"%s" % ((src_lane or {}).get("laneID") or job.get("src") or u"")
    dst_id = u"%s" % ((dst_lane or {}).get("laneID") or job.get("dst") or u"")
    width = float(width or DEFAULT_LANE_WIDTH)
    speed = float(speed or DEFAULT_SPEED)

    out_points = []
    n = len(points)
    for i, (x, y, phi) in enumerate(points):
        curvature = 0.0
        theta = phi
        hgd = phi
        travel_mode = TRAVEL_HALF
        trajectory_type = TRAJECTORY_HALF
        if crab[i]:
            travel_mode = TRAVEL_CRAB
            trajectory_type = TRAJECTORY_OBLIQUE
            if i in crab_start or i in crab_end or i >= n - 1:
                theta = phi
            else:
                nx, ny = points[i + 1][0], points[i + 1][1]
                theta = math.atan2(ny - y, nx - x) if (
                    abs(nx - x) > 1e-12 or abs(ny - y) > 1e-12) else phi
            hgd = phi
        elif 0 < i < n - 1:
            ax, ay = points[i - 1][0], points[i - 1][1]
            bx, by = points[i + 1][0], points[i + 1][1]
            ds = math.hypot(x - ax, y - ay) + math.hypot(bx - x, by - y)
            if ds > 1e-9:
                curvature = _wrap(points[i + 1][2] - points[i - 1][2]) / ds
        side, lane_index = _nearest_lane((x, y), src_pts, dst_pts)
        lane_id = src_id if side in (u"", u"src") else dst_id
        out_points.append({
            "x": x, "y": y,
            "theta": float(theta), "hgd": float(hgd),
            "curvature": float(curvature),
            "width": width,
            "reverse": 0.0,
            "travel_mode": int(travel_mode),
            "lane_keeping": 0.0,
            "advised_speed": float(speed),
            "lane_id": lane_id,
            "lane_index": int(lane_index),
            "is_reverse": False,
            "trajectory_type": int(trajectory_type),
        })

    target = dict(out_points[-1])
    if stamp_sec is None:
        import time
        stamp_sec = int(time.time())
    job_id = u"%s" % (job.get("job_id") or u"",)
    return {
        "header": {"stamp_sec": int(stamp_sec),
                   "stamp_nanosec": int(stamp_nanosec),
                   "frame_id": "path_task"},
        "task_id": job_id,
        "load_weight": 0.0,
        "path_id": int(path_id),
        "task_type": 3,
        "map_orien": 0,
        "target_pose": target,
        "path_info": out_points,
    }


# ---------------------------------------------------------------------------
# path / trajectory metrics
# ---------------------------------------------------------------------------
def polyline_length(points):
    total = 0.0
    for i in range(1, len(points or ())):
        total += math.hypot(float(points[i][0]) - float(points[i - 1][0]),
                            float(points[i][1]) - float(points[i - 1][1]))
    return total


def path_metrics(path):
    """Length / straight-distance / ratio / crab metrics of a planned path."""
    points = [(float(p[0]), float(p[1]), float(p[2])) for p in path or ()]
    length = polyline_length(points)
    straight = 0.0
    if len(points) >= 2:
        straight = math.hypot(points[-1][0] - points[0][0],
                              points[-1][1] - points[0][1])
    analysis = PM.analyse(points)
    return {
        "len_m": length,
        "straight_m": straight,
        "ratio": (length / straight) if straight > 1e-6 else 0.0,
        "crab_m": float(analysis.get("crab_m") or 0.0),
        "crab_n": int(analysis.get("crab_n") or 0),
        "stops_n": int(analysis.get("stops_n") or 0),
        "points_n": len(points),
    }


def trailer_poses(points, params):
    """Towed trailer rear-axle poses [(x, y, heading)] for a tractor trajectory.

    A tractor-trailer's trailer does NOT share the tractor's heading in a turn.
    core.mawan._vehicle_boxes draws the trailer aligned with the tractor -- fine
    for the single-pose start/goal checks (the rig is straight there), but along
    a turning path it puts the trailer box up to metres away from where the
    trailer really is.  This integrates the standard kinematic tow: the trailer
    rear axle is dragged behind the hinge at the fixed hitch-to-axle distance.

    points: [(x, y, yaw)] of the tractor rear-axle centre, forward travel.
    """
    pts = list(points or ())
    if not pts:
        return []
    la = float(params.get("trailer_hinge_offset", 0.459))
    l2 = float(params.get("trailer_hinge_to_axle", 9.83))
    x0, y0, psi0 = (float(pts[0][0]), float(pts[0][1]), float(pts[0][2]))
    hx = x0 + la * math.cos(psi0)
    hy = y0 + la * math.sin(psi0)
    ax = hx - l2 * math.cos(psi0)
    ay = hy - l2 * math.sin(psi0)
    out = [(ax, ay, psi0)]
    for pose in pts[1:]:
        x, y, psi = float(pose[0]), float(pose[1]), float(pose[2])
        hx = x + la * math.cos(psi)
        hy = y + la * math.sin(psi)
        dx, dy = hx - ax, hy - ay
        dist = math.hypot(dx, dy)
        if dist < 1e-9:
            th = out[-1][2]
        else:
            ax = hx - l2 * dx / dist
            ay = hy - l2 * dy / dist
            th = math.atan2(dy, dx)
        out.append((ax, ay, th))
    return out


def _truck_boxes(pose, params, trailer_pose):
    """Tractor + trailer boxes for one pose with the trailer at trailer_pose."""
    safety = float(params.get("safety", 0.20))
    length = float(params.get("length", 6.369))
    width = float(params.get("width", 2.80))
    rear_axle = float(params.get("rear_axle_to_rear", 0.932))
    tractor = C._corners(pose, length - rear_axle + safety,
                         rear_axle + safety, width * 0.5 + safety)
    trailer_length = float(params.get("trailer_length", 14.136))
    trailer_width = float(params.get("trailer_width", 2.72))
    trailer_rear = float(params.get("trailer_rear_axle_to_rear", 3.45))
    trailer = C._corners(
        trailer_pose,
        trailer_length - trailer_rear + safety,
        trailer_rear + safety,
        trailer_width * 0.5 + safety)
    return [tractor, trailer]


def sweep_frames(points, params, max_frames=4000):
    """Per-pose vehicle footprint boxes for a trajectory [(x, y, yaw), ...].

    Same envelope as core.mawan._vehicle_boxes (profile + safety margin); for
    the tractor-trailer the trailer is TOWED along the trajectory
    (trailer_poses) instead of being drawn aligned with the tractor.  A long
    trajectory is strided down to max_frames poses; the first and last poses
    are always kept.
    """
    pts = list(points or ())
    if len(pts) > max_frames:
        step = int(math.ceil(len(pts) / float(max_frames)))
        picked = pts[::step]
        if picked[-1] != pts[-1]:
            picked.append(pts[-1])
        pts = picked
    frames = []
    if (params or {}).get("model") == u"tractor_trailer":
        trailers = trailer_poses(pts, params)
        for pose, trailer in zip(pts, trailers):
            frames.extend(_truck_boxes(
                (float(pose[0]), float(pose[1]), float(pose[2])),
                params, trailer))
        return frames
    for pose in pts:
        boxes = C._vehicle_boxes((float(pose[0]), float(pose[1]),
                                  float(pose[2])), params)
        frames.extend(boxes)
    return frames


# ---------------------------------------------------------------------------
# simulation record CSV (same columns as the sim's record_loop.py)
# ---------------------------------------------------------------------------
def parse_loop_csv(path):
    """Read a record_loop-format CSV into {"loc": [...], "plan": [...], ...}.

    Columns: t,kind,a,b,c,d,e
      loc : a=x b=y c=yaw d=lat_err(m) e=head_err(deg)
      plan: a=task_status b=lat_error c=distance2target d=vehicle_status
      cmd : a=front_steer_deg b=rear_steer_deg c=steering d=speed e=throttle
      traj: a=trajectory_type b=n_points ...
    """
    out = {"loc": [], "plan": [], "cmd": [], "traj": [], "other": []}
    try:
        handle = open(path, "r", encoding="utf-8")
    except TypeError:
        handle = open(path, "r")
    with handle:
        lines = handle.read().splitlines()
    for line in lines[1:]:
        parts = line.split(",")
        if len(parts) < 3:
            continue
        try:
            t = float(parts[0])
        except ValueError:
            continue
        kind = parts[1].strip()
        nums = []
        for raw in parts[2:]:
            try:
                nums.append(float(raw))
            except ValueError:
                nums.append(float("nan"))
        if kind == "loc" and len(nums) >= 5:
            out["loc"].append({"t": t, "x": nums[0], "y": nums[1],
                               "yaw": nums[2], "lat": nums[3],
                               "head": nums[4]})
        elif kind == "plan" and len(nums) >= 4:
            out["plan"].append({"t": t, "task_status": nums[0],
                                "lat_error": nums[1], "d2t": nums[2],
                                "vehicle_status": nums[3]})
        elif kind == "cmd" and len(nums) >= 5:
            out["cmd"].append({"t": t, "front": nums[0], "rear": nums[1],
                               "steering": nums[2], "speed": nums[3],
                               "throttle": nums[4]})
        elif kind == "traj" and nums:
            out["traj"].append({"t": t, "values": nums})
        else:
            out["other"].append({"t": t, "kind": kind, "values": nums})
    return out


def trajectory_from_loc(loc_rows):
    return [(row["x"], row["y"], row["yaw"]) for row in loc_rows or ()
            if all(map(math.isfinite, (row["x"], row["y"], row["yaw"])))]


def tracking_stats(loc_rows):
    """Lateral / heading tracking error statistics (NaN rows ignored)."""
    lat = [abs(row["lat"]) for row in loc_rows or ()
           if math.isfinite(row.get("lat", float("nan")))]
    head = [abs(row["head"]) for row in loc_rows or ()
            if math.isfinite(row.get("head", float("nan")))]
    out = {"n_lat": len(lat), "n_head": len(head)}
    if lat:
        out["lat_max"] = max(lat)
        out["lat_mean"] = sum(lat) / len(lat)
        out["lat_rms"] = math.sqrt(sum(v * v for v in lat) / len(lat))
    if head:
        out["head_max"] = max(head)
        out["head_mean"] = sum(head) / len(head)
        out["head_rms"] = math.sqrt(sum(v * v for v in head) / len(head))
    return out


# ---------------------------------------------------------------------------
# file names shared by the runner and the importer
# ---------------------------------------------------------------------------
_SAFE = re.compile(r"[^A-Za-z0-9_.-]+")


def safe_name(job_id, maxlen=80):
    """A file-name-safe spelling of a job_id (which has : > # | + in it).

    The readable part is kept (truncated) and an 8-char hash of the full id is
    always appended, so two long ids that share a prefix cannot collide.
    """
    text = u"%s" % (job_id or u"",)
    digest = hashlib.md5(text.encode("utf-8")).hexdigest()[:8]
    readable = _SAFE.sub(u"_", text).strip(u"_") or u"job"
    keep = max(1, int(maxlen) - len(digest) - 1)
    return u"%s_%s" % (readable[:keep], digest)


def traj_filename(job_id):
    return u"traj_%s.csv" % (safe_name(job_id),)


def write_json(path, data):
    tmp = path + u".tmp"
    with open(tmp, "wb") as handle:
        handle.write(json.dumps(data, ensure_ascii=False,
                                indent=1).encode("utf-8"))
    os.replace(tmp, path)


def read_json(path):
    with open(path, "rb") as handle:
        return json.loads(handle.read().decode("utf-8"))
