# -*- coding: utf-8 -*-
"""push_sim: path -> CloudPathTask JSON, metrics, CSV parsing, sweep frames."""
import json
import math
import os
import tempfile

from port_planner.core import vehicle as VEHICLE
from port_planner.services import push_sim as PS

PARAMS = VEHICLE.get(VEHICLE.FLATBED)


def _straight(n=11, heading=0.0, x0=0.0, y0=0.0, step=1.0):
    ux, uy = math.cos(heading), math.sin(heading)
    return [(x0 + ux * step * i, y0 + uy * step * i, heading)
            for i in range(n)]


def _crab(n=11, heading=0.0, travel_deg=28.0, step=0.5):
    t = math.radians(travel_deg)
    return [(math.cos(t) * step * i, math.sin(t) * step * i, heading)
            for i in range(n)]


def test_straight_path_becomes_half_trajectory_points():
    job = {"job_id": u"MW:S>T#bay|base", "src": u"S", "dst": u"T"}
    src = {"laneID": u"S", "pts": [(0.0, 0.0), (4.0, 0.0)]}
    dst = {"laneID": u"T", "pts": [(5.0, 0.0), (10.0, 0.0)]}
    task = PS.build_cloud_task(job, _straight(), 7, speed=1.2, width=3.6,
                               src_lane=src, dst_lane=dst, stamp_sec=100)
    assert task["header"]["frame_id"] == "path_task"
    assert task["task_id"] == job["job_id"]
    assert task["path_id"] == 7
    assert task["task_type"] == 3
    assert task["map_orien"] == 0
    pts = task["path_info"]
    assert len(pts) == 11
    for p in pts:
        assert p["travel_mode"] == 0, p
        assert p["trajectory_type"] == 5, p
        assert abs(p["theta"]) < 1e-9 and abs(p["hgd"]) < 1e-9, p
        assert p["reverse"] == 0.0 and p["is_reverse"] is False, p
        assert p["advised_speed"] == 1.2 and p["width"] == 3.6, p
    assert pts[0]["lane_id"] == u"S" and pts[0]["lane_index"] == 0
    assert pts[-1]["lane_id"] == u"T" and pts[-1]["lane_index"] == 1
    assert task["target_pose"] == pts[-1]
    # JSON round-trip: this is what the bundle stores and the runner reads
    assert json.loads(json.dumps(task))["path_info"][0]["x"] == 0.0


def test_crab_section_uses_oblique_and_body_heading():
    job = {"job_id": u"j", "src": u"S", "dst": u"T"}
    task = PS.build_cloud_task(job, _crab(travel_deg=28.0), 1)
    pts = task["path_info"]
    assert len(pts) == 11
    for p in pts:
        assert p["travel_mode"] == 2, p
        assert p["trajectory_type"] == 3, p
        assert abs(p["hgd"]) < 1e-9, p          # body heading unchanged
        assert p["curvature"] == 0.0, p
    for p in (pts[0], pts[-1]):
        assert abs(p["theta"]) < 1e-9, p        # run ends: theta = body heading
    for p in pts[1:-1]:
        assert abs(p["theta"] - math.radians(28.0)) < 1e-6, p


def test_arc_curvature_is_heading_change_per_metre():
    job = {"job_id": u"j", "src": u"S", "dst": u"T"}
    radius = 8.0
    step = 0.5
    dphi = step / radius
    path = []
    phi = 0.0
    x, y = radius, 0.0
    for i in range(10):
        path.append((x, y, phi))
        # move along the tangent of the current heading
        x += step * math.cos(phi)
        y += step * math.sin(phi)
        phi += dphi
    task = PS.build_cloud_task(job, path, 1)
    mid = task["path_info"][5]
    assert abs(mid["curvature"] - 1.0 / radius) < 0.02, mid
    assert task["path_info"][0]["curvature"] == 0.0


def test_build_cloud_task_refuses_a_degenerate_path():
    for bad in ([], [(0.0, 0.0, 0.0)]):
        try:
            PS.build_cloud_task({"job_id": u"j"}, bad, 1)
        except ValueError:
            continue
        raise AssertionError("expected ValueError for %r" % (bad,))


def test_path_metrics_straight_and_l_shape():
    m = PS.path_metrics(_straight(n=11))
    assert abs(m["len_m"] - 10.0) < 1e-9, m
    assert abs(m["straight_m"] - 10.0) < 1e-9, m
    assert abs(m["ratio"] - 1.0) < 1e-9, m
    assert m["crab_m"] == 0.0 and m["stops_n"] == 0, m
    # 10 m east then 10 m north: length 20, straight sqrt(200) ~ 14.14
    path = _straight(n=11) + [(10.0, float(i), math.pi / 2.0)
                              for i in range(1, 11)]
    m = PS.path_metrics(path)
    assert abs(m["len_m"] - 20.0) < 1e-9, m
    assert abs(m["ratio"] - 20.0 / math.sqrt(200.0)) < 1e-9, m
    # both endpoints identical -> ratio 0, not a division error
    loop = _straight(n=11) + [(10.0 - i, 0.0, 0.0) for i in range(1, 11)]
    assert PS.path_metrics(loop)["ratio"] == 0.0


def test_parse_loop_csv_reads_loc_plan_cmd_rows():
    text = (
        "t,kind,a,b,c,d,e\n"
        "1.0,cmd,1.5,-0.5,0.1,1.0,20.0\n"
        "1.1,loc,10.0,20.0,0.5,0.12,-1.5\n"
        "1.2,loc,10.5,20.0,0.5,nan,nan\n"
        "1.3,plan,2,0.08,15.0,1,0\n"
        "1.4,traj,5,3,0,0,0\n"
    )
    tmp = tempfile.mkdtemp(prefix="pp-sim-")
    path = os.path.join(tmp, "loop.csv")
    with open(path, "w") as handle:
        handle.write(text)
    data = PS.parse_loop_csv(path)
    assert len(data["loc"]) == 2, data
    assert len(data["plan"]) == 1 and len(data["cmd"]) == 1
    assert data["loc"][0]["x"] == 10.0 and data["loc"][0]["lat"] == 0.12
    assert math.isnan(data["loc"][1]["lat"])
    assert data["plan"][0]["task_status"] == 2
    assert data["plan"][0]["d2t"] == 15.0
    stats = PS.tracking_stats(data["loc"])
    assert stats["n_lat"] == 1 and abs(stats["lat_max"] - 0.12) < 1e-9
    assert abs(stats["head_max"] - 1.5) < 1e-9
    traj = PS.trajectory_from_loc(data["loc"])
    assert traj == [(10.0, 20.0, 0.5), (10.5, 20.0, 0.5)]


def test_sweep_frames_flatbed_uses_profile_envelope():
    frames = PS.sweep_frames([(0.0, 0.0, 0.0)], PARAMS)
    assert len(frames) == 1, frames
    xs = [p[0] for p in frames[0]]
    ys = [p[1] for p in frames[0]]
    assert abs(max(xs) - 7.75) < 1e-6 and abs(min(xs) + 7.75) < 1e-6, xs
    assert abs(max(ys) - 1.575) < 1e-6 and abs(min(ys) + 1.575) < 1e-6, ys


def test_safe_name_is_windows_safe_unique_and_stable():
    a = PS.safe_name(u"MW:Y2721>Y2721-1#bay|base")
    b = PS.safe_name(u"MW:Y2721>Y2721-1#bay|start_back+2")
    assert a == PS.safe_name(u"MW:Y2721>Y2721-1#bay|base")
    assert a != b
    for name in (a, b):
        assert not any(ch in name for ch in u':>#|+'), name
    long_a = PS.safe_name(u"MW:" + u"a" * 200 + u"|base")
    long_b = PS.safe_name(u"MW:" + u"a" * 200 + u"|next_bay")
    assert long_a != long_b and len(long_a) <= 80 and len(long_b) <= 80
    assert PS.traj_filename(u"x").startswith(u"traj_")


def test_map_fingerprint_changes_with_content():
    tmp = tempfile.mkdtemp(prefix="pp-sim-map-")
    with open(os.path.join(tmp, "LC.json"), "w") as handle:
        handle.write('{"features": []}')
    with open(os.path.join(tmp, "FE.json"), "w") as handle:
        handle.write('{"features": []}')
    fp1 = PS.map_fingerprint(tmp)
    assert fp1["missing"] and u"LC.json" in fp1["files"]
    assert len(fp1["digest"]) == 64
    with open(os.path.join(tmp, "LC.json"), "w") as handle:
        handle.write('{"features": [1]}')
    fp2 = PS.map_fingerprint(tmp)
    assert fp2["digest"] != fp1["digest"]


def test_truck_trailer_is_towed_and_lags_in_a_turn():
    """Trailer heading lags the tractor heading on an arc (it is not rigid)."""
    truck = VEHICLE.get(VEHICLE.TRUCK)
    radius = 15.0
    path = []
    phi = 0.0
    for i in range(200):
        path.append((radius * math.sin(phi), radius * (1.0 - math.cos(phi)),
                     phi))
        phi += 0.02
    trailers = PS.trailer_poses(path, truck)
    assert len(trailers) == len(path)
    # straight start: trailer aligned; later in the turn it trails the tractor
    assert abs(trailers[0][2] - path[0][2]) < 1e-9
    lag = abs(PS._wrap(path[-1][2] - trailers[-1][2]))
    assert lag > math.radians(10.0), math.degrees(lag)
    # hinge-to-axle distance is preserved along the tow
    la = truck["trailer_hinge_offset"]
    l2 = truck["trailer_hinge_to_axle"]
    for (x, y, psi), (tx, ty, tpsi) in zip(path, trailers):
        hx, hy = x + la * math.cos(psi), y + la * math.sin(psi)
        assert abs(math.hypot(hx - tx, hy - ty) - l2) < 1e-6
    # two boxes per pose (tractor + trailer)
    frames = PS.sweep_frames(path, truck)
    assert len(frames) == 2 * len(path)
