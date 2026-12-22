#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sim_run_bundle -- drive every job of sim_bundle.json through the WH simulation.

RUNS ON THE SIMULATION MACHINE (ROS2 Foxy, after ``source install_x86/setup.bash``).
It is self-contained on purpose: no plugin package, no numpy -- only rclpy and
the message packages the simulation already provides.

For every job that carries a ``cloud_task`` (a CloudPathTask JSON built by the
plugin's tools/sim_loop/export_sim_jobs.py):

    1. teleport the simulated vehicle to the job's start pose
       (publishes geometry_msgs/PoseStamped on /sim/reset_pose -- requires the
       reset patch in simulate/gazebo/nodes/vehicle_state_sim.py; the runner
       ABORTS if the pose does not take, because running a path from the wrong
       pose would fill the results with silent nonsense);
    2. record the loop (same CSV columns as skill_tools/record_loop.py)
       to <out>/traj_<safe job id>.csv;
    3. publish the CloudPathTask, then to_auto_mode + resume (same handshake as
       replay_cloud_path.py / run_lujing_paths.py);
    4. wait for completion with the same three-part criterion as
       run_lujing_paths.py (new task active -> /cloud_task_response for THIS
       path_id after activation -> distance2target < 2 m or 80 % travelled),
       or timeout -> stop;
    5. append the job's summary to <out>/sim_results.json (rewritten after every
       job, so an interrupted batch still leaves usable results).

Usage:
    source /home/llz/workspace/IGV/dvpn-sanyos-portkit202406/install_x86/setup.bash
    python3 sim_run_bundle.py --bundle sim_bundle.json --out /tmp/igv_sim/push_run1
    python3 sim_run_bundle.py --bundle sim_bundle.json --out /tmp/igv_sim/smoke \
        --only base --max-jobs 5 --timeout 90
"""
import argparse
import json
import math
import os
import re
import time


def safe_name(job_id, maxlen=80):
    import hashlib
    text = u"%s" % (job_id or u"",)
    digest = hashlib.md5(text.encode("utf-8")).hexdigest()[:8]
    readable = re.sub(r"[^A-Za-z0-9_.-]+", u"_", text).strip(u"_") or u"job"
    keep = max(1, int(maxlen) - len(digest) - 1)
    return u"%s_%s" % (readable[:keep], digest)


def norm(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def write_json_atomic(path, data):
    tmp = path + u".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


MAP_FILES = ("LC.json", "BP.json", "FE.json", "OB.json",
             "bridge.json", "LC_LEFT.json", "LC_RIGHT.json")


def map_fingerprint(map_dir):
    """与插件 services/push_sim.map_fingerprint 相同的摘要；算不了返回 None."""
    import hashlib
    if not map_dir or not os.path.isdir(map_dir):
        return None
    files = {}
    for name in MAP_FILES:
        path = os.path.join(map_dir, name)
        if os.path.isfile(path):
            digest = hashlib.sha256()
            with open(path, "rb") as handle:
                for block in iter(lambda: handle.read(1 << 20), b""):
                    digest.update(block)
            files[name] = digest.hexdigest()
    if not files:
        return None
    return hashlib.sha256("\n".join(
        "%s:%s" % (name, files[name]) for name in sorted(files)
    ).encode("utf-8")).hexdigest()


def path_length(cloud_task):
    pts = cloud_task.get("path_info") or []
    total = 0.0
    for i in range(1, len(pts)):
        total += math.hypot(float(pts[i]["x"]) - float(pts[i - 1]["x"]),
                            float(pts[i]["y"]) - float(pts[i - 1]["y"]))
    return total


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bundle", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=120.0,
                    help="single job timeout (s)")
    ap.add_argument("--min-time", type=float, default=3.0,
                    help="ignore completion before this many seconds (s)")
    ap.add_argument("--settle", type=float, default=1.5,
                    help="pause between jobs (s)")
    ap.add_argument("--only", default="",
                    help="substring filter on job_id (comma separated)")
    ap.add_argument("--max-jobs", type=int, default=0)
    ap.add_argument("--continue-on-timeout", action="store_true")
    ap.add_argument("--sim-map", default="",
                    help="仿真实际的 map/<project>/ 目录；可选，用于记录地图"
                         "指纹（默认尝试 /home/llz/workspace/simulate/map/mawan）")
    ap.add_argument("--reset-topic", default="/sim/reset_pose",
                    help="复位位姿话题（PoseStamped，x/y + 四元数 z/w 航向）")
    ap.add_argument("--no-reset", action="store_true",
                    help="do NOT teleport (only valid when the vehicle is "
                         "already at the job's start pose; for debugging)")
    args = ap.parse_args()

    if not os.path.isdir(args.out):
        os.makedirs(args.out)
    with open(args.bundle, "r", encoding="utf-8") as handle:
        bundle = json.load(handle)
    jobs = [j for j in bundle.get("jobs") or [] if j.get("cloud_task")]
    if args.only:
        keys = [k.strip() for k in args.only.split(",") if k.strip()]
        jobs = [j for j in jobs if any(k in j["job_id"] for k in keys)]
    if args.max_jobs > 0:
        jobs = jobs[:args.max_jobs]
    if not jobs:
        print("ERROR: bundle has no runnable jobs (no cloud_task)", flush=True)
        raise SystemExit(1)

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Header
    from geometry_msgs.msg import PoseStamped
    from cloud_msgs.msg import (CloudPathTask, CloudPathPoint, CloudADCCmd,
                                CloudTaskResponse)
    from msf_loc_msgs.msg import LocExpandInfo
    from port_msgs.msg import (ControlCommand, PlanningTrajectory,
                               PlanningStatus)

    class Runner(Node):
        def __init__(self):
            super().__init__("push_bundle_runner")
            self.path_pub = self.create_publisher(
                CloudPathTask, "/cloud_path_task", 1)
            self.adc_pub = self.create_publisher(
                CloudADCCmd, "/cloud_adc_cmd", 1)
            self.reset_pub = self.create_publisher(
                PoseStamped, args.reset_topic, 5)
            self.loc = {}
            self.plan = {"d2t": 0.0, "task_status": -1, "lat_error": 0.0}
            self.resp = {}            # path_id -> last response wall time
            self.resp_job_type = {}
            self.traj_msg = None
            self.traj_time = 0.0
            self.csv = None
            self.create_subscription(LocExpandInfo, "/lane_fusion_location",
                                     self.cb_loc, 20)
            self.create_subscription(CloudTaskResponse, "/cloud_task_response",
                                     self.cb_resp, 10)
            # topic names differ between builds ("/planning/planning_status"
            # in the truck sim, "/planning_status" in the Gazebo IGV sim):
            # listen to both spellings, whichever exists wins.
            for topic in ("/planning/planning_status", "/planning_status"):
                try:
                    self.create_subscription(PlanningStatus, topic,
                                             self.cb_plan, 10)
                except Exception:
                    pass
            self.create_subscription(ControlCommand, "/control_command",
                                     self.cb_cmd, 20)
            for topic in ("/planning/trajectory", "/planning_trajectory"):
                try:
                    self.create_subscription(PlanningTrajectory, topic,
                                             self.cb_traj, 20)
                except Exception:
                    pass

        # -- recording (same CSV columns as skill_tools/record_loop.py) ----
        def _w(self, line):
            if self.csv is not None:
                self.csv.write(line + "\n")
                self.csv.flush()

        def cb_cmd(self, m):
            if self.csv is not None and m.header.frame_id != "control":
                return
            # ControlCommand differs between builds: the IGV one carries
            # double_axis_front/rear_steer, the truck one only steering (rad).
            front = getattr(m, "double_axis_front_steer", None)
            if front is None:
                front = math.degrees(float(getattr(m, "steering", 0.0)))
            rear = getattr(m, "double_axis_rear_steer", 0.0)
            self._w("%.6f,cmd,%.6f,%.6f,%.6f,%.6f,%.6f" % (
                time.time(), float(front), float(rear),
                float(getattr(m, "steering", 0.0)), float(m.speed),
                float(m.throttle)))

        def cb_loc(self, m):
            if not any(f in (m.header.frame_id or "")
                       for f in ("test_nodes", "hx_map", "map",
                                 "lane_fusion_location")):
                return
            x, y, yaw = float(m.position.x), float(m.position.y), float(m.yaw)
            lat, head = self._tracking_error(x, y, yaw)
            self.loc = {"x": x, "y": y, "yaw": yaw}
            if self.csv is not None:
                self._w("%.6f,loc,%.6f,%.6f,%.6f,%.3f,%.3f" % (
                    time.time(), x, y, yaw, lat, head))

        def _tracking_error(self, x, y, yaw):
            tr = self.traj_msg
            now = time.time()
            if (tr is None or now - self.traj_time > 1.0
                    or tr.frame_type != 0 or len(tr.trajectory) == 0):
                return float("nan"), float("nan")
            best = None
            best_d2 = 1e18
            for p in tr.trajectory:
                d2 = (p.x - x) ** 2 + (p.y - y) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best = p
            if best is None:
                return float("nan"), float("nan")
            lat = -(x - best.x) * math.sin(best.theta) + \
                  (y - best.y) * math.cos(best.theta)
            heading_priority = bool(getattr(tr, "heading_priority", False))
            refer = getattr(tr, "refer_path_theta", None)
            if heading_priority and refer is not None:
                expected = float(refer)
            else:
                expected = float(best.theta)
            if tr.reverse:
                expected += math.pi
            head = yaw - expected
            while head > math.pi:
                head -= 2 * math.pi
            while head < -math.pi:
                head += 2 * math.pi
            return lat, math.degrees(head)

        def cb_plan(self, m):
            self.plan["task_status"] = int(m.task_status)
            self.plan["lat_error"] = float(m.lat_error)
            self.plan["d2t"] = float(m.distance2_target)
            if self.csv is not None:
                self._w("%.6f,plan,%d,%.4f,%.2f,%d,0" % (
                    time.time(), int(m.task_status), float(m.lat_error),
                    float(m.distance2_target), int(m.vehicle_status)))

        def cb_resp(self, m):
            self.resp[int(m.path_id)] = time.time()
            self.resp_job_type[int(m.path_id)] = int(m.job_type)

        def cb_traj(self, m):
            self.traj_msg = m
            self.traj_time = time.time()

        # -- helpers ------------------------------------------------------
        @staticmethod
        def header(frame_id):
            h = Header()
            h.frame_id = frame_id
            now = time.time()
            h.stamp.sec = int(now)
            h.stamp.nanosec = int((now - int(now)) * 1e9)
            return h

        def spin_for(self, seconds):
            deadline = time.time() + seconds
            while rclpy.ok() and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

        def send_stop(self):
            stop = CloudADCCmd()
            stop.header = self.header("cloud_adc_command")
            stop.stop = 1
            for _ in range(3):
                self.adc_pub.publish(stop)
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.1)

        def reset_pose(self, x, y, yaw, timeout=3.0):
            msg = PoseStamped()
            msg.header = self.header("hx_map")
            msg.pose.position.x = float(x)
            msg.pose.position.y = float(y)
            msg.pose.orientation.z = math.sin(yaw * 0.5)
            msg.pose.orientation.w = math.cos(yaw * 0.5)
            deadline = time.time() + 2.0
            while time.time() < deadline and self.reset_pub.get_subscription_count() == 0:
                rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(3):
                self.reset_pub.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.1)
            deadline = time.time() + float(timeout)
            while rclpy.ok() and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                loc = self.loc
                if loc:
                    d = math.hypot(loc["x"] - x, loc["y"] - y)
                    h = abs(norm(loc["yaw"] - yaw))
                    if d < 0.15 and h < 0.05:
                        return True
            return False

        def publish_task(self, data):
            task = CloudPathTask()
            task.header = self.header(
                (data.get("header") or {}).get("frame_id", "path_task"))
            task.task_id = str(data.get("task_id", "push"))
            task.load_weight = float(data.get("load_weight", 0.0))
            task.path_id = int(data.get("path_id", 1))
            task.task_type = int(data.get("task_type", 3))
            task.map_orien = int(data.get("map_orien", 0))

            def fill(point, d):
                point.x = float(d.get("x", 0.0))
                point.y = float(d.get("y", 0.0))
                point.theta = float(d.get("theta", 0.0))
                point.hgd = float(d.get("hgd", 0.0))
                point.curvature = float(d.get("curvature", 0.0))
                point.width = float(d.get("width", 0.0))
                point.reverse = float(d.get("reverse", 0.0))
                point.travel_mode = int(d.get("travel_mode", 0))
                point.lane_keeping = float(d.get("lane_keeping", 0.0))
                point.advised_speed = float(d.get("advised_speed", 0.0))
                point.lane_id = str(d.get("lane_id", ""))
                point.lane_index = int(d.get("lane_index", 0))
                point.is_reverse = bool(d.get("is_reverse", False))
                point.trajectory_type.value = int(d.get("trajectory_type", 5))

            fill(task.target_pose, data.get("target_pose") or {})
            for d in data.get("path_info") or []:
                p = CloudPathPoint()
                fill(p, d)
                task.path_info.append(p)
            for _ in range(5):
                self.path_pub.publish(task)
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.1)
            self.spin_for(1.0)
            auto = CloudADCCmd()
            auto.header = self.header("cloud_adc_command")
            auto.to_auto_mode = 1
            run = CloudADCCmd()
            run.header = self.header("cloud_adc_command")
            run.resume = 1
            for _ in range(3):
                self.adc_pub.publish(auto)
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.1)
            for _ in range(3):
                self.adc_pub.publish(run)
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.1)

    results_path = os.path.join(args.out, "sim_results.json")
    results = {
        "schema": "port_planner.sim_results/1",
        "bundle_created_at": bundle.get("created_at"),
        "map_fingerprint": ((bundle.get("map") or {}).get("fingerprint")
                            or {}).get("digest"),
        "vehicle": bundle.get("vehicle"),
        "started_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "jobs": [],
    }
    sim_map_dir = args.sim_map or "/home/llz/workspace/simulate/map/mawan"
    results["sim_map_dir"] = sim_map_dir
    results["sim_map_fingerprint"] = map_fingerprint(sim_map_dir)
    bundle_fp = results.get("map_fingerprint")
    if results["sim_map_fingerprint"] and bundle_fp and \
            results["sim_map_fingerprint"] != bundle_fp:
        print("WARNING: sim map fingerprint %s != bundle %s -- the sim is "
              "running a DIFFERENT map version than the bundle was built for"
              % (results["sim_map_fingerprint"][:12], bundle_fp[:12]),
              flush=True)
    write_json_atomic(results_path, results)

    rclpy.init()
    node = Runner()
    deadline = time.time() + 10.0
    while not node.loc and time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.loc:
        print("ERROR: no localization on /lane_fusion_location", flush=True)
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)
    print("start pose x=%.3f y=%.3f yaw=%.3f; %d jobs"
          % (node.loc["x"], node.loc["y"], node.loc["yaw"], len(jobs)),
          flush=True)

    failed_reset = False
    for index, job in enumerate(jobs):
        job_id = job["job_id"]
        task_data = job["cloud_task"]
        path_id = int(task_data.get("path_id", index + 1))
        sp = job.get("start_pose") or [task_data["path_info"][0]["x"],
                                       task_data["path_info"][0]["y"],
                                       task_data["path_info"][0]["theta"]]
        approx_len = path_length(task_data)
        print("\n[%d/%d] %s  path_id=%d  len=%.1fm  pts=%d"
              % (index + 1, len(jobs), job_id, path_id, approx_len,
                 len(task_data.get("path_info") or [])), flush=True)

        entry = {
            "job_id": job_id,
            "group_key": job.get("group_key"),
            "action": job.get("action"),
            "path_id": path_id,
            "approx_len_m": round(approx_len, 3),
            "reset_ok": None,
            "completed": False,
            "timeout": False,
            "elapsed_s": None,
            "traveled_m": 0.0,
            "final_d2t": None,
            "final_task_status": None,
            "lat_max": None, "lat_mean": None, "head_max": None,
            "head_mean": None, "n_loc": 0,
            "csv": None,
            "error": "",
        }
        if not args.no_reset:
            # stop first, settle, then teleport
            node.send_stop()
            node.spin_for(0.5)
            ok = node.reset_pose(sp[0], sp[1], float(sp[2]))
            entry["reset_ok"] = bool(ok)
            if not ok:
                entry["error"] = "reset_pose_not_applied"
                print("  ERROR: /sim/reset_pose was not applied "
                      "(vehicle_state_sim.py needs the reset patch). "
                      "Aborting: running a path from the wrong pose is "
                      "worse than no result.", flush=True)
                results["jobs"].append(entry)
                write_json_atomic(results_path, results)
                failed_reset = True
                break
        node.spin_for(0.5)
        start_x, start_y = node.loc["x"], node.loc["y"]

        csv_path = os.path.join(args.out, "traj_%s.csv" % safe_name(job_id))
        node.csv = open(csv_path, "w")
        node.csv.write("t,kind,a,b,c,d,e\n")
        node.csv.flush()
        entry["csv"] = os.path.basename(csv_path)
        node.resp.pop(path_id, None)
        node.plan["d2t"] = 0.0
        node.plan["task_status"] = -1
        node.traj_msg = None

        t0 = time.time()
        node.publish_task(task_data)

        active = False
        active_time = 0.0
        deadline = time.time() + args.timeout
        ok = False
        moved = 0.0
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.time()
            moved = math.hypot(node.loc["x"] - start_x,
                               node.loc["y"] - start_y)
            if not active and (node.plan["d2t"] > max(3.0, 0.3 * approx_len)
                               or moved > 5.0):
                active = True
                active_time = now
                print("  task active: d2t=%.1f moved=%.1f"
                      % (node.plan["d2t"], moved), flush=True)
            evidence = (node.plan["d2t"] < 2.0 or moved > 0.8 * approx_len)
            if (active and now - t0 >= args.min_time
                    and node.resp.get(path_id, 0.0) >= active_time
                    and evidence):
                ok = True
                break
        t1 = time.time()
        entry["completed"] = bool(ok)
        entry["timeout"] = not ok
        entry["elapsed_s"] = round(t1 - t0, 2)
        entry["traveled_m"] = round(moved, 3)
        entry["final_d2t"] = round(float(node.plan["d2t"]), 3)
        entry["final_task_status"] = int(node.plan["task_status"])
        # tracking statistics from this job's CSV
        lats, heads = [], []
        try:
            with open(csv_path, "r") as handle:
                for line in handle.read().splitlines()[1:]:
                    parts = line.split(",")
                    if len(parts) >= 7 and parts[1] == "loc":
                        lat, head = float(parts[5]), float(parts[6])
                        if math.isfinite(lat):
                            lats.append(abs(lat))
                        if math.isfinite(head):
                            heads.append(abs(head))
        except (OSError, ValueError):
            pass
        entry["n_loc"] = len(lats)
        if lats:
            entry["lat_max"] = round(max(lats), 4)
            entry["lat_mean"] = round(sum(lats) / len(lats), 4)
        if heads:
            entry["head_max"] = round(max(heads), 3)
            entry["head_mean"] = round(sum(heads) / len(heads), 3)
        node.csv.close()
        node.csv = None
        results["jobs"].append(entry)
        write_json_atomic(results_path, results)
        print("  %s  %.1fs  traveled=%.1fm  d2t=%.2f  lat_max=%s  head_max=%s"
              % ("DONE" if ok else "TIMEOUT", t1 - t0, moved,
                 node.plan["d2t"], entry["lat_max"], entry["head_max"]),
              flush=True)
        if not ok:
            node.send_stop()
            if not args.continue_on_timeout:
                print("abort (use --continue-on-timeout to continue)",
                      flush=True)
                break
        node.spin_for(args.settle)

    node.send_stop()
    results["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    write_json_atomic(results_path, results)

    done = sum(1 for e in results["jobs"] if e["completed"])
    print("\n===== push bundle summary =====", flush=True)
    for e in results["jobs"]:
        print("%-58s %-7s %6s  lat_max=%-6s head_max=%-6s"
              % (e["job_id"][:58], "PASS" if e["completed"] else "FAIL",
                 e["elapsed_s"], e["lat_max"], e["head_max"]), flush=True)
    print("%d/%d completed; results: %s" % (done, len(jobs), results_path),
          flush=True)
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(2 if (failed_reset or done < len(jobs)) else 0)


if __name__ == "__main__":
    main()
