# -*- coding: utf-8 -*-
"""config -- per-project settings, with the machine/job split kept intact.

WHY THE SPLIT EXISTS
--------------------
The ArcMap build learned this the hard way: one shared file held both "how many
workers does this machine run" and "which FE does this map use". Switching maps
then kept the previous map's FE, and the planner drew a path 400 m up another
yard's corridor without a single warning. So:

  * JOB keys name files or a yard and must never cross projects;
  * SHARED keys are machine or vehicle settings and may.

In QGIS the primary store is the project itself (QgsProject.readEntry/writeEntry),
so a .qgz carries its own settings and moving it to another machine does not lose
them. A JSON mirror is written next to it for tools, tests and diffing. This
module is GIS-free: it talks to a dict-like ``store`` and does not care which.
"""
from __future__ import print_function

import json
import os

DEFAULT_CONFIG = {
    # ---- job keys (never inherited from another project) -----------------
    "fe": u"",            # obstacle polygons; blank = discover from the project
    "out": u"",           # planned-path layer; blank = <project dir>/forward_paths.gpkg
    "lanes": u"",         # lane layer; blank = discover
    "bays": u"",          # bay points; blank = discover
    "links": u"",         # link table; blank = discover
    "points": u"",        # survey points for 车道线连接器; blank = discover

    # ---- 入栏规划器 MW版 (separate from the original bay planner) --------
    "mawan_lc": u"",      # blank = discover the project's LC
    "mawan_bp": u"",      # blank = discover the project's BP
    "mawan_fe": u"",      # blank = discover the project's FE
    "mawan_out_dir": u"",
    "mawan_target_radius_m": 60.0,
    "mawan_target_cone_deg": 60.0,
    "mawan_target_max_turn_deg": 135.0,
    "mawan_target_max_lateral_m": 8.0,
    "mawan_connected_tol_m": 1.0,
    "mawan_bp_far_warn_m": 2.0,
    "mawan_group_limit": 20,
    "mawan_goal_bay_retry": 2,
    "mawan_retract_step_m": 0.5,
    "mawan_predecessor_max": 2,
    "mawan_goal_shift_max_m": 5.0,
    "mawan_goal_lead_m": 25.0,
    "mawan_queue_band_m": 50.0,
    "mawan_retry_step_m": 2.0,
    #: V1 (virtual=1) learning.  The map virtual lines are evidence; the
    #: join tolerance keeps a trimmed endpoint usable without merging a
    #: parallel lane (3.6 m away).  Non-E->S/CLOSE/ambiguous routes stay
    #: disabled until reviewed.
    "mawan_rule_mode": u"rules",       # legacy | hybrid | rules
    "mawan_rules_path": u"",           # blank = <mawan_out>/mawan_rules.gpkg
    "mawan_virtual_lc": u"",        # blank = the project LC; set to mw LC when it carries virtual=1
    "mawan_virtual_join_m": 1.0,
    "mawan_virtual_min_confidence": 0.8,
    "mawan_virtual_chain_m": 20.0,
    #: A rule whose target lane is shorter than this is a stub, not a stop.
    #: A tight turn also gets a goal lead into the target lane so a forward-only
    #: rig is not forced into a loop for room.
    "mawan_rule_min_target_m": 5.0,
    "mawan_rule_tight_turn_deg": 60.0,
    "mawan_rule_goal_lead_m": 25.0,
    "mawan_rule_min_move_m": 25.0,
    "mawan_goal_mode": u"v1_target_start",  # v1_target_start | lane_into
    "mawan_start_side": u"v1",         # v1 | end
    "mawan_junction_join_m": 2.0,
    "mawan_junction_max_gap_m": 30.0,

    # ---- Bay Planner filters --------------------------------------------
    "generate_from": u"",   # only manoeuvres leaving these lanes (; separated)
    "generate_to": u"",     # only manoeuvres arriving at these
    "only_pairs": u"",      # exact whitelist of "src>dst#case" keys
    "infer_rows": u"YC.A",  # rows the 反推 button handles; blank = all YC rows

    # ---- machine / vehicle settings (may be shared) ----------------------
    "threads": 0,          # 0 = auto (see thread_budget); N = N DLL worker threads
    "dual_pass": 1,        # 1 = the narrow and wide passes run concurrently
    "max_expanded": 0,     # 0 = DLL default (6,000,000)
    "sweep": False,        # also write vehicle/trailer footprints
    "fast_box": True,      # the three-level fast box ladder before the full box
    "force_single_thread": False,   # diagnostic: serialise the DLL call
    "snap_max_m": 4.0,     # HEADING snapping radius around a lane centreline
    # POSITION snapping. The vehicle looks the start pose up ON the lane centreline,
    # so a pose that is 0.3 m beside it can fail to match even though the drawing looks
    # right. Drawing therefore projects the click onto the nearest lane -- but only
    # within snap_pose_max_m, because dragging a point two metres onto a lane turns a
    # mis-click into a pose nobody drew. Every snap is reported in metres.
    "snap_pose_to_lane": True,
    "snap_pose_max_m": 0.5,
    "head_bay_index": 1,   # 1-based: which bay of a row is the head bay
    "turn_standoff_m": 23.0,
    "map_margin_m": 25.0,  # how far outside the project's data a pose may sit
    "strict": False,       # lane connector: turn every warning into an error
    #: Put each action's caption on the button. On by default: a row of 13 icons
    #: with no words is unreadable to anyone who did not write the toolbar.
    "toolbar_labels": True,
    # constraint layer: how big the corner cushions are, what counts as a corner,
    # how short an edge may be before its corner is ignored, and whether hole
    # corners get cushions too
    "cushion_m": 0.5,
    #: 0 = OFF: the arc is clamped to 45% of the adjacent edge and drawn anyway.
    #: A 1.0 m floor left a whole 0.87 m lamppost sharp (all its edges were short),
    #: which is what the operator saw as "这个角没有圆形余量".
    "cushion_min_edge_m": 0.0,
    #: Only corners with an interior angle below this get a cushion. 150 = any bend
    #: of 30 deg or more; 120 was the old default and left 126-145 deg yard corners
    #: sharp.
    "cushion_sharp_deg": 150.0,
    "cushion_holes": False,
    # "union" = the FE copy with the corner arc merged in (one geometry, the
    # corner is gone); "disc" = the FE copy PLUS separate circles on the corners
    "cushion_style": "union",
    # skip faces that lie entirely inside another face: they can change nothing
    # (a collision with them is already a collision with the container)
    "drop_contained": True,

    # ---- driving shape (off by default: these can only remove solutions) --
    "start_straight": 0.0,   # "auto" -> -1 (computed per query)
    "goal_straight": 0.0,
    "turn_span": 0.0,
    "turn_radius": 0.0,
    # Second ADMISSIBLE bound: the trailer's own Dubins distance, max'd with the
    # tractor's. An admissible bound cannot change the optimal path, only how much of
    # the graph is expanded -- measured again on the 90 deg truck query: 787,036 ->
    # 638,925 expansions (-19%) with the path identical (53.38 m). On by default
    # because "same answer, less work" needs no decision from the operator.
    "h_trailer": 1,

    # ---- guided corridor (Phase 5; off by default) -----------------------
    "guide_mode": u"off",     # off | auto | force
    "guide_half_width": 8.0,
    #: Route the corridor along the lane network instead of a straight line. A
    #: straight line through a yard prunes 97% of the search and destroys the
    #: answer; a routed one follows the aisles.
    "guide_route_lanes": True,
    #: Guided runs may skip the narrow first pass: with a corridor the band is the
    #: gate, so the wide analytic pass alone can produce the same answer for half
    #: the work. Measured before being made the default.
    "guide_single_pass": False,
    "guide_start_free": 8.0,
    "guide_goal_free": 8.0,
    #: H3: seed a corridor from a RELAXED (obstacle-free) plan of the same query.
    #: Measured on the Adani bay-head groups (9 groups, 1.5M, 1 thread): plain
    #: search 1/9 in 306 s; relaxed plan 9/9 in 20 s; guided with its corridor
    #: 4/9 in 46 s. None = follow the MACHINE's own default (True for the Adani
    #: truck only; the other three profiles measured no gain); a bool is the
    #: operator's decision and wins. See vehicle.relax_guide_default().
    "relax_guide": None,
    #: Budget of that relaxed pass. Separate from max_expanded: there is nothing
    #: to avoid, so it only needs enough expansions to FIND a manoeuvre.
    "relax_guide_budget": 1500000,
    #: Reuse a solved group instead of planning it again. The key covers the poses,
    #: the obstacle layer's identity, the shape constraints and the corridor, so a
    #: changed goal or a re-exported FE invalidates it automatically.
    #: Solve tight poses (>= 90 deg of heading change within 30 m) analytically before
    #: searching: those are the queries the search needs minutes for, and the answer
    #: has an obvious shape. Off means "search everything".
    "analytic_tight": True,
    "cache": True,
    #: What the field survey sampled. False = points on the LANE CENTRE LINE (chain
    #: them and you have the lane). True = points on the LANE BOUNDARY (SIDE/LANE_NAME
    #: say which wall), in which case the centre line is DERIVED by pairing the two
    #: boundaries of each aisle and the result is what gets written as LC.
    #: Which machine to plan for: "truck" (tractor + trailer) or "reach_stacker".
    #: The reach stacker is a rear-steered single body -- a different kinematic model,
    #: not just different numbers -- so it is refused until the core supports it.
    "vehicle_profile": "truck",
    #: Flatbed only: True = arcs only (crab disabled), False = full-eight + crab.
    "flatbed_full8": False,
    "points_are_boundary": False,
    #: How many manoeuvres 入栏规划器 may queue at once. 0 (default) = all of them.
    #: A yard derives hundreds; verifying the flow needs four or five, and trimming the
    #: queue afterwards by hand is not a workflow. Set it to 4 for a small batch.
    "bay_group_limit": 0,
    #: 入栏规划器（旧版）的进场引线，米。0 = 按车型算 (lead_for: 1.8 车身 /
    #: 2.5 轴距, 至少 20 m)。云控数据的第一贝位离车道起点只有 ~15 m，20 m 的引线
    #: 放不下 —— 那一排的「进栏」会全部被跳过（报「贝位离车道起点太近」）。
    #: 场区贝位靠前的, 在这里给一个更小的值即可。
    "bay_approach_m": 0.0,
    #: 入栏规划器（旧版）要先跳过的车道 / 堆场，逗号或分号分隔的 laneID。
    #: 例：1M0102,2M0102,3M0102 —— 这三条 M 线的贝号是按全场轴线编的、与行车方向相反，
    #: 第一贝位不是「沿车道第一个」，暂时不生成它们的入栏组。
    "bay_skip_lanes": "",
}

#: Keys that describe THE JOB. Never inherited from another project.
JOB_KEYS = (u"fe", u"out", u"lanes", u"bays", u"links", u"points",
            u"mawan_lc", u"mawan_bp", u"mawan_fe", u"mawan_out_dir",
            u"mawan_target_radius_m", u"mawan_target_cone_deg",
            u"mawan_target_max_turn_deg", u"mawan_target_max_lateral_m",
            u"mawan_connected_tol_m",
            u"mawan_bp_far_warn_m", u"mawan_group_limit",
            u"mawan_goal_bay_retry", u"mawan_retract_step_m",
            u"mawan_predecessor_max", u"mawan_goal_shift_max_m",
            u"mawan_goal_lead_m", u"mawan_queue_band_m",
            u"mawan_retry_step_m", u"mawan_rule_mode", u"mawan_rules_path",
            u"mawan_virtual_lc", u"mawan_virtual_join_m",
            u"mawan_virtual_min_confidence", u"mawan_virtual_chain_m",
            u"mawan_rule_min_target_m",
            u"mawan_rule_tight_turn_deg", u"mawan_rule_goal_lead_m",
            u"mawan_rule_min_move_m",
            u"mawan_goal_mode", u"mawan_start_side",
            u"mawan_junction_join_m", u"mawan_junction_max_gap_m",
            u"generate_from", u"generate_to", u"only_pairs", u"infer_rows")

#: Keys that may be shared between projects: nothing here names a file or a yard.
SHARED_KEYS = (u"threads", u"dual_pass", u"max_expanded", u"sweep", u"fast_box",
               u"force_single_thread", u"snap_max_m", u"snap_pose_to_lane",
               u"snap_pose_max_m", u"head_bay_index",
               u"turn_standoff_m", u"map_margin_m", u"strict",
               u"cushion_m", u"cushion_min_edge_m", u"cushion_sharp_deg",
               u"cushion_holes",
               u"cushion_style", u"drop_contained", u"toolbar_labels",
               u"start_straight", u"goal_straight", u"turn_span",
               u"turn_radius", u"h_trailer",
               u"guide_mode", u"guide_route_lanes", u"guide_single_pass", u"guide_half_width", u"guide_start_free",
               u"guide_goal_free", u"relax_guide", u"relax_guide_budget",
               u"points_are_boundary", u"strict", u"bay_group_limit",
               u"vehicle_profile", u"flatbed_full8")
#: NOT persisted: `cache`. It has no control in the dialog, so a value saved back when
#: the default was False stayed in the settings file and silently kept the cache off --
#: the operator copied the same group, changed nothing, and still waited for a full
#: re-plan. Without a switch, the default is the only answer.

ENTRY_GROUP = u"port_planner"


# ---------------------------------------------------------------------------
# Thread / memory policy (kept here so a test can pin it down)
# ---------------------------------------------------------------------------
#: A dual-pass query peaks around 1.16 GB (planner_core.h:3332-3337); a single
#: pass around 0.58 GB. Those are the numbers the ceiling is computed from.
PEAK_GB_DUAL = 1.16
PEAK_GB_SINGLE = 0.58

#: Never plan with more threads than this, whatever the machine says: past ~10 the
#: search is memory-bandwidth bound and the extra threads only add latency.
THREADS_HARD_CAP = 10

#: The auto thread count is capped by the CORE COUNT, not by a fixed 4.
#:
#: The old fixed cap of 4 came from one 20-group measurement (4 threads 9.13 s,
#: 8 threads 12.86 s) that was dominated by a single group -- but the parallelism
#: is ACROSS QUERIES, so that batch could never use more than a couple of threads
#: anyway. Measured properly with identical queries: 1 query 145.4 s, 2 queries on
#: 2 threads 61.1 s each, 4 queries on 4 threads 38.6 s each (3.77x throughput).
#: So the right rule is "as many workers as there are queries, up to the cores and
#: the memory", which `thread_budget` now applies with the batch size folded in.
THREADS_DEFAULT_CAP = 8


def thread_budget(threads=0, dual_pass=True, cores=None, ram_gb=16.0,
                  memory_share=0.6, queries=0):
    """How many DLL worker threads to actually use.

    Returns (threads, reason). ``reason`` is shown in the settings dialog, because
    a silently reduced thread count looks like the setting was ignored.

    Two ceilings, and both are real:
      * thread count -- each query may run a second thread for the wide pass, so
        threads x (1 + dual_pass) must fit inside the core count, otherwise the
        passes fight each other and the batch runs slower than serial;
      * memory -- a bad_alloc inside the DLL surfaces as code 99 for that group,
        which reads as "no path" rather than "out of memory".
    """
    import os
    try:
        cores = int(cores or os.cpu_count() or 1)
    except Exception:
        cores = 1
    try:
        ram_gb = float(ram_gb or 16.0)
    except Exception:
        ram_gb = 16.0

    per_thread_gb = PEAK_GB_DUAL if dual_pass else PEAK_GB_SINGLE
    by_cores = max(1, min(THREADS_DEFAULT_CAP, cores // 2) if dual_pass
                   else min(THREADS_HARD_CAP, cores))
    by_memory = max(1, int((ram_gb * memory_share) // per_thread_gb))
    # More workers than queries is pure overhead: the pool hands out whole queries.
    by_queries = max(1, int(queries)) if queries and int(queries) > 0 else 0
    want = int(threads) if threads and int(threads) > 0 else min(by_cores, by_memory)
    if by_queries:
        want = min(want, by_queries)

    allowed = min(by_cores, by_memory, THREADS_HARD_CAP)
    if want > allowed:
        return allowed, (u"按核数与内存限制为 %d 线程（%d 核 / %.1f GB，"
                         u"每线程约 %.2f GB）" % (allowed, cores, ram_gb,
                                                 per_thread_gb))
    return max(1, want), u""


# ---------------------------------------------------------------------------
# Config object
# ---------------------------------------------------------------------------
class Config(object):
    """Settings for one project, backed by any dict-like ``store``.

    The store contract is tiny on purpose:
        store.get(key, default) / store.set(key, value) / store.keys()
    A QGIS project entry store and a JSON file both fit.
    """

    def __init__(self, store=None, shared=None):
        self._store = store
        self._shared = shared     # optional: machine settings from another scope

    # -- raw access -------------------------------------------------------
    #: Keys whose stored value is IGNORED. `cache` is not a user setting and has no
    #: control in the dialog; a project saved when its default was False kept it off
    #: forever, and the operator saw "缓存：关" on every run with no way to change it.
    #: Ignoring the store is the only way to honour a default nobody can edit.
    FORCED = ("cache",)

    def get(self, key, default=None):
        if key in self.FORCED:
            return DEFAULT_CONFIG.get(key, default)
        if self._store is not None:
            try:
                value = self._store.get(key)
            except Exception:
                value = None
            if value is not None:
                return value
        if key in SHARED_KEYS and self._shared is not None:
            try:
                value = self._shared.get(key)
            except Exception:
                value = None
            if value is not None:
                return value
        return DEFAULT_CONFIG.get(key, default)

    def set(self, key, value):
        if self._store is None:
            raise RuntimeError(u"配置只读：没有可写的存储")
        self._store.set(key, value)

    def update(self, values):
        for key, value in (values or {}).items():
            self.set(key, value)

    def as_dict(self):
        out = {}
        for key in DEFAULT_CONFIG:
            out[key] = self.get(key)
        return out

    # -- typed accessors --------------------------------------------------
    def flag(self, key, default=False):
        """A boolean setting, whatever the store turned it into.

        QgsProject.readEntry hands a stored bool back as the STRING "false", and
        bool("false") is True. Left unfixed that turns off nothing: sweep, dual
        pass and strict mode would all read as enabled the moment the operator
        unchecked them once and the project was saved.
        """
        value = self.get(key)
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)):
            return bool(value)
        text = (u"%s" % (value if value is not None else u"",)).strip().lower()
        if text in (u"true", u"1", u"yes", u"on"):
            return True
        if text in (u"false", u"0", u"no", u"off", u""):
            return False
        return default

    def path(self, key):
        return (u"%s" % (self.get(key) or u"")).strip()

    def threads(self, dual_pass=None, queries=0):
        """(threads, reason) after the policy in thread_budget()."""
        if self.flag("force_single_thread"):
            return 1, u"强制单线程（诊断模式）"
        dp = self.flag("dual_pass") if dual_pass is None else dual_pass
        return thread_budget(threads=self.get("threads") or 0,
                             dual_pass=bool(dp), queries=queries)

    def shape_tuning(self):
        """The driving-shape fields as the DLL wants them.

        ``start_straight`` is the odd one: the string "auto" means -1, the
        sentinel for "compute it per query as the point where the goal comes
        abeam". A plain 0.0 means off. Everything else is metres.
        """
        def _num(key):
            value = self.get(key)
            if isinstance(value, str) and value.strip().lower() == u"auto":
                return -1.0
            try:
                return float(value)
            except (TypeError, ValueError):
                return 0.0

        return {
            "start_straight": _num("start_straight"),
            "goal_straight": _num("goal_straight"),
            "turn_span": _num("turn_span"),
            "turn_radius": _num("turn_radius"),
            "h_trailer": 1 if int(self.get("h_trailer") or 0) else 0,
            "max_expanded": int(self.get("max_expanded") or 0),
        }

    def problems(self):
        """Configuration mistakes that will cost the operator time later."""
        out = []
        if self.flag("force_single_thread"):
            out.append(u"强制单线程已开启：规划会明显变慢，仅用于排查问题。")
        threads, why = self.threads()
        if why:
            out.append(why)
        if int(self.get("h_trailer") or 0) and not self.get("fast_box"):
            out.append(u"h_trailer 与 fast_box 同时改动过，路径长度可能与基线不同。")
        return out


class DictStore(object):
    """A dict with the store contract, plus JSON load/save for the sidecar file."""

    def __init__(self, data=None):
        self.data = dict(data or {})

    def get(self, key, default=None):
        return self.data.get(key, default)

    def set(self, key, value):
        self.data[key] = value

    def keys(self):
        return list(self.data.keys())

    # -- persistence ------------------------------------------------------
    @classmethod
    def load(cls, path):
        try:
            with open(path, "rb") as fh:
                data = json.loads(fh.read().decode("utf-8"))
                # `cache` is not a user setting and has no control in the dialog.
                # An old settings file that saved it as False kept the result cache
                # permanently off, so every re-run of an identical group re-planned and
                # the operator could not tell why. Ignore whatever was stored.
                if isinstance(data, dict):
                    data.pop("cache", None)
            return cls(data if isinstance(data, dict) else {})
        except Exception:
            return cls({})

    def save(self, path):
        root = os.path.dirname(path)
        if root and not os.path.isdir(root):
            os.makedirs(root)
        with open(path, "wb") as fh:
            fh.write(json.dumps(self.data, ensure_ascii=False,
                                indent=2).encode("utf-8"))

    def merge_shared(self, other):
        """Copy only the machine settings from another store."""
        if not isinstance(other, DictStore):
            return 0
        n = 0
        for key in SHARED_KEYS:
            if key in other.data:
                self.data[key] = other.data[key]
                n += 1
        return n


def sidecar_path(config_dir, project_path):
    """``<dir>/config_<hash>.json`` next to the per-project ledger."""
    import hashlib
    if not project_path:
        return os.path.join(config_dir, u"config_unsaved.json")
    try:
        h = hashlib.md5(os.path.normcase(
            os.path.abspath(project_path)).encode("utf-8")).hexdigest()[:10]
    except Exception:
        h = u"0000000000"
    return os.path.join(config_dir, u"config_%s.json" % h)


#: The name the output takes when nobody names one. A shapefile on purpose:
#: that is what the ArcMap workflow produced and what downstream readers already
#: consume. Every field of PATH_SCHEMA_FIELDS fits in a DBF's 10-character limit,
#: so nothing is lost -- and GeoPackage stays available in the dialog.
DEFAULT_OUTPUT_NAME = u"forward_paths.shp"


def default_output_path(project_path, name=None):
    """The output layer's default home: beside the project, or the CWD."""
    name = name or DEFAULT_OUTPUT_NAME
    base = os.path.dirname(os.path.abspath(project_path)) if project_path else os.getcwd()
    return os.path.join(base, name)
