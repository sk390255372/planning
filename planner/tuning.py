# -*- coding: utf-8 -*-
"""tuning -- Config -> BatchTuning, with the thread policy applied.

WHAT THE DLL DOES WITH THIS STRUCT
----------------------------------
Every field that is left at its sentinel keeps `PlannerParams`' default, and the
struct carries a version number because the layout changes. A caller whose version
does not match gets SILENT defaults -- not an error, not a warning, just a
single-threaded run with a smaller budget that produces a plausible answer. That
is why planner/abi.py asserts the layout against the DLL's own FpAbiLayout()
before the first call.

WHY THE DEFAULTS ARE SENTINELS AND NOT VALUES
---------------------------------------------
"0" already means something for several fields (a 0 m straight lead is OFF, not
"use the default"), so the batch ABI uses explicit sentinels: 0 for max_expanded,
INT_MIN for anytime_expansions, -1 for dual_pass. Writing the real default instead
would pin the answer to this build's constants and make a future default change
invisible.
"""
from __future__ import print_function

from . import abi


def build(cfg, threads=None, dual_pass=None, overrides=None, queries=0):
    """A BatchTuning for this project's settings.

    ``threads`` / ``dual_pass`` / ``overrides`` win over the config, which is how
    a benchmark sweeps the thread count without mutating the project.
    ``queries`` is how many queries this call will carry: the worker count is
    capped by it, because the pool hands out whole queries and extra workers with
    nothing to do are pure overhead.
    """
    from ..core import vehicle as VEHICLE

    t = abi.BatchTuning()
    t.version = abi.FP_BATCH_TUNING_VERSION

    if threads is None:
        threads, _why = (cfg.threads(queries=queries)
                         if hasattr(cfg, "threads") else (0, u""))
    t.batch_threads = int(threads or 0)

    if dual_pass is None:
        dual_pass = cfg.get("dual_pass")
    t.dual_pass = -1 if dual_pass is None else (1 if dual_pass else 0)

    t.max_expanded = int(cfg.get("max_expanded") or 0)
    # "keep the default" -- 0 is a real value for this field, -1 means off.
    t.anytime_expansions = abi.FP_BATCH_KEEP_INT
    t.box_mode = 0
    t.bound_margin = 0.0

    shape = cfg.shape_tuning() if hasattr(cfg, "shape_tuning") else {}
    # NO hidden per-machine default here any more. Filling a machine default in when
    # the dialog showed 0 meant "0 = off" could never be expressed: the operator set 0,
    # the planner used 12, and the resulting path looped to satisfy a straight lead
    # nobody had asked for. The dialog now WRITES the machine's default into the field
    # (visible, editable), so what is shown is what runs.
    t.start_straight = float(shape.get("start_straight") or 0.0)
    t.goal_straight = float(shape.get("goal_straight") or 0.0)
    t.turn_span = float(shape.get("turn_span") or 0.0)
    # "0 = the machine's own minimum" meant the KINEMATIC minimum (wheel_base /
    # tan(max_steer) = 3.19 m for the stacker), while the machine's measured minimum
    # is 8.0 m -- so the search could plan a turn the real vehicle cannot make, and the
    # fit (which uses 8.0) then rejected the very path the search had produced. Zero now
    # means the MEASURED minimum, which is what the label says.
    radius = float(shape.get("turn_radius") or 0.0)
    if radius <= 0.0:
        radius = float(VEHICLE.get(cfg).get("turn_radius") or 0.0)
    t.turn_radius = radius
    t.h_trailer = int(shape.get("h_trailer") or 0)
    # version 10: obstacle-aware heuristic. Off unless the config asks for it;
    # admissible (a max of lower bounds), so no path gets longer than optimal.
    t.h_obstacle = 1 if cfg.flag("h_obstacle") else 0

    # version 7: which machine, and its geometry when it is a single body.
    # The search reads these only for models 1 and 2; the truck path is untouched.
    params = VEHICLE.get(cfg)
    model = params.get("model")
    t.vehicle_model = 1 if model == u"rear_steer" else 0
    t.steer_max_deg = float(params.get("steer_max_deg") or 0.0)
    t.body_length = float(params.get("length") or 0.0)
    t.body_width = float(params.get("width") or 0.0)
    t.body_wheelbase = float(params.get("wheelbase") or 0.0)
    if model == u"tractor_trailer":
        # version 9: the truck's own geometry. Without these the core keeps its
        # built-in WH truck for model 0 -- the body_* fields above are read only
        # by models 1 and 2.  The WH profile sends 6.369 x 2.80 / wheelbase 4.0 /
        # 14.136 x 2.72 (synced 2026-12-22); the Adani profile sends its
        # 6.094 x 2.552 tractor, 14.200 x 2.548 trailer and 7.0 m minimum radius.
        t.truck_length = float(params.get("length") or 0.0)
        t.truck_width = float(params.get("width") or 0.0)
        t.truck_wheelbase = float(params.get("wheelbase") or 0.0)
        t.truck_rear_axle_to_rear = float(params.get("rear_axle_to_rear") or 0.0)
        t.trailer_length = float(params.get("trailer_length") or 0.0)
        t.trailer_width = float(params.get("trailer_width") or 0.0)
        t.trailer_rear_axle_to_rear = float(params.get("trailer_rear_axle_to_rear") or 0.0)
        t.trailer_hinge_offset = float(params.get("trailer_hinge_offset") or 0.0)
        t.trailer_hinge_to_axle = float(params.get("trailer_hinge_to_axle") or 0.0)
        t.truck_min_turn_radius = float(params.get("min_turn_radius") or 0.0)
    if model == u"flatbed":
        # version 8: the flatbed IGV. Its geometry travels PADDED (envelope), and the
        # core switches its own padding off for this model -- adding it in both places
        # would produce a 0.28 m gap where the operator asked for 0.10.
        t.vehicle_model = 2
        eff_length, eff_width, _half = VEHICLE.envelope(cfg)
        t.body_length = eff_length
        t.body_width = eff_width
        t.body_wheelbase = float(params.get("wheelbase") or 0.0)   # equivalent 4.25
        t.steer_max_deg = float(params.get("steer_max_deg") or 0.0)
        t.crab_max_deg = float(params.get("crab_max_deg") or 0.0)
        if cfg.flag("flatbed_full8"):
            # Settings checkbox: only full-eight arcs; no crab moves at all.
            t.crab_max_deg = 0.0
        # The dialog greys these out for the flatbed, but the CONFIG may still hold the
        # numbers another machine wrote (the stacker's 12 m straight lead-in, for
        # example). Reading them here would force the flatbed into a 12 m straight run
        # it never asked for, and a crab machine turning on arcs would fail on it.
        t.start_straight = 0.0
        t.goal_straight = 0.0
        t.turn_span = 0.0
        # The turning radius is the machine's own, not whatever another machine left
        # in the config: the truck's 8.0 m would have the flatbed planning gentler arcs
        # than its 7.99 m full-eight limit. The dialog writes it on a machine switch
        # (and now DISABLES the box, because the search always uses max_steer anyway),
        # and this is the belt-and-braces so a config edited outside the dialog cannot
        # carry a foreign radius in.
        t.turn_radius = float(params.get("turn_radius") or 0.0)

    for key, value in (overrides or {}).items():
        if not hasattr(t, key):
            raise AttributeError(u"BatchTuning 没有字段 %r" % (key,))
        setattr(t, key, value)
    return t


def describe(cfg, tuning=None):
    """What the planner is about to be told, in one line per item.

    Printed before a Run: a batch that suddenly takes twice as long is almost
    always a thread count, a shape constraint or a budget that changed, and none
    of those are visible from the output layer.
    """
    t = tuning or build(cfg)
    wanted = 0
    try:
        wanted = int(cfg.get("threads") or 0)
    except (TypeError, ValueError):
        wanted = 0
    cap_note = u""
    if wanted > t.batch_threads:
        # The setting is capped, and saying nothing about it is how "I set 8 and it
        # still says 4" happens. Two things cap it: THREADS_DEFAULT_CAP (measured --
        # more threads do not help a batch dominated by one query) and the query
        # count, because the pool parallelises across queries only.
        cap_note = u"（设置 %d，按 %d 用）" % (wanted, t.batch_threads)
    if t.dual_pass == 1:
        cap_note += u"，%d 个 OS 线程" % (2 * t.batch_threads)
    lines = [u"线程 %d%s%s%s" % (
        t.batch_threads,
        u"（0 = DLL 自行决定）" if t.batch_threads == 0 else u"",
        cap_note,
        u"，双趟并发" if t.dual_pass == 1 else u"，单趟")]
    lines.append(u"预算 %s 次展开" % (t.max_expanded or u"默认 6,000,000"))
    if t.start_straight or t.goal_straight or t.turn_span or t.turn_radius:
        lines.append(u"驾驶形状：起步直行 %s，进终点直行 %s，转弯跨度 %s，半径 %s"
                     % (t.start_straight, t.goal_straight, t.turn_span,
                        t.turn_radius))
    else:
        lines.append(u"驾驶形状：全关（最短路径）")
    if t.vehicle_model == 2:
        lines.append(u"全向形态：全八 δ=%.0f° → R=%.2f m，蟹行 ±%.0f°（蟹行代价 1.03）"
                     % (t.steer_max_deg, t.turn_radius, t.crab_max_deg))
    if t.h_trailer:
        lines.append(u"挂车启发：开")
    return u"\n".join(lines)
