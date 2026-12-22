// planner_batch.h -- batch ABI for planner_bridge.dll.
//
// Additive. PlanForwardPath / FreeBridgeResult in planner_bridge.cpp are left
// exactly as they are, so the shipped single-query tool keeps working unchanged
// while the batch path is brought up; both live in the same DLL (see
// build/build_dll_batch.bat, which compiles both translation units).
//
// PORT NOTE (QGIS x64 port). The original comment said "32-bit only, like the
// rest of this DLL", because ArcMap 10.x is a 32-bit process. That is no longer
// true: this copy is built by native/build_x64.bat for the 64-bit QGIS Python
// (3.12) and loaded through ctypes. The structs below therefore change size on
// x64 (size_t is 8 bytes there), and the Python mirror in planner/abi.py is
// asserted against FpAbiLayout() at load time rather than trusted.
#pragma once
#include <cstddef>

// Portable export decoration: MSVC on Windows, default visibility elsewhere.
#if defined(_WIN32) || defined(_MSC_VER)
#  define FP_BATCH_CALL __declspec(dllexport)
#else
#  define FP_BATCH_CALL __attribute__((visibility("default")))
#endif

// Bump when BatchTuning's layout changes. The caller passes the version it was
// built against; a mismatch falls back to defaults rather than reading garbage.
#define FP_BATCH_TUNING_VERSION 10

// Sentinel for "leave this PlannerParams field at its default". Chosen as
// INT_MIN so 0 and every meaningful negative (anytime_expansions < 0 means OFF)
// stay usable as real values.
#define FP_BATCH_KEEP_INT (-2147483647 - 1)

extern "C" {

// One query. Angles in radians. stphi may be NAN, meaning "the trailer starts
// in line with the tractor" -- the same contract PlanForwardPath has.
struct PlanQuery {
    double sx, sy, sphi;
    double stphi;
    double ex, ey, ephi;
    int    query_id;    // echoed back verbatim; the caller indexes its inputs by it
    int    _pad;
};

struct BatchPoint { double x, y, phi; };

// One oriented bounding box, frame-major: x[0..3] then y[0..3].
//
// Deliberately a flat 64-byte record with no inner allocation. The single-query
// ABI mallocs two double arrays PER FRAME PER LIST (planner_bridge.cpp:41-45),
// so a 200-frame path costs 1200 small allocations and a 200-query batch costs
// ~240k of them. Those serialise on the CRT heap lock, which would cap the
// threaded path for a reason that has nothing to do with the search.
struct BatchFrame { double x[4]; double y[4]; };

// Per-query outcome. 'code' carries PlanResult::code verbatim (planner_core.h
// :1863-1880) plus the bridge's 4 (bad params) and 99 (out of memory). One bad
// query must not fail the batch, so the code lives per item rather than as an
// aggregate return value.
struct BatchItem {
    int    query_id;
    int    code;
    int    path_count;
    int    vehicle_count;
    int    trailer_count;
    int    expanded;        // diagnostics, planner_core.h:1881
    int    anytime_stop;    // 1 = the anytime budget ended the search (planner_core.h:1892)
    int    _pad;
    double cost;            // the search's own cost, NOT metres (planner_core.h:1896)
    double best_dist;       // closest approach to the goal; diagnostics
    size_t path_off;        // element offsets into BatchOutput::points / ::frames
    size_t vehicle_off;
    size_t trailer_off;
};

// Two flat arenas for the whole batch: one malloc each, one free.
struct BatchOutput {
    BatchItem*  items;        int    item_count;   int _pad0;
    BatchPoint* points;       size_t point_count;
    BatchFrame* frames;       size_t frame_count;
};

// A small versioned POD instead of exposing PlannerParams.
//
// Everything NOT named here keeps the PlannerParams default that
// planner_bridge.cpp uses, which is what makes "one query through the batch
// API" bit-identical to "one query through PlanForwardPath" by construction
// rather than by inspection. The cost weights in PlannerParams change often
// (clearance_soft has been moved three times, planner_core.h:404-432), so they
// are deliberately not mirrored here yet.
struct BatchTuning {
    int    version;            // must == FP_BATCH_TUNING_VERSION
    int    batch_threads;      // 0 = auto, 1 = serial, N = N worker threads
    int    dual_pass;          // -1 = keep default (true); 0/1 override
    int    max_expanded;       // 0 = keep default (3000000)
    int    anytime_expansions; // FP_BATCH_KEEP_INT = keep default (500000)
    // How the SEARCH BOX is derived. This is not a PlannerParams field,
    // because the box belongs to the batch's per-query bookkeeping rather
    // than to the planner:
    //   0 (default) = legacy. Union the query's start/goal box with the
    //       OBSTACLE extent and then add bound_margin. That union is why
    //       bound_margin is nearly inert on real input -- the FE spans
    //       ~1 km, so a 12 m margin against a 26 m query changes nothing,
    //       and the search is handed a square kilometre to spend its
    //       budget in. Kept as the default so the batch stays identical to
    //       PlanForwardPath by construction (tests/test_batch_vs_v1.py).
    //   1 = query-only. Drop the obstacle union entirely: the box is the
    //       start/goal box +- bound_margin, nothing else. Obstacles are
    //       still tested in full; the box only bounds where the search may
    //       go. Measured on a production lane: 3252099 -> 2100112
    //       expansions, and the path improved from len 51.58 / cost 111.49
    //       to len 49.00 / cost 87.42 with fold_max 50.7 -> 32.2 deg.
    //       The box can only reject, so it may block a real route: the
    //       caller is expected to fall back to mode 0 when a query comes
    //       back code 3 or 5 (fp_batch_core.plan_queries does).
    int    box_mode;
    int    _pad;               // keeps bound_margin 8-byte aligned
    double bound_margin;       // 0.0 = keep the .pyt default (40.0)
    // Straight lead-in / lead-out, in metres. 0.0 = off, which is the default
    // and keeps every existing tuning answer bit-identical.
    //
    // These are PlannerParams fields, unlike box_mode above: they belong to the
    // search, not to the batch's per-query bookkeeping. They are in the tuning
    // struct because the alternative is a recompile per trial, and what they
    // want is to be tried -- the full driving-habit shape on the two-yard
    // fixture costs +2.8 m on a 159.8 m path (+1.8%).
    double start_straight;
    double goal_straight;
    // Metres past the junction during which steering is still allowed. 0
    // leaves the turn unconstrained. See PlannerParams::turn_span -- without it
    // a 90 deg turn spreads over all the room that is left, which is a sweep on
    // screen, not the corner a driver makes at a junction.
    double turn_span;
    // Radius of the single-arc turn, in metres. 0 = the rig's own minimum.
    // See PlannerParams::turn_radius: a minimum-radius arc reads as a corner,
    // and what an operator draws when asked for a driving-habit turn is the
    // gentler arc of a turning lane.
    double turn_radius;
    // 1 = add the TRAILER's own Dubins distance to the heuristic as a second
    // admissible lower bound. Measured: -27% expansions and -22% wall clock on
    // the dense LC-endpoint case with the path bit-identical, -9% expansions on
    // a sparse 37 m manoeuvre. See PlannerParams::h_trailer.
    int    h_trailer;
    // Which machine this batch plans for. Added in version 7.
    //   0 = tractor + trailer (front-wheel steered, articulated) -- the default
    //   1 = rear-axle steered single body (reach stacker): one rigid body, the
    //       steering acts at the REAR axle, so the turning centre is behind the
    //       machine and the front axle sweeps a wider circle than the rear.
    //   2 = flatbed IGV (added in version 8): one rigid body, FRONT-wheel
    //       equivalent bicycle on the "equivalent wheelbase" 4.25 m, PLUS crab
    //       translation. It has no zero-radius spin and no reverse: the machine is
    //       a full-eight arc (R = L/2 / tan(delta)) plus diagonal travel.
    // The geometry travels with the model because a reach stacker is not the
    // truck with different numbers: it is a different kinematic model.
    int    vehicle_model;
    // Rear-axle steering limit, degrees, each way.
    double steer_max_deg;
    // Single-body geometry for model 1, in metres.
    double body_length;
    double body_width;
    double body_wheelbase;
    int    _pad2;
    // Crab steering limit for model 2, degrees each way. The wheels all turn the
    // same way, so the body heading does NOT change while the machine travels
    // along heading + alpha. Values outside |alpha| > this are not reachable.
    double crab_max_deg;
    // --- version 9: tractor + trailer geometry for model 0 ---------------
    // Every field is optional: 0 keeps the PlannerParams default. Both live
    // tractor+trailer profiles send their own geometry.
    //
    // The built-in truck now matches WH's current VehicleParam.pb.txt
    // (6.369 x 2.80, wheelbase 4.0, trailer 14.136 x 2.72). Adani and the
    // ordinary WH profile each send their own numbers, and they must reach
    // the collision box and the steering limit, not just the Python sweeps.
    double truck_length;
    double truck_width;
    double truck_wheelbase;
    double truck_rear_axle_to_rear;     // rear axle -> tail, "rear_to_rear_axis"
    double trailer_length;
    double trailer_width;
    double trailer_rear_axle_to_rear;
    double trailer_hinge_offset;        // rear axle -> kingpin (forward)
    double trailer_hinge_to_axle;       // kingpin -> trailer axle
    // The machine's own minimum turning radius, metres. 0 keeps the default
    // lock (30 deg, rMin = wheelbase / tan(max_steer)). When set, max_steer is
    // derived from wheelbase / radius so rMin() and the steering column agree.
    double truck_min_turn_radius;
    // --- version 10: obstacle-aware heuristic (PlannerParams::h_obstacle) ---
    // 1 = add the obstacle distance field seeded at the goal as a second lower
    // bound in the heuristic. It is admissible (a max of lower bounds), so the
    // optimality break stays valid; it costs one field build per query.
    int    h_obstacle;
    int    _pad3;
};

// Per-query route corridor for PlanForwardPathsGuided.
//
// mode 0 = off (the query behaves exactly like PlanForwardPathsBatch), 1 =
// prune the grid expansion to the corridor, 2 = also prune the Dubins shot
// samples.  half_width/start_free/goal_free are metres.  The four shape fields
// are per-query PlannerParams overrides; <0 means "use the batch tuning".
struct PlanGuideParams {
    int    mode;
    int    _pad;
    double half_width;
    double start_free;
    double goal_free;
    double start_straight;
    double goal_straight;
    double turn_span;
    double turn_radius;
    int    single_pass;   // 1 = use retry_dubins_region as the only pass
    int    dual_pass;     // 1 = run the two passes concurrently
};

// Runs every query in the shard.
//
// Returns 0 when the batch ran (individual failures are in items[i].code),
// 4 for bad arguments, 99 for out of memory / an internal error. Exceptions
// never cross this boundary.
//
// 'tuning' may be NULL, which means "every default".
//
// cancel_flag is polled between queries. It is a pointer to a plain int, NOT a
// callback: ctypes.CDLL releases the GIL around this call (that is what makes
// the threaded path actually parallel), so invoking a ctypes CFUNCTYPE from in
// here would enter Python without the GIL and crash. A flag the caller writes
// needs no GIL dance. May be NULL.
//
// Results are written in arena order but indexed by query_id; the caller must
// read them by query_id, never by completion order.
FP_BATCH_CALL int PlanForwardPathsBatch(
    const PlanQuery* queries, int query_count,
    const BatchTuning* tuning,
    const double* const* obs_x, const double* const* obs_y,
    const int* obs_counts, int obs_num,
    volatile int* cancel_flag,
    BatchOutput* out);

// Same batch, with an optional per-query guide polyline.
//
// guide_xy is a flat [x0,y0,x1,y1,...] arena for ALL queries; guide_offsets has
// query_count+1 entries into it (in POINTS, not doubles); guide_params has one
// entry per query.  A query with mode 0 (or offsets[i] == offsets[i+1]) gets no
// guide and runs exactly like PlanForwardPathsBatch.  The arrays may all be
// NULL, which is equivalent to mode 0 everywhere.
FP_BATCH_CALL int PlanForwardPathsGuided(
    const PlanQuery* queries, int query_count,
    const BatchTuning* tuning,
    const double* guide_xy,
    const int* guide_offsets,
    const PlanGuideParams* guide_params,
    const double* const* obs_x, const double* const* obs_y,
    const int* obs_counts, int obs_num,
    volatile int* cancel_flag,
    BatchOutput* out);

// Frees both arenas. Safe on a zeroed struct and on a partially built one, so
// it may be called after a failure return.
FP_BATCH_CALL void FreeBatchOutput(BatchOutput* out);

}  // extern "C"
