// planner_batch.cpp -- the batch scheduler behind planner_batch.h.
//
// Three things in here are load-bearing, and all three are grounded in
// planner_core.h rather than in taste:
//
//   1. Every thread gets its OWN fp::Obstacles copy. Obstacles::seen / seen_cur
//      are mutable per-query scratch (planner_core.h:1005-1006) and forEachNear
//      does ++seen_cur (:1088). Two searches sharing one instance lose an
//      increment and then SKIP a ring, which is a wrong collision answer, not a
//      slow one. planForward already relies on exactly this copy for its wide
//      pass (:2900), and the comment there says why in the same words.
//
//   2. The per-query search box is computed from the RAW obstacle vertices, not
//      from the simplified ones inside Obstacles. simplifyRing only ever grows
//      a ring (:1019-1021), so a box taken after simplification is a superset
//      and would move the answer. ForwardPlanner.pyt:536-549 builds it from raw
//      vertices, and this has to agree with it vertex for vertex.
//
//   3. Nothing is shared between threads except the read-only input arrays and
//      disjoint elements of the one results vector. Anything else is a race.
//
// Build: see build/build_dll_batch.bat (both this and planner_bridge.cpp go
// into one DLL, so there is exactly one copy of the planner in memory).

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <thread>
#include <vector>

#include "planner_core.h"
#include "planner_dual.h"
#include "planner_batch.h"

namespace {

// Must match ForwardPlanner.pyt's _BOUND_MARGIN (:73).
const double kDefaultBoundMargin = 40.0;

// Crab steps cost a little more than driving straight, so the flatbed prefers a
// normal arc unless the sideways travel actually saves distance. 1.03 was chosen
// as "visible but not decisive": a 28-degree crab over 10 m pays 0.3 m of cost.
const double kFlatbedCrabPen = 1.03;

// A mode switch is a STOP: the machine re-steers all wheels (the rear group swings
// from -delta to +alpha) and drives on. In a distance-based cost that is worth
// several metres, not zero. Measured on the open-space 90 degree corner before this
// term existed: 37.55 m with four crab slides of 9/3/1/4 points, one of them 0.5 m
// -- every one a stop the driver would never make.
//
// 2 m, not 5: the rear-group charge above already kills a 0.5 m blip (a one-step
// crab costs ~2*steer_change_pen*2*delta, about 5 m, before this term). Five metres
// per stop made a legitimate 25 m crab manoeuvre lose to a 50 m arc detour on the
// real MW groups; 2 m keeps the stop priced without trading the whole manoeuvre
// away. A long crab still pays 1.03/m and only wins when it saves real distance.
const double kFlatbedModeSwitchPen = 2.0;

// Anything not explicitly overridden keeps the PlannerParams default, which is
// what planner_bridge.cpp passes today (:133-134). That is what makes "one
// query through the batch API" identical to "one query through
// PlanForwardPath" by construction instead of by inspection.
fp::PlannerParams paramsFor(const BatchTuning* t) {
    fp::PlannerParams P;
    const bool known = (t != 0 && t->version == FP_BATCH_TUNING_VERSION);
    if (known) {
        if (t->dual_pass >= 0) P.dual_pass = (t->dual_pass != 0);
        if (t->max_expanded > 0) P.max_expanded = t->max_expanded;
        if (t->anytime_expansions != FP_BATCH_KEEP_INT)
            P.anytime_expansions = t->anytime_expansions;
        // Negative is the "auto" sentinel: compute the straight run per query
        // as the point where the goal comes abeam (planner_core.h). 0.0 is off,
        // a positive value is a fixed distance.
        if (t->start_straight < 0.0) P.start_straight_auto = true;
        else if (t->start_straight > 0.0) P.start_straight = t->start_straight;
        if (t->goal_straight > 0.0) P.goal_straight = t->goal_straight;
        if (t->turn_span > 0.0) P.turn_span = t->turn_span;
        if (t->turn_radius > 0.0) P.turn_radius = t->turn_radius;
        if (t->h_trailer > 0) P.h_trailer = true;
        if (t->h_obstacle > 0) P.h_obstacle = true;
        // version 7/8: the machine and its geometry. Values are copied verbatim;
        // the search reads them per model (see successors() and flatbed()).
        P.vehicle_model = t->vehicle_model;
        if (t->steer_max_deg > 0.0)
            P.rear_steer_max = t->steer_max_deg * 3.14159265358979323846 / 180.0;
        if (t->body_wheelbase > 0.0) P.body_wheel_base = t->body_wheelbase;
        if (t->body_length > 0.0) P.body_length = t->body_length;
        if (t->body_width > 0.0) P.body_width = t->body_width;
        // For a single body, the machine's OWN geometry becomes the geometry the
        // search uses. Everything downstream (bicycleStep, the OBB builders, the
        // Dubins radius, the turn-radius clamps) reads P.wheel_base / P.length /
        // P.width, so overriding them here is what makes the stacker behave like an
        // 11.5 m machine on a 7.0 m wheelbase instead of a 7.48 m tractor on 4.395.
        // The trailer fields are neutralised by hasTrailer() == false.
        if (P.rearSteer()) {
            if (P.body_length > 0.0) P.length = P.body_length;
            if (P.body_width > 0.0) P.width = P.body_width;
            if (P.body_wheel_base > 0.0) P.wheel_base = P.body_wheel_base;
            // The body box is built around the pose with this offset, so leaving the
            // truck's 1.425 here put the stacker's front bumper 5.8 m too far back:
            // the machine was drawn (and collision-tested) around the wrong point.
            // The igv parameter file measures from the FRONT AXLE --
            //   cororigin_tofront 0.788, cororigin_torear 7.088, wheel base 6.0 --
            // and 0.788 + 6.0 + 1.088 = 7.876 = vehicle_length, which confirms it.
            // So the offset from the pose to the tail is 7.088.
            // TODO: carry this as its own ABI field instead of deriving it here; it is
            // spelled out rather than hidden so the next person sees the number.
            if (P.body_length > 0.0) P.rear_to_rear_axis = P.body_length - 0.788;
            if (P.rear_steer_max > 0.0) P.max_steer = P.rear_steer_max;
            // Rear-axle steering turns the body the OPPOSITE way for the same signed
            // control: steering the rear axle to the left swings the nose right. The
            // successor generation is written for a front-steered bicycle, so the
            // sign is flipped once, here, rather than in every expansion.
            P.rear_steer_sign = -1.0;
            // Reach stacker: keep its measured 0.08 m margin, matching
            // core/vehicle.py's REACH_STACKER "safety". The truck's 0.20 m
            // operating rule does NOT transfer to this machine: its bay leaves
            // 2.21 m for a 2.094 m half-width, so 0.08 (2.174 m) fits while
            // 0.20 (2.294 m) would not.
            P.vehicle_length_safety = 0.08;
            P.vehicle_width_safety = 0.08;
        } else if (P.flatbed()) {
            // FLATBED IGV (model 2). The pose origin is the BODY CENTRE and the
            // machine turns as a full-eight (front axles one way, rear axles the
            // other), whose centre path is a circle of radius
            //     R = (axle_to_axle / 2) / tan(delta)
            // -- exactly a front-wheel bicycle on half the axle spacing. That is
            // why the caller passes the machine's `equivalent_wheel_base` (4.25 m)
            // here: it is the wheelbase of the equivalent bicycle, and rMin() then
            // gives 4.25 / tan(28 deg) = 7.99 m without any further arithmetic.
            if (P.body_length > 0.0) P.length = P.body_length;
            if (P.body_width > 0.0) P.width = P.body_width;
            if (P.body_wheel_base > 0.0) P.wheel_base = P.body_wheel_base;
            // Origin at the centre of the body: equal overhangs, so the box is the
            // half-length on each side. The caller already added the clearance to
            // body_length/body_width, so the internal padding is switched OFF --
            // adding it in both places would double the gap (0.10 -> 0.28).
            if (P.body_length > 0.0) P.rear_to_rear_axis = P.body_length * 0.5;
            if (P.rear_steer_max > 0.0) P.max_steer = P.rear_steer_max;
            P.rear_steer_sign = 1.0;
            if (t->crab_max_deg > 0.0)
                P.crab_steer = t->crab_max_deg * 3.14159265358979323846 / 180.0;
            // The flatbed is pre-padded by the caller (2.95 + 2*0.10 wide,
            // 15.30 + 2*0.10 long), so the search must not pad again.
            P.vehicle_length_safety = 0.0;
            P.vehicle_width_safety = 0.0;
            P.crab_pen = kFlatbedCrabPen;
            P.mode_switch_pen = kFlatbedModeSwitchPen;
        } else {
            // TRACTOR + TRAILER (model 0). Version 9 geometry: every field is
            // optional and 0 means "keep the built-in WH truck" (synced
            // 2026-12-22). Both live profiles send all their geometry here.
            //
            // It is NOT enough to set body_length/body_width for this model:
            // bodyLen() returns P.length when vehicle_model == 0 (planner_core.h),
            // so the search would keep colliding with the built-in 6.369 x 2.80
            // box while the Python sweeps drew the new machine.
            if (t->truck_length > 0.0) P.length = t->truck_length;
            if (t->truck_width > 0.0) P.width = t->truck_width;
            if (t->truck_wheelbase > 0.0) P.wheel_base = t->truck_wheelbase;
            if (t->truck_rear_axle_to_rear > 0.0)
                P.rear_to_rear_axis = t->truck_rear_axle_to_rear;
            if (t->trailer_length > 0.0) P.trailer_length = t->trailer_length;
            if (t->trailer_width > 0.0) P.trailer_width = t->trailer_width;
            if (t->trailer_rear_axle_to_rear > 0.0)
                P.trailer_rear_axle_to_rear = t->trailer_rear_axle_to_rear;
            if (t->trailer_hinge_offset > 0.0) P.d1 = t->trailer_hinge_offset;
            if (t->trailer_hinge_to_axle > 0.0) P.L1 = t->trailer_hinge_to_axle;
            // The steering lock is not a separate machine parameter here: the
            // caller gives the minimum turning radius and the lock follows from
            // the wheelbase, so rMin() = wheel_base / tan(max_steer) is that
            // radius exactly. A 26.6 deg lock on the Adani 3.497 m wheelbase.
            if (t->truck_min_turn_radius > 0.0 && P.wheel_base > 0.0) {
                // Both live profiles send their own radius, so honour it
                // exactly: a tiny 1e-6 rad difference must not be rounded away
                // (that would mask a wrong radius and make plans disagree).
                P.max_steer = std::atan(P.wheel_base / t->truck_min_turn_radius);
            }
        }
    }
    // Only the DEFAULT depends on the room in this process. A caller that named
    // the schedule explicitly still gets what it asked for, so the two builds
    // can still be diffed against each other in one session.
    if (!known || t->dual_pass < 0) {
        if (!fp::canAffordDualPass(P.max_expanded)) P.dual_pass = false;
    }
    return P;
}

double marginFor(const BatchTuning* t) {
    if (t == 0 || t->version != FP_BATCH_TUNING_VERSION) return kDefaultBoundMargin;
    return (t->bound_margin > 0.0) ? t->bound_margin : kDefaultBoundMargin;
}

// 0 = legacy (union with the obstacle extent), 1 = query-only. An absent or
// unknown-version tuning gets 0, so a caller that predates the field keeps
// exactly the box it used to get. See BatchTuning::box_mode for the numbers.
int boxModeFor(const BatchTuning* t) {
    if (t == 0 || t->version != FP_BATCH_TUNING_VERSION) return 0;
    return (t->box_mode == 1) ? 1 : 0;
}

// One query, into one thread's own arenas. The offsets recorded here are
// relative to those vectors and are rebased during the merge.
void planOne(const PlanQuery& q, const fp::PlannerParams& base,
             const fp::Guide* guide,
             fp::Obstacles& obs,                 // this THREAD's private copy
             double xmin, double xmax, double ymin, double ymax,
             BatchItem* it,
             std::vector<BatchPoint>& pts,
             std::vector<BatchFrame>& frames)
{
    it->code = 99;
    it->path_count = it->vehicle_count = it->trailer_count = 0;
    it->expanded = 0;
    it->anytime_stop = 0;
    it->cost = 0.0;
    it->best_dist = 0.0;
    it->path_off = pts.size();
    it->vehicle_off = frames.size();
    it->trailer_off = frames.size();

    fp::PlannerParams P = base;             // start_trailer_phi is per query
    P.start_trailer_phi = q.stphi;
    if (guide != 0) {
        if (guide->start_straight >= 0.0) {
            P.start_straight = guide->start_straight;
            P.start_straight_auto = false;
        }
        if (guide->goal_straight >= 0.0) P.goal_straight = guide->goal_straight;
        if (guide->turn_span >= 0.0) P.turn_span = guide->turn_span;
        if (guide->turn_radius >= 0.0) P.turn_radius = guide->turn_radius;
        if (guide->single_pass) {
            P.dubins_region = P.retry_dubins_region;
            P.retry_dubins_region = P.dubins_region;
        } else if (guide->dual_pass) {
            P.dual_pass = fp::canAffordDualPass(P.max_expanded);
        }
    }

    fp::Pose start;
    start.x = q.sx; start.y = q.sy; start.theta = fp::normAngle(q.sphi);
    fp::Pose goal;
    goal.x = q.ex; goal.y = q.ey; goal.theta = fp::normAngle(q.ephi);

    const fp::PlanResult r =
        fp::planForward(start, goal, obs, P, xmin, xmax, ymin, ymax, guide);

    it->code = r.code;
    it->expanded = r.expanded;
    it->anytime_stop = r.anytime_stop ? 1 : 0;
    it->cost = r.cost;
    it->best_dist = r.best_dist;
    if (r.code != 0 || r.path.empty()) return;

    it->path_off = pts.size();
    for (size_t k = 0; k < r.path.size(); ++k) {
        BatchPoint p;
        p.x = r.path[k].x; p.y = r.path[k].y; p.phi = r.path[k].theta;
        pts.push_back(p);
    }
    it->path_count = (int)r.path.size();

    it->vehicle_off = frames.size();
    for (size_t k = 0; k < r.vehicle.size(); ++k) {
        BatchFrame f;
        for (int j = 0; j < 4; ++j) {
            f.x[j] = r.vehicle[k][j].x;
            f.y[j] = r.vehicle[k][j].y;
        }
        frames.push_back(f);
    }
    it->vehicle_count = (int)r.vehicle.size();

    it->trailer_off = frames.size();
    for (size_t k = 0; k < r.trailer.size(); ++k) {
        BatchFrame f;
        for (int j = 0; j < 4; ++j) {
            f.x[j] = r.trailer[k][j].x;
            f.y[j] = r.trailer[k][j].y;
        }
        frames.push_back(f);
    }
    it->trailer_count = (int)r.trailer.size();
}

}  // namespace

static int runBatchImpl(
    const PlanQuery* queries, int query_count,
    const BatchTuning* tuning,
    const double* guide_xy,
    const int* guide_offsets,
    const PlanGuideParams* guide_params,
    const double* const* obs_x, const double* const* obs_y,
    const int* obs_counts, int obs_num,
    volatile int* cancel_flag,
    BatchOutput* out)
{
    if (out == 0) return 4;
    out->items = 0;  out->item_count = 0;
    out->points = 0; out->point_count = 0;
    out->frames = 0; out->frame_count = 0;

    if (query_count < 0) return 4;
    if (query_count > 0 && queries == 0) return 4;
    if (obs_num < 0) return 4;
    if (obs_num > 0 && (obs_x == 0 || obs_y == 0 || obs_counts == 0)) return 4;
    if (guide_params != 0 && guide_offsets == 0) return 4;
    if (guide_offsets != 0) {
        if (guide_offsets[0] < 0) return 4;
        for (int i = 0; i < query_count; ++i) {
            if (guide_offsets[i + 1] < guide_offsets[i]) return 4;
        }
        if (guide_offsets[query_count] > 0 && guide_xy == 0) return 4;
    }

    try {
        // ---- the obstacle field is built ONCE for the whole batch ----------
        // N queries otherwise each rebuild simplifyRing + edge boxes + buckets.
        std::vector<std::vector<fp::Vec2> > polys;
        polys.reserve((size_t)obs_num);
        double ox0 = 0.0, oy0 = 0.0, ox1 = 0.0, oy1 = 0.0;
        bool have_obs = false;
        for (int i = 0; i < obs_num; ++i) {
            const int n = obs_counts[i];
            if (n <= 0) continue;
            if (obs_x[i] == 0 || obs_y[i] == 0) return 4;
            std::vector<fp::Vec2> poly;
            poly.reserve((size_t)n);
            for (int j = 0; j < n; ++j) {
                fp::Vec2 v;
                v.x = obs_x[i][j];
                v.y = obs_y[i][j];
                // RAW extent, taken as the rings arrive -- see note 2 at the top.
                if (!have_obs) {
                    ox0 = ox1 = v.x; oy0 = oy1 = v.y; have_obs = true;
                } else {
                    if (v.x < ox0) ox0 = v.x;
                    if (v.x > ox1) ox1 = v.x;
                    if (v.y < oy0) oy0 = v.y;
                    if (v.y > oy1) oy1 = v.y;
                }
                poly.push_back(v);
            }
            polys.push_back(poly);
        }
        fp::Obstacles master;
        master.set(polys);

        const fp::PlannerParams P = paramsFor(tuning);
        const double margin = marginFor(tuning);
        const int box_mode = boxModeFor(tuning);

        std::vector<BatchItem> items((size_t)query_count);

        unsigned hw = std::thread::hardware_concurrency();
        if (hw == 0) hw = 1;
        int nth = (tuning != 0 &&
                   tuning->version == FP_BATCH_TUNING_VERSION &&
                   tuning->batch_threads > 0) ? tuning->batch_threads : (int)hw;
        if (nth > query_count) nth = query_count;
        if (nth < 1) nth = 1;

        std::atomic<int> next(0);
        std::vector<std::vector<BatchPoint> > t_pts((size_t)nth);
        std::vector<std::vector<BatchFrame> > t_frames((size_t)nth);
        std::vector<std::vector<int> >        t_mine((size_t)nth);
        std::vector<std::exception_ptr>       t_err((size_t)nth);

        // One body per thread. Each owns t_*[tid]; items[] is touched only at
        // indices this thread claimed, so no two threads share an object.
        struct Body {
            static void run(int tid,
                            const PlanQuery* queries, int query_count,
                            const fp::Obstacles& master, const fp::PlannerParams& P,
                            const double* guide_xy, const int* guide_offsets,
                            const PlanGuideParams* guide_params,
                            double margin, bool have_obs, int box_mode,
                            double ox0, double oy0, double ox1, double oy1,
                            volatile int* cancel_flag,
                            std::atomic<int>& next,
                            std::vector<BatchItem>& items,
                            std::vector<std::vector<BatchPoint> >& t_pts,
                            std::vector<std::vector<BatchFrame> >& t_frames,
                            std::vector<std::vector<int> >& t_mine,
                            std::vector<std::exception_ptr>& t_err) {
                try {
                    // Per THREAD, not per query: queries on one thread run
                    // strictly one after another, so the scratch is reused
                    // safely and the copy is paid nth times, not N times.
                    fp::Obstacles local = master;

                    for (;;) {
                        const int i = next.fetch_add(1);
                        if (i >= query_count) break;
                        if (cancel_flag != 0 && *cancel_flag != 0) break;

                        const PlanQuery& q = queries[i];
                        BatchItem& it = items[(size_t)i];
                        it.query_id = q.query_id;

                        // Same rule planner_bridge.cpp:105-109 applies: every
                        // angle must be finite, and stphi must merely not be an
                        // infinity, because NAN is the documented "in line".
                        if (!std::isfinite(q.sx) || !std::isfinite(q.sy) ||
                            !std::isfinite(q.sphi) ||
                            !std::isfinite(q.ex) || !std::isfinite(q.ey) ||
                            !std::isfinite(q.ephi) || std::isinf(q.stphi)) {
                            it.code = 4;
                            t_mine[(size_t)tid].push_back(i);
                            continue;
                        }

                        double x0 = (q.sx < q.ex) ? q.sx : q.ex;
                        double x1 = (q.sx > q.ex) ? q.sx : q.ex;
                        double y0 = (q.sy < q.ey) ? q.sy : q.ey;
                        double y1 = (q.sy > q.ey) ? q.sy : q.ey;

                        // Per-query guide. The points are owned by the caller
                        // for the duration of the call; this copies only this
                        // query's slice into a small local vector.
                        fp::Guide guide;
                        const fp::Guide* gp = 0;
                        if (guide_params != 0 && guide_offsets != 0 &&
                            guide_params[i].mode > 0) {
                            const int gbeg = guide_offsets[i];
                            const int gend = guide_offsets[i + 1];
                            if (gend - gbeg >= 2 && guide_xy != 0) {
                                guide.pts.reserve((size_t)(gend - gbeg));
                                for (int k = gbeg; k < gend; ++k) {
                                    fp::Vec2 v;
                                    v.x = guide_xy[2 * k];
                                    v.y = guide_xy[2 * k + 1];
                                    guide.pts.push_back(v);
                                    if (v.x < x0) x0 = v.x;
                                    if (v.x > x1) x1 = v.x;
                                    if (v.y < y0) y0 = v.y;
                                    if (v.y > y1) y1 = v.y;
                                }
                                const PlanGuideParams& gp0 = guide_params[i];
                                guide.mode = gp0.mode;
                                guide.half_width = gp0.half_width;
                                guide.start_free = gp0.start_free;
                                guide.goal_free = gp0.goal_free;
                                guide.start_straight = gp0.start_straight;
                                guide.goal_straight = gp0.goal_straight;
                                guide.turn_span = gp0.turn_span;
                                guide.turn_radius = gp0.turn_radius;
                                guide.single_pass = gp0.single_pass;
                                guide.dual_pass = gp0.dual_pass;
                                gp = &guide;
                            }
                        }

                        // box_mode 1 keeps the query's own box and never
                        // widens it to the yard. The obstacles are still
                        // handed to planOne in full -- only the ground the
                        // search may walk on shrinks. The guide bbox above is
                        // already part of x0..y1 so the corridor is inside.
                        if (have_obs && box_mode == 0) {
                            if (ox0 < x0) x0 = ox0;
                            if (ox1 > x1) x1 = ox1;
                            if (oy0 < y0) y0 = oy0;
                            if (oy1 > y1) y1 = oy1;
                        }

                        // Per-query catch. One bad_alloc must not take the
                        // batch down, and on 32-bit bad_alloc is a normal
                        // outcome rather than an exotic one.
                        try {
                            planOne(q, P, gp, local,
                                    x0 - margin, x1 + margin,
                                    y0 - margin, y1 + margin,
                                    &it, t_pts[(size_t)tid],
                                    t_frames[(size_t)tid]);
                        } catch (...) {
                            it.code = 99;
                            it.path_count = 0;
                            it.vehicle_count = 0;
                            it.trailer_count = 0;
                        }
                        t_mine[(size_t)tid].push_back(i);
                    }
                } catch (...) {
                    // An exception escaping a std::thread calls
                    // std::terminate, so it is carried to the join point --
                    // the same rule planForward follows at
                    // planner_core.h:2907-2917.
                    t_err[(size_t)tid] = std::current_exception();
                }
            }
        };

        std::vector<std::thread> pool;
        pool.reserve((size_t)(nth - 1));
        try {
            for (int t = 1; t < nth; ++t) {
                pool.push_back(std::thread(Body::run, t,
                    queries, query_count, master, P,
                    guide_xy, guide_offsets, guide_params,
                    margin, have_obs, box_mode,
                    ox0, oy0, ox1, oy1, cancel_flag,
                    std::ref(next), std::ref(items),
                    std::ref(t_pts), std::ref(t_frames),
                    std::ref(t_mine), std::ref(t_err)));
            }
        } catch (...) {
            // A joinable std::thread destructor calls std::terminate, so let
            // the ones already started drain before the exception goes out.
            next.store(query_count);
            for (size_t t = 0; t < pool.size(); ++t) pool[t].join();
            throw;
        }

        // The calling thread is a worker too, so a single-query batch does not
        // pay for a thread it does not need.
        Body::run(0, queries, query_count, master, P,
                  guide_xy, guide_offsets, guide_params,
                  margin, have_obs, box_mode,
                  ox0, oy0, ox1, oy1, cancel_flag,
                  next, items, t_pts, t_frames, t_mine, t_err);

        for (size_t t = 0; t < pool.size(); ++t) pool[t].join();
        for (int t = 0; t < nth; ++t) {
            if (t_err[(size_t)t]) std::rethrow_exception(t_err[(size_t)t]);
        }

        // ---- merge into two flat arenas: one malloc each, one free --------
        size_t total_pts = 0, total_frames = 0;
        for (int t = 0; t < nth; ++t) {
            total_pts    += t_pts[(size_t)t].size();
            total_frames += t_frames[(size_t)t].size();
        }

        out->items = (BatchItem*)std::malloc(
            (size_t)query_count * sizeof(BatchItem));
        if (out->items == 0) return 99;
        for (int i = 0; i < query_count; ++i) out->items[i] = items[(size_t)i];
        out->item_count = query_count;

        if (total_pts > 0) {
            out->points = (BatchPoint*)std::malloc(
                total_pts * sizeof(BatchPoint));
            if (out->points == 0) { FreeBatchOutput(out); return 99; }
        }
        if (total_frames > 0) {
            out->frames = (BatchFrame*)std::malloc(
                total_frames * sizeof(BatchFrame));
            if (out->frames == 0) { FreeBatchOutput(out); return 99; }
        }

        size_t pbase = 0, fbase = 0;
        for (int t = 0; t < nth; ++t) {
            if (!t_pts[(size_t)t].empty()) {
                std::memcpy(out->points + pbase, &t_pts[(size_t)t][0],
                            t_pts[(size_t)t].size() * sizeof(BatchPoint));
            }
            if (!t_frames[(size_t)t].empty()) {
                std::memcpy(out->frames + fbase, &t_frames[(size_t)t][0],
                            t_frames[(size_t)t].size() * sizeof(BatchFrame));
            }

            // Rebase this thread's offsets. Walking the thread's own index
            // list is the only correct way to do this: inferring ownership
            // from the offset range misattributes items whenever a thread
            // produced nothing, and it does that silently.
            const std::vector<int>& mine = t_mine[(size_t)t];
            for (size_t k = 0; k < mine.size(); ++k) {
                BatchItem& it = out->items[mine[k]];
                it.path_off    += pbase;
                it.vehicle_off += fbase;
                it.trailer_off += fbase;
            }
            pbase    += t_pts[(size_t)t].size();
            fbase    += t_frames[(size_t)t].size();
        }
        out->point_count = total_pts;
        out->frame_count = total_frames;
        return 0;
    } catch (...) {
        FreeBatchOutput(out);
        return 99;   // exceptions must never cross the ABI
    }
}

extern "C" FP_BATCH_CALL int PlanForwardPathsBatch(
    const PlanQuery* queries, int query_count,
    const BatchTuning* tuning,
    const double* const* obs_x, const double* const* obs_y,
    const int* obs_counts, int obs_num,
    volatile int* cancel_flag,
    BatchOutput* out)
{
    return runBatchImpl(queries, query_count, tuning,
                        0, 0, 0,
                        obs_x, obs_y, obs_counts, obs_num,
                        cancel_flag, out);
}

extern "C" FP_BATCH_CALL int PlanForwardPathsGuided(
    const PlanQuery* queries, int query_count,
    const BatchTuning* tuning,
    const double* guide_xy,
    const int* guide_offsets,
    const PlanGuideParams* guide_params,
    const double* const* obs_x, const double* const* obs_y,
    const int* obs_counts, int obs_num,
    volatile int* cancel_flag,
    BatchOutput* out)
{
    return runBatchImpl(queries, query_count, tuning,
                        guide_xy, guide_offsets, guide_params,
                        obs_x, obs_y, obs_counts, obs_num,
                        cancel_flag, out);
}

extern "C" FP_BATCH_CALL void FreeBatchOutput(BatchOutput* out)
{
    if (out == 0) return;
    if (out->items  != 0) { std::free(out->items);  out->items  = 0; }
    if (out->points != 0) { std::free(out->points); out->points = 0; }
    if (out->frames != 0) { std::free(out->frames); out->frames = 0; }
    out->item_count = 0;
    out->point_count = 0;
    out->frame_count = 0;
}

// ---------------------------------------------------------------------------
// FpAbiLayout -- the layout probe the Python side asserts against.
//
// WHY THIS EXISTS. BatchTuning carries a version number, and the DLL's response
// to a mismatch is to SILENTLY keep every default (paramsFor, :49-64). That is
// the right behaviour for forward compatibility and the wrong one for a port:
// on a bad mirror the caller believes it asked for 8 threads and a budget, and
// gets silent single-threaded defaults instead. tests/test_abi_version.py
// records catching exactly this once.
//
// So the caller reads the real sizes out of the real DLL before it builds a
// single struct. This is the only place a mismatch can be reported loudly.
//
// Fills, in this order (11 ints), and returns 0:
//     [0]  FP_BATCH_TUNING_VERSION
//     [1]  sizeof(PlanQuery)
//     [2]  sizeof(BatchPoint)
//     [3]  sizeof(BatchFrame)
//     [4]  sizeof(BatchItem)
//     [5]  sizeof(BatchOutput)
//     [6]  sizeof(BatchTuning)
//     [7]  sizeof(PlanGuideParams)
//     [8]  sizeof(void*)          -- 4 on the old x86 build, 8 here
//     [9]  sizeof(size_t)
//     [10] sizeof(int)
// Returns 4 when 'out' is null (the same "bad arguments" code the batch uses).
// ---------------------------------------------------------------------------
extern "C" FP_BATCH_CALL int FpAbiLayout(int* out)
{
    if (out == 0) return 4;
    out[0]  = FP_BATCH_TUNING_VERSION;
    out[1]  = (int)sizeof(PlanQuery);
    out[2]  = (int)sizeof(BatchPoint);
    out[3]  = (int)sizeof(BatchFrame);
    out[4]  = (int)sizeof(BatchItem);
    out[5]  = (int)sizeof(BatchOutput);
    out[6]  = (int)sizeof(BatchTuning);
    out[7]  = (int)sizeof(PlanGuideParams);
    out[8]  = (int)sizeof(void*);
    out[9]  = (int)sizeof(std::size_t);
    out[10] = (int)sizeof(int);
    return 0;
}

// Compile-time checks for the sizes the Python mirror hard-codes (planner/abi.py).
// If one of these ever fires, the fix is to update the mirror AND this file, not
// to widen the tolerances.
static_assert(sizeof(BatchPoint)  == 24, "BatchPoint must be 3 doubles");
static_assert(sizeof(BatchFrame)  == 64, "BatchFrame must be 8 doubles");
// version 7 added the vehicle model and its geometry (+40 bytes: 2 ints, 4 doubles).
// version 9 added the tractor/trailer geometry for model 0 (+80 bytes: 10 doubles).
static_assert(sizeof(BatchTuning) == 216, "BatchTuning must be 216 bytes since version 10");
static_assert(offsetof(BatchItem, cost)        == 32, "BatchItem.cost offset");
static_assert(offsetof(BatchItem, path_off)    == 48, "BatchItem.path_off offset");
#if defined(_WIN64) || defined(__x86_64__) || defined(__aarch64__)
// 64-bit only: on x86 the pointer in BatchOutput is 4 bytes, so point_count
// sits at 16 there. This tree is built for the 64-bit QGIS Python only.
static_assert(offsetof(BatchOutput, point_count) == 24, "BatchOutput.point_count offset (x64)");
static_assert(sizeof(BatchOutput) == 48, "BatchOutput must be 48 bytes on x64");
static_assert(sizeof(BatchItem)   == 72, "BatchItem must be 72 bytes on x64");
#endif
