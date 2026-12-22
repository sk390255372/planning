// planner_core.h -- Hybrid A* forward-only path planner for an articulated
// tractor+trailer, per arcmap_forward_planner_simple.md sections 3 and 4.
//
// Header-only, C++17, standard library only. Shared by planner_bridge.cpp
// (the DLL) and test_cpp.cpp (the standalone self-test).
#pragma once
#define _USE_MATH_DEFINES
#include <cmath>
#include <cstdio>
#include <vector>
#include <array>
#include <deque>
#include <queue>
#include <algorithm>
#include <chrono>
// planForwardOnce's abort flag is an atomic rather than a volatile bool: it is
// written by the caller's thread and read by the search, so it needs a real
// happens-before edge, not just a promise from the optimiser not to cache it.
// With no second thread in the profiled build the atomic is uncontended and
// behaves like the plain bool it prints as.
#include <atomic>
#ifndef FP_PROF
// Only the concurrent two-pass path at the bottom of this header needs these,
// and only the ship build compiles that path. Keeping them out of the profiled
// translation unit keeps that build as close to what it measured as possible.
#include <exception>
#include <thread>
#endif

namespace fp {

constexpr double PI = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Optional phase timing (build the diagnostic with /DFP_PROF)
// ---------------------------------------------------------------------------
//
// Guessing at this file's hot spots has been wrong twice -- weighted A* and the
// obstacle scan both looked like the answer and neither was -- so the search
// carries its own stopwatch. Costs a steady_clock read per instrumented site
// (~20 ns), which is negligible against the per-expansion cost it is measuring,
// and compiles to nothing without the macro.
#ifdef FP_PROF
inline double nowSec() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
// The eps values the stop rule is measured at, smallest first. 0.02 is here to
// catch a case where the incumbent is already essentially optimal (the rule
// then fires immediately and the whole proof phase was unnecessary); 0.20 is
// here to bracket the other end, where the rule is starting to cost real path
// quality. Four points, one run -- see Prof's step 19 block for why they are
// measured together rather than in four separate runs.
//
// Declared before Prof, not after, because Prof::print reads it: a name used in
// an in-class member body has to be visible at the class definition, and relying
// on the friendlier reading of that rule is not worth the portability risk.
static const double kEps[4] = {0.02, 0.05, 0.10, 0.20};

struct Prof {
    double heur = 0, shot = 0, coll = 0, soft = 0, map = 0, pq = 0, recon = 0, esdf = 0;
    // Step 17: `nodes.push_back` is a deque block allocation, not a hash-table
    // operation, but its timer was closed into `map` -- so `map` reported more
    // than the closed set, and the profile said 14.0% of a factory run was
    // "bestG map" while part of that was the deque. Split out so the 10.29%
    // bucket in perf_step17.md can be believed before anything is aimed at it.
    // Re-attribution only: the same seconds land in a different field.
    double nodes = 0;
    // Step 17: how much of `map` is rehashing. One nRehash unit is one whole
    // table rebuild. nReprobe sums the live entries re-inserted across all of
    // them, and it exists because a rebuild's probes are *timed* but were never
    // *counted* -- an "nMap op" is a whole find, or a find plus a set, and the
    // set may carry an entire rebuild inside it, so the per-op figure mixes two
    // very different operations.
    long long nRehash = 0, nReprobe = 0;
    // Step 17: the rebuild seconds themselves. Like the shot regions above,
    // this is a *breakdown of* `map` and is therefore deliberately kept out of
    // `tot` -- `map` already contains it, and adding it here would count the
    // same seconds twice. It is a slight superset of the rebuild time inside
    // `map`: the initial reserve() at planForwardOnce's head runs before any
    // timer is open, so that one allocation is timed here and not there.
    double rehash = 0;
    // The obstacle-aware field is a second one-off precompute, and it needs its
    // own slot: it previously borrowed the esdf block and redeclared that
    // block's timer, which does not compile under /DFP_PROF. Sharing a block
    // would also have hidden it -- the two builds are unrelated in cost.
    double odist = 0;
    long long nHeur = 0, nShot = 0, nColl = 0, nSoft = 0, nMap = 0, nPq = 0, nShotSampled = 0;
    //: What the collision grid actually hands the test. nCells is cells visited
    //: by forEachNear, nCand the bucket entries it walked (before duplicate
    //: suppression), nDedup those skipped as already seen. Together with nPoly
    //: (rings that reached obbHitsPoly) they say whether a collide call is
    //: dominated by real polygon work or by fixed overhead -- which decides
    //: whether batching the test could pay at all.
    long long nCells = 0, nCand = 0, nDedup = 0;
    // Step 15: the shot block, decomposed. These four are a *breakdown of*
    // `shot`, so they are deliberately kept out of `tot` above -- `shot`
    // already contains them and adding them would count the same seconds
    // twice. Their sum plus the loop's untimed remainder is `shot`; if it
    // comes out larger than `shot`, a region is nested inside another and the
    // split is wrong.
    double shotmath = 0, shotsample = 0, shotloop = 0, shotaccept = 0;
    // Step 18 (T2): the shot loop's own rigFieldGap. It is NOT in the `soft`
    // bucket: `soft` has exactly one increment site (the expansion loop,
    // :2323-2326), while the tail's field query at :2210 sits inside
    // `shotloop`, so its seconds were charged to `shot` and were invisible.
    // rigFieldGap is the one cost the `soft` bucket and the shot block's
    // non-collide work have in common, so until both halves are on the clock
    // neither budget can be read. A breakdown of `shot`, so -- like the four
    // regions above -- deliberately kept out of `tot`.
    double shotgap = 0;
    long long nShotGap = 0;
    // The shot's own poseCollides calls, which nColl does NOT see. nColl has
    // exactly one increment site (the expansion loop), while the tail is
    // checked at its own site inside the shot block -- so before this counter,
    // every collision the analytic tail paid for was invisible, and nPoly /
    // nVert (which increment inside poseCollides' helper, i.e. from *both*
    // sites) were divided by a call count that only covered one of them.
    long long nShotColl = 0;
    // What the exact test actually chews on. The call count alone cannot say
    // whether the fix is fewer polygons or cheaper ones, and guessing which has
    // already been wrong three times: nPoly/nVert say how many obstacles survive
    // the bbox prefilter per call, and verts-per-poly says whether the survivors
    // are the small rings or the 400-vertex ones.
    long long nPoly = 0, nVert = 0;
    // Step 18 (T3): what the heuristic is actually being asked, counted rather
    // than timed. The `heur` bucket has exactly one site (:2378-2381) so its
    // 669 ns/call (step 17) is clean, but a clean *total* does not say what is
    // inside it. Counters, not nowSec() calls: the heuristic is ~0.5 us, and a
    // second timer pair per call would be measurable against it -- which is the
    // mistake perf_step15.md section 8.1 recorded for the shot loop.
    //
    // nHeurFallback: dubinsShortest returned no word (word < 0), so the value
    // came from the straight-line fallback (planner_core.h:1878).
    // nHeurClamp: len <= tol_deflate, so the result was clamped to 0 (:1883-1884).
    // nHeurWord[w]: which of the six words won, for w = 0..5.
    // nOdisting: hOf took the obstacle-field branch (:2001-2003). This is the
    //   one that matters for reading the ns/call: it says whether the figure
    //   includes an ObstacleDist::at, which no printed line stated -- the
    //   `odist build` line is conditional (:214-215), so its absence is not
    //   evidence, and step 17's 669 ns/call was read without knowing.
    long long nHeurFallback = 0, nHeurClamp = 0, nOdisting = 0;
    long long nHeurWord[6] = {0, 0, 0, 0, 0, 0};
    // Step 18 (T4): how much field the soft cost actually reads, and how often
    // the reading changes a decision. Every second of the `soft` bucket is
    // rigFieldGap, and rigFieldGap is 8 x Esdf::at -- so these are the
    // denominators and the payoff, which the seconds alone cannot give.
    //
    // nEsdfAt: every Esdf::at call, including the early return below. Esdf::at
    //   has exactly ONE caller in this file (rigFieldGap, :1491), so this must
    //   come out as exactly 8 x (nSoft + nShotGap). That identity is a wiring
    //   check, not a coincidence: if it fails, a counter is on the wrong site.
    //   It is the denominator for "what would a coarser esdf_res save" --
    //   esdf_res is the only planner parameter that has never been swept; it
    //   exists on disk only as its default (:601). NOT swept here either.
    // nEsdfFar: ... of which returned 1e18 early (d empty, or a 1x1 grid). If
    //   this equals nEsdfAt the field is dead and every soft second bought a
    //   constant; the bilinear read is only live when this is 0.
    // nSoftHit / nShotGapHit: how often `gap < P.clearance_soft` is TRUE, at
    //   the expansion-loop site and the tail site respectively. This is the
    //   other end of the question out\probe_hcost.log raised: that probe found
    //   min 1.500 m and "below soft(1.50): 0 (0.00%)" in all 12 cases, i.e. the
    //   whole soft field may be computed ~14.8M times and used never. Counted
    //   rather than assumed. The two sites are NOT symmetric even when both
    //   fire -- the expansion loop charges clearance_pen * step_size, the tail
    //   charges clearance_pen * 0.25 -- so they are kept as separate counters.
    long long nEsdfAt = 0, nEsdfFar = 0, nSoftHit = 0, nShotGapHit = 0;
    // --- Step 19: the stop policy ----------------------------------------
    // Every step up to 18 aimed at making the *existing* work cheaper. None of
    // them asked the prior question: how much of this run was work the answer
    // did not need? Lane3 answers it badly -- it spends the whole 3M budget and
    // returns exactly what it already had, so the last ~2.8M expansions bought
    // nothing. These counters measure that, and they are counters rather than
    // seconds because the question is "how many expansions", not "how long".
    //
    // The stop rule under test is  bestSolutionCost <= (1+eps) * hStart.
    // hStart is hOf(start): the obstacle-free Dubins distance deflated by
    // hDeflate, i.e. an admissible lower bound on the cost of ANY solution. So
    // if that inequality holds, the incumbent is provably within (1+eps) of
    // optimal -- the bound is a proof, not a heuristic. See the measurement
    // site in planForwardOnce for why it is checked but never taken.
    //
    // epsStopAt[k]: the expansion index at which the rule would FIRST have
    // fired for eps = kEps[k], or -1 if it never would have. Four eps in one
    // run, because they cost one comparison each and a second run would be a
    // second machine state (see the warning in perf_step18.md section 4: the
    // same binary ran 64.7 s and 738.6 s on different days).
    // epsBestCost[k]: the incumbent cost at that moment, so the *quality* of
    // what the rule would have returned is on the same line as its speed.
    long long nIncumbent = 0;      // times bestSolutionCost was improved
    long long expandedAtIncumbent = -1;  // `expanded` when it last improved
    // Step R4': `expanded` when the FIRST incumbent appeared, or -1 if none did.
    // Deliberately a second counter rather than a reuse of the one above: that
    // one is assigned on every improvement and so ends up holding the LAST one,
    // and the anytime budget is defined from the FIRST. The two are the same
    // number only on a lane whose first solution is also its final answer --
    // true for Lane4/5/6, NOT true for Lane1, which records 7 incumbents. The
    // whole question "does a budget of B change this lane's answer" is the gap
    // between these two numbers, so measuring one and reasoning about the other
    // is exactly the mistake this counter exists to prevent.
    long long expandedAtFirstIncumbent = -1;
    long long nShotGatePass = 0;   // shot attempts that reached dubinsSample
    long long nShotAccepted = 0;   // shot attempts that became the incumbent
    long long nEpsStops = 0;       // (bookkeeping) eps rules that ever fired
    double epsStopAt[4] = {-1.0, -1.0, -1.0, -1.0};
    double epsBestCost[4] = {-1.0, -1.0, -1.0, -1.0};
    void reset() { *this = Prof(); }
    void print() const {
        // `nodes` is in `tot` for the same reason it was previously inside
        // `map`: the seconds are real and were always part of this sum. Leaving
        // it out would silently shrink every historical comparison.
        const double tot = heur + shot + coll + soft + map + pq + recon + esdf
                           + odist + nodes;
        std::printf("  [prof] total %.3f s over the instrumented sites\n", tot);
        std::printf("    heuristic  %8.3f s  (%lld calls, %.0f ns each)\n",
                    heur, nHeur, nHeur ? heur * 1e9 / nHeur : 0.0);
        // Step 18 (T3): what is inside that ns/call figure. Read nOdisting
        // first -- it decides whether the number covers a field lookup.
        std::printf("      -> fallback(word<0) %lld   clamped(len<=tol) %lld"
                    "   odist branch taken %lld\n",
                    nHeurFallback, nHeurClamp, nOdisting);
        std::printf("      -> winning word: %lld %lld %lld %lld %lld %lld"
                    " (LSL RSR LSR RSL RLR LRL)\n",
                    nHeurWord[0], nHeurWord[1], nHeurWord[2], nHeurWord[3],
                    nHeurWord[4], nHeurWord[5]);
        std::printf("    shot block %8.3f s  (%lld entries, %lld sampled)\n",
                    shot, nShot, nShotSampled);
        // The four regions that make up `shot`. The remainder of `shot` not
        // covered here is the block's own bookkeeping plus the region timers'
        // overhead (4 regions x 2 nowSec() calls per shot).
        std::printf("      -> math %8.3f s   sample %8.3f s   loop %8.3f s"
                    "   check %8.3f s\n",
                    shotmath, shotsample, shotloop, shotaccept);
        std::printf("      -> the shot called poseCollides %lld times; nColl"
                    " below counts a DIFFERENT site (the expansion loop) and"
                    " excludes these\n",
                    nShotColl);
        std::printf("      -> of which rigFieldGap (the field query, NOT in"
                    " `soft`)  %.3f s  (%lld calls)\n",
                    shotgap, nShotGap);
        // Step 18 (T4): both branch-taken counts on one line, so the expansion
        // loop's share and the tail's share need no arithmetic across logs.
        // "charged" is the count that entered the `if`, i.e. actually paid.
        std::printf("      -> soft charged: expansion loop %lld / %lld,"
                    " tail %lld / %lld   (gap < clearance_soft)\n",
                    nSoftHit, nSoft, nShotGapHit, nShotGap);
        std::printf("    collide    %8.3f s  (%lld calls, %.0f ns each)\n",
                    coll, nColl, nColl ? coll * 1e9 / nColl : 0.0);
        // Read this ratio with nShotColl in hand. nPoly/nVert increment inside
        // poseCollides' own helper, so they take contributions from BOTH call
        // sites, while nColl has one site. The ratio is therefore an upper
        // bound on the expansion loop's own cost, inflated by whatever the
        // tail spent -- and it was read as if it were the expansion loop's
        // value in step 14 section B. With the shot off (region ~ 0) the shot
        // contributes nothing and the ratio is clean; subtract the two runs to
        // recover the tail's share.
        std::printf("      -> exact test on %lld polys / %lld verts"
                    "  (%.2f poly and %.1f verts per collide, INFLATED: see"
                    " nShotColl)\n",
                    nPoly, nVert,
                    nColl ? (double)nPoly / nColl : 0.0,
                    nColl ? (double)nVert / nColl : 0.0);
        // The grid's side of the same calls. nCand counts bucket SLOTS walked,
        // so nCand/nPoly is how much of what the grid offers is thrown away
        // before the geometry is touched, and nCells/nColl is how many cells a
        // single collide visits.
        std::printf("      -> grid: %lld cells, %lld bucket slots, %lld already "
                    "seen  (%.2f cell, %.2f slot per collide; %.0f%% of slots "
                    "dropped)\n",
                    nCells, nCand, nDedup,
                    nColl ? (double)nCells / nColl : 0.0,
                    nColl ? (double)nCand / nColl : 0.0,
                    nCand ? 100.0 * (double)(nCand - nPoly) / (double)nCand
                          : 0.0);
        std::printf("    soft field %8.3f s  (%lld calls)\n", soft, nSoft);
        // Step 18 (T4). nEsdfAt must come out as exactly 8 x (nSoft + nShotGap):
        // Esdf::at has one caller (rigFieldGap) and rigFieldGap reads 4 corners
        // of 2 bodies. Printed as a ratio so a counter on the wrong site shows
        // up as a number other than 8.00 rather than needing to be worked out.
        std::printf("      -> Esdf::at %lld calls, of which no-field early"
                    " returns %lld   (%.2f per rigFieldGap)\n",
                    nEsdfAt, nEsdfFar,
                    (nSoft + nShotGap)
                        ? (double)nEsdfAt / (double)(nSoft + nShotGap) : 0.0);
        std::printf("    bestG map  %8.3f s  (%lld ops)\n", map, nMap);
        // Step 17: the piece of `map` that is not the map at all. Printed on its
        // own line, and always printed, so the two lines below can be cited by
        // line number the way the rest of the block is.
        std::printf("      -> of which nodes.push_back (deque block alloc)  %.3f s\n",
                    nodes);
        std::printf("      -> rehashes %lld, live entries re-probed %lld,"
                    " %.3f s of the map above\n",
                    nRehash, nReprobe, rehash);
        std::printf("    open PQ    %8.3f s  (%lld ops)\n", pq, nPq);
        std::printf("    reconstruct%8.3f s\n", recon);
        std::printf("    esdf build %8.3f s\n", esdf);
        if (odist > 0.0)
            std::printf("    odist build%8.3f s\n", odist);
        // Step 19: the stop policy. Read the two "would stop at" columns
        // against `expanded` (printed by the harness) to get the saving, and
        // against each other to get the price of the saving. A rule that never
        // fires prints `never`, which is a real answer: it means eps is too
        // tight for this query and tightening the code is not the lever.
        std::printf("    [policy] incumbents %lld, first at expansion %lld,"
                    " last at expansion %lld\n",
                    nIncumbent, expandedAtFirstIncumbent, expandedAtIncumbent);
        // Step R4'. The span is the number the anytime budget is spent against:
        // a budget >= span returns this lane's answer bit-identically, a budget
        // below it returns whatever the incumbent was when the budget ran out.
        // Printed as an explicit number so "does B change this lane" is read off
        // the log rather than inferred from the two columns.
        std::printf("      incumbent span %lld (last - first; -1 if no"
                    " incumbent, 0 if first was also last)\n",
                    (expandedAtFirstIncumbent >= 0 && expandedAtIncumbent >= 0)
                        ? expandedAtIncumbent - expandedAtFirstIncumbent : -1LL);
        std::printf("      shot accepted %lld / sampled %lld\n",
                    nShotAccepted, nShotGatePass);
        for (int k = 0; k < 4; ++k) {
            std::printf("      eps=%.2f  would stop at expansion ", kEps[k]);
            if (epsStopAt[k] < 0.0)
                std::printf("never            (no incumbent ever got there)\n");
            else
                std::printf("%9.0f  with cost %.2f\n",
                            epsStopAt[k], epsBestCost[k]);
        }
    }
};
// A function-local static rather than an inline variable: the build scripts do
// not pass /std:c++17, and this header has to keep compiling without it.
inline Prof& g_prof() { static Prof p; return p; }
// Each site names its own timer, because several of them share a block and a
// single fixed name would collide.
#define FP_PROF_BEGIN(name) const double fp_t_##name = ::fp::nowSec()
#define FP_PROF_END(field, name) ::fp::g_prof().field += ::fp::nowSec() - fp_t_##name
#define FP_PROF_COUNT(field) ++::fp::g_prof().field
// Step 19: assigning a counter rather than incrementing one (the expansion
// index at which something happened). Same reasoning as the three above: it has
// to expand to nothing in the ship build, not merely to something cheap.
#define FP_PROF_SET(field, value) (::fp::g_prof().field = (value))
#else
#define FP_PROF_BEGIN(name) ((void)0)
#define FP_PROF_END(field, name) ((void)0)
#define FP_PROF_COUNT(field) ((void)0)
#define FP_PROF_SET(field, value) ((void)0)
#endif

// Normalise to [-pi, pi).
inline double normAngle(double a) {
    return a - 2.0 * PI * std::floor((a + PI) / (2.0 * PI));
}

// Normalise to [0, 2*pi).
//
// Algebraically this is fmod plus a sign fix, but fmod is a CRT call -- 32-bit
// SSE2 has no single instruction for a double remainder -- and dubinsShortest
// reaches this about 17 times per evaluation. Measured on the shipped build
// (probe_heur.exe): 20.8 ns per call, ~364 ns of the heuristic's ~1080, second
// only to the nine atan2 calls. The four cases below cover |a| < 4*pi by exact
// subtraction rather than by approximation, which is where every call site
// lands; anything larger goes to the library.
//
// Exactness, not luck: for a in (2pi, 4pi) the subtraction a - 2pi is exact by
// Sterbenz's lemma, since a/(2pi) is in (1, 2) and the operands are then within
// a factor of two of each other. Same for a + 2pi on (-4pi, -2pi). Outside
// those ranges the remainder is either a itself or the library's answer. A
// "while (a >= 2pi) a -= 2pi" loop would NOT be safe here: past 4pi the ratio
// exceeds 2, Sterbenz no longer applies, and each subtraction rounds -- and the
// two long sums in RLR/LRL reach 6pi, so that shortcut would have been wrong
// exactly where it was rare enough to survive a small test. probe_heur asserts
// this function bit-for-bit against the fmod form over 6651 adversarial
// arguments (exact +-2pi/+-4pi/0 boundaries, signed zero, +-1 ulp) and 161376
// real pose pairs.
inline double mod2pi(double a) {
    if (a >= 0.0) {
        if (a < 2.0 * PI) return a;             // fmod returns a unchanged
        if (a < 4.0 * PI) return a - 2.0 * PI;  // exact; a = 2pi falls through here
    } else {
        if (a > -2.0 * PI) return a + 2.0 * PI;
        // Both ends of this interval are open, and a = -2*pi is the reason:
        // there a + 2*pi is +0.0 rather than a negative remainder, while fmod
        // returns -0.0 and the caller's sign test leaves it alone. Guarding on
        // `a > -4*pi` alone returns +2*pi for a = -2*pi -- caught by that
        // assert, and not reachable by the four-case planner runs.
        if (a > -4.0 * PI && a < -2.0 * PI) return (a + 2.0 * PI) + 2.0 * PI;
    }
    const double b = std::fmod(a, 2.0 * PI);
    return (b < 0.0) ? (b + 2.0 * PI) : b;
}

struct Vec2 { double x, y; };
struct Pose { double x, y, theta; };

// An oriented bounding box, expressed relative to a rear-axle reference pose.
struct OBB {
    Pose c;              // centre pose (rear axle position + heading)
    double front;        // extent ahead of the reference point
    double rear;         // extent behind the reference point
    double half_width;
};

struct PlannerParams {
    // --- vehicle (section 4.1) ---
    //
    // Tractor geometry comes from WH's current vehicle parameter file
    // (truck_vehicle_param, synced 2026-12-22). It previously carried a 15.3 m
    // tractor on an 8.5 m wheelbase -- a rig that cannot exist, and one that
    // turns on a 33.4 m circle. Every "the vehicle cannot turn in there" result
    // traced back to that wheelbase. The defaults now mirror
    // core/vehicle.py's TRUCK profile:
    //   vehicle_length 6.369, vehicle_wheel_base 4.0,
    //   vehicle_rearaxle_to_rear 0.932, steer_up_bound 30 deg.
    // The equivalent_wheel_base of 4.25 in that file is a control-side
    // figure; the geometric wheelbase governs the turn radius here.
    // --- which machine (added with ABI version 7) ---
    //
    //   0 = tractor + trailer: articulated, FRONT-wheel steered, two rigid bodies.
    //   1 = rear-axle steered single body (reach stacker): one rigid body, the
    //       steering acts at the REAR axle, so the turning centre sits behind the
    //       machine and the front axle sweeps a wider circle than the rear.
    //   2 = flatbed IGV: one rigid body, front-wheel EQUIVALENT bicycle whose
    //       wheelbase is the machine's "equivalent wheelbase" (half the axle-to-axle
    //       distance, because the origin is the body centre and this machine turns
    //       as a full-eight: front axles one way, rear axles the other), plus crab
    //       translation at up to crab_steer either side of the heading.
    //       It has no zero-radius spin and no reverse: a 90 deg heading change is a
    //       7.99 m arc, not a turn on the spot.
    //
    // The model, not just the numbers: a rear-steered body cannot follow the same
    // primitives, so `vehicle_model` gates the successor function and the goal test.
    int vehicle_model = 0;
    // Rear-axle steering limit and wheelbase for model 1. 0 keeps model 0's values.
    double rear_steer_max = 0.0;
    double body_wheel_base = 0.0;
    // Body geometry for model 1 (used by the collision box and the sweep).
    double body_length = 0.0;
    double body_width = 0.0;
    //: +1 for a front-steered bicycle, -1 for rear-axle steering. Applied once in
    //: bicycleStep so the successor generation itself stays unchanged.
    double rear_steer_sign = 1.0;
    //: Crab travel limit, radians, for model 2. The wheels all turn together, so
    //: the body heading is unchanged and the velocity points along theta + alpha.
    double crab_steer = 0.0;
    //: Cost multiplier on a crab step. 1.0 charges the same as driving straight;
    //: the flatbed sets 1.03 so the search prefers a normal arc over a long
    //: sideways slide, which is what the machine's operator does as well.
    double crab_pen = 1.0;
    //: Cost of ONE mode switch between an arc and a crab step, in the same
    //: units as a metre of travel. A full-eight machine cannot change its
    //: steering mode while moving: it stops, re-steers all wheels (the rear
    //: group goes from -delta to +alpha), and drives on. 0 for every model that
    //: has no crab. See the cost block in the expansion loop for why charging
    //: the wheel angle alone was not enough.
    double mode_switch_pen = 0.0;

    //: The machine being planned for is a rear-axle steered single body.
    bool rearSteer() const { return vehicle_model == 1; }
    //: The machine being planned for is a flatbed IGV (bicycle + crab).
    bool flatbed() const { return vehicle_model == 2; }
    //: Whether the rig has a second rigid body towed behind. The goal test, the
    //: collision box and the sweep all ask this instead of assuming a trailer, so
    //: "does this machine have a trailer" is answered in ONE place.
    //:
    //: Anyone adding a single-body model MUST include it here: `!rearSteer()` used
    //: to be the test, and a third model would have been planned as a truck-and-
    //: trailer while its own geometry was also applied -- a rig that cannot exist.
    bool hasTrailer() const { return vehicle_model == 0; }
    //: Effective body geometry for the collision box and the sweep.
    double bodyLen() const { return vehicle_model == 0 ? length : body_length; }
    double bodyWid() const { return vehicle_model == 0 ? width : body_width; }
    double bodyWheelBase() const {
        return vehicle_model == 0 ? wheel_base : body_wheel_base;
    }

    double length = 6.369;
    double width = 2.8;
    double wheel_base = 4.0;
    double rear_to_rear_axis = 0.932;
    double max_steer = 0.5236;            // 30 deg, steer_up_bound
    // Safety inflation applied to every body before collision testing. It is
    // a margin on top of the real box, so it is also the physical gap the
    // planner guarantees: a padded box that just touches leaves exactly this
    // much real clearance, and any pose that would come closer is rejected
    // outright. Nothing in the cost function can override it.
    //
    // Its history, because it has been moved three times for three different
    // reasons.
    // Shipped at 0.30 m; the LC lane end sits 2.03 m off a yard boundary
    // against a 1.70 m padded half-width, and that 0.33 m of slack is not
    // enough to complete the manoeuvre, so it was cut to 0.05 m to keep the
    // endpoint reachable.
    // Then raised to 0.15 m on the argument that the 0.05 retreat had been
    // decided while clearance_soft was an unsatisfiable 1.5 m, i.e. while the
    // soft term was really a second length penalty. That argument was tested
    // only on three dense-stack queries and it does not survive the fourth.
    // Measured on the open-area detour (src/test_fe.cpp [3]'s own scenario):
    // coupled with the clearance_soft = 0.3 that made the search cheap enough
    // to afford 0.15, the trailer's real clearance there falls 1.414 -> 0.160 m
    // and test_fe fails. The cheapness and the loss are the same fact -- soft
    // 0.3 stops pricing open ground, so the search stops avoiding it.
    //
    // 0.08 is where padding stops being free. Raising it 0.05 -> 0.08 doubles
    // the production path's worst-case clearance, 0.097 -> 0.193 m, while the
    // open-area detour keeps its full 1.303 m *unchanged* and LC improves
    // 0.080 -> 0.100 m. Past 0.08 the two start to trade: at 0.10 with soft
    // 1.5 LC exhausts the budget, and reaching 0.10 at all needs soft <= 1.2,
    // which drags the detour down to 0.815 m. So 0.08 is the last value that
    // buys margin without spending any.
    //
    // OPERATING RULE (2026-12, supersedes the trade-off above): the avoidance
    // distance is 0.20 m -- the body expanded 0.20 m on every side must not
    // overlap OR touch the FE. That is a requirement, not a tuning preference,
    // so reachability loses: a query that used to thread a 0.10 m gap now
    // comes back code 3/5 instead of a tighter path. Keep this equal to
    // core/vehicle.py's TRUCK "safety"; the preview and the report read it
    // from there and a mismatch draws a body that is not the one tested.
    double vehicle_length_safety = 0.20;
    double vehicle_width_safety = 0.20;
    double d1 = 0.459;                    // saddle offset (tractor rear axle -> hinge)
    double trailer_length = 14.136;
    double trailer_width = 2.72;
    double trailer_length_safety = 0.20;
    double trailer_width_safety = 0.20;
    double L1 = 9.83;                     // hinge -> trailer rear axle
    double trailer_rear_axle_to_rear = 3.45;

    // Articulation limit: the fold angle between tractor and trailer, i.e.
    // |theta_tractor - theta_trailer|. It is NOT the steering angle above --
    // that one is max_steer = 30 deg and unchanged.
    //
    // The real rig folds to 72 deg; in service it stays near 45 deg. Without
    // this bound the kinematic trailerFollow() will happily jackknife, and the
    // planner will return paths a driver could not hold -- a 30 deg front
    // steer sustained on a 6.93 m radius folds the trailer without limit
    // (the steady-state off-tracking radius sqrt(L1^2 - d1^2) = 9.82 m is the
    // tightest arc the trailer can actually follow). So this is what makes the
    // "the vehicle can follow the path" requirement binding, rather than the
    // shorter path winning at any cost.
    //
    // max_articulation is hard: a successor past it is rejected exactly like a
    // collision. articulation_soft only prices the approach to it, so the
    // search prefers to stay under 45 deg but may still use the full 72 deg
    // when the geometry leaves no choice.
    double max_articulation = 1.2566;     // 72 deg
    // Enforced this far *inside* max_articulation. The planner checks the fold
    // every 0.25 m substep, but the caller drives the simplified polyline, and
    // trailerFollow() over a longer chord does not fold by quite the same
    // amount -- measured on the reference query at a 30 deg limit, the returned
    // geometry reached 30.3 deg. One degree is comfortably more than that
    // discrepancy and costs nothing at the real limit (the reference paths fold
    // 55.6 and 60.6 deg against 71 deg effective), so the delivered path can be
    // checked against the stated number without a tolerance.
    double articulation_margin = 0.01745; // 1 deg
    double articulation_soft = 0.7854;    // 45 deg
    // Cost per radian over the soft threshold, charged per metre travelled --
    // the same shape as the keep-away term below, so the two are comparable
    // and "fold a bit more" trades against "drive a bit closer".
    //
    // SHIPPED AT ZERO, and that is deliberate rather than an oversight. The
    // hard limit above is the part that makes the result trustworthy: it can
    // only ever remove a path the real rig could not drive. The soft term is a
    // *preference*, and it is not free -- at pen = 8 the LC endpoint query
    // stops solving at all. That query's winning path folds 60.6 deg, which is
    // inside the 72 deg limit; charging it for the 15.6 deg above the 45 deg
    // soft line prices it above everything else the search can reach, and three
    // million expansions no longer close it (measured: code 0 / 57.22 m with
    // pen = 0, code 5 / budget exhausted with pen = 8, same input, same box).
    // Turning it on is a real trade against reachability and belongs with the
    // other cost weights, swept against the reference queries, not switched on
    // alongside the limit.
    double articulation_pen = 0.0;

    // Heading of the *trailer* at the start pose, when the caller knows it.
    //
    // The start line gives the tractor's heading; the trailer's does not have
    // to follow it, and in a yard it usually does not -- the tractor is drawn
    // angled into the aisle while the trailer is still parallel to the lane it
    // came down, because that is where the driver actually left it.
    //
    // Assuming the two are in line (NAN, the default) places the trailer
    // somewhere it is not, and the collision prescreen then rejects a start the
    // real rig fits in perfectly -- reported to the user as "the body is in the
    // FE" on a legal sketch. NAN keeps that assumption for every caller that
    // does not know the trailer's heading, so the C++ harness and the existing
    // tests are unaffected.
    double start_trailer_phi = NAN;

    // Fold angle allowed at the goal, i.e. how straight the rig has to be when
    // it comes to rest. A parked rig is straight, so this is small.
    //
    // This is a hard constraint on the goal test, not a preference, and it is
    // what makes the goal a *pose for the whole rig* rather than a pose for the
    // tractor that happens to have a trailer hanging off it. Without it the
    // planner stops the moment the tractor arrives, so a path can end mid-turn
    // with the trailer still folded -- which is how the LC endpoint used to be
    // solved, at 60.6 deg.
    //
    // The cost of that honesty is that reaching the goal now takes roughly L1
    // (9.6 m) of straightening room before the stop, because the trailer has to
    // be dragged into line behind the tractor. The heuristic cannot see that --
    // it prices the tractor alone -- so the expansion count near the goal goes
    // up, and a goal without the room becomes genuinely unreachable.
    //
    // 1.5 deg, set 2026-09-21 from measurement rather than from taste. The
    // acceptance standard is "the parked rig is straight to within 0-1.5 deg",
    // because most of the turns in this yard are turning manoeuvres. At the old
    // 0.1 rad (5.73 deg) route 5 was DELIVERED at 5.663 deg -- 0.07 deg inside
    // the limit -- and the user's own rig confirmed it: tractor straight, trailer
    // still 1.286 m out to the right.
    //
    // Note the structural consequence, and do not "fix" it by loosening this
    // value: the search accepts any goal inside the tolerance, so the delivered
    // fold lands just under the limit almost by construction. Measured delivery
    // at 1.5 deg is 1.49 deg. That is the design, not slop.
    //
    // The price is paid mid-path, not at the goal. Straightening the rig at the
    // stop forces a wider swing, and route 5's whole-path peak articulation rose
    // from 59.3 to 70.3 deg against the 72 deg hard limit (71 deg effective).
    // Recorded here so that trade is not rediscovered later as a surprise.
    // 0.3 deg, matching ang_tol: 1.5 deg left the trailer 0.37 m off at its end, which
    // is exactly what the operator sees as "not squared up".
    double goal_fold_tol = 0.005236;  // 0.3 deg

    // --- planning (section 4.2) ---
    double xy_res = 0.5;
    double phi_res = 0.05;
    double step_size = 0.5;
    double fwd_pen = 1.0;

    // Straight lead-in and lead-out, in metres. 0 disables each, which is the
    // default: every measured result, every tuning and every equivalence test
    // in this repo keeps the behaviour it had unless a caller asks for these.
    //
    // They exist because the shortest path turns as soon as it legally can.
    // No cost term here can argue with that -- see the derivation in the
    // expansion loop -- so a late turn has to be a constraint. start_straight
    // forces the vehicle to cover that much ground before any steering at all;
    // goal_straight forbids steering within that distance of the goal, which
    // makes the search straighten up early and run in, instead of aligning on
    // the last few metres.
    //
    // Both are refused only when delta != 0, and straight ahead is always
    // legal, so neither can make a query unreachable by deadlock. A value
    // larger than the room available does make it unreachable for real, which
    // is a planning answer, not a hang.
    double start_straight = 0.0;
    double goal_straight = 0.0;
    //: ignore start_straight and compute it per query as the point where the
    //: goal comes abeam of the start heading -- "drive down the aisle until
    //: your target is level with you, then turn". See the derivation in
    //: planForwardOnce. Off by default, so nothing measured changes.
    bool start_straight_auto = false;
    //: metres past the junction during which steering is still allowed. 0
    //: leaves the turn unconstrained -- start_straight then says only when the
    //: turn may BEGIN, and the search spreads a 90 deg turn over whatever room
    //: is left, which is a sweep rather than a corner. The rig's minimum radius
    //: is 6.93 m (wheel_base 4.0 at max_steer 30 deg), so a 90 deg corner
    //: needs 10.9 m of arc; anything at or above that is reachable.
    double turn_span = 0.0;
    //: radius of the single-arc turn, in metres. 0 (or anything below the
    //: rig's minimum 6.928 m) means use the minimum. Larger gives the gentler
    //: arc of a real turning lane and moves the turn earlier; see
    //: tangentArcTurn.
    double turn_radius = 0.0;
    // Steering penalties, sized against the 0.5 m forward step they compete
    // with. A max-steer step costs 0.5 for distance and up to steer_pen*0.471
    // for the steering itself, so the old steer_pen = 1.0 made turning cost
    // more than twice driving straight.
    //
    // That mattered well beyond style. The open list is priced by a Dubins
    // *length* heuristic, which cannot see any of these penalties, so every
    // unit of penalty is a unit of blindness for A*. At steer_pen = 1.0 /
    // change = 29, a 43 m S-curve scored ~226 -- about 5x its geometric
    // length -- and the search expanded 2.3M states to find it. At the values
    // below the same query takes 933k states and returns the identical path.
    // The penalties still do their job (no sawtooth, no needless shuffling);
    // they just no longer swamp the heuristic.
    double steer_pen = 0.2;
    double steer_change_pen = 5.0;
    // STEP R1 WAS TRIED AND WITHDRAWN. Restored to the factory 10.0.
    //
    // The idea was to ship the retry's width as the FIRST pass (35.0) and drop
    // the retry, on the strength of out\ladder_summary.txt section P2: one dr35
    // pass reproduces the two-pass factory's pass-2 counters exactly on all six
    // production lanes and is 172.195 s faster over them (-37.3%), Lane1's
    // expansion count 3,535,557 -> 535,556. That measurement is real -- and it
    // is real *for the class of query it was taken on*. All six production lanes
    // have a narrow first pass that FAILS, so their answer already came from a
    // 35.0 pass and R1 runs literally that same call.
    //
    // It is NOT real for a query whose narrow pass SUCCEEDS, and that class is
    // not empty. MEASURED, 26 built-in cases, 26 run on each side, frozen
    // pre-edit binary vs R1 binary, diffed by out\r1_report.py: 15 identical,
    // 11 changed -- and the 11 are exactly the cases whose narrow pass succeeds,
    // with nothing outside that class moving and nothing inside it standing
    // still. The change is not one-way. Lengths: 6 of 11 longer, worst
    // production query 57.48 -> 64.62 m (+12.4%). Expansions: 5 of 11 up, worst
    // gangliu21 goal +1m 179,429 -> 1,523,253 (8.49x); 2 of 11 now exhaust the
    // 3M budget where they used to finish normally. Two went the other way by a
    // lot (cross far blocks 718,438 -> 15,995). All 11 still return code 0, so
    // no query lost its answer -- but it is a *different* path, and priority 1
    // here is the path, not the seconds.
    //
    // The mechanism is the shot block, not the gate. A wide gate makes every
    // node near the goal pay for the sampling loop, which is the most expensive
    // thing this search does (77.8% of Lane3's pass 2). A narrow pass expands
    // cheap nodes and its shot block almost never opens (0.7-16% of its time),
    // which is precisely how it can be both useless and quick.
    //
    // What replaced it: the two passes now run CONCURRENTLY and the narrow one
    // wins whenever it succeeds, so the answer stays bit-identical to the
    // factory's while the wasted pass stops costing wall clock. See planForward
    // at the bottom of this header for the contract and the ordering rules.
    double dubins_region = 10.0;
    // A Dubins shot whose length exceeds the straight-line remainder by no
    // more than this is accepted on the spot instead of being priced against
    // the incumbent. Without it every query pays to *prove* optimality, which
    // costs ~450k expansions on a plain two-point query.
    double dubins_slack = 1.0;

    // The tail radius for the retry pass, and the reason there is a retry at all.
    //
    // dubins_region above is what stops the search from ever *landing* the last
    // stretch of a query whose closable nodes are all further back than that
    // gate: inside the gate the only nodes may be off the lane (so every tail
    // from them crosses a container and dies on collision), while the nodes that
    // are on the lane and heading-aligned sit 20-40 m out. The grid then has to
    // walk the whole corridor a step at a time, and on the user's query it ran
    // out of budget 4.84 m short of the goal with every other gate relaxed.
    //
    // So a search that comes back with no solution is re-run once with this
    // radius. MEASURED, not reasoned: on that query at the shipped 0.25 m
    // resolution the first pass hits the 3M budget (64.4 s, best_dist 4.84 m)
    // and the retry returns 99.27 m in 37k expansions / 1.1 s, against an LC
    // lane that is 99.44 m long -- i.e. the real route, driven down the lane.
    // The threshold sits between 10 and 20 m, so 35 m leaves ~1.75x of margin.
    //
    // Why this cannot cost safety or optimality: a wider gate can only ADD
    // candidates. Each one is sampled at 0.25 m, tested with poseCollides
    // including the padding, priced with the same terms as a grid step, and
    // taken only if it beats the incumbent (see the acceptance test below).
    // The stop condition is untouched, so the retry can only replace "no
    // solution" with a solution the narrow gate was structurally unable to
    // find. It cannot turn a solved query into a different one, because it
    // never runs when the first pass succeeded -- which is also why the four
    // baseline cases are bit-identical under it.
    //
    // Set this <= dubins_region to disable the retry entirely.
    //
    // STEP R1 (first pass at 35.0, retry off) was tried and withdrawn -- read
    // the block at dubins_region above for the 26-case measurement that killed
    // it. This value is back to the factory 35.0, so the two-pass contract is
    // unchanged. What changed is *when* the second pass runs: it now runs
    // alongside the first rather than after it, and its result is discarded if
    // the first pass succeeds. That is a scheduling change, not a search change,
    // and it is why the answer stays bit-identical while the wall clock drops.
    double retry_dubins_region = 35.0;

    // Run the two passes concurrently instead of one after the other. The
    // answer is identical either way -- read the SCHEDULE note at planForward,
    // which is the contract and which records how it is checked. This exists
    // as a switch so one ship-build binary can produce both schedules and the
    // only thing that differs between them is wall clock, measured in a single
    // session. The profiled build ignores it: g_prof() is a single global, so
    // two concurrent passes would lose increments in the very counters the
    // profiled build exists to produce. Set false to get the serial factory.
    bool dual_pass = true;

    // Weighted-A* inflation. 1.0 = plain, optimal A*. Left plumbed in because
    // it is a one-line speed knob, but MEASURED NOT TO WORK on this problem --
    // read this before raising it.
    //
    // In theory >1 biases toward the goal and only gives up a few percent of
    // path length. In practice, on the FE yard query, w = 3.0 returns the
    // 151 m loop in 2.5 s while w = 1.0 returns the correct 43.50 m S-curve in
    // 125 s -- 240% longer, not 5%. The inflated f makes the "no open node can
    // still beat the incumbent" break fire the moment the first solution is
    // recorded, and the first solution found is the loop: a near-goal node
    // fires a Dubins shot that wraps around. w = 2.0 is the clearest evidence
    // it is a stopping problem, not a reachability one -- it expands 1.5M
    // states, twice what w = 1.0 needs, and still returns the loop.
    //
    // The cost landscape here is a strong discontinuity between a grid chain
    // and an analytic tail, so the "slightly suboptimal" assumption behind
    // weighted A* does not hold. Speed has to come from a smaller search
    // space, not from stopping the proof.
    double heuristic_weight = 1.0;

    // Obstacle-aware half of the heuristic. Off by default: it is a *safety*
    // change to the search's cost-to-go, so it has to earn its place with a
    // measurement on all four reference cases before it ships (LC endpoint is
    // the one it is aimed at). See ObstacleDist for what it is and why taking
    // the max with the Dubins value cannot break optimality.
    //
    // Unlike heuristic_weight this is not an inflation: it is a second lower
    // bound, so the "no open node can still beat the incumbent" break at the
    // top of the loop stays valid.
    bool h_obstacle = false;
    //: Add the TRAILER's own Dubins distance to the heuristic as a second
    //: admissible lower bound; see the note at hOf. Off by default.
    bool h_trailer = false;
    // Cell size of that field, in metres. Coarser is cheaper and looser; the
    // query deflation scales with it (res * 2), so a coarse field loses its
    // grip near the goal exactly where the LC pocket needs it.
    double h_obstacle_res = 1.0;
    // Query deflation, in units of h_obstacle_res. 2.0 is the floor that keeps
    // the field a true lower bound (nearest-cell read + a path clipping a
    // blocked corner). Lowering it is an admissibility-breaking DIAGNOSTIC used
    // to price the ceiling of this whole idea -- never a setting to ship.
    double h_obstacle_slack = 2.0;

    // Cap on how long a Dubins shot may be before it is discarded *unsampled*.
    //
    // A shot closes the gap to the goal exactly, but from a node that is near
    // the goal with a mismatched heading the analytic word can wrap right
    // around: measured on the FE yard, a node 6.2 m out produced a 110 m tail
    // (ratio ~17). Sampling that tail costs a full trailerFollow + poseCollides
    // per 0.25 m sample -- 441 of them -- and the cheap gate that should have
    // rejected it compares against bestSolutionCost, which starts at 1e18 and
    // so never fires before the first incumbent exists.
    //
    // Measured on the FE yard query, same box and same 932 927 expansions:
    //   shots disabled       146.0 s -> 59.5 s
    //   shots limited to 3 m           62.9 s
    // The shot changed nothing here (the winning path is pure grid), so 86.5 s
    // -- 59% of the run -- was spent sampling wrapping tails that were then
    // priced and thrown away.
    //
    // The cap is max(ratio * straight-line-to-goal, reach). The floor exists
    // because a legitimate U-turn closure needs about pi*R_min = 52 m even from
    // a few metres out, and discarding that would lose real solutions; the
    // ratio catches the wrapping case, whose length grows with the wrap and not
    // with the remaining distance. Set ratio <= 0 to disable the cap.
    double dubins_shot_ratio = 6.0;
    double dubins_shot_reach = 60.0;

    // Soft "keep away from the containers" cost. The collision check is a hard
    // padding (see vehicle_*_safety above) and nothing in the cost prefers the
    // middle of a lane, so the shortest path legitimately grazes that padding
    // wherever the geometry is tight -- correct, but it reads as unsafe. This
    // adds a penalty for being close, so the search trades a little length for
    // room.
    //
    // clearance_soft: the physical gap (metres, real body edge to obstacle)
    //   below which the penalty starts. At or above it, nothing.
    // clearance_pen: cost per metre of shortfall, per metre travelled.
    // Purely a cost term. It can never make an infeasible pose feasible and
    // never rejects a successor, so the hard padding guarantee is untouched --
    // this only ever moves the path *further* from the obstacles.
    //
    // clearance_soft stays at 1.5, and the reason is the mirror image of the
    // one that once argued it down. In a dense stack almost no metre of any
    // path is 1.5 m from anything, so there the term is nearly proportional to
    // path length and raising clearance_pen only re-scales a length-like cost
    // -- measured, pen 4 -> 8 -> 16 -> 32 left the production path
    // bit-identical. That makes 1.5 look like it says nothing. It does not:
    // that is a property of stacked ground, not of the number. In open ground
    // the same value is what keeps a path off the obstacles at all. Measured
    // on the detour, soft 1.5 -> 0.3 collapses the trailer's real clearance
    // 1.303 -> 0.235 m, and in test_fe's wider box 1.414 -> 0.160 m.
    //
    // Lowering it does make the search much cheaper (LC 1.58M -> 0.90M
    // expansions), which is a real temptation, but the price is paid exactly
    // where clearance_soft is the only thing pricing the ground. The margin
    // that cheapness was spent on now comes from padding = 0.08 instead, which
    // costs nothing in open areas. Raise or lower this only together with a
    // measurement on BOTH a stacked and an open query -- the three stacked
    // reference cases structurally cannot see the difference.
    double clearance_soft = 1.5;
    double clearance_pen = 4.0;

    // Cell size for the soft-cost distance field, in metres. Deliberately
    // coarse: it only scales a penalty, so a decimetre of error is invisible,
    // and the whole yard has to fit in memory (13 MB at 1 m over the FE box).
    double esdf_res = 1.0;

    // --- tolerances / limits ---
    double pos_tol = 0.5;
    // 0.3 deg. The old 0.05 rad (2.86 deg) let the tractor arrive visibly turned:
    // the trailer's absolute heading error is the SUM of this and the fold tolerance,
    // and at 14 m a degree is 25 cm at the trailer's end. Alignment is the whole point
    // of the goal pose, so it is held tight.
    double ang_tol = 0.005236;
    // Budget for *proving* optimality, not for finding a path. This is a
    // safety net, not the working limit: since the heuristic became the
    // obstacle-free Dubins distance (see dubinsHeuristic) the search prices a
    // mismatched heading for the arc it really needs, and yard queries that
    // used to need 546k expansions settle in a small fraction of that.
    //
    // It is raised from 1M because hitting it returns a valid but arbitrarily
    // suboptimal path, and the yard query the fix in dubinsSteerCost was
    // written for settles at 933k -- close enough to the old ceiling that a
    // slightly harder query would have slipped back over. Real input is worth
    // 3M here: it costs nothing on queries that converge, and it is the
    // difference between a right answer and a 148 m loop on the ones that do
    // not.
    //
    // Raised 3M -> 6M on the two-yard fixture. Measured through the production
    // batch path (tools/plan_batch_one.py), same query, same obstacles, only
    // the budget changed:
    //
    //     3,000,000  code 5, nodes 3000001, no path   (and the tight box too)
    //     6,000,000  code 0, 1 path written
    //
    // The path was always there; the ceiling was the only thing missing. A
    // 32-bit worker has room for it -- the batch runs dual_pass off, so the
    // peak is one pass, not two -- but it is close enough to the address-space
    // limit that fp_batch_core's FAST_BOX first attempt is worth keeping on:
    // it is what keeps the common query small enough that this never matters.
    // Both paths read this default, so the batch and PlanForwardPath stay
    // comparable, which is what tests/test_batch_equiv.py pins.
    int max_expanded = 6000000;

    // Step R4': the anytime budget, in expansions AFTER the first incumbent.
    // Negative means off; with it off this field is read by nothing and the
    // search is exactly the search it was.
    //
    // SHIPPED AT 500000 as of 2026-09-29. That value is a judgement about
    // queries nobody has measured, not about the ones that were: the largest
    // incumbent span in the whole measured corpus is Lane1's 113,533, so 200000
    // is already free on everything measured and 500000 buys 4.4x of margin for
    // a query that turns out to have a wider span. It is NOT free in time --
    // measured on Lane3, which is the only lane the budget touches at all,
    // 200000 gives 31.0 s (the narrow-pass floor) and 500000 gives 43.7 s. The
    // larger budget was chosen deliberately over the faster one.
    //
    // This is the one stop rule in this header that trades path quality for a
    // time bound, and it is the only one that is *allowed* to fire while an
    // improvement is still possible -- the optimality break above it fires only
    // when no improvement is left, and max_expanded is a safety net reached by
    // searches that have no answer at all. So it needs its own statement of
    // what makes it safe, and there is exactly one thing: an incumbent exists,
    // so what comes back is a real, drivable path that already satisfies every
    // hard constraint (the 72 deg fold limit, the goal fold rule, collision).
    // Only optimality is surrendered. Lowering B cannot turn a solvable query
    // into an unsolvable one, and cannot even turn a success into a failure:
    // the budget only ever stops the search EARLIER than it would have stopped.
    //
    // The lane it exists for is Lane3: it reaches its final answer at 68,506
    // expansions and then spends the remaining 2.93M improving nothing (97.7%
    // of the run). But B is measured from the FIRST incumbent, not the last,
    // and the gap between those two is what decides whether a given B is free
    // on a given lane -- Lane1 records 7 incumbents, so a small B is NOT free
    // there even though it wastes nothing after its last one. Measure, do not
    // assume: prof.expandedAtFirstIncumbent, printed by the [policy] line, is
    // the number B has to clear for a lane to be untouched.
    //
    // A non-negative value here is LIVE in every shipped build, because
    // planner_bridge.cpp passes a default-constructed PlannerParams. The
    // override path in bench_slow distinguishes "slot absent" from "slot
    // passed as a negative", so -1 still means OFF rather than "keep the
    // default" -- otherwise the bench could not turn the budget off once the
    // default became positive, and an off arm would silently run with it on.
    int anytime_expansions = 500000;

    // Closed-set discretisation. NOTE: doc section 4.2 nominates
    // xy_grid_resolution=0.5 / phi_grid_resolution=0.05 for this role, but
    // those values contradict step_size=0.5: one 0.5 m step then displaces the
    // vehicle by less than one cell (a full-lock step shifts only ~0.002 m
    // sideways and turns 0.03 rad < 0.05), so the successor lands in the
    // parent's own cell and the "same cell, higher cost" prune kills every
    // turning branch. The closed set must therefore be finer than one step:
    //   xy  -- a step always moves 0.5 m, so at least one axis advances by
    //          >= 0.5*cos(45 deg) = 0.354 m and crosses a cell of 0.25 m.
    //   phi -- must stay below the *smallest* per-step turn, which is the
    //          half-steer branch: 0.5*tan(max_steer/2)/wheel_base = 0.0141.
    double closed_xy_res = 0.25;
    double closed_phi_res = 0.0125;

    double rMin() const { return wheel_base / std::tan(max_steer); }
};

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

// Corners in cyclic order: (front,+w) (front,-w) (-rear,-w) (-rear,+w).
inline void obbCorners(const OBB& b, Vec2 out[4]) {
    const double lx[4] = { b.front,  b.front, -b.rear,  -b.rear };
    const double ly[4] = { b.half_width, -b.half_width, -b.half_width, b.half_width };
    const double ct = std::cos(b.c.theta), st = std::sin(b.c.theta);
    for (int i = 0; i < 4; ++i) {
        out[i].x = b.c.x + lx[i] * ct - ly[i] * st;
        out[i].y = b.c.y + lx[i] * st + ly[i] * ct;
    }
}

// Crossing-number containment, written without the divide.
//
// The textbook form computes the x of the edge/ray crossing as
//     x = (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y) + pi.x
// and compares p.x against it. That is one floating-point divide per edge, and
// this runs four times per obstacle per poseCollides -- 4n divides per polygon,
// on the single most-executed loop in the planner. A divide is ~25 cycles
// against ~4 for a multiply, so at 119 vertices the divides alone were a third
// of the collision cost.
//
// Multiplying through by (pj.y - pi.y) removes them. The outer test already
// guarantees pj.y != pi.y, so dy is non-zero and its sign is known, and the
// inequality direction just flips with it. Algebraically identical, and the
// same branch structure.
inline bool pointInPoly(const Vec2& p, const std::vector<Vec2>& poly) {
    bool in = false;
    const size_t n = poly.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        if ((poly[i].y > p.y) != (poly[j].y > p.y)) {
            const double dy = poly[j].y - poly[i].y;
            const double lhs = (p.x - poly[i].x) * dy;
            const double rhs = (poly[j].x - poly[i].x) * (p.y - poly[i].y);
            if (dy > 0.0 ? (lhs < rhs) : (lhs > rhs)) in = !in;
        }
    }
    return in;
}

// Convex polygon (corners in cyclic order) containment.
inline bool pointInOBB(const Vec2& p, const Vec2 c[4]) {
    int sign = 0;
    for (int i = 0; i < 4; ++i) {
        const Vec2& a = c[i];
        const Vec2& b = c[(i + 1) % 4];
        const double cr = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        const int s = (cr > 0.0) ? 1 : ((cr < 0.0) ? -1 : 0);
        if (s == 0) continue;
        if (sign == 0) sign = s;
        else if (s != sign) return false;
    }
    return true;
}

inline bool segIntersect(const Vec2& p1, const Vec2& p2,
                         const Vec2& p3, const Vec2& p4) {
    const double d1 = (p4.x - p3.x) * (p1.y - p3.y) - (p4.y - p3.y) * (p1.x - p3.x);
    const double d2 = (p4.x - p3.x) * (p2.y - p3.y) - (p4.y - p3.y) * (p2.x - p3.x);
    const double d3 = (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x);
    const double d4 = (p2.x - p1.x) * (p4.y - p1.y) - (p2.y - p1.y) * (p4.x - p1.x);
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
           ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

// Drop ring vertices a short chord can replace without shrinking the ring.
//
// FE rings arrive from ArcGIS carrying digitising noise. Of the 5866 vertices in
// the shipped fixture only 219 are exactly collinear, but at 1 mm of tolerance
// 61% of them sit that close to the chord between their neighbours -- they are
// not structure, they are noise, and they are expensive noise: obbHitsPoly is
// O(n) in the ring's vertex count (4 pointInPoly scans, n pointInOBB, and a 4n
// segIntersect loop), and at 119 vertices on average that is 88% of the whole
// planner's runtime. The bbox gates added later blunt that slope but do not
// change its order: a longer ring still means more edges to walk.
//
// The safety argument is what makes this usable. Removing a *convex* vertex puts
// the chord inside the ring, shrinking the obstacle, which would let the planner
// eat into the 0.30 m padding. Removing a *concave* one does the opposite: the
// chord bulges outside the boundary, so the ring only ever grows. This routine
// therefore drops concave vertices only, which makes it conservative by
// construction -- the result contains the original ring, whatever eps is chosen.
// That is why a millimetre tolerance is safe next to a 300 mm padding: the
// obstacle can only get bigger, so it can only make a plan more cautious, never
// less. eps <= 0 leaves the ring untouched.
inline void simplifyRing(const std::vector<Vec2>& in, double eps,
                         std::vector<Vec2>& out) {
    out = in;
    if (eps <= 0.0 || out.size() < 4) return;

    double a2 = 0.0;                                  // signed area -> winding
    for (size_t i = 0; i < out.size(); ++i) {
        const Vec2& p = out[i];
        const Vec2& q = out[(i + 1) % out.size()];
        a2 += p.x * q.y - q.x * p.y;
    }
    const bool ccw = (a2 > 0.0);

    std::vector<Vec2> keep;
    keep.reserve(out.size());
    bool dropped = true;
    while (dropped && out.size() > 3) {               // never below a triangle
        dropped = false;
        keep.clear();
        const size_t n = out.size();
        for (size_t i = 0; i < n; ++i) {
            const Vec2& a = out[(i + n - 1) % n];
            const Vec2& b = out[i];
            const Vec2& c = out[(i + 1) % n];
            const double chx = c.x - a.x, chy = c.y - a.y;
            const double turn = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
            const bool convex = ccw ? (turn > 0.0) : (turn < 0.0);
            const double len = std::sqrt(chx * chx + chy * chy);
            if (convex || len < 1e-12) { keep.push_back(b); continue; }
            const double d = std::fabs(chx * (b.y - a.y) - chy * (b.x - a.x)) / len;
            if (d > eps) { keep.push_back(b); continue; }
            dropped = true;                           // b is redundant, skip it
        }
        if (dropped) out.swap(keep);
    }
}

// Obstacle set with per-polygon bounding boxes for cheap rejection, plus a
// uniform grid index over those boxes.
//
// The grid exists because every collision query used to scan all 49 FE rings.
// At ~10 poseCollides per expansion and 800k expansions that is roughly 400M
// bbox tests -- each one cheap, but 400M of them is not. Bucketing each ring
// into the cells its bbox covers means a query visits only the rings genuinely
// near the body, which in a yard is a handful.
//
// Measured, the grid turned out not to be the win it looked like: 10/20/40/80 m
// cells and a single bucket all landed within noise of each other (52-59 s,
// identical expansions and path). The bbox prefilter was never the expensive
// part, and indexing it optimised the cheap step. It is kept because it costs
// nothing and it does bound the work in a dense yard, but the real fix is
// simplify_eps above, which attacks the O(n) exact test that the prefilter
// feeds.
//
// Cell size trades build cost and candidate count against discrimination: too
// small and a long thin ring lands in many buckets, too large and the buckets
// stop narrowing anything. It is sized against the vehicle, since a query box
// is one body.
struct Obstacles {
    std::vector<std::vector<Vec2>> polys;
    std::vector<std::array<double, 4>> box;  // minx, miny, maxx, maxy

    // Per-edge bounding boxes, all rings concatenated, with edgebase[k] giving
    // ring k's first entry. obbHitsPoly tests 4 body edges against every ring
    // edge, and measured at 76.8 vertices per collide that 4n segIntersect sweep
    // is 80 of the ~96 operations spent per vertex. An AABB overlap is necessary
    // for a segment intersection, so one 4-comparison reject in front of it skips
    // the sweep for the great majority of edges -- a body sitting beside a ring
    // is near a handful of its edges, not all of them. Exact: this culls work,
    // never a hit.
    std::vector<std::array<double, 4>> edgebox;
    std::vector<size_t> edgebase;            // one entry per ring

    double cell_size = 20.0;      // set before set() to change the bucketing

    // Chord tolerance for simplifyRing(), in metres. Rings that come in under
    // this stay exactly as they were given; the rest lose their concave noise.
    // At 1 mm the shipped fixture keeps 2275 of 5866 vertices (2.6x fewer) with
    // every obstacle only enlarged. Set to 0 to disable and get the input back
    // verbatim.
    double simplify_eps = 0.001;

    double gx0 = 0.0, gy0 = 0.0;
    int gnx = 0, gny = 0;
    std::vector<std::vector<int>> buckets;

    // Per-query duplicate suppression. A ring whose bbox spans several cells
    // must be *tested* once, not once per cell it appears in. A monotonic
    // counter avoids clearing an array on every one of the ~8M queries.
    mutable std::vector<int> seen;
    mutable int seen_cur = 0;

    void set(const std::vector<std::vector<Vec2>>& in) {
        polys.clear();
        box.clear();
        buckets.clear();
        seen.clear();
        seen_cur = 0;
        std::vector<Vec2> slim;
        for (const auto& q : in) {
            if (q.size() < 3) continue;
            simplifyRing(q, simplify_eps, slim);
            if (slim.size() < 3) continue;
            // The bbox is taken from the simplified ring. That stays correct
            // because the simplification only grows the ring, so the box can
            // only grow with it -- it still contains every original vertex.
            double mnx = slim[0].x, mny = slim[0].y, mxx = slim[0].x, mxy = slim[0].y;
            for (const auto& v : slim) {
                mnx = std::min(mnx, v.x); mny = std::min(mny, v.y);
                mxx = std::max(mxx, v.x); mxy = std::max(mxy, v.y);
            }
            polys.push_back(slim);
            box.push_back({mnx, mny, mxx, mxy});
        }
        // Edge boxes are built before the grid so that every early return below
        // still leaves them consistent with polys.
        edgebase.assign(polys.size(), 0);
        edgebox.clear();
        for (size_t k = 0; k < polys.size(); ++k) {
            edgebase[k] = edgebox.size();
            const std::vector<Vec2>& q = polys[k];
            const size_t n = q.size();
            for (size_t i = 0; i < n; ++i) {
                const Vec2& a = q[i];
                const Vec2& b = q[(i + 1) % n];
                edgebox.push_back({ std::min(a.x, b.x), std::min(a.y, b.y),
                                    std::max(a.x, b.x), std::max(a.y, b.y) });
            }
        }
        if (polys.empty()) return;

        const double cell = (cell_size > 1e-6) ? cell_size : 1e-6;
        for (size_t k = 0; k < box.size(); ++k) {
            gx0 = (k == 0) ? box[k][0] : std::min(gx0, box[k][0]);
            gy0 = (k == 0) ? box[k][1] : std::min(gy0, box[k][1]);
        }
        double mxx = box[0][2], mxy = box[0][3];
        for (size_t k = 1; k < box.size(); ++k) {
            mxx = std::max(mxx, box[k][2]);
            mxy = std::max(mxy, box[k][3]);
        }
        gnx = (int)std::floor((mxx - gx0) / cell) + 1;
        gny = (int)std::floor((mxy - gy0) / cell) + 1;
        if (gnx < 1 || gny < 1) return;

        buckets.assign((size_t)gnx * gny, std::vector<int>());
        for (size_t k = 0; k < box.size(); ++k) {
            const int i0 = clampCell((int)std::floor((box[k][0] - gx0) / cell), gnx);
            const int i1 = clampCell((int)std::floor((box[k][2] - gx0) / cell), gnx);
            const int j0 = clampCell((int)std::floor((box[k][1] - gy0) / cell), gny);
            const int j1 = clampCell((int)std::floor((box[k][3] - gy0) / cell), gny);
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i)
                    buckets[(size_t)j * gnx + i].push_back((int)k);
        }
        seen.assign(polys.size(), 0);
    }

    static int clampCell(int v, int n) {
        return (v < 0) ? 0 : ((v >= n) ? n - 1 : v);
    }

    // Visit every polygon whose bucket overlaps the query box, once each.
    // fn returns false to stop early (used to bail out on the first hit).
    template <typename Fn>
    void forEachNear(double mnx, double mny, double mxx, double mxy, Fn fn) const {
        if (buckets.empty()) return;
        const double cell = (cell_size > 1e-6) ? cell_size : 1e-6;
        const int i0 = clampCell((int)std::floor((mnx - gx0) / cell), gnx);
        const int i1 = clampCell((int)std::floor((mxx - gx0) / cell), gnx);
        const int j0 = clampCell((int)std::floor((mny - gy0) / cell), gny);
        const int j1 = clampCell((int)std::floor((mxy - gy0) / cell), gny);
        ++seen_cur;
        for (int j = j0; j <= j1; ++j) {
            for (int i = i0; i <= i1; ++i) {
#ifdef FP_PROF
                ++::fp::g_prof().nCells;
#endif
                const std::vector<int>& b = buckets[(size_t)j * gnx + i];
                for (size_t t = 0; t < b.size(); ++t) {
#ifdef FP_PROF
                    ++::fp::g_prof().nCand;
#endif
                    const int k = b[t];
                    if (seen[k] == seen_cur) {
#ifdef FP_PROF
                        ++::fp::g_prof().nDedup;
#endif
                        continue;
                    }
                    seen[k] = seen_cur;
                    if (!fn(k)) return;
                }
            }
        }
    }

    bool empty() const { return polys.empty(); }
};

// Edge-crossing + vertex-containment test (robust for concave polygons).
//
// ebox points at this ring's edgebase entry in Obstacles::edgebox, rbox is the
// ring's own bbox (Obstacles::box[k], already loaded by the caller for the
// prefilter); the vertex test and the edge test are fused into one pass so the
// cheap reject for edge i runs before the four segIntersect calls it guards.
//
// Two bounds-checks in front of the O(n) loops, measured rather than assumed.
// probe_coll.cpp priced the variants over a pose sample drawn from the
// production and LC queries, scored by the best of fifteen interleaved rounds:
//
//   variant                              production   LC endpoint
//   shipped                                 1.000x       1.000x
//   fuse the four crossing scans into one    0.706x       0.923x
//   + both guards below                      1.602x       1.625x
//   of which the vertex guard alone          1.472x       1.569x
//
// The fusing that looked obviously right -- read the ring once instead of four
// times -- is a 30% *loss*: a corner inside the ring is then detected at the end
// of the pass instead of the start of it, and every edge pays a branch for the
// hoisted edge direction. The win is in the two guards, which keep most probes
// out of the O(n) loops entirely:
//
//   * a corner outside the ring's bbox cannot be inside the ring (4 compares
//     against a full crossing scan of n edges);
//   * a ring vertex outside the body's bbox cannot be inside the body (4
//     compares against pointInOBB's 12 multiplies plus the body's corner
//     loads) -- in a yard most of a 40 m container's vertices are nowhere near
//     the 7.5 m tractor.
//
// Both are exact -- an OBB lies inside its own AABB, and a ring inside its own
// bbox -- so they cull work and never a hit. That was checked, not argued: the
// probe asserts every variant returns the same answer as the shipped code on
// all ~42k sample poses, and an earlier draft that got the edge indexing wrong
// (using the edge's start as its endpoint) was caught by exactly that check
// before any timing was believed.
inline bool obbHitsPoly(const Vec2 c[4], const std::vector<Vec2>& poly,
                        const std::array<double, 4>* ebox,
                        const std::array<double, 4>& rbox) {
    const size_t n = poly.size();
    if (n < 3) return false;
#ifdef FP_PROF
    ++::fp::g_prof().nPoly;
    ::fp::g_prof().nVert += (long long)n;
#endif
    for (int i = 0; i < 4; ++i) {
        const Vec2& p = c[i];
        if (p.x < rbox[0] || p.x > rbox[2] || p.y < rbox[1] || p.y > rbox[3]) continue;
        if (pointInPoly(p, poly)) return true;
    }

    double bmnx = c[0].x, bmny = c[0].y, bmxx = c[0].x, bmxy = c[0].y;
    for (int i = 1; i < 4; ++i) {
        bmnx = std::min(bmnx, c[i].x); bmny = std::min(bmny, c[i].y);
        bmxx = std::max(bmxx, c[i].x); bmxy = std::max(bmxy, c[i].y);
    }

    for (size_t i = 0; i < n; ++i) {
        const Vec2& p = poly[i];
        if (p.x >= bmnx && p.x <= bmxx && p.y >= bmny && p.y <= bmxy)
            if (pointInOBB(p, c)) return true;
        const std::array<double, 4>& eb = ebox[i];
        if (eb[2] < bmnx || eb[0] > bmxx || eb[3] < bmny || eb[1] > bmxy) continue;
        const Vec2& q = poly[(i + 1) % n];
        for (int k = 0; k < 4; ++k)
            if (segIntersect(c[k], c[(k + 1) % 4], p, q)) return true;
    }
    return false;
}

// Does one OBB touch any obstacle? (grid lookup, bbox prefilter, exact test)
inline bool cornersHit(const Vec2 c[4], const Obstacles& obs) {
    double mnx = c[0].x, mny = c[0].y, mxx = c[0].x, mxy = c[0].y;
    for (int i = 1; i < 4; ++i) {
        mnx = std::min(mnx, c[i].x); mny = std::min(mny, c[i].y);
        mxx = std::max(mxx, c[i].x); mxy = std::max(mxy, c[i].y);
    }
    bool hit = false;
    obs.forEachNear(mnx, mny, mxx, mxy, [&](int k) -> bool {
        const auto& b = obs.box[k];
        if (mxx < b[0] || mnx > b[2] || mxy < b[1] || mny > b[3]) return true;
        if (obbHitsPoly(c, obs.polys[k], obs.edgebox.data() + obs.edgebase[k], b)) {
            hit = true; return false;
        }
        return true;
    });
    return hit;
}

// ---------------------------------------------------------------------------
// Vehicle model
// ---------------------------------------------------------------------------

inline OBB tractorOBB(const Pose& p, const PlannerParams& P) {
    OBB b;
    b.c = p;
    b.front = P.length - P.rear_to_rear_axis + P.vehicle_length_safety;
    b.rear = P.rear_to_rear_axis + P.vehicle_length_safety;
    b.half_width = P.width * 0.5 + P.vehicle_width_safety;
    return b;
}

inline OBB trailerOBB(const Pose& t, const PlannerParams& P) {
    OBB b;
    b.c = t;
    // NOTE: a ZERO-SIZE box here crashed QGIS with an access violation. The OBB is
    // fed to the swept/DDA collision tests, which do not tolerate a degenerate box.
    // Until the trailer tests are skipped at their CALL SITES, the box stays valid
    // (truck dimensions) -- conservative, and a phantom trailer can only make the
    // search refuse a pose, never accept a bad one.
    b.front = P.trailer_length - P.trailer_rear_axle_to_rear + P.trailer_length_safety;
    b.rear = P.trailer_rear_axle_to_rear + P.trailer_length_safety;
    b.half_width = P.trailer_width * 0.5 + P.trailer_width_safety;
    return b;
}

// Section 3.2 -- rear-axle bicycle model, forward only, midpoint integration.
inline Pose bicycleStep(const Pose& p, double ds, double delta, const PlannerParams& P) {
    if (P.rearSteer()) {
        // REAR-AXLE STEERING with the pose referenced at the FRONT AXLE.
        //
        // The machine's own parameter file puts the origin at the front axle
        // (cororigin_tofront 0.788 / cororigin_torear 7.088 / wheel base 6.0, and
        // 0.788 + 6.0 + 1.088 = 7.876 = vehicle_length -- that closes it). With the
        // reference at the FRONT axle, that axle is unsteered and therefore travels
        // along the body heading; only the rotation direction differs from the
        // tractor-trailer bicycle, because steering the REAR axle to the left turns
        // the body clockwise.
        //
        //     dtheta = -ds * tan(delta) / L
        //     x      += ds * cos(theta + dtheta/2)
        //
        // An earlier attempt added delta to the travel direction as well, which is
        // correct only for a rear-referenced pose; here it dragged the body sideways
        // and every stacker query failed (0/2, code 5). This form is the one that
        // matches the front-axle convention.
        const double dth = -ds * std::tan(delta) / P.wheel_base;
        Pose out;
        out.theta = normAngle(p.theta + dth);
        out.x = p.x + ds * std::cos(p.theta + dth * 0.5);
        out.y = p.y + ds * std::sin(p.theta + dth * 0.5);
        return out;
    }
    const double dth = ds * std::tan(delta) / P.wheel_base;
    Pose out;
    out.theta = normAngle(p.theta + dth);
    out.x = p.x + ds * std::cos(p.theta + dth * 0.5);
    out.y = p.y + ds * std::sin(p.theta + dth * 0.5);
    return out;
}

// Crab step for the flatbed IGV: the body heading does NOT change, the machine
// travels along theta + alpha. That is what "crab" means physically -- all wheels
// turned the same way -- and it is the only primitive besides the bicycle arc: the
// machine has no zero-radius spin (that would need 90 degrees of wheel angle).
inline Pose crabStep(const Pose& p, double ds, double alpha, const PlannerParams& P) {
    (void)P;
    Pose out;
    out.theta = p.theta;
    out.x = p.x + ds * std::cos(p.theta + alpha);
    out.y = p.y + ds * std::sin(p.theta + alpha);
    return out;
}

// Section 3.3 -- off-axle single trailer follow (closed form).
inline Pose trailerFollow(const Pose& tractor, const Pose& prevTrailer,
                          const PlannerParams& P) {
    const double hx = tractor.x + P.d1 * std::cos(tractor.theta);
    const double hy = tractor.y + P.d1 * std::sin(tractor.theta);
    Pose out;
    out.theta = std::atan2(hy - prevTrailer.y, hx - prevTrailer.x);
    out.x = hx - P.L1 * std::cos(out.theta);
    out.y = hy - P.L1 * std::sin(out.theta);
    return out;
}

// Trailer pose when aligned with the tractor (used at start and goal).
inline Pose trailerAligned(const Pose& tractor, const PlannerParams& P) {
    // A rear-steered single body has no trailer, so "the trailer aligned with the
    // tractor" is the tractor itself. Every goal/start construction goes through this
    // function, so returning early here keeps the whole rig coherent instead of
    // teaching three call sites about the machine.
    if (!P.hasTrailer()) return tractor;
    const double hx = tractor.x + P.d1 * std::cos(tractor.theta);
    const double hy = tractor.y + P.d1 * std::sin(tractor.theta);
    Pose out;
    out.theta = tractor.theta;
    out.x = hx - P.L1 * std::cos(tractor.theta);
    out.y = hy - P.L1 * std::sin(tractor.theta);
    return out;
}

// Trailer pose at a heading the caller supplies instead of the tractor's.
//
// Same construction as trailerAligned except for the heading: the hinge is
// fixed by the tractor, so the trailer swings about the hinge and only its
// heading is taken from phi. Swinging it about its own centre instead would
// move the hinge off the tractor's back axle, which the rig cannot do.
inline Pose trailerAtHeading(const Pose& tractor, double phi,
                             const PlannerParams& P) {
    const double hx = tractor.x + P.d1 * std::cos(tractor.theta);
    const double hy = tractor.y + P.d1 * std::sin(tractor.theta);
    Pose out;
    out.theta = phi;
    out.x = hx - P.L1 * std::cos(phi);
    out.y = hy - P.L1 * std::sin(phi);
    return out;
}

// Fold angle between the two bodies: 0 when in line, growing as the rig
// jackknifes in either direction. Always in [0, pi].
inline double articulationAngle(const Pose& tractor, const Pose& trailer) {
    return std::fabs(normAngle(tractor.theta - trailer.theta));
}

inline bool poseCollides(const Pose& tractor, const Pose& trailer,
                         const Obstacles& obs, const PlannerParams& P) {
    if (obs.empty()) return false;
    Vec2 a[4], b[4];
    obbCorners(tractorOBB(tractor, P), a);
    if (cornersHit(a, obs)) return true;
    // A rear-steered single body has no trailer. Testing one anyway blocked EVERY
    // pose: a 14.1 m phantom trailer cannot fit in a 10 m aisle, so the search
    // returned "budget exhausted" (code 5) with the poses themselves perfectly
    // legal. The skip belongs HERE, not in trailerOBB() -- a zero-size box sent
    // into cornersHit crashed QGIS with an access violation.
    if (!P.hasTrailer()) return false;
    obbCorners(trailerOBB(trailer, P), b);
    return cornersHit(b, obs);
}

// ---------------------------------------------------------------------------
// Clearance measurement (verification only -- the planner never calls this)
// ---------------------------------------------------------------------------

// Shortest distance from a point to a segment.
inline double pointSegDist(const Vec2& p, const Vec2& a, const Vec2& b) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    if (len2 < 1e-18) return std::hypot(p.x - a.x, p.y - a.y);
    double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

// Shortest distance between two segments (0 if they cross).
inline double segSegDist(const Vec2& a1, const Vec2& a2,
                         const Vec2& b1, const Vec2& b2) {
    if (segIntersect(a1, a2, b1, b2)) return 0.0;
    double d = pointSegDist(a1, b1, b2);
    d = std::min(d, pointSegDist(a2, b1, b2));
    d = std::min(d, pointSegDist(b1, a1, a2));
    d = std::min(d, pointSegDist(b2, a1, a2));
    return d;
}

// Clearance from one posed body to the nearest obstacle boundary, in metres.
//
// Measured from the *un-inflated* box, which is what a "stay at least N cm off
// the container" rule is about. The planner collides the inflated box, so it
// always keeps a strictly larger margin; the two differ by exactly the safety
// padding in PlannerParams.
inline double bodyClearance(const Pose& body, bool trailer,
                            const Obstacles& obs, const PlannerParams& P) {
    if (obs.empty()) return 1e18;

    OBB b = trailer ? trailerOBB(body, P) : tractorOBB(body, P);
    const double pad_len = trailer ? P.trailer_length_safety : P.vehicle_length_safety;
    const double pad_wid = trailer ? P.trailer_width_safety : P.vehicle_width_safety;
    b.front -= pad_len;
    b.rear -= pad_len;
    b.half_width -= pad_wid;

    Vec2 c[4];
    obbCorners(b, c);

    double mnx = c[0].x, mny = c[0].y, mxx = c[0].x, mxy = c[0].y;
    for (int i = 1; i < 4; ++i) {
        mnx = std::min(mnx, c[i].x); mny = std::min(mny, c[i].y);
        mxx = std::max(mxx, c[i].x); mxy = std::max(mxy, c[i].y);
    }

    double best = 1e18;
    for (size_t k = 0; k < obs.polys.size(); ++k) {
        const auto& bx = obs.box[k];
        const double dx = std::max(0.0, std::max(bx[0] - mxx, mnx - bx[2]));
        const double dy = std::max(0.0, std::max(bx[1] - mxy, mny - bx[3]));
        if (std::hypot(dx, dy) > best) continue;   // bbox gap already worse

        const std::vector<Vec2>& q = obs.polys[k];
        const size_t n = q.size();
        if (n < 3) continue;

        // A body inside an obstacle has zero clearance, not the distance out.
        for (int i = 0; i < 4; ++i)
            if (pointInPoly(c[i], q)) return 0.0;

        for (size_t j = 0; j < n; ++j) {
            const Vec2& e0 = q[j];
            const Vec2& e1 = q[(j + 1) % n];
            for (int i = 0; i < 4; ++i) {
                const double d = segSegDist(c[i], c[(i + 1) % 4], e0, e1);
                if (d < best) best = d;
            }
        }
    }
    return best;
}

// ---------------------------------------------------------------------------
// Distance field for the soft cost (never affects feasibility)
// ---------------------------------------------------------------------------
//
// The "keep away" term needs a proximity reading for every successor the
// search generates, and an exact body-to-polygon distance there costs a
// segment-segment test against every edge of every obstacle -- hundreds of
// millions of operations on a hard query. A chamfer distance transform over a
// coarse grid turns that into a few array reads.
//
// Being approximate is fine: this only scales a penalty, it never decides a
// collision. Accuracy beyond the soft threshold is irrelevant anyway -- cells
// that far away are all just "no penalty".
struct Esdf {
    double x0 = 0.0, y0 = 0.0, res = 1.0;
    int nx = 0, ny = 0;
    std::vector<float> d;   // distance in CELLS (multiply by res for metres)

    // Bilinear read. Nearest-cell sampling makes the penalty a staircase, and
    // the optimiser then treats the plateaus as noise instead of a gradient.
    double at(double x, double y) const {
        // Step 18 (T4). Counted BEFORE the guard so nEsdfAt is the true call
        // volume and nEsdfFar is the subset that read nothing -- the two are
        // only separable if both are on different sites. Inert without
        // /DFP_PROF, which is how the shipped DLL is built (build_dll.bat:51).
        FP_PROF_COUNT(nEsdfAt);
        if (d.empty() || nx < 2 || ny < 2) {
            FP_PROF_COUNT(nEsdfFar);
            return 1e18;   // no field -> no penalty
        }
        double fx = (x - x0) / res - 0.5;
        double fy = (y - y0) / res - 0.5;
        if (fx < 0.0) fx = 0.0;
        if (fy < 0.0) fy = 0.0;
        int i0 = (int)fx, j0 = (int)fy;
        if (i0 > nx - 2) i0 = nx - 2;
        if (j0 > ny - 2) j0 = ny - 2;
        const double u = fx - i0, v = fy - j0;
        const size_t r0 = (size_t)j0 * nx + i0, r1 = r0 + nx;
        const double a = d[r0], b = d[r0 + 1];
        const double c = d[r1], e = d[r1 + 1];
        return ((a * (1 - u) + b * u) * (1 - v) +
                (c * (1 - u) + e * u) * v) * res;
    }
};

inline Esdf buildEsdf(const Obstacles& obs, double xmin, double xmax,
                      double ymin, double ymax, double res, double cap) {
    Esdf f;
    f.res = (res > 1e-6) ? res : 1e-6;
    f.x0 = xmin;
    f.y0 = ymin;
    f.nx = (int)std::ceil((xmax - xmin) / f.res) + 1;
    f.ny = (int)std::ceil((ymax - ymin) / f.res) + 1;
    if (f.nx < 2 || f.ny < 2) return f;

    // Everything starts "far": the cap is the soft threshold in cell units, so
    // the transform never has to represent distances we would not penalise.
    const float capped = (float)(cap / f.res);
    f.d.assign((size_t)f.nx * f.ny, capped);

    // Seed from the polygon *outlines*, marking a cell every half resolution
    // step along each edge. Bounding boxes would be cheaper to rasterise but
    // are wrong for this data: a large or concave FE ring has a box covering
    // ground the ring does not occupy, every cell in that box would read as
    // "touching an obstacle", and the soft cost would then be tolled across
    // open yard -- a flat levy on every step, which the length heuristic
    // cannot see and which collapses the search. The outline is also exactly
    // the quantity wanted: distance to the nearest container face.
    //
    // Cost is the total edge length over half a cell -- a few thousand marks
    // for the whole yard, regardless of how much area the rings enclose.
    auto mark = [&](double x, double y) {
        const int i = (int)std::floor((x - f.x0) / f.res);
        const int j = (int)std::floor((y - f.y0) / f.res);
        if (i < 0 || j < 0 || i >= f.nx || j >= f.ny) return;
        f.d[(size_t)j * f.nx + i] = 0.0f;
    };
    for (const auto& q : obs.polys) {
        const size_t n = q.size();
        for (size_t j = 0; j < n; ++j) {
            const Vec2& a = q[j];
            const Vec2& b = q[(j + 1) % n];
            const double dx = b.x - a.x, dy = b.y - a.y;
            int steps = (int)std::ceil(std::hypot(dx, dy) / (f.res * 0.5));
            if (steps < 1) steps = 1;
            for (int s = 0; s <= steps; ++s) {
                const double t = (double)s / (double)steps;
                mark(a.x + dx * t, a.y + dy * t);
            }
        }
    }

    // Two-pass chamfer, 3x3 neighbourhood, (1, sqrt(2)) weights. ~2% anisotropic
    // error, which for a penalty weight is nothing.
    const float D1 = 1.0f, D2 = 1.41421356f;
    for (int j = 0; j < f.ny; ++j) {
        for (int i = 0; i < f.nx; ++i) {
            const size_t k = (size_t)j * f.nx + i;
            float v = f.d[k];
            if (i > 0)                  v = std::min(v, f.d[k - 1] + D1);
            if (j > 0)                  v = std::min(v, f.d[k - f.nx] + D1);
            if (i > 0 && j > 0)         v = std::min(v, f.d[k - f.nx - 1] + D2);
            if (i + 1 < f.nx && j > 0)  v = std::min(v, f.d[k - f.nx + 1] + D2);
            f.d[k] = v;
        }
    }
    for (int j = f.ny - 1; j >= 0; --j) {
        for (int i = f.nx - 1; i >= 0; --i) {
            const size_t k = (size_t)j * f.nx + i;
            float v = f.d[k];
            if (i + 1 < f.nx)                    v = std::min(v, f.d[k + 1] + D1);
            if (j + 1 < f.ny)                    v = std::min(v, f.d[k + f.nx] + D1);
            if (i + 1 < f.nx && j + 1 < f.ny)    v = std::min(v, f.d[k + f.nx + 1] + D2);
            if (i > 0 && j + 1 < f.ny)           v = std::min(v, f.d[k + f.nx - 1] + D2);
            f.d[k] = v;
        }
    }
    return f;
}

// Obstacle-aware lower bound on the length still to be driven, as a field over
// the search box seeded at the goal.
//
// dubinsHeuristic prices the *heading* a pose is stuck with but is blind to the
// FE -- it will hand back a straight line through a container -- so in a pocket
// like the LC endpoint it stays loose exactly where the search is working, and
// A* spreads over the whole pocket instead of committing to its entrance. This
// is the other half: the distance a *point* would have to travel through free
// space, which knows about the pocket and nothing about the rig.
//
// Taking max() of the two keeps both properties. Each is a lower bound on the
// true remaining cost (a point is smaller than the rig, so a point's path is no
// longer than the rig's; Dubins length is the obstacle-free optimum and every
// cost term the search adds is non-negative), and the max of two lower bounds
// is still a lower bound. That is what makes this safe where inflating f is
// not: the stop condition at the top of the search loop stays valid, so the
// answer stays optimal. Weighted A* is the cautionary tale -- see
// heuristic_weight.
//
// Every approximation is pushed in the safe (optimistic) direction:
//   * A cell is blocked only when its own centre is inside a ring. Cells that
//     straddle an edge stay free. A passage the rig can actually drive is wider
//     than the rig (2.8 m + 2 x 0.08 m of padding) and so always survives as a
//     free corridor here; what the raster may close is only something narrower
//     than ~2 cells, which the rig could not use anyway.
//   * Moves are charged res per step whichever way they go, so a diagonal step
//     costs res instead of res*sqrt(2). The field is therefore a Chebyshev-like
//     distance, up to 29% *below* the grid's real path length. Deliberate: it
//     buys an O(N) breadth-first pass and a queue of ints instead of a heap,
//     which matters in a 32-bit process, and the slack only ever loosens a
//     bound that the Dubins value dominates in open ground anyway.
//   * A query reads the SMALLEST of the four cells around the point and then
//     subtracts res * 2, covering the nearest-cell error (res*sqrt(2)/2) plus
//     whatever a continuous path gains by clipping a blocked corner.
// A cell the goal cannot be reached from -- or a field too big to allocate --
// reads as 0, i.e. the Dubins value alone: never an overestimate, and exactly
// the old behaviour.
struct ObstacleDist {
    double x0 = 0.0, y0 = 0.0, res = 1.0;
    int nx = 0, ny = 0;
    std::vector<float> d;   // metres; negative = no route found from here

    bool ok() const { return !d.empty(); }

    void cellOf(double x, double y, int& i, int& j) const {
        i = (int)std::floor((x - x0) / res);
        j = (int)std::floor((y - y0) / res);
        if (i < 0) i = 0; else if (i >= nx) i = nx - 1;
        if (j < 0) j = 0; else if (j >= ny) j = ny - 1;
    }

    double at(double x, double y) const { return at(x, y, res * 2.0); }

    // slackM is the query's deflation; see the struct comment. It is a
    // parameter only so a measurement can price the ceiling -- a smaller value
    // is NOT a safe setting, and the two lower-bound cases it protects are the
    // nearest-cell read (res*sqrt(2)/2) and a continuous path clipping a
    // blocked corner.
    double at(double x, double y, double slackM) const {
        if (d.empty() || nx < 2 || ny < 2) return 0.0;
        int i = (int)std::floor((x - x0) / res);
        int j = (int)std::floor((y - y0) / res);
        if (i > nx - 2) i = nx - 2;
        if (j > ny - 2) j = ny - 2;
        if (i < 0) i = 0;
        if (j < 0) j = 0;
        double best = 1e18;
        for (int dj = 0; dj < 2; ++dj)
            for (int di = 0; di < 2; ++di) {
                const float v = d[(size_t)(j + dj) * nx + i + di];
                if (v < 0.0f) continue;      // unreachable: does not vote
                if (v < best) best = v;
            }
        if (best > 1e17) return 0.0;
        return (best > slackM) ? (best - slackM) : 0.0;
    }
};

inline ObstacleDist buildObstacleDist(const Obstacles& obs, const Pose& goal,
                                      double xmin, double xmax,
                                      double ymin, double ymax, double res) {
    ObstacleDist f;
    f.res = (res > 1e-6) ? res : 1e-6;
    f.x0 = xmin;
    f.y0 = ymin;
    f.nx = (int)std::ceil((xmax - xmin) / f.res) + 1;
    f.ny = (int)std::ceil((ymax - ymin) / f.res) + 1;
    if (f.nx < 2 || f.ny < 2) return ObstacleDist();
    // 32-bit process, yard-sized box: a fine resolution over a big box is a
    // real way to fail the allocation. Falling back to an empty field means the
    // search runs exactly as it did before this existed.
    const double cells = (double)f.nx * (double)f.ny;
    if (cells > 6.0e6) return ObstacleDist();

    const size_t n = (size_t)f.nx * f.ny;
    std::vector<char> blocked(n, 0);

    // Rasterise ring interiors by scanline, not by testing every cell of every
    // ring's bbox: a big FE ring's bbox is most of the yard, and pointInPoly per
    // cell would be edges x cells. One row at a time costs the ring's edge count
    // per row instead, plus a fill of only the cells actually inside.
    std::vector<double> xs;
    for (size_t k = 0; k < obs.polys.size(); ++k) {
        const std::vector<Vec2>& q = obs.polys[k];
        const size_t m = q.size();
        if (m < 3) continue;
        double mny = q[0].y, mxy = q[0].y;
        for (size_t v = 1; v < m; ++v) {
            if (q[v].y < mny) mny = q[v].y;
            if (q[v].y > mxy) mxy = q[v].y;
        }
        int j0 = (int)std::floor((mny - f.y0) / f.res);
        int j1 = (int)std::floor((mxy - f.y0) / f.res);
        if (j0 < 0) j0 = 0;
        if (j1 > f.ny - 1) j1 = f.ny - 1;
        for (int j = j0; j <= j1; ++j) {
            const double y = f.y0 + (double)j * f.res;
            xs.clear();
            for (size_t v = 0; v < m; ++v) {
                const Vec2& a = q[v];
                const Vec2& b = q[(v + 1) % m];
                // Half-open crossing rule: a vertex on the row counts once.
                if ((a.y > y) == (b.y > y)) continue;
                const double t = (y - a.y) / (b.y - a.y);
                xs.push_back(a.x + (b.x - a.x) * t);
            }
            if (xs.size() < 2) continue;
            std::sort(xs.begin(), xs.end());
            for (size_t s = 0; s + 1 < xs.size(); s += 2) {
                // Cell centres strictly inside the span, so this marks exactly
                // "centre in the ring".
                int i0 = (int)std::ceil((xs[s] - f.x0) / f.res);
                int i1 = (int)std::floor((xs[s + 1] - f.x0) / f.res);
                if (i0 < 0) i0 = 0;
                if (i1 > f.nx - 1) i1 = f.nx - 1;
                for (int i = i0; i <= i1; ++i) blocked[(size_t)j * f.nx + i] = 1;
            }
        }
    }

    int gi = 0, gj = 0;
    f.cellOf(goal.x, goal.y, gi, gj);
    const size_t gk = (size_t)gj * f.nx + gi;
    if (blocked[gk]) return ObstacleDist();   // goal sealed in: no usable field

    // Breadth-first out of the goal cell. Uniform step cost is what makes this
    // a BFS; see the block comment for why that trade is taken.
    std::vector<float> d(n, -1.0f);
    std::vector<int> q;
    q.reserve(n);
    d[gk] = 0.0f;
    q.push_back((int)gk);
    size_t head = 0;
    const int DX[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    const int DY[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    while (head < q.size()) {
        const int c = q[head++];
        const int ci = c % f.nx, cj = c / f.nx;
        const float nd = d[c] + (float)f.res;
        for (int t = 0; t < 8; ++t) {
            const int ni = ci + DX[t], nj = cj + DY[t];
            if (ni < 0 || nj < 0 || ni >= f.nx || nj >= f.ny) continue;
            const size_t nk = (size_t)nj * f.nx + ni;
            if (blocked[nk] || d[nk] >= 0.0f) continue;
            d[nk] = nd;
            q.push_back((int)nk);
        }
    }
    f.d.swap(d);
    return f;
}


// ---------------------------------------------------------------------------
// Optional route corridor ("guide")
// ---------------------------------------------------------------------------
//
// A guide is a polyline the caller believes the manoeuvre should follow (the
// lane route from src lane, through the junction, to dst lane / bay).  It is NOT
// a path and it is NOT a safety constraint: collision, articulation, goal and
// cost are untouched.  It only says "do not search ground that is nowhere near
// this route", which is the one thing the map knows and the search currently
// throws away.
//
// mode 0 = off, 1 = prune the grid expansion, 2 = also prune the Dubins shot
// samples.  The start/goal free discs keep the search free at the ends, where
// the operator's pose is allowed to leave the lane (bay entry, lane offset).
struct Guide {
    std::vector<Vec2> pts;
    int    mode = 0;
    double half_width = 12.0;
    double start_free = 15.0;
    double goal_free = 25.0;
    // Per-query driving-shape overrides; <0 means "leave PlannerParams alone".
    double start_straight = -1.0;
    double goal_straight = -1.0;
    double turn_span = -1.0;
    double turn_radius = -1.0;
    // Guided queries use the WIDE analytic gate as their only pass.  The
    // narrow 10 m pass exists to keep the unguided answer bit-identical; with
    // a corridor the wide gate is the one that closes, and paying the narrow
    // 1.5M-expansion failure first costs more than it can save.
    int single_pass = 0;
    // When set, the guided query runs the two passes concurrently (the
    // narrow one still wins when it solves, so G1-class queries keep their
    // bit-identical path while the wide failure is off the critical path).
    int dual_pass = 0;
};

// Distance to the guide centreline, metres, on a 0.5 m grid over the query box.
// Built with the same chamfer transform as Esdf because a per-state segment
// distance would cost O(guide points) on every expansion; this is a bilinear
// read instead.
struct GuideField {
    double x0 = 0.0, y0 = 0.0, res = 0.5;
    int nx = 0, ny = 0;
    std::vector<float> d;   // in CELLS; multiply by res

    bool ok() const { return !d.empty() && nx >= 2 && ny >= 2; }

    double at(double x, double y) const {
        if (!ok()) return 1e18;
        double fx = (x - x0) / res - 0.5;
        double fy = (y - y0) / res - 0.5;
        if (fx < 0.0) fx = 0.0;
        if (fy < 0.0) fy = 0.0;
        int i0 = (int)fx, j0 = (int)fy;
        if (i0 > nx - 2) i0 = nx - 2;
        if (j0 > ny - 2) j0 = ny - 2;
        const double u = fx - i0, v = fy - j0;
        const size_t r0 = (size_t)j0 * nx + i0, r1 = r0 + nx;
        const double a = d[r0], b = d[r0 + 1];
        const double c = d[r1], e = d[r1 + 1];
        const double val = ((a * (1 - u) + b * u) * (1 - v) +
                            (c * (1 - u) + e * u) * v);
        if (val >= 1e8) return 1e18;
        return val * res;
    }
};

inline GuideField buildGuideField(const Guide& g,
                                  double xmin, double xmax,
                                  double ymin, double ymax) {
    GuideField f;
    if (g.mode <= 0 || g.pts.size() < 2) return f;
    f.res = 0.5;
    // THE FIELD ONLY HAS TO ANSWER QUESTIONS ABOUT THE BAND.
    //
    // It used to cover the whole yard. In a 1 km terminal that is (941/0.5) x
    // (973/0.5) = 3.7 M cells at 0.5 m, and the batch grows the box with the guide
    // extent and margins before calling this -- which crosses the 4 M guard below,
    // returns an EMPTY field, and makes guideAllows() allow everything. Guidance
    // then silently does nothing: the operator has a corridor on the map, the run
    // reports success, and the node count is bit-for-bit identical to a free
    // search. That is exactly the report we got (7926319 -> 7926319).
    //
    // So bound the field by the corridor itself, grown by the half width plus a
    // couple of cells. Points outside it are further from the corridor than
    // half_width, and the clamp in at() gives them the border distance, which is
    // larger than the band -- rejected, as intended.
    double gx0 = g.pts[0].x, gx1 = g.pts[0].x;
    double gy0 = g.pts[0].y, gy1 = g.pts[0].y;
    for (size_t k = 1; k < g.pts.size(); ++k) {
        if (g.pts[k].x < gx0) gx0 = g.pts[k].x;
        if (g.pts[k].x > gx1) gx1 = g.pts[k].x;
        if (g.pts[k].y < gy0) gy0 = g.pts[k].y;
        if (g.pts[k].y > gy1) gy1 = g.pts[k].y;
    }
    const double pad = g.half_width + 2.0 * f.res;
    gx0 -= pad; gx1 += pad; gy0 -= pad; gy1 += pad;
    if (gx0 < xmin) gx0 = xmin;
    if (gx1 > xmax) gx1 = xmax;
    if (gy0 < ymin) gy0 = ymin;
    if (gy1 > ymax) gy1 = ymax;
    if (gx1 - gx0 < f.res) gx1 = gx0 + f.res;
    if (gy1 - gy0 < f.res) gy1 = gy0 + f.res;
    f.x0 = gx0;
    f.y0 = gy0;
    for (;;) {
        f.nx = (int)std::ceil((gx1 - gx0) / f.res) + 1;
        f.ny = (int)std::ceil((gy1 - gy0) / f.res) + 1;
        if (f.nx < 2 || f.ny < 2) return GuideField();
        if ((double)f.nx * (double)f.ny <= 4.0e6) break;
        // A corridor longer than the whole yard could still exceed the guard;
        // coarsening the grid keeps guidance alive instead of switching it off.
        f.res *= 2.0;
        if (f.res > 8.0) return GuideField();
    }
    const double cells = (double)f.nx * (double)f.ny;
    if (cells > 4.0e6) return GuideField();   // 32-bit guard
    f.d.assign((size_t)f.nx * f.ny, 1e9f);

    auto mark = [&](double x, double y) {
        const int i = (int)std::floor((x - f.x0) / f.res);
        const int j = (int)std::floor((y - f.y0) / f.res);
        if (i < 0 || j < 0 || i >= f.nx || j >= f.ny) return;
        f.d[(size_t)j * f.nx + i] = 0.0f;
    };
    for (size_t k = 0; k + 1 < g.pts.size(); ++k) {
        const Vec2& a = g.pts[k];
        const Vec2& b = g.pts[k + 1];
        const double dx = b.x - a.x, dy = b.y - a.y;
        int steps = (int)std::ceil(std::hypot(dx, dy) / (f.res * 0.5));
        if (steps < 1) steps = 1;
        for (int t = 0; t <= steps; ++t) {
            const double u = (double)t / (double)steps;
            mark(a.x + dx * u, a.y + dy * u);
        }
    }

    const float D1 = 1.0f, D2 = 1.41421356f;
    for (int j = 0; j < f.ny; ++j) {
        for (int i = 0; i < f.nx; ++i) {
            const size_t k = (size_t)j * f.nx + i;
            float v = f.d[k];
            if (i > 0)                  v = std::min(v, f.d[k - 1] + D1);
            if (j > 0)                  v = std::min(v, f.d[k - f.nx] + D1);
            if (i > 0 && j > 0)         v = std::min(v, f.d[k - f.nx - 1] + D2);
            if (i + 1 < f.nx && j > 0)  v = std::min(v, f.d[k - f.nx + 1] + D2);
            f.d[k] = v;
        }
    }
    for (int j = f.ny - 1; j >= 0; --j) {
        for (int i = f.nx - 1; i >= 0; --i) {
            const size_t k = (size_t)j * f.nx + i;
            float v = f.d[k];
            if (i + 1 < f.nx)                  v = std::min(v, f.d[k + 1] + D1);
            if (j + 1 < f.ny)                  v = std::min(v, f.d[k + f.nx] + D1);
            if (i + 1 < f.nx && j + 1 < f.ny)  v = std::min(v, f.d[k + f.nx + 1] + D2);
            if (i > 0 && j + 1 < f.ny)         v = std::min(v, f.d[k + f.nx - 1] + D2);
            f.d[k] = v;
        }
    }
    return f;
}

inline bool guideAllows(const Guide& g, const GuideField& f,
                        double x, double y, const Pose& start, const Pose& goal) {
    if (g.mode <= 0 || !f.ok()) return true;
    double dx = x - start.x, dy = y - start.y;
    if (dx * dx + dy * dy <= g.start_free * g.start_free) return true;
    dx = x - goal.x; dy = y - goal.y;
    if (dx * dx + dy * dy <= g.goal_free * g.goal_free) return true;
    return f.at(x, y) <= g.half_width;
}

// Gap from the posed rig to the nearest obstacle, in real metres: the minimum
// distance from either body's corners to the nearest obstacle outline.
//
// Corners of the *un-inflated* body, so the number is the physical gap the
// user can see on the map -- clearance_soft then means what it says, and the
// same quantity bodyClearance reports for verification. (Measuring the
// inflated box, or sampling the centreline instead of the corners, makes the
// threshold bite somewhere other than where it claims.)
//
// Corners rather than every edge point: for a convex body the closest approach
// is at a corner in all but exactly parallel edge-to-edge cases, and a
// distance field cannot answer an edge-to-edge query anyway. Slight
// over-estimate in those parallel cases, which is the benign direction.
inline double rigFieldGap(const Pose& tractor, const Pose& trailer,
                          const Esdf& f, const PlannerParams& P) {
    double best = 1e18;
    for (int body = 0; body < 2; ++body) {
        OBB b = body ? trailerOBB(trailer, P) : tractorOBB(tractor, P);
        const double pad_l = body ? P.trailer_length_safety : P.vehicle_length_safety;
        const double pad_w = body ? P.trailer_width_safety : P.vehicle_width_safety;
        b.front -= pad_l;
        b.rear -= pad_l;
        b.half_width -= pad_w;

        Vec2 c[4];
        obbCorners(b, c);
        for (int i = 0; i < 4; ++i) {
            const double g = f.at(c[i].x, c[i].y);
            if (g < best) best = g;
        }
    }
    return best;
}

// ---------------------------------------------------------------------------
// Dubins (section 3.6) -- forward-only, six words
// ---------------------------------------------------------------------------

struct DubinsPath {
    int word = -1;      // 0 LSL, 1 RSR, 2 LSR, 3 RSL, 4 RLR, 5 LRL
    double t = 0, p = 0, q = 0;  // segment lengths (arcs in rad, line in units of R)
};

inline DubinsPath dubinsShortest(const Pose& s, const Pose& g, double R) {
    DubinsPath best;
    double dx = g.x - s.x, dy = g.y - s.y;
    const double D = std::sqrt(dx * dx + dy * dy);
    const double theta = (D < 1e-12) ? 0.0 : std::atan2(dy, dx);
    const double d = D / R;
    const double alpha = normAngle(s.theta - theta);
    const double beta = normAngle(g.theta - theta);
    const double sa = std::sin(alpha), sb = std::sin(beta);
    const double ca = std::cos(alpha), cb = std::cos(beta);
    const double cab = std::cos(alpha - beta);

    // The two tight-turn words (RLR, LRL) share one expression and one
    // feasibility test, and the shipped order evaluated phi = atan2(...) before
    // that test and discarded it when the test failed -- which it does beyond
    // about 3.74*R, where (6 - d*d)/8 alone is already below -1. Hoisting both
    // out of the loop removes two atan2 calls per evaluation on all but the last
    // few metres of the approach (measured 1.12x on the heuristic; 8.7% of pose
    // pairs past 30 m can use the tight turns at all, against 81.8% inside it).
    // No floating-point operand changes, and the words are still tried in the
    // order 4 then 5, so a tie on `total < bestLen` still resolves to the same
    // word.
    const double tightT = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0;
    const bool tightOk = std::fabs(tightT) <= 1.0;

    double bestLen = 1e18;
    for (int w = 0; w < 6; ++w) {
        double t = 0, p = 0, q = 0;
        bool ok = false;
        if (w == 0) {                       // LSL
            const double tmp0 = d + sa - sb;
            const double p_sq = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sa - sb);
            if (p_sq >= 0.0) {
                const double tmp1 = std::atan2(cb - ca, tmp0);
                t = mod2pi(-alpha + tmp1);
                p = std::sqrt(p_sq);
                q = mod2pi(beta - tmp1);
                ok = true;
            }
        } else if (w == 1) {                // RSR
            const double tmp0 = d - sa + sb;
            const double p_sq = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sb - sa);
            if (p_sq >= 0.0) {
                const double tmp1 = std::atan2(ca - cb, tmp0);
                t = mod2pi(alpha - tmp1);
                p = std::sqrt(p_sq);
                q = mod2pi(-beta + tmp1);
                ok = true;
            }
        } else if (w == 2) {                // LSR
            const double p_sq = -2.0 + d * d + 2.0 * cab + 2.0 * d * (sa + sb);
            if (p_sq >= 0.0) {
                p = std::sqrt(p_sq);
                const double tmp0 = std::atan2(-ca - cb, d + sa + sb) - std::atan2(-2.0, p);
                t = mod2pi(-alpha + tmp0);
                q = mod2pi(-mod2pi(beta) + tmp0);
                ok = true;
            }
        } else if (w == 3) {                // RSL
            const double p_sq = -2.0 + d * d + 2.0 * cab - 2.0 * d * (sa + sb);
            if (p_sq >= 0.0) {
                p = std::sqrt(p_sq);
                const double tmp0 = std::atan2(ca + cb, d - sa - sb) - std::atan2(2.0, p);
                t = mod2pi(alpha - tmp0);
                q = mod2pi(beta - tmp0);
                ok = true;
            }
        } else if (w == 4) {                // RLR
            if (tightOk) {
                const double phi = std::atan2(ca - cb, d - sa + sb);
                p = mod2pi(2.0 * PI - std::acos(tightT));
                t = mod2pi(alpha - phi + mod2pi(p * 0.5));
                q = mod2pi(alpha - beta - t + mod2pi(p));
                ok = true;
            }
        } else {                            // LRL
            if (tightOk) {
                const double phi = std::atan2(ca - cb, d + sa - sb);
                p = mod2pi(2.0 * PI - std::acos(tightT));
                t = mod2pi(-alpha + phi + mod2pi(p * 0.5));
                q = mod2pi(beta - alpha - t + mod2pi(p));
                ok = true;
            }
        }
        if (!ok) continue;
        const double total = t + p + q;
        if (total < bestLen) {
            bestLen = total;
            best.word = w; best.t = t; best.p = p; best.q = q;
        }
    }
    return best;
}

// Sample a Dubins path into world poses (start pose included as element 0).
inline bool dubinsSample(const Pose& s, const Pose& g, double R,
                         const DubinsPath& dp, double worldStep,
                         std::vector<Pose>& out) {
    if (dp.word < 0) return false;

    // Segment letters for each word.
    static const char* WORDS[6] = {"LSL", "RSR", "LSR", "RSL", "RLR", "LRL"};
    const char* w = WORDS[dp.word];
    const double lens[3] = { dp.t, dp.p, dp.q };

    // Normalised coordinate frame: start at origin heading alpha, goal at (d,0).
    const double dx = g.x - s.x, dy = g.y - s.y;
    const double D = std::sqrt(dx * dx + dy * dy);
    const double theta = (D < 1e-12) ? 0.0 : std::atan2(dy, dx);
    const double alpha = normAngle(s.theta - theta);

    struct NP { double x, y, th; };
    std::vector<NP> pts;
    pts.reserve(256);
    NP cur = {0.0, 0.0, alpha};
    pts.push_back(cur);

    const double unitStep = worldStep / R;   // sample spacing in normalised units

    for (int seg = 0; seg < 3; ++seg) {
        const double len = lens[seg];
        if (len <= 1e-12) continue;
        int steps = (int)std::ceil(len / unitStep);
        if (steps < 1) steps = 1;
        if (steps > 4096) steps = 4096;
        const double dstep = len / steps;

        if (w[seg] == 'S') {
            for (int i = 0; i < steps; ++i) {
                cur.x += dstep * std::cos(cur.th);
                cur.y += dstep * std::sin(cur.th);
                pts.push_back(cur);
            }
        } else {
            const double dir = (w[seg] == 'L') ? 1.0 : -1.0;
            for (int i = 0; i < steps; ++i) {
                const double cx = cur.x + dir * (-std::sin(cur.th));
                const double cy = cur.y + dir * (std::cos(cur.th));
                const double dth = dir * dstep;
                const double vx = cur.x - cx, vy = cur.y - cy;
                const double ct = std::cos(dth), st = std::sin(dth);
                cur.x = cx + vx * ct - vy * st;
                cur.y = cy + vx * st + vy * ct;
                cur.th = cur.th + dth;
                pts.push_back(cur);
            }
        }
    }

    const double ct = std::cos(theta), st = std::sin(theta);
    out.clear();
    out.reserve(pts.size());
    for (const auto& np : pts) {
        Pose wp;
        wp.x = s.x + (np.x * ct - np.y * st) * R;
        wp.y = s.y + (np.x * st + np.y * ct) * R;
        wp.theta = normAngle(np.th + theta);
        out.push_back(wp);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Hybrid A* (section 3.5)
// ---------------------------------------------------------------------------

struct PlanResult {
    // 0 ok, 1 start collision, 2 goal collision, 3 proven no path (see note),
    // 4 invalid parameters (bridge), 5 no path found *within the budget*,
    // 6 the supplied start trailer heading puts the rig past its fold limit.
    //
    // 6 is deliberately not 1. The start is not necessarily anywhere near an
    // obstacle -- it is a pose the rig cannot be folded into, which is a
    // property of the input the user drew, and the remedy is to redraw the
    // trailer line rather than to move the rig off the FE.
    //
    // 3 and 5 both mean "no path was returned", and for a long time they were
    // the same code. They are not the same answer. A 3 is a result: the
    // reachable set was exhausted, so no forward-only path exists at this
    // geometry and the caller should change the yard. A 5 is the absence of a
    // result: the search ran out of its expansion budget with the goal still
    // unvisited, and a larger budget or a looser tolerance might succeed. A
    // caller that cannot tell them apart cannot say which to do.
    int code = 3;
    int expanded = 0;                   // search nodes popped (diagnostics)
    int generated = 0;                  // search nodes created (diagnostics)
    int trailer_rejects = 0;            // rejections caused by the trailer OBB alone
    //: branches refused by start_straight / goal_straight. Zero here while
    //: those are set means the constraint never met a node it could apply to,
    //: which is the difference between "it did nothing" and "it did nothing
    //: useful" -- two answers that look identical from the outside.
    long long straight_blocked = 0;
    //: true when the driving-shape constraints were active for this search, so
    //: a "no path" answer is not the proof code 3 claims. See the tail of
    //: planForwardOnce.
    bool shape_constrained = false;
    //: the straight run the automatic turn point actually chose, in metres. A
    //: rule that silently picks 30 m when the operator drew the turn at 65
    //: looks exactly like a rule that picked 65 and a search that ignored it,
    //: and this is the only number that tells those apart.
    double straight_run = -1.0;
    double best_dist = 0.0;             // closest approach to the goal (diagnostics)
    //: where that closest approach happened; see bestPose in planForwardOnce
    Pose best_pose;
    // Step R4': the anytime budget stopped this search (see
    // PlannerParams::anytime_expansions). It says nothing about whether the
    // path is valid -- it is, that is the whole contract -- only that the
    // search stopped while it could still have improved on it. A caller that
    // wants the un-truncated answer must re-run with the budget off, and a
    // caller that wants to know whether two configurations agree must compare
    // this flag before comparing the paths.
    bool anytime_stop = false;
    // The search's own cost of the returned path (g + analytic tail), in the
    // units the planner minimises -- not metres. The two differ wherever
    // steering penalties apply, and reporting only the metres hides that.
    double cost = 0.0;
    std::vector<Pose> path;             // tractor poses
    std::vector<std::array<Vec2, 4>> vehicle;
    std::vector<std::array<Vec2, 4>> trailer;
};

struct Node {
    Pose tractor;
    Pose trailer;
    double g = 0.0;
    //: The FRONT-group steering angle this node arrived holding. On an arc that
    //: is delta; on a crab step it is the crab angle. The rear group is -delta
    //: on an arc and +delta on a crab, which is why `crab` has to be kept as
    //: well: 14 deg of front steer means opposite things in the two modes.
    double delta = 0.0;
    //: metres travelled from the start along the path, NOT g: g also carries
    //: the steering, clearance and articulation penalties, and the straight
    //: lead-in has to be measured in ground covered.
    double dist = 0.0;
    //: True when this node was reached by a crab step (flatbed only). Defaults
    //: false so every other model is bit-identical to the old struct.
    bool crab = false;
    int parent = -1;
};

inline long long gridKey(const Pose& p, const PlannerParams& P) {
    const long long ix = (long long)std::floor(p.x / P.closed_xy_res) & 0x1FFFFFLL;
    const long long iy = (long long)std::floor(p.y / P.closed_xy_res) & 0x1FFFFFLL;
    const long long it = (long long)std::floor(normAngle(p.theta) / P.closed_phi_res) & 0x1FFFFFLL;
    return (ix << 42) | (iy << 21) | it;
}

// ---------------------------------------------------------------------------
// FlatMap -- the closed set, as open-addressed parallel arrays
// ---------------------------------------------------------------------------
//
// The closed set has exactly three uses: seed the start, compare a popped
// node's g against the stored best, and insert-or-improve a successor. There is
// no erase and no iteration -- the "deletion" a closed set normally needs is
// here just a stale-g comparison that skips the node and leaves the entry in
// place. That is the one shape open addressing is unambiguously better at, so
// the map is two parallel arrays probed linearly instead of a node-per-entry
// hash table.
//
// Why (step 7's profile, /DFP_PROF, same binary): bestG was the second-largest
// term after collision, 8.53 s / 1.79M ops on the LC endpoint (738 ns per op)
// and 1.66 s on the production query. Those 738 ns are a hash plus a pointer
// chase through a malloc'd node, repeatable neither in cache nor in the
// predictor. It also costs memory: 8 B key + 8 B value + a next pointer +
// allocator overhead per entry, against 8 B + 8 B per slot here.
//
// Sentinel safety: gridKey returns three 21-bit fields OR'd into bits 0..62,
// so bit 63 is always 0 and the key is never negative -- -1 (all ones) is
// therefore not a legal key and can mark an empty slot. Full-key comparison on
// every probe (keys[i] == k) means a hash collision costs a probe, never a
// wrong answer.
//
// The mix step is not decoration: gridKey's low 21 bits are the heading index,
// and a heading grid over 2*pi at this resolution has only a few hundred
// distinct values. Without a finalizer, `key & mask` is dominated by theta at
// any capacity small enough to matter, and every heading bucket piles into the
// same slot.
struct FlatMap {
    static constexpr long long EMPTY = -1;

    std::vector<long long> keys;   // EMPTY where free
    std::vector<double> vals;      // parallel to keys
    size_t mask = 0;               // capacity - 1, capacity a power of two
    size_t count = 0;

    // splitmix64 finalizer. See the note above on why the raw key is unusable.
    static size_t mix(long long k) {
        unsigned long long x = (unsigned long long)k;
        x ^= x >> 33;
        x *= 0xff51afd7ed558ccdULL;
        x ^= x >> 33;
        return (size_t)x;
    }

    // Rebuild at a new power-of-two capacity. Steals the old arrays first
    // (swap, not copy) and re-probes each live entry into the new table.
    void rehashTo(size_t cap) {
        FP_PROF_BEGIN(rh);
        std::vector<long long> ok; ok.swap(keys);
        std::vector<double> ov;    ov.swap(vals);
        keys.assign(cap, EMPTY);
        vals.assign(cap, 0.0);
        mask = cap - 1;
        count = 0;
        for (size_t j = 0; j < ok.size(); ++j) {
            if (ok[j] == EMPTY) continue;
            size_t i = mix(ok[j]) & mask;
            while (keys[i] != EMPTY) i = (i + 1) & mask;
            keys[i] = ok[j];
            vals[i] = ov[j];
            ++count;
        }
#ifdef FP_PROF
        // Step 17: this rebuild's probes have always been *inside* the `map`
        // timer but *outside* `nMap`, so the reported ns-per-op silently
        // averaged a whole table rebuild into a plain lookup. Counting them is
        // what lets the two be told apart. Guarded, so with the macro off this
        // method compiles byte-identical to what the shipped DLL gets.
        ++::fp::g_prof().nRehash;
        ::fp::g_prof().nReprobe += (long long)count;
        FP_PROF_END(rehash, rh);
#endif
    }

    // Size the table for `entries` live keys at a ~2/3 load factor. Mirrors the
    // reserve(65536) the unordered_map did, so the growth schedule -- and with
    // it the amount of rehashing -- is recognisably the same as before.
    void reserve(size_t entries) {
        size_t want = entries + entries / 2;
        size_t cap = 16;
        while (cap < want) cap <<= 1;
        if (cap > keys.size()) rehashTo(cap);
    }

    // nullptr when absent. The returned pointer stays valid until the next
    // set() that grows the table -- so read it before calling set().
    double* find(long long k) {
        if (keys.empty()) return nullptr;
        size_t i = mix(k) & mask;
        for (;;) {
            if (keys[i] == k) return &vals[i];
            if (keys[i] == EMPTY) return nullptr;
            i = (i + 1) & mask;
        }
    }

    void set(long long k, double v) {
        if (keys.empty()) rehashTo(16);
        size_t i = mix(k) & mask;
        while (keys[i] != EMPTY && keys[i] != k) i = (i + 1) & mask;
        if (keys[i] == k) { vals[i] = v; return; }   // overwrite: no growth
        const size_t cap = mask + 1;
        if (count + 1 > cap - cap / 3) {             // 2/3 load, integer-exact
            rehashTo(cap * 2);
            i = mix(k) & mask;
            while (keys[i] != EMPTY) i = (i + 1) & mask;
        }
        keys[i] = k;
        vals[i] = v;
        ++count;
    }
};

// Straight-line distance to the goal *position*. Kept for the goal test and
// for the Dubins-shot acceptance test, both of which are about position, not
// about the cost of a pose-limited manoeuvre.
inline double heuristic(const Pose& a, const Pose& b) {
    const double dx = a.x - b.x, dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

// Obstacle-free Dubins distance -- the length of the shortest forward,
// curvature-limited path joining the two *poses*.
//
// This is what prices the open list. Straight-line distance is admissible but
// very weak for a car with R_min ~ 7.6 m: it ignores that a mismatched heading
// cannot be fixed without an arc, so A* happily expands every state whose
// straight-line f looks promising and the search stays open long after the
// geometry is decided. That is what made a four-container crossroads exhaust
// the 1M expansion budget and report "no path" with a wide detour available.
// Dubins length collapses that, because a state pointing the wrong way is
// priced for the arc it will really need.
//
// Still admissible: any real path is forward and curvature-limited, so it is
// at least as long as the obstacle-free optimum, and every other cost term the
// search adds is non-negative.
//
// tol_deflate compensates for the goal test being a tolerance, not an equality:
// a pose within pos_tol/ang_tol already counts as arrived, so its true
// remaining cost can be that much less than the exact-pose Dubins length.
// Without it the heuristic could overestimate near the goal and the
// "no open node can still beat the incumbent" break would fire early.
inline double dubinsHeuristic(const Pose& a, const Pose& b, double R,
                              double tol_deflate) {
    const DubinsPath dp = dubinsShortest(a, b, R);
    // Step 18 (T3): what the ~0.5 us this function costs is being asked to do.
    // Counters, not nowSec() calls -- see the field comment in Prof.
    // `dubinsHeuristic` has exactly one non-test call site (:1930, inside hOf),
    // so these counts describe the search, not a probe.
    //
    // The control flow is left exactly as it was, including the `len > tol`
    // test being written as the positive branch: flipping it to `len <= tol`
    // would send NaN down the other path (both comparisons are false for NaN),
    // and `len` can be inf, so "equivalent" is not a thing to assume here.
    if (dp.word < 0) {
        FP_PROF_COUNT(nHeurFallback);
        return heuristic(a, b);   // no word: fall back, stays safe
    }
    FP_PROF_COUNT(nHeurWord[dp.word]);
    const double len = (dp.t + dp.p + dp.q) * R;
    if (len > tol_deflate) return len - tol_deflate;
    FP_PROF_COUNT(nHeurClamp);
    return 0.0;
}

// Steering penalty of a Dubins word, charged on exactly the footing the grid
// uses: steer_pen per unit of |steer| per step, and steer_change_pen per unit
// of |delta| change between consecutive segments.
//
// This exists because an analytic tail that skips these is not a shortcut, it
// is a subsidy. The grid pays them over every metre it builds, so pricing a
// tail on length alone makes a long detour ending in an arc look cheaper than
// a short path that has to turn -- measured on the FE yard, a 148 m loop
// (38 m of grid + a 110 m tail) scored 218 while the 43 m S-curve scored 226,
// purely because the loop's 110 m of arc was free. Charging the tail its real
// steering cost removes the asymmetry and the search picks the short path.
//
// delta0 is the steering the vehicle arrives with, so the first segment's
// entry transient is charged too. crab0 says the arrival was a crab step: the
// first tail segment then also crosses a mode boundary, and on a flatbed the
// rear group swings from +delta0 to -delta, which must be paid for like any
// other switch (see the expansion-loop cost block).
inline double dubinsSteerCost(const DubinsPath& dp, double delta0,
                              const PlannerParams& P, double R,
                              bool crab0 = false) {
    if (dp.word < 0) return 0.0;
    static const char* WORDS[6] = { "LSL", "RSR", "LSR", "RSL", "RLR", "LRL" };
    const char* w = WORDS[dp.word];
    const double segLen[3] = { dp.t * R, dp.p * R, dp.q * R };   // metres

    double cost = 0.0;
    double prevDelta = delta0;
    bool prevCrab = crab0;
    for (int i = 0; i < 3; ++i) {
        const double delta = (w[i] == 'L') ?  P.max_steer
                           : (w[i] == 'R') ? -P.max_steer
                                           : 0.0;
        // Same per-step charge the grid applies over the same distance.
        const double steps = segLen[i] / P.step_size;
        cost += P.steer_pen * std::fabs(delta) * steps;
        // Entry transient. For the first segment prevDelta is the steering the
        // vehicle arrives with, so a tail that begins on the lock the vehicle
        // is already on pays nothing and one that starts turning does not.
        double change = std::fabs(delta - prevDelta);
        if (P.flatbed() && prevCrab) {
            // Leaving a crab step for an arc/straight: front group alpha -> delta,
            // rear group +alpha -> -delta, plus the stop itself.
            change += std::fabs(-delta - delta0) + P.mode_switch_pen;
        }
        cost += P.steer_change_pen * change;
        prevDelta = delta;
        prevCrab = false;
    }
    return cost;
}

// Check a posed tractor+trailer pair at the goal (trailer assumed aligned).
//
//: how much room the automatic turn point insists on, in metres per side.
//:
//: "The line does not collide" is not the same as "you can see your way
//: through". With no margin the rule picks the first point where the rig's
//: diagonal footprint merely grazes the far corner of the yard -- measured at
//: 34 m on the operator's group, where the tractor's rear corner clears the
//: corner of yard B by 0.3 m in x -- and the answer is a long diagonal again,
//: which is the behaviour the whole rule exists to remove. A driver waits until
//: the way through is obviously open. 2 m per side puts that same turn at
//: 61 m, against the 65.8 m the operator drew by hand.
constexpr double kAutoTurnMargin = 2.0;

// Can the whole rig drive from `from` to `to` in a straight line, with margin?
//
// This is what decides where a driver turns off an aisle, and it is one
// sentence: you turn at the first place from which the destination can be
// reached without anything in the way. It needs no lane network and no turn
// markers -- only the obstacles, which the planner already has.
//
// Measured on the operator's own group, start (525.8, 330.2) heading west and
// goal (419.9, 239.7): walking west, the line to the goal stops clipping the
// north-west corner of yard B (x >= 470, y <= 300) at x ~ 456. They drew the
// turn by hand at exactly that point and could not say why -- this is why, and
// it is arithmetic: the line's height at x = 470 must clear 300 with room to
// spare.
//
// The trailer is taken as tracking the bearing, which is the steady state of a
// straight run. The first metre of the run is really still the turn, so this
// stays slightly optimistic there; the search's own collision test is what
// actually decides, and this only chooses where to allow the turn.
inline bool straightRunClear(const Obstacles& obs, const PlannerParams& P,
                             const Pose& from, const Pose& to) {
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double len = std::hypot(dx, dy);
    if (len < 1e-9) return true;
    PlannerParams fat = P;
    fat.vehicle_width_safety = P.vehicle_width_safety + kAutoTurnMargin;
    fat.vehicle_length_safety = P.vehicle_length_safety + kAutoTurnMargin;
    const double th = std::atan2(dy, dx);
    const int n = (int)std::ceil(len / 0.5) + 1;
    for (int i = 0; i <= n; ++i) {
        const double t = (double)i / (double)n;
        Pose p;
        p.x = from.x + dx * t;
        p.y = from.y + dy * t;
        p.theta = th;
        if (poseCollides(p, trailerAligned(p, fat), obs, fat)) return false;
    }
    return true;
}

// The single-arc turn: straight, ONE arc, straight.
//
// This is the shape a dedicated turning lane has, and it is what "go straight,
// turn, straighten, go straight" means literally -- one arc, no second
// correction. The arc radius R must be tangent to the line the vehicle leaves
// on AND the line it arrives on, so its centre is the intersection of the two
// lines offset by R; the turn starts at the foot of the perpendicular on the
// start line. For start (525.8, 330.2) heading west and goal (419.9, 239.7)
// heading south that is R = wheel_base/tan(max_steer) = 7.612 m, turn point
// (427.51, 330.20) -- 98.29 m out -- an 11.96 m arc, and an exit at
// (419.90, 322.59), already on the goal's own lane.
//
// Why it is wanted: a path that aims at the goal's POSITION leaves the turn on
// the bearing to the goal (-132.8 deg here) and then has to turn AGAIN near the
// goal to match its heading. That is the "straight, turn, straight, turn,
// straighten" the operator objected to, and no amount of tuning removes it --
// the second turn is the heading mismatch, not a cost the search chose.
//
// Returns false when no tangent arc exists for this pair of headings (parallel
// headings), or when the arc's own geometry puts the turn behind the start or
// the exit ahead of the goal, or when the path hits an obstacle. The caller
// falls back to the visibility rule.
inline bool tangentArcTurn(const Pose& start, const Pose& goal,
                           const Obstacles& obs, const PlannerParams& P,
                           double& outStraight, double& outSpan) {
    // The tightest turn the rig can make is only the DEFAULT. Comparing the
    // plan against what an operator would actually drive came down to radius,
    // not route: a minimum-radius arc reads as a corner, a larger one reads as
    // the arc of a turning lane. Larger is always drivable -- it is less steer,
    // not more -- and it moves the turn EARLIER, because the tangent point is
    // the goal's own line offset by R.
    const double minR = P.wheel_base / std::tan(P.max_steer);
    const double R = (P.turn_radius > minR) ? P.turn_radius : minR;
    if (!(R > 1e-6)) return false;
    const double ths = start.theta, thg = goal.theta;
    const double ux = std::cos(ths), uy = std::sin(ths);
    const double vx = std::cos(thg), vy = std::sin(thg);
    const double crs = ux * vy - uy * vx;
    if (std::fabs(crs) < 1e-9) return false;          // parallel headings
    const double dth = normAngle(thg - ths);

    for (int k = 0; k < 2; ++k) {
        const double sig = (k == 0) ? 1.0 : -1.0;     // +1 left, -1 right
        if ((sig > 0.0 && dth < 1e-6) || (sig < 0.0 && dth > -1e-6)) continue;
        // Centre lines: each base line pushed R to the side the rig turns to.
        const double nsx = -std::sin(ths) * sig, nsy = std::cos(ths) * sig;
        const double ngx = -std::sin(thg) * sig, ngy = std::cos(thg) * sig;
        const double Ax = start.x + R * nsx, Ay = start.y + R * nsy;
        const double Bx = goal.x + R * ngx, By = goal.y + R * ngy;
        const double dx = Bx - Ax, dy = By - Ay;
        const double t = (dx * vy - dy * vx) / crs;   // turn point, along ths
        const double s = (dx * uy - dy * ux) / crs;   // exit, along thg (-ve = before the goal)
        if (t < 0.0 || s > 0.0) continue;

        // Both straights and the arc itself must be drivable.
        const double Tx = start.x + t * ux, Ty = start.y + t * uy;
        const double Ex = goal.x + s * vx, Ey = goal.y + s * vy;
        Pose tPose, ePose;
        tPose.x = Tx; tPose.y = Ty; tPose.theta = ths;
        ePose.x = Ex; ePose.y = Ey; ePose.theta = thg;
        if (!straightRunClear(obs, P, start, tPose)) continue;
        if (!straightRunClear(obs, P, ePose, goal)) continue;

        // Arc about the centre, which sits R to the side the rig turns to. The
        // point on the circle starts 90 deg off the heading on that same side
        // and sweeps with the heading, so i = 0 is the turn point and i = n is
        // the exit -- checked at i = 0 and i = n by the two straight runs.
        const double ccx = Tx + R * nsx, ccy = Ty + R * nsy;
        const double phi0 = ths + (sig > 0.0 ? -fp::PI / 2.0 : fp::PI / 2.0);
        const int n = (int)std::ceil(R * std::fabs(dth) / 0.25) + 1;
        bool clear = true;
        for (int i = 1; i < n; ++i) {
            const double a = dth * (double)i / (double)n;
            const double phi = phi0 + (sig > 0.0 ? a : -a);
            Pose p;
            p.x = ccx + R * std::cos(phi);
            p.y = ccy + R * std::sin(phi);
            p.theta = normAngle(ths + a);
            if (poseCollides(p, trailerAligned(p, P), obs, P)) { clear = false; break; }
        }
        if (!clear) continue;

        outStraight = t;
        outSpan = R * std::fabs(dth) + 1.0;           // a metre of slack
        return true;
    }
    return false;
}

// One search. planForward (below) is the entry point callers use; this is the
// body it calls, split out so the retry pass can run it twice without a second
// copy of a 400-line function.
inline PlanResult planForwardOnce(const Pose& start, const Pose& goal,
                                  const Obstacles& obs, const PlannerParams& P,
                                  double xmin, double xmax,
                                  double ymin, double ymax,
                                  const std::atomic<bool>* cancel = nullptr,
                                  const Guide* guide = nullptr,
                                  const GuideField* gfield = nullptr) {
    PlanResult res;

    // The trailer's start heading is the caller's if they supplied one,
    // otherwise it is assumed in line with the tractor (see
    // start_trailer_phi). The goal trailer stays aligned either way.
    const Pose sTrailer = std::isnan(P.start_trailer_phi)
        ? trailerAligned(start, P)
        : trailerAtHeading(start, P.start_trailer_phi, P);
    const Pose gTrailer = trailerAligned(goal, P);

    // Route corridor, when the caller supplied one. It only restricts where the
    // search may walk; collision/articulation/goal/cost below are unchanged.
    const bool guideActive = (guide != nullptr && guide->mode > 0 &&
                              gfield != nullptr && gfield->ok());

    // A start the rig cannot fold itself into is bad input, not a planning
    // failure, so it gets its own code rather than being reported as a
    // collision: the sketch may be perfectly clear of the FE and still be a
    // pose no driver could hold. Only reachable when a trailer heading was
    // supplied -- with the aligned default the fold is zero by construction.
    if (articulationAngle(start, sTrailer) >
        P.max_articulation - P.articulation_margin) {
        res.code = 6;
        return res;
    }

    if (poseCollides(start, sTrailer, obs, P)) { res.code = 1; return res; }
    if (poseCollides(goal, gTrailer, obs, P)) { res.code = 2; return res; }

    const double R = P.rMin();
    const double dm = P.max_steer;
    const double deltas[5] = { -dm, -dm * 0.5, 0.0, dm * 0.5, dm };
    // Crag travel fractions for the flatbed IGV (model 2): quarter and full crab,
    // both ways. Declared unconditionally so the expansion loop has one shape and
    // nCrab == 0 keeps models 0 and 1 bit-identical.
    const double kCrabScale[4] = { -1.0, -0.5, 0.5, 1.0 };
    const int nSteer = 5;
    const int nCrab = P.flatbed() ? 4 : 0;

    // Heuristic deflation for the tolerant goal test (see dubinsHeuristic).
    const double hDeflate = P.pos_tol + R * P.ang_tol;

    // Soft keep-away cost. Off when there is nothing to avoid, so the
    // obstacle-free case pays nothing at all for it.
    const bool useSoft = (P.clearance_pen > 0.0 && P.clearance_soft > 0.0 &&
                          !obs.empty());
    // The field is capped so cells beyond the soft threshold need not be
    // represented precisely -- they all mean "no penalty" either way. The
    // margin keeps interpolated values comfortably clear of the threshold
    // rather than sitting exactly on it.
    const double esdfCap = P.clearance_soft + 2.0;
    FP_PROF_BEGIN(esdf);
    const Esdf esdf = useSoft
        ? buildEsdf(obs, xmin, xmax, ymin, ymax, P.esdf_res, esdfCap)
        : Esdf();
    FP_PROF_END(esdf, esdf);

    // Obstacle-aware cost-to-go, seeded at the goal (see ObstacleDist). Built
    // once per plan, independent of the start pose, and off unless asked for.
    FP_PROF_BEGIN(odistbuild);
    const ObstacleDist odist = (P.h_obstacle && !obs.empty())
        ? buildObstacleDist(obs, goal, xmin, xmax, ymin, ymax, P.h_obstacle_res)
        : ObstacleDist();
    FP_PROF_END(odist, odistbuild);

    // The heuristic the search actually uses: the Dubins value, tightened by
    // the obstacle-aware field wherever that field knows more. Both are lower
    // bounds, so the max is one too and the stop condition below stays valid.
    // The trailer's own Dubins distance is a SECOND admissible lower bound, and
    // the max of two admissible bounds is admissible -- the same construction
    // h_obstacle already uses, for the same reason.
    //
    // Why it is wanted: the shipped heuristic prices only the TRACTOR, but the
    // goal acceptance requires the whole rig parked. A node whose tractor is
    // nearly at the goal while its trailer is still folded is nowhere near done,
    // and the tractor-only bound says it almost is -- which is the 90 degree
    // yard manoeuvre exactly. The trailer is towed, so its curvature is bounded,
    // and its path is at least the Dubins distance from where it is to where it
    // must end up.
    //
    // MODEL 2 CAVEAT (crab). The admissibility argument above is "any real path
    // is forward and curvature-limited". A crab step breaks the second half:
    // 10 m forward + 5 m left is a ~13 m Dubins path but an 11.2 m crab line.
    // So for the flatbed this bound can overestimate, and the optimality break
    // (open.top().f >= bestSolutionCost) may settle on a valid path that is not
    // the cheapest one. It cannot settle on an INVALID one -- collision, goal,
    // mode cost and the 28 deg crab limit are all still checked. An admissible
    // replacement would be the straight-line distance, which is far weaker and
    // would cost every flatbed query far more expansions; the trade is recorded
    // here rather than hidden.
    const Pose gTrailerH = trailerAligned(goal, P);
    auto hOf = [&](const Pose& p, const Pose& pTrailer) -> double {
        double h = dubinsHeuristic(p, goal, R, hDeflate);
        if (P.h_trailer) {
            const double ht = dubinsHeuristic(pTrailer, gTrailerH, R, hDeflate);
            if (ht > h) h = ht;
        }
        if (!odist.ok()) return h;
        // Step 18 (T3): the whole point of this counter is to settle whether
        // the heuristic's ns/call figure includes an ObstacleDist::at. It is a
        // count of times this branch was TAKEN, so nOdisting == 0 proves the
        // figure is pure Dubins, and nOdisting == nHeur proves the opposite.
        // Nothing on the printed page said which, because the `odist build`
        // line only appears when odist > 0.0 (:135-136).
        FP_PROF_COUNT(nOdisting);
        const double d = odist.at(p.x, p.y,
                                  P.h_obstacle_slack * P.h_obstacle_res);
        return (d > h) ? d : h;
    };

#ifdef FP_PROF
    // Step 19: the lower bound the early-stop rule is measured against.
    //
    // Deliberately inside the guard. Hoisting it out and reusing it for the
    // start node's f would be numerically identical, but it would put a line
    // into the SHIP build, and this repo's guarantee is stronger than "same
    // answer": it is that the ship build is unchanged, provable by byte-
    // comparing the .text (step 17) or by grepping the preprocessed TU for zero
    // hits (step 18 section 3.4). One extra heuristic call per plan, in a build
    // that spends five million of them, buys that guarantee back -- cheap.
    //
    // Why h(start) and not open.top().f: h(start) is a lower bound on the cost
    // of ANY solution to this query, whereas open.top().f bounds only what is
    // still reachable from the frontier. h(start) <= open.top().f always, so a
    // rule built on it fires earlier, and it needs no frontier inspection.
    const double hStart = hOf(start, sTrailer);
#endif

    // The node store is a deque, not a vector, and that is a memory decision
    // measured on this search rather than a style one.
    //
    // MEASURED (FP_TRACE [mem], the user's query, retry off, 3M expansions):
    // 4,760,395 nodes at 72 B are 326.9 MiB of *steady* state, but the vector's
    // last growth -- 3,779,136 -> 5,668,704 slots, MSVC grows by 1.5x --
    // allocates the new buffer while the old one is still alive, so the peak
    // during that one reallocation is 648.7 MiB, i.e. the doubling costs TWICE
    // the container. That single allocation is what a 32-bit host refuses: the
    // same query returns code 0 in a bare console process and dies of
    // std::bad_alloc inside ArcGIS's Python (see the plan file, step 11 wrap-up).
    //
    // A deque allocates fixed blocks instead (MSVC: max(16, 4096/sizeof(T))
    // elements, 56 for this Node) and never moves an existing element, so the
    // largest request drops from hundreds of MiB to ~4 KiB and there is no
    // double residency at all. Nothing else changes: push_back, operator[],
    // size() and the parent-chain walk are the only operations this code uses,
    // and the stored values are bit-identical, so the search -- and therefore
    // the returned path -- cannot differ. deque is *stronger* than vector here
    // as well: it invalidates no references on push_back, where the line below
    // copies the node out precisely because a vector's reference would not
    // survive.
    std::deque<Node> nodes;
    FlatMap bestG;
    bestG.reserve(65536);

    struct PQItem { double f; int idx; };
    struct Cmp { bool operator()(const PQItem& a, const PQItem& b) const { return a.f > b.f; } };
    std::priority_queue<PQItem, std::vector<PQItem>, Cmp> open;

    {
        Node s;
        s.tractor = start;
        s.trailer = sTrailer;
        s.g = 0.0;
        s.delta = 0.0;
        s.dist = 0.0;
        s.crab = false;
        s.parent = -1;
        nodes.push_back(s);
        bestG.set(gridKey(start, P), 0.0);
        PQItem it; it.f = P.heuristic_weight * hOf(start, sTrailer); it.idx = 0;
        open.push(it);
    }

    std::vector<Pose> tailTractor, tailTrailer;
    int goalIdx = -1;
    int expanded = 0;
    long long straightBlocked = 0;
    double bestDist = 1e18;
    //: the tractor pose that achieved bestDist. Where the search got stuck is
    //: the whole diagnosis on a code 5 -- "27 m short" is a different problem
    //: depending on whether those 27 m are an open apron or the far side of a
    //: wall.
    Pose bestPose;
    // Cost of the best complete solution found so far (g + analytic tail).
    // A candidate is recorded, not returned on sight: the search only stops
    // once no open node can still beat it.
    double bestSolutionCost = 1e18;
    // Diagnostics: why successors get dropped, and how far the search reaches.
    int rejBounds = 0, rejCollide = 0, rejClosed = 0, trailerRejects = 0, rejArtic = 0;
    // Closures thrown away because the rig would still be folded at the goal.
    // Worth counting separately from rejArtic: that one is the 72 deg driving
    // limit, this one is the parked-rig rule, and they fail for different
    // reasons and call for different fixes.
    int rejGoalFold = 0;
    int rejGoalStraight = 0;
    // Distinguishes "the open list ran dry" (a proof) from "the budget ran out"
    // (not a proof). Only consulted when no solution was found.
    bool budgetHit = false;
    // Step R4'. `expanded` when the first incumbent was recorded, or -1 while
    // there is none. The anytime budget counts from here, NOT from
    // expandedAtIncumbent (the profiled counter), which holds the last
    // improvement. See PlannerParams::anytime_expansions.
    int firstIncumbentAt = -1;
    bool anytimeStopped = false;
    double maxAbsY = std::fabs(start.y), maxAbsTheta = std::fabs(start.theta);

    // "Drive straight until the goal is abeam, then turn."
    //
    // This is the automatic form of start_straight, and it is what a driver
    // actually does: stay in the aisle until you are level with your target,
    // then turn off. It is also, for a perpendicular goal, exactly the junction
    // of the start's lane with the goal's lane -- so it needs no lane network
    // and no turn markers to compute, only the two poses the operator already
    // drew.
    //
    // Computed per query, unlike the fixed start_straight, because the right
    // distance changes with every group and the batch tuning is one value.
    // Where the vehicle is allowed to start turning, when it is not simply
    // given.
    //
    // The abeam point -- the goal directly off the start heading's beam -- is
    // the LATEST a turn can ever be useful, and using it as the answer plans
    // the longest L that reaches the goal. A driver does the opposite: they
    // turn at the FIRST point from which the destination is reachable in a
    // straight line, which on the operator's own group is 40 m earlier and
    // makes the path 30 m shorter. So walk outward from the start and take the
    // first clear one, falling back to abeam if none is clear.
    double startStraight = P.start_straight;
    //: how far past the turn point steering is still allowed. A single arc
    //: needs only its own length, and saying so is what stops the search from
    //: spreading the turn over every metre that is left.
    double turnSpan = P.turn_span;
    if (P.start_straight_auto) {
        // Preferred: one arc tangent to both the lane the vehicle leaves on and
        // the one it arrives on. That is "straight, turn, straight" with no
        // second correction, and it is a property of the two HEADINGS, so it is
        // computed rather than searched.
        double t = 0.0, span = 0.0;
        if (tangentArcTurn(start, goal, obs, P, t, span)) {
            startStraight = t;
            turnSpan = span;
        } else {
            // Fallback: the first point from which a straight run to the goal
            // is clear. Weaker -- it aims at the goal's position, so it leaves
            // the second correction in -- but it exists whenever the geometry
            // does, and a tangent arc does not.
            const double abeam = std::max(
                0.0, (goal.x - start.x) * std::cos(start.theta) +
                     (goal.y - start.y) * std::sin(start.theta));
            startStraight = abeam;
            const double ct = std::cos(start.theta);
            const double st = std::sin(start.theta);
            for (double d = 0.0; d <= abeam; d += 1.0) {
                Pose p;
                p.x = start.x + d * ct;
                p.y = start.y + d * st;
                p.theta = start.theta;
                if (straightRunClear(obs, P, p, goal)) {
                    startStraight = d;
                    break;
                }
            }
        }
    }
    const bool turnWindow = (turnSpan > 0.0 && startStraight > 0.0);

    while (!open.empty()) {
#ifdef FP_PROF
        // Step 19: MEASUREMENT ONLY. This block takes no branch, changes no
        // value the search reads, and is compiled out of the ship build. It
        // asks the one question steps 12-18 never asked: how many of these
        // expansions was the answer not waiting for?
        //
        // The rule under test is bestSolutionCost <= (1+eps) * hStart. Because
        // hStart is an admissible lower bound on the cost of any solution, that
        // inequality PROVES the incumbent is within (1+eps) of optimal -- it is
        // a certificate, not a guess. Recording the expansion index at which it
        // would first have held, for four eps at once, turns "is this worth
        // doing" into arithmetic: (would-stop-at) vs the harness's `expanded`.
        //
        // Checked here, above the optimality break, so the numbers are
        // comparable with that break's own firing point.
        if (goalIdx >= 0) {
            Prof& pf = g_prof();
            for (int k = 0; k < 4; ++k) {
                if (pf.epsStopAt[k] < 0.0 &&
                    bestSolutionCost <= (1.0 + kEps[k]) * hStart) {
                    pf.epsStopAt[k] = (double)expanded;
                    pf.epsBestCost[k] = bestSolutionCost;
                }
            }
        }
#endif
        // f = g + h is a lower bound on any solution through that node, so an
        // incumbent no worse than the best open f cannot be improved on.
        if (goalIdx >= 0 && open.top().f >= bestSolutionCost) {
#ifdef FP_DIAG
            std::printf("  [stop] expanded=%d incumbent=%.4f open_top_f=%.4f | "
                        "tail=%.2f m | best_dist=%.3f\n",
                        expanded, bestSolutionCost, open.top().f,
                        tailTractor.size() > 1
                            ? (tailTractor.size() - 1) * 0.25 : 0.0, bestDist);
#endif
            break;
        }

        // Step R4': the anytime budget. Placed directly below the optimality
        // break above, and that placement is the whole correctness argument.
        // That break returns the incumbent from this exact program point, so
        // everything it relies on -- goalIdx naming a node whose g and analytic
        // tail are the incumbent's, and tailTractor/tailTrailer holding that
        // same tail, both written only at the two acceptance sites -- holds
        // here too. This break therefore needs no new invariant, only a weaker
        // permission: it is allowed to fire while an improvement is still
        // possible, which is the entire point of a budget.
        //
        // Note what is NOT set: budgetHit. That flag separates "the open list
        // ran dry, so no path exists" (code 3) from "the search ran out of
        // room, but a path might exist" (code 5), and it is consulted only when
        // goalIdx < 0. This break requires goalIdx >= 0, so it can never reach
        // that test and the distinction keeps meaning what it says.
        if (P.anytime_expansions >= 0 && firstIncumbentAt >= 0 &&
            expanded - firstIncumbentAt >= P.anytime_expansions) {
            anytimeStopped = true;
            break;
        }

        FP_PROF_BEGIN(pop);
        const int idx = open.top().idx;
        open.pop();
        FP_PROF_END(pq, pop);
        FP_PROF_COUNT(nPq);

        const Node node = nodes[idx];
        FP_PROF_BEGIN(stale);
        const double* bit = bestG.find(gridKey(node.tractor, P));
        FP_PROF_END(map, stale);
        FP_PROF_COUNT(nMap);
        if (bit && node.g > *bit + 1e-9) continue;  // stale

        const double dist = heuristic(node.tractor, goal);
        if (dist < bestDist) { bestDist = dist; bestPose = node.tractor; }
#ifdef FP_TRACE
        if (expanded < 46 || expanded % 200 == 0) {
            std::printf("  pop %4d: x=%8.3f y=%7.3f th=%7.4f g=%8.3f f=%8.3f dist=%7.3f open=%d\n",
                        expanded, node.tractor.x, node.tractor.y, node.tractor.theta,
                        node.g, node.g + dist, dist, (int)open.size());
        }
#endif
        const double dth = std::fabs(normAngle(node.tractor.theta - goal.theta));

        // Arriving at the goal means the whole rig is parked, not just the
        // tractor: a trailer still folded behind it is not the pose that was
        // asked for. Checked on the node's own trailer, which is what the
        // caller receives when this branch wins (see the reconstruction).
        if (dist < P.pos_tol && dth < P.ang_tol &&
            articulationAngle(node.tractor, node.trailer) < P.goal_fold_tol) {
            if (node.g < bestSolutionCost) {
                bestSolutionCost = node.g;
                goalIdx = idx;
                tailTractor.clear();
                tailTrailer.clear();
                if (firstIncumbentAt < 0) {
                    firstIncumbentAt = expanded;
                    FP_PROF_SET(expandedAtFirstIncumbent, (long long)expanded);
                }
                FP_PROF_COUNT(nIncumbent);
                FP_PROF_SET(expandedAtIncumbent, (long long)expanded);
            }
            continue;   // at the goal; nothing to expand
        }

        // Dubins shortcut: close the gap exactly. This is a *candidate*
        // solution, not an immediate win. The shot is not bounded by the
        // remaining straight-line distance -- a same-heading lateral offset
        // needs an S-curve, and a poor heading match can force a full-circle
        // LRL/RLR -- so it must be priced against the incumbent. Accepting the
        // first collision-free shot makes the planner return huge loops.
        // A straight run-in is REQUIRED near the goal when goal_straight is
        // set, so the analytic shot is what has to stay out of the way: it
        // closes with a Dubins word, which is an arc as often as not, and it
        // would land the last metres turning -- exactly the habit the setting
        // exists to remove. Inside that radius the search must arrive by
        // expanding straight.
        //
        // Measured STRAIGHT-LINE, not with the Dubins `dist` above. That
        // distinction is the whole guard: Dubins distance is never less than
        // the straight-line one, so a node 6 m from the goal can still read
        // 16 m and keep its shot, and the run-in then turns in the last few
        // metres -- observed as heading -83 -> -76 -> -90 on the way in.
        const double runIn = std::hypot(node.tractor.x - goal.x,
                                        node.tractor.y - goal.y);
        const bool straightRunIn =
            (P.goal_straight > 0.0 && runIn < P.goal_straight);
        if (dist < P.dubins_region && !straightRunIn) {
            FP_PROF_BEGIN(shot);
            FP_PROF_COUNT(nShot);
            // The region timers below only attribute the seconds that `shot`
            // was already accumulating (see Prof::print). Every FP_PROF_*
            // macro expands to nothing without /DFP_PROF, and the shipped
            // planner_bridge.dll is built without it (build\build_dll.bat:51),
            // so the boundaries cannot reach shipping code. What they must not
            // do either is change this build's behaviour: the tests below run
            // in the same order with the same short-circuits as before --
            // dubinsSample still runs only when the three cheap gates above it
            // pass, and it still fills `curve` as a side effect before
            // curve.size() is read.
            FP_PROF_BEGIN(shotmath);
            const DubinsPath dp = dubinsShortest(node.tractor, goal, R);
            const double shotLen = (dp.t + dp.p + dp.q) * R;
            // Price the tail's steering too (see dubinsSteerCost). Without it
            // a 110 m arc costs the same as 110 m of straight line and the
            // planner buys detours with free turns.
            const double shotSteer = dubinsSteerCost(dp, node.delta, P, R,
                                                     P.flatbed() && node.crab);
            // Cheap gate first: a shot that cannot beat the incumbent even
            // with zero soft cost is not worth sampling. The acceptance test
            // further down compares against the *straight-line* dist on
            // purpose -- that one asks "is this closure near-straight", not
            // "is it near the cheapest possible".
            // Reject a wrapping tail before paying to sample it (see
            // dubins_shot_ratio). This must come before dubinsSample.
            const double shotCap = (P.dubins_shot_ratio > 0.0)
                ? std::max(P.dubins_shot_ratio * dist, P.dubins_shot_reach)
                : 1e18;
            FP_PROF_END(shotmath, shotmath);
            std::vector<Pose> curve;
            bool sampled = false;
            if (dp.word >= 0 &&
                shotLen <= shotCap &&
                node.g + shotLen + shotSteer < bestSolutionCost - 1e-9) {
                FP_PROF_BEGIN(shotsample);
                sampled = dubinsSample(node.tractor, goal, R, dp, 0.25, curve) &&
                          curve.size() > 1;
                FP_PROF_END(shotsample, shotsample);
            }
            if (sampled) {
                FP_PROF_COUNT(nShotSampled);
                // Step 19: same event, different question. nShotSampled is the
                // denominator for "what did the sampling cost"; this is the
                // numerator for "how often did it clear the gate at all".
                FP_PROF_COUNT(nShotGatePass);
                Pose tr = node.trailer;
                bool ok = true;
                double shotSoft = 0.0;
                std::vector<Pose> trs;
                trs.reserve(curve.size());
                FP_PROF_BEGIN(shotloop);
                for (size_t i = 0; i < curve.size(); ++i) {
                    if (guideActive && guide->mode >= 2 &&
                        !guideAllows(*guide, *gfield, curve[i].x, curve[i].y,
                                     start, goal)) {
                        ok = false;
                        break;
                    }
                    if (!P.hasTrailer()) {
                        // ONE RIGID BODY (reach stacker or flatbed): the "trailer" IS the
                        // tractor, so the fold is identically zero. This loop used to
                        // call trailerFollow unconditionally, which invented a phantom
                        // 9.2 m trailer behind a single-body machine; that phantom folded
                        // on every TURNING shot, the parked-rig test then rejected the
                        // shot, and the search had to close the goal on the 0.5 m grid
                        // instead. Measured on the flatbed: a goal 15 m forward closed in
                        // 11 expansions, an 8 m lateral offset needed 4400, a pure
                        // lateral one 1,129,524 and a 67 m loop. The stacker had the same
                        // phantom and the same silent rejection.
                        tr = curve[i];
                    } else if (i > 0) {
                        tr = trailerFollow(curve[i], tr, P);
                    }
                    trs.push_back(tr);
                    FP_PROF_COUNT(nShotColl);
                    if (poseCollides(curve[i], tr, obs, P)) {
                        Vec2 tOnly[4];
                        obbCorners(tractorOBB(curve[i], P), tOnly);
                        if (!cornersHit(tOnly, obs)) ++trailerRejects;
                        ok = false; break;
                    }
                    // The tail is real driven geometry, so the fold limit
                    // applies to it exactly as it does to a grid step. Without
                    // this the search could satisfy the limit over every grid
                    // node and then violate it in the 60 m analytic closure.
                    if (articulationAngle(curve[i], tr) >
                        P.max_articulation - P.articulation_margin) {
                        ++rejArtic;
                        ok = false; break;
                    }
                    // Charge the soft cost along the tail too, at the same
                    // rate as an ordinary step (samples are 0.25 m apart).
                    // Without this an unpenalised shot could undercut every
                    // path the search paid a penalty to build, and the
                    // keep-away term would cancel itself out near the goal.
                    if (useSoft && i > 0) {
                        // Step 18 (T2): this call was inside `shotloop`, so its
                        // seconds landed in `shot` while the identical call at
                        // the expansion loop landed in `soft`. Timed here for
                        // the first time. Same shape as the `soft` site: two
                        // nowSec() per call, so `shotgap` is an upper bound on
                        // rigFieldGap itself -- scale it with nShotGap.
                        FP_PROF_BEGIN(shotgap);
                        const double g = rigFieldGap(curve[i], tr, esdf, P);
                        FP_PROF_END(shotgap, shotgap);
                        FP_PROF_COUNT(nShotGap);
                        // Step 18 (T4): counted, not assumed -- see the Prof
                        // comment. A `++` inside the taken branch, so it cannot
                        // perturb the branch itself.
                        if (g < P.clearance_soft) {
                            FP_PROF_COUNT(nShotGapHit);
                            shotSoft += P.clearance_pen * 0.25 *
                                        (P.clearance_soft - g);
                        }
                    }
                    // Same soft fold rate as a grid step (samples are 0.25 m
                    // apart), or the tail would enjoy free folding.
                    if (P.articulation_pen > 0.0 && i > 0) {
                        const double g = articulationAngle(curve[i], tr);
                        if (g > P.articulation_soft)
                            shotSoft += P.articulation_pen * 0.25 *
                                        (g - P.articulation_soft);
                    }
                }
                FP_PROF_END(shotloop, shotloop);
                FP_PROF_BEGIN(shotaccept);
                // The tail is the other way the goal gets reached, so it has to
                // satisfy the same parked-rig rule. Checked on the last sample,
                // which is the pose the caller actually receives (the tail is
                // appended to the path; see the reconstruction below). A tail
                // that merely passes near the goal still has to end straight --
                // the closed forms that can do it are the ones whose final
                // segment is the straight after the last turn.
                if (ok && articulationAngle(curve.back(), trs.back()) >=
                              P.goal_fold_tol) {
                    ok = false;
                    ++rejGoalFold;
                }
                // The straightRunIn gate above only stops a shot from being
                // TAKEN inside the radius. It says nothing about the shot's
                // own shape, and a Dubins word launched from outside the radius
                // can spend its entire closing arc inside it -- which is how a
                // path with goal_straight set still arrived turning, the last
                // 12 m running -83 -> -76 -> -90 deg. Measured: goal_straight
                // = 15 blocked 73,608 expansions and changed the tail not at
                // all. So the tail is checked here, on the sampled curve, where
                // the shape actually is.
                if (ok && P.goal_straight > 0.0 && curve.size() > 1) {
                    double back = 0.0;
                    for (std::size_t i = curve.size(); i-- > 1; ) {
                        back += std::hypot(curve[i].x - curve[i - 1].x,
                                           curve[i].y - curve[i - 1].y);
                        if (std::fabs(normAngle(curve[i - 1].theta -
                                                goal.theta)) > P.ang_tol) {
                            ok = false;
                            ++rejGoalStraight;
                            break;
                        }
                        if (back >= P.goal_straight) break;
                    }
                }
                const double shotCost = node.g + shotLen + shotSteer + shotSoft;
#ifdef FP_DIAG
                if (ok) {
                    std::printf("  [shot] expanded=%d word=%d g=%.2f len=%.2f steer=%.2f "
                                "soft=%.2f cost=%.2f dist=%.2f ratio=%.1f "
                                "incumbent_before=%.2f\n",
                                expanded, dp.word, node.g, shotLen, shotSteer, shotSoft,
                                shotCost, dist,
                                shotLen / (dist > 1e-9 ? dist : 1e-9),
                                bestSolutionCost);
                }
#endif
                // Closed before the accept below, on purpose: that block ends in
                // a `break`, and a break would skip an FP_PROF_END placed after
                // it -- silently dropping this region's seconds instead of
                // reporting them. What the accept does is four assignments, so
                // nothing measurable is left outside.
                FP_PROF_END(shotaccept, shotaccept);
                if (ok && shotCost < bestSolutionCost - 1e-9) {
                    bestSolutionCost = shotCost;
                    goalIdx = idx;
                    tailTractor.swap(curve);
                    tailTrailer.swap(trs);
                    if (firstIncumbentAt < 0) {
                        firstIncumbentAt = expanded;
                        FP_PROF_SET(expandedAtFirstIncumbent,
                                    (long long)expanded);
                    }
                    FP_PROF_COUNT(nIncumbent);
                    FP_PROF_SET(expandedAtIncumbent, (long long)expanded);
                    FP_PROF_COUNT(nShotAccepted);
                    // Near-straight closure: good enough to stop on.
                    if (shotLen <= dist + P.dubins_slack) break;
                }
            }
            FP_PROF_END(shot, shot);
        }

        // Expand.
        for (int d = 0; d < nSteer + nCrab; ++d) {
            // The flatbed's crab moves are appended after the five steering
            // angles: same step length, no heading change, velocity along
            // theta + alpha. Everything below (bounds, collision, guide, cost,
            // closed set) is shared, which is what keeps the extra primitive from
            // needing a second copy of the expansion logic.
            const bool isCrab = (d >= nSteer);
            const double delta = isCrab ? 0.0 : deltas[d];
            const double crabAlpha =
                isCrab ? P.crab_steer * kCrabScale[d - nSteer] : 0.0;

            // Straight lead-in and lead-out, in metres. Both are hard
            // constraints and both are only ever applied to delta != 0, so
            // neither can strand the search: straight ahead is always
            // available. That matters -- a steering-RATE limit would be the
            // more physical way to say the same thing, but with only these
            // five discrete steering angles any rate below 15 deg per step
            // leaves delta == 0 with no legal successor at all and the search
            // deadlocks on the spot. A fixed straight run has no such edge.
            //
            // Why it is wanted: the shortest path turns as soon as it legally
            // can, and no cost term this planner has can argue with that.
            // steer_pen * |delta| per step integrates to steer_pen * (total
            // heading change), and steer_change_pen * |delta - prev| to the
            // total steering variation -- both are independent of WHERE the
            // turn happens, so only length decides, and length always says
            // "turn now, straighten at the very end". Making the turn late is
            // therefore a constraint, not a price.
            if (delta != 0.0) {
                if (startStraight > 0.0 && node.dist < startStraight) {
                    ++straightBlocked;
                    continue;
                }
                // ...and making the turn SHORT is a second constraint, for the
                // same reason. start_straight alone says when the turn may
                // begin, not how long it may take, and everything left over
                // between there and the goal is room to spread a 90 deg turn
                // over 80 m. Gentle steering is cheaper here, so that is what
                // the search picks -- and it does not look like a driver, who
                // turns at the junction and is straight again within a truck
                // length.
                //
                // The floor is the rig's own minimum radius: wheel_base 4.0 m
                // at max_steer 30 deg is 6.93 m, so a 90 deg corner needs a
                // 10.9 m arc. A turn_span below that makes the corner
                // unreachable, which is a planning answer, not a hang -- same
                // edge as start_straight and refused the same way.
                if (turnWindow && node.dist > startStraight + turnSpan) {
                    ++straightBlocked;
                    continue;
                }
                if (straightRunIn) {
                    ++straightBlocked;
                    continue;
                }
            }

            Pose cur = node.tractor;
            Pose curTr = node.trailer;

            int nsub = (int)std::ceil(P.step_size / 0.25);
            if (nsub < 1) nsub = 1;
            const double ds = P.step_size / nsub;

            int why = 0;   // 1 = out of bounds, 2 = collision, 3 = over-articulated, 4 = outside guide
            for (int i = 0; i < nsub; ++i) {
                const Pose nx = isCrab ? crabStep(cur, ds, crabAlpha, P)
                                       : bicycleStep(cur, ds, delta, P);
                if (guideActive &&
                    !guideAllows(*guide, *gfield, nx.x, nx.y, start, goal)) {
                    why = 4;
                    break;
                }
                // A flatbed is one rigid body, so its "trailer" IS the tractor and
                // the fold is identically zero. Models 0 and 1 keep the existing
                // expression untouched -- the stacker's own no-trailer handling is
                // a separate question and not part of this change.
                const Pose nxTr = P.hasTrailer() ? trailerFollow(nx, curTr, P) : nx;
                if (nx.x < xmin || nx.x > xmax || nx.y < ymin || nx.y > ymax) { why = 1; break; }
                FP_PROF_BEGIN(coll);
                const bool hit = poseCollides(nx, nxTr, obs, P);
                FP_PROF_END(coll, coll);
                FP_PROF_COUNT(nColl);
                if (hit) {
                    // Trailer-only clip? Tractor clear but the followed trailer
                    // hits -- proves the trailer OBB check is doing real work.
                    Vec2 tOnly[4];
                    obbCorners(tractorOBB(nx, P), tOnly);
                    if (!cornersHit(tOnly, obs)) ++trailerRejects;
                    why = 2; break;
                }
                // Hard fold limit. Checked *after* collision so a jackknifed
                // pose that also hits still counts as a collision (that is the
                // more actionable diagnosis). Rejecting here, mid-step, is what
                // keeps the whole path within the limit: a branch is dropped at
                // the first substep that exceeds it, never at the end.
                if (articulationAngle(nx, nxTr) >
                    P.max_articulation - P.articulation_margin) { why = 3; break; }
                cur = nx;
                curTr = nxTr;
            }
            if (why == 1) { ++rejBounds; continue; }
            if (why == 2) { ++rejCollide; continue; }
            if (why == 3) { ++rejArtic; continue; }
            if (why == 4) { continue; }   // outside the guide corridor

            // Keep-away cost. Charged per metre travelled, so it is directly
            // comparable with the forward-travel term above and a tight spot
            // is worth avoiding exactly when the detour costs less than the
            // penalty. Only evaluated for successors that survived collision,
            // so a rejected branch never pays for the field lookup.
            double softPen = 0.0;
            if (useSoft) {
                FP_PROF_BEGIN(soft);
                const double gap = rigFieldGap(cur, curTr, esdf, P);
                FP_PROF_END(soft, soft);
                FP_PROF_COUNT(nSoft);
                if (gap < P.clearance_soft) {
                    // Step 18 (T4): the expansion loop's own branch-taken count.
                    FP_PROF_COUNT(nSoftHit);
                    softPen = P.clearance_pen * P.step_size *
                              (P.clearance_soft - gap);
                }
            }

            // Soft fold cost: pushing past 45 deg is allowed but paid for, so
            // the search only spends the fold limit where the geometry forces
            // it. Charged per metre travelled, like the keep-away term, so the
            // two trade off against each other directly.
            double articPen = 0.0;
            if (P.articulation_pen > 0.0) {
                const double g = articulationAngle(cur, curTr);
                if (g > P.articulation_soft)
                    articPen = P.articulation_pen * P.step_size *
                               (g - P.articulation_soft);
            }

            // The wheel angle the machine actually holds. For the flatbed the crab
            // offset IS a steering angle (all wheels turned together), so charging
            // steer/steer-change on it is what stops the search from RATCHETING
            // between crab and straight every step: measured before this, a path
            // alternated 1.7 deg / 29.7 deg every 0.5 m and the delivered line had a
            // curvature of 1.9 1/m, i.e. a zigzag no machine can drive.
            //
            // The FRONT group alone is not enough on a full-eight machine. The rear
            // group sits at -delta on an arc and at +alpha on a crab, so an arc at
            // +14 deg and a crab at +14 deg have the same front angle and the same
            // steerEff -- the switch between them used to be FREE. Measured on a
            // 90 degree corner, the search inserted four crab slides of 9/3/1/4
            // points (one of them 0.5 m long) purely because of that; every one is
            // a stop plus a 28 degree reversal of the rear group on the real machine.
            // So a mode switch is charged the rear group's actual wheel travel plus
            // mode_switch_pen (the stop). Arc->arc and crab->crab still use the front
            // term only, and every non-flatbed model keeps the old expression
            // bit-for-bit.
            const double steerEff = delta + crabAlpha;
            double steerChange = std::fabs(steerEff - node.delta);
            if (P.flatbed() && isCrab != node.crab) {
                const double rearNew = isCrab ? crabAlpha : -delta;
                const double rearOld = node.crab ? node.delta : -node.delta;
                steerChange += std::fabs(rearNew - rearOld) + P.mode_switch_pen;
            } else if (P.flatbed() && isCrab && node.crab &&
                       std::fabs(crabAlpha - node.delta) > 1e-9) {
                // Crab at a DIFFERENT angle: all wheels must be re-steered while
                // the body is translating sideways, which is a corner in the
                // travel direction (the heading does not change) -- a stop, not
                // a steering motion. Without this a run could mix 14 and 28 deg
                // and PM.analyse would average them into an angle nobody drives.
                steerChange += P.mode_switch_pen;
            }
            const double gNew = node.g +
                                P.step_size * P.fwd_pen *
                                    (isCrab ? P.crab_pen : 1.0) +
                                P.steer_pen * std::fabs(steerEff) +
                                P.steer_change_pen * steerChange +
                                softPen + articPen;

            if (std::fabs(cur.y) > maxAbsY) maxAbsY = std::fabs(cur.y);
            if (std::fabs(cur.theta) > maxAbsTheta) maxAbsTheta = std::fabs(cur.theta);

            const long long k = gridKey(cur, P);
            FP_PROF_BEGIN(m1);
            double* f = bestG.find(k);
            // `fresh` is read out of f before set() may grow the table and
            // invalidate the pointer; f is not touched afterwards.
            const bool fresh = (f == nullptr || gNew < *f - 1e-9);
            if (fresh) bestG.set(k, gNew);
            FP_PROF_END(map, m1);
            FP_PROF_COUNT(nMap);
            if (fresh) {
                Node n;
                n.tractor = cur;
                n.trailer = curTr;
                n.g = gNew;
                n.delta = steerEff;
                n.crab = isCrab;
                // every substep completed, so the step covered exactly
                // step_size: a branch that broke early was `continue`d above
                n.dist = node.dist + P.step_size;
                n.parent = idx;
                FP_PROF_BEGIN(m2);
                nodes.push_back(n);
                // Step 17: was FP_PROF_END(map, m2). A deque block allocation
                // was being charged to the closed-set hash table, which is what
                // made `bestG map` look like a target worth aiming at.
                FP_PROF_END(nodes, m2);
                PQItem it;
                FP_PROF_BEGIN(h1);
                it.f = gNew + P.heuristic_weight * hOf(cur, curTr);
                FP_PROF_END(heur, h1);
                FP_PROF_COUNT(nHeur);
                it.idx = (int)nodes.size() - 1;
                FP_PROF_BEGIN(p1);
                open.push(it);
                FP_PROF_END(pq, p1);
                FP_PROF_COUNT(nPq);
            } else {
                ++rejClosed;
            }
        }

        if (++expanded > P.max_expanded) { budgetHit = true; break; }

        // Cooperative abort, used only by planForward's concurrent two-pass
        // path (ship build only -- see the block at the bottom of this header).
        // The caller only ever sets it for a pass whose answer is already known
        // to be discarded, so this cannot change a result: it stops work, it
        // never chooses between two answers. Deliberately placed AFTER the
        // budget test so that test's position and semantics are untouched, and
        // evaluated once per completed expansion, which bounds the stop latency
        // at one expansion's work. `cancel` is null on every other path, so the
        // branch is a predictable not-taken there.
        if (cancel && cancel->load(std::memory_order_relaxed)) break;
    }

#ifdef FP_TRACE
    std::printf("  [end] expanded=%d generated=%d open_left=%d best_dist=%.3f\n"
                "        rej: bounds=%d collide=%d (trailer-only=%d) closed=%d"
                " fold=%d goal_fold=%d\n"
                "        reached |y|max=%.2f |th|max=%.3f\n",
                expanded, (int)nodes.size(), (int)open.size(), bestDist,
                rejBounds, rejCollide, trailerRejects, rejClosed, rejArtic,
                rejGoalFold, maxAbsY, maxAbsTheta);

    // Where the memory actually goes. The search dies of bad_alloc in a 32-bit
    // host well before the address space is full, so the question is not "how
    // much" but "which container, and how much of that is a transient the
    // reallocation needs on top of the steady state". Reported in MiB because
    // that is the unit the failures are in.
    //
    // nodes is a deque now: fixed blocks, no growth copy, so its peak is its
    // size -- there is no cap to report and nothing to double. (Before the
    // change this line read cap + cap/1.5 = 1.667*cap for MSVC's 1.5x vector
    // growth, which was 648.7 MiB against 326.9 MiB steady.)
    //
    // bestG still rehashes by doubling and swaps the old arrays out only after
    // the new ones are built, so both tables are live at the peak: 2*cap slots.
    // That is the largest transient left, and it is reported as such.
    {
        const double MB = 1024.0 * 1024.0;
        const double nodeB = (double)sizeof(Node);
        const double nodeNow = nodeB * (double)nodes.size() / MB;
        const double pqB = (double)(sizeof(PQItem));
        // priority_queue exposes only size(); its buffer is a vector, so the
        // final capacity is bounded by the same 1.5x schedule from the last
        // exact size it was given. Reported as a range, not a point.
        const double pqNow = pqB * (double)open.size() / MB;
        const double bgB = (double)(sizeof(long long) + sizeof(double));
        const double bgCap = (double)bestG.keys.size();
        const double bgNow = bgB * (double)bestG.count / MB;
        const double bgPeak = bgB * (bgCap + bgCap / 2.0) / MB;
        std::printf("  [mem] sizeof(Node)=%.0f B  sizeof(PQItem)=%.0f B  "
                    "bestG slot=%.0f B\n"
                    "        nodes  size=%d  -> %.1f MB, no growth copy (deque)\n"
                    "        open   size=%d  -> %.1f MB now, "
                    "cap>=size so peak >= %.1f MB\n"
                    "        bestG  count=%d cap=%d  -> %.1f MB now, "
                    "%.1f MB peak (rehash doubles)\n",
                    nodeB, pqB, bgB,
                    (int)nodes.size(), nodeNow,
                    (int)open.size(), pqNow, pqNow * 1.5,
                    (int)bestG.count, (int)bestG.keys.size(), bgNow, bgPeak);
    }
#endif
#ifdef FP_PROF
    g_prof().print();
#endif
    res.expanded = expanded;
    res.straight_blocked = straightBlocked;
    res.straight_run = startStraight;
    res.generated = (int)nodes.size();
    res.trailer_rejects = trailerRejects;
    res.best_dist = bestDist;
    res.best_pose = bestPose;
    res.anytime_stop = anytimeStopped;
    // No solution. Which of the two it is depends on why the loop ended, and
    // the caller needs both: exhaust the open list and the geometry is the
    // problem, hit the budget and it is the search that is short.
    //
    // ...UNLESS the driving-shape constraints are on. start_straight,
    // turn_span and goal_straight all work by refusing branches, so the
    // reachable set they exhaust is a SUBSET of the real one, and exhausting a
    // subset proves nothing about the query. Reporting 3 there would tell the
    // operator "no forward-only path exists at this geometry, change the yard"
    // when the truth is "no path with this shape" -- measured: a group whose
    // unconstrained answer is 159 m comes back code 3 under
    // start_straight=130 + turn_span=15. So a constrained exhaustion is the
    // ABSENCE of a result, which is what 5 means, and the caller is told to
    // loosen something rather than to move a yard.
    const bool restricted = (startStraight > 0.0) || turnWindow ||
                            (P.goal_straight > 0.0);
    res.shape_constrained = restricted;
    if (goalIdx < 0) {
        res.code = (budgetHit || restricted) ? 5 : 3;
        return res;
    }
    res.cost = bestSolutionCost;

    // Reconstruct the node chain, then append the Dubins tail.
    std::vector<Pose> trPoses;
    for (int i = goalIdx; i >= 0; i = nodes[i].parent) {
        res.path.push_back(nodes[i].tractor);
        trPoses.push_back(nodes[i].trailer);
    }
    std::reverse(res.path.begin(), res.path.end());
    std::reverse(trPoses.begin(), trPoses.end());

    for (size_t i = 1; i < tailTractor.size(); ++i) {
        if (heuristic(res.path.back(), tailTractor[i]) < 1e-9) continue;
        res.path.push_back(tailTractor[i]);
        trPoses.push_back(tailTrailer[i]);
    }

    res.vehicle.resize(res.path.size());
    res.trailer.resize(res.path.size());
    for (size_t i = 0; i < res.path.size(); ++i) {
        Vec2 a[4], b[4];
        obbCorners(tractorOBB(res.path[i], P), a);
        obbCorners(trailerOBB(trPoses[i], P), b);
        for (int j = 0; j < 4; ++j) {
            res.vehicle[i][j] = a[j];
            res.trailer[i][j] = b[j];
        }
    }

    res.code = 0;
    return res;
}

// The entry point callers use. Two searches, stitched together by one rule: the
// NARROW pass wins whenever it produced a real answer, and the wide pass is
// consulted only when the narrow one found nothing. Read
// PlannerParams::retry_dubins_region for why the narrow gate is the thing that
// fails, and why widening it can neither admit a colliding path nor break
// optimality.
//
// code 3 is retried as well as code 5. "The open list ran out" is a proof of
// no path *made under this gate*, and a gate that is too narrow is precisely
// how this planner fails, so the narrow proof is not a proof about the real
// problem. Retrying it costs a second search on queries that really are
// unreachable -- the price of not answering "no path" when there is one.
//
// If the retry also fails, the FIRST result is returned, so a query that is
// genuinely unreachable reports exactly what it reported before this existed.
inline PlanResult combinePasses(const PlanResult& narrow,
                                const PlanResult& retry) {
    // 3 and 5 are the two "no solution" outcomes; anything else is either a
    // solved query or bad input, and no gate can change either.
    if (narrow.code != 3 && narrow.code != 5) return narrow;
    if (retry.code != 0) return narrow;
    // Everything reported comes from the pass that solved it, except the
    // expansion count, which is the sum of both so that "ran out of budget"
    // keeps meaning what it says about the work actually done.
    PlanResult out = retry;
    out.expanded = narrow.expanded + retry.expanded;
    return out;
}

// SCHEDULE -- the two passes are independent searches and combinePasses above
// never changes, so *when* they run relative to each other cannot change the
// answer, only the wall clock. The ship build runs them concurrently; the
// profiled build runs them one after the other. That difference is deliberate,
// not an oversight, and the reason is the profiler:
//
//   g_prof() (above) is ONE global object. Two concurrent passes would both
//   write it, and `++g_prof().nColl` is not atomic, so increments would be lost
//   -- corrupting precisely the counters this project treats as its ground
//   truth. Making the profiler per-thread and merging afterwards would have to
//   reproduce the factory's *cumulative* block-2 semantics (perf_step17.md
//   :118-124 -- a two-pass Lane3 prints exactly 2x its block-1 counters), and
//   the fields that are assignments rather than increments (expandedAtIncumbent,
//   epsStopAt, epsBestCost) turn that merge into a rule that can be subtly
//   wrong in silence. A silently wrong counter is worse than a slower build.
//
// So the profiled build stays byte-for-byte the serial factory it was, and the
// concurrent path is verified a different way -- same cases, both builds, diff
// the ANSWERS. That is what out\dual_*.txt records. The counters describe the
// work and the two builds do the same work; this comment is the contract, and
// the contract is checked rather than argued.
//
// The concurrent path is opt-out via PlannerParams::dual_pass, which exists so
// one ship-build binary can run both schedules in a single session. Wall clock
// is the only thing the schedule changes, and this repo bans comparing seconds
// across sessions (the same binary ran 64.7 s and 738.6 s on different days).
inline PlanResult planForward(const Pose& start, const Pose& goal,
                              const Obstacles& obs, const PlannerParams& P,
                              double xmin, double xmax,
                              double ymin, double ymax,
                              const Guide* guide = nullptr) {
    const bool mayRetry = (P.retry_dubins_region > P.dubins_region);
    GuideField gfield;
    if (guide != nullptr && guide->mode > 0)
        gfield = buildGuideField(*guide, xmin, xmax, ymin, ymax);

#ifdef FP_PROF
    // Serial: the profiled build, and the only path that can carry counters.
    PlanResult res = planForwardOnce(start, goal, obs, P, xmin, xmax, ymin, ymax,
                                      nullptr, guide, &gfield);
    if (res.code != 3 && res.code != 5) return res;
    if (!mayRetry) return res;

    PlannerParams wide = P;
    wide.dubins_region = P.retry_dubins_region;
    return combinePasses(res, planForwardOnce(start, goal, obs, wide,
                                              xmin, xmax, ymin, ymax, nullptr,
                                              guide, &gfield));
#else
    if (!mayRetry || !P.dual_pass) {
        PlanResult res = planForwardOnce(start, goal, obs, P, xmin, xmax, ymin, ymax,
                                          nullptr, guide, &gfield);
        if (res.code != 3 && res.code != 5) return res;
        if (!mayRetry) return res;
        PlannerParams wide = P;
        wide.dubins_region = P.retry_dubins_region;
        return combinePasses(res, planForwardOnce(start, goal, obs, wide,
                                                  xmin, xmax, ymin, ymax, nullptr,
                                                  guide, &gfield));
    }

    // --- concurrent two-pass ---------------------------------------------
    //
    // What this buys, measured: the narrow pass is 180 s of the factory's
    // 461.6 s over the six production lanes (ladder_summary.txt), it delivers
    // nothing on any of them, and it is CHEAP per expansion -- its shot block
    // opens on 0.7-16% of its time, against 77.8% on Lane3's wide pass. So it
    // is exactly the kind of work a core would otherwise sit idle through, and
    // running it beside the wide pass removes it from the critical path.
    //
    // Ordering is not arbitrary. The narrow pass runs on the CALLING thread
    // because it is the one that always wins when it succeeds, so it must never
    // be the pass that gets stopped. The wide pass runs on the spawned thread
    // and is cancelled the moment the narrow one comes back with a real answer
    // -- without that, a query the narrow pass solves in a second would wait out
    // the wide pass's whole run, which on the built-in cases reaches 114 s. That
    // would be slower than the serial factory on exactly the queries R1's
    // withdrawal was about.
    //
    // The wide pass needs its OWN Obstacles. Obstacles::seen / seen_cur are
    // mutable scratch for per-query duplicate suppression; two searches sharing
    // one instance race on them, and a lost update makes a collision query skip
    // a ring -- a WRONG ANSWER, not merely a slow one. The copy is cheap (49
    // rings, 2275 verts) beside the searches it feeds.
    //
    // The real price is peak memory, and it is worth stating plainly: a pass
    // that exhausts the 3M budget holds ~580 MB, so two concurrent passes can
    // reach ~1.16 GB in a 32-bit process that has 2 GB of address space total.
    // Lane3-class queries hit the budget on both passes. If this starts dying of
    // bad_alloc, this -- not max_expanded, which is a separate ceiling -- is the
    // thing to revisit.
    Obstacles obsWide = obs;              // own seen/seen_cur; see above
    PlannerParams wide = P;
    wide.dubins_region = P.retry_dubins_region;

    PlanResult retryRes;
    std::atomic<bool> cancelWide(false);
    std::exception_ptr wideError;
    std::thread wideThread([&]() {
        try {
            retryRes = planForwardOnce(start, goal, obsWide, wide,
                                       xmin, xmax, ymin, ymax, &cancelWide,
                                       guide, &gfield);
        } catch (...) {
            // Carry it to the calling thread rather than letting it escape a
            // thread, which would call std::terminate. Rethrown after the join,
            // so a bad_alloc behaves exactly as it did before this change.
            wideError = std::current_exception();
        }
    });

    const PlanResult res = planForwardOnce(start, goal, obs, P,
                                           xmin, xmax, ymin, ymax, nullptr,
                                           guide, &gfield);
    if (res.code != 3 && res.code != 5) cancelWide = true;   // narrow wins
    wideThread.join();
    if (wideError) std::rethrow_exception(wideError);
    return combinePasses(res, retryRes);
#endif
}

}  // namespace fp
