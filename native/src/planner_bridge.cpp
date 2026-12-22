// planner_bridge.cpp -- 32-bit DLL bridge implementing the C ABI from
// arcmap_forward_planner_simple.md section 5.1, backed by the Hybrid A*
// planner in planner_core.h.
//
// Build: cl /LD /O2 /EHsc /MT /utf-8 planner_bridge.cpp /Fe:planner_bridge.dll
#include <cstdlib>
#include <cmath>
#include <vector>

#include "planner_core.h"
#include "planner_dual.h"

extern "C" {

struct BridgePoint { double x, y, phi; };
struct BridgePolygon { double* x; double* y; int count; };
struct BridgeFrameList { BridgePolygon* frames; int* vertex_counts; int frame_count; };
struct BridgeResult {
    BridgePoint* path; int path_count;
    BridgeFrameList vehicle;   // tractor OBB per path frame
    BridgeFrameList trailer;   // trailer OBB per path frame
};

// Fill a BridgeFrameList from per-frame OBB corners. Returns false on OOM.
static bool fillFrames(const std::vector<std::array<fp::Vec2, 4>>& src,
                       BridgeFrameList* dst) {
    dst->frames = 0;
    dst->vertex_counts = 0;
    dst->frame_count = 0;
    if (src.empty()) return true;

    const int n = (int)src.size();
    dst->frames = (BridgePolygon*)std::malloc((size_t)n * sizeof(BridgePolygon));
    dst->vertex_counts = (int*)std::malloc((size_t)n * sizeof(int));
    if (dst->frames == 0 || dst->vertex_counts == 0) {
        std::free(dst->frames); std::free(dst->vertex_counts);
        dst->frames = 0; dst->vertex_counts = 0;
        return false;
    }

    for (int i = 0; i < n; ++i) {
        dst->frames[i].x = (double*)std::malloc(4 * sizeof(double));
        dst->frames[i].y = (double*)std::malloc(4 * sizeof(double));
        dst->frames[i].count = 4;
        if (dst->frames[i].x == 0 || dst->frames[i].y == 0) {
            std::free(dst->frames[i].x); std::free(dst->frames[i].y);
            dst->frames[i].x = 0; dst->frames[i].y = 0;
            dst->frames[i].count = 0;
            // free what we built so far
            for (int j = 0; j < i; ++j) {
                std::free(dst->frames[j].x);
                std::free(dst->frames[j].y);
            }
            std::free(dst->frames); std::free(dst->vertex_counts);
            dst->frames = 0; dst->vertex_counts = 0;
            return false;
        }
        for (int j = 0; j < 4; ++j) {
            dst->frames[i].x[j] = src[i][j].x;
            dst->frames[i].y[j] = src[i][j].y;
        }
        dst->vertex_counts[i] = 4;
    }
    dst->frame_count = n;
    return true;
}

static void freeFrameList(BridgeFrameList* fl) {
    if (fl->frames != 0) {
        for (int i = 0; i < fl->frame_count; ++i) {
            if (fl->frames[i].x) std::free(fl->frames[i].x);
            if (fl->frames[i].y) std::free(fl->frames[i].y);
        }
        std::free(fl->frames);
    }
    if (fl->vertex_counts != 0) std::free(fl->vertex_counts);
    fl->frames = 0;
    fl->vertex_counts = 0;
    fl->frame_count = 0;
}

// stphi is the trailer's start heading, and NAN means "in line with the
// tractor" -- the caller only knows it when the user drew a trailer line.
// It therefore gets its own check: the others must be finite, this one must
// only not be infinite, or an inf would be read as a real heading.
__declspec(dllexport) int PlanForwardPath(
    double sx, double sy, double sphi,
    double stphi,
    double ex, double ey, double ephi,
    double xmin, double xmax, double ymin, double ymax,
    const double* const* obs_x, const double* const* obs_y,
    const int* obs_counts, int obs_num,
    BridgeResult* result)
{
    try {
        if (result == 0) return 4;
        result->path = 0;
        result->path_count = 0;
        result->vehicle.frames = 0;
        result->vehicle.vertex_counts = 0;
        result->vehicle.frame_count = 0;
        result->trailer.frames = 0;
        result->trailer.vertex_counts = 0;
        result->trailer.frame_count = 0;

        if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sphi) ||
            !std::isfinite(ex) || !std::isfinite(ey) || !std::isfinite(ephi)) {
            return 4;
        }
        if (std::isinf(stphi)) return 4;
        if (obs_num < 0) return 4;
        if (obs_num > 0 && (obs_x == 0 || obs_y == 0 || obs_counts == 0)) return 4;

        std::vector<std::vector<fp::Vec2>> polys;
        polys.reserve((size_t)obs_num);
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
                poly.push_back(v);
            }
            polys.push_back(poly);
        }

        fp::Obstacles obs;
        obs.set(polys);

        fp::PlannerParams P;
        P.start_trailer_phi = stphi;
        // The concurrent two-pass schedule wants ~1.1 GB as one contiguous
        // block, and a std::vector cannot make do with fragments. A 32-bit
        // ArcGIS host does not have it, so there the passes are run one after
        // the other: half the peak, same answer. See planner_dual.h.
        if (!fp::canAffordDualPass(P.max_expanded)) P.dual_pass = false;
        fp::Pose start; start.x = sx; start.y = sy; start.theta = fp::normAngle(sphi);
        fp::Pose goal;  goal.x = ex;  goal.y = ey;  goal.theta = fp::normAngle(ephi);

        const fp::PlanResult r = fp::planForward(start, goal, obs, P,
                                                 xmin, xmax, ymin, ymax);
        if (r.code != 0) return r.code;
        if (r.path.empty()) return 3;

        const int n = (int)r.path.size();
        result->path = (BridgePoint*)std::malloc((size_t)n * sizeof(BridgePoint));
        if (result->path == 0) return 99;
        for (int i = 0; i < n; ++i) {
            result->path[i].x = r.path[i].x;
            result->path[i].y = r.path[i].y;
            result->path[i].phi = r.path[i].theta;
        }
        result->path_count = n;

        if (!fillFrames(r.vehicle, &result->vehicle)) return 99;
        if (!fillFrames(r.trailer, &result->trailer)) {
            freeFrameList(&result->vehicle);
            return 99;
        }

        return 0;
    } catch (...) {
        return 99;  // exceptions must never cross the ABI
    }
}

__declspec(dllexport) void FreeBridgeResult(BridgeResult* result)
{
    if (result == 0) return;

    if (result->path != 0) {
        std::free(result->path);
        result->path = 0;
    }
    result->path_count = 0;
    freeFrameList(&result->vehicle);
    freeFrameList(&result->trailer);
}

}  // extern "C"
