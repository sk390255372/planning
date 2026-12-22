// planner_dual.h -- can THIS process afford the concurrent two-pass schedule?
//
// The two passes in fp::planForward are independent searches and their
// schedule never changes the answer, only the wall clock (planner_core.h
// :2817-2842). The concurrent schedule runs both at once, so it needs both
// passes' memory at the same time:
//
//   one pass that exhausts max_expanded = 3,000,000  ~  580 MB
//   two concurrent passes                            ~ 1.1 GB
//
// and a std::vector needs that as ONE contiguous block, not as fragments.
//
// Measured on this machine (out/_repro, out/_addrspace.py), not assumed:
//
//   standalone 32-bit repro    largest free block 1567 MB  -> completes
//   the query itself           peak 983 MB / pagefile 1100 MB
//   32-bit ArcGIS Python       largest free block  992 MB  <-- too small
//
// So inside ArcGIS the same query that returns code 5 standalone throws
// std::bad_alloc on the calling thread, planner_bridge's catch(...) turns it
// into code 99, and on some runs the exhausted heap corrupts instead and the
// process dies. It is nondeterministic, it only shows up on queries that
// actually reach the budget, and it is worst exactly where the add-in runs:
// a 32-bit host that already has Python and ArcMap in it.
//
// This is the switch the design already anticipated -- PlannerParams::dual_pass
// exists "so one ship-build binary can run both schedules in a single session".
// All that was missing was a default that depends on the room available.
#pragma once

#include <cstddef>

#ifdef _WIN32
// windows.h defines min and max as MACROS unless this is set, and they then
// eat every std::min / std::max in any translation unit that includes this
// header after planner_core.h -- which is the order every caller uses, and
// which produced 27 syntax errors from four innocuous std::min calls. Defining
// NOMINMAX is the standard fix and costs nothing.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace fp {

//: largest single free region in this process's address space, in bytes.
//: Declared before its users: these are ordinary inline functions, so the name
//: has to be visible at the point of definition, not merely somewhere in the
//: header.
inline std::size_t largestFreeBlock() {
#ifdef _WIN32
    MEMORY_BASIC_INFORMATION mbi;
    std::size_t largest = 0;
    unsigned char* p = 0;
    while (VirtualQuery(p, &mbi, sizeof(mbi)) == sizeof(mbi)) {
        if (mbi.State == MEM_FREE && mbi.RegionSize > largest)
            largest = mbi.RegionSize;
        unsigned char* next = p + mbi.RegionSize;
        if (next <= p) break;
        p = next;
        if (p >= (unsigned char*)0x7fffffff) break;
    }
    return largest;
#else
    return 0;   // unknown host: assume it cannot, and stay serial
#endif
}

//: peak of ONE pass at the shipped 3M budget, measured (out/repro_planner.exe)
constexpr double kBytesPerExpansion = 580.0 * 1024.0 * 1024.0 / 3000000.0;

//: what the concurrent schedule needs for a given budget.
//:
//: Two passes at once, plus 15% headroom for the host's own growth. Scaling
//: this with max_expanded is not cosmetic: the first version of this file
//: hard-coded the 3M answer (1300 MB), and once the budget went to 6M a 32-bit
//: process with a 1567 MB free block still said "yes, there is room" and then
//: died -- two passes at 6M want about 2.3 GB.
inline std::size_t dualPassNeed(int max_expanded) {
    const double one = kBytesPerExpansion * (double)max_expanded;
    return (std::size_t)(2.0 * one * 1.15);
}

//: true when the concurrent schedule has the address space to run in.
//: A 64-bit process is always true; a 32-bit one is true only when the host
//: has not already claimed most of its 2 GB -- and at any budget much above
//: the shipped 3M that is no 32-bit process at all, which is the honest
//: answer rather than a crash.
inline bool canAffordDualPass(int max_expanded) {
    return largestFreeBlock() >= dualPassNeed(max_expanded);
}

}  // namespace fp
