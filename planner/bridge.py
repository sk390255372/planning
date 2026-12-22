# -*- coding: utf-8 -*-
"""bridge -- the ctypes call, in-process, multi-threaded.

WHAT CHANGED FROM THE ARCMAP BUILD, AND WHY
-------------------------------------------
The ArcMap tool could not call the DLL in its own process: the planner was a
32-bit DLL and the worker had to be a separate 32-bit process, so a batch was
pickled to disk, run by N subprocesses, and read back from a custom binary
(``FPRS``) file. Every one of those steps existed only to cross a bitness
boundary that no longer exists.

Here the DLL is x86-64, the interpreter is x86-64, and
``PlanForwardPathsBatch`` is already a thread pool: it builds the obstacle field
once, hands each thread its own copy of it, and pulls queries off an atomic
counter. So this module passes ``batch_threads = cores`` and calls it once. The
obstacle field is built once for the whole batch instead of once per worker
process, and nothing is serialised to disk.

WHY CTYPES.CDLL AND NOT CTYPES.PYDLL
------------------------------------
``CDLL`` releases the GIL around the call, which is what makes the DLL's own
threads actually parallel. That is also why the ABI takes a ``volatile int*
cancel`` flag instead of a callback: calling back into Python from inside the DLL
would re-enter the interpreter without the GIL.

CHUNKING
--------
The DLL has no progress callback, so the batch is cut into chunks and progress is
reported between them. A chunk boundary is also where cancellation is noticed
promptly. The obstacle arrays are packed ONCE and shared by every chunk.
"""
from __future__ import print_function

import ctypes
import math

from . import abi


def _pack_rings(rings):
    """[(x, y), ...] rings -> (obs_x, obs_y, counts, keepalive).

    Each ring becomes its own obstacle, holes included: the planner only asks
    "does the body overlap this ring", so treating a hole as solid is
    conservative and cannot let the vehicle clip a container. The buffers are
    returned as well, because a ctypes array that nobody references is collected
    while the DLL is still reading it.
    """
    real = [r for r in (rings or []) if r and len(r) >= 3]
    n = len(real)
    ptr_double = ctypes.POINTER(ctypes.c_double)
    xs = (ptr_double * max(n, 1))()
    ys = (ptr_double * max(n, 1))()
    counts = (ctypes.c_int * max(n, 1))()
    keepalive = []
    for i, ring in enumerate(real):
        buf_x = (ctypes.c_double * len(ring))()
        buf_y = (ctypes.c_double * len(ring))()
        for j, (x, y) in enumerate(ring):
            buf_x[j] = float(x)
            buf_y[j] = float(y)
        keepalive.append(buf_x)
        keepalive.append(buf_y)
        xs[i] = ctypes.cast(buf_x, ptr_double)
        ys[i] = ctypes.cast(buf_y, ptr_double)
        counts[i] = len(ring)
    return xs, ys, counts, n, keepalive


def _pack_queries(queries):
    n = len(queries)
    arr = (abi.PlanQuery * max(n, 1))()
    for i, q in enumerate(queries):
        arr[i].sx = float(q["sx"])
        arr[i].sy = float(q["sy"])
        arr[i].sphi = float(q["sphi"])
        stphi = q.get("stphi")
        arr[i].stphi = float("nan") if stphi is None else float(stphi)
        arr[i].ex = float(q["ex"])
        arr[i].ey = float(q["ey"])
        arr[i].ephi = float(q["ephi"])
        arr[i].query_id = int(q["qid"])
        arr[i]._pad = 0
    return arr, n


def _read_item(out, item):
    """One BatchItem plus its slices of the two arenas."""
    path = []
    for k in range(item.path_count):
        point = out.points[item.path_off + k]
        path.append((float(point.x), float(point.y), float(point.phi)))
    vehicle = []
    for k in range(item.vehicle_count):
        frame = out.frames[item.vehicle_off + k]
        vehicle.append([(float(frame.x[j]), float(frame.y[j])) for j in range(4)])
    trailer = []
    for k in range(item.trailer_count):
        frame = out.frames[item.trailer_off + k]
        trailer.append([(float(frame.x[j]), float(frame.y[j])) for j in range(4)])
    return {
        "qid": int(item.query_id),
        "code": int(item.code),
        "expanded": int(item.expanded),
        "anytime_stop": int(item.anytime_stop),
        "cost": float(item.cost),
        "best_dist": float(item.best_dist),
        "path": path,
        "vehicle": vehicle,
        "trailer": trailer,
    }


class Core(object):
    """A loaded planner DLL. One per plugin session."""

    def __init__(self, dll_path=None):
        self.dll_path = dll_path
        self.lib = abi.load(dll_path)
        self.layout = abi.read_layout(self.lib)

    # -- one call, no progress -------------------------------------------
    def _call(self, queries, rings, tuning, guides=None, cancel=None):
        xs, ys, counts, n_obs, keepalive = _pack_rings(rings)
        arr, n_q = _pack_queries(queries)
        out = abi.BatchOutput()
        try:
            if guides is None:
                rc = self.lib.PlanForwardPathsBatch(
                    arr, n_q, ctypes.byref(tuning), xs, ys, counts, n_obs,
                    ctypes.byref(cancel) if cancel is not None else None,
                    ctypes.byref(out))
            else:
                guide_xy, guide_offsets, guide_params = guides
                rc = self.lib.PlanForwardPathsGuided(
                    arr, n_q, ctypes.byref(tuning),
                    guide_xy, guide_offsets, guide_params,
                    xs, ys, counts, n_obs,
                    ctypes.byref(cancel) if cancel is not None else None,
                    ctypes.byref(out))
            if rc != 0:
                raise RuntimeError(u"规划核心返回 %d（4 = 参数非法，99 = 内存/内部错误）"
                                   % rc)
            results = []
            for i in range(int(out.item_count)):
                results.append(_read_item(out, out.items[i]))
            return results
        finally:
            # The arenas belong to the DLL's own heap (/MT); only it may free them.
            try:
                self.lib.FreeBatchOutput(ctypes.byref(out))
            except Exception:
                pass
            del keepalive

    # -- chunked, with progress and cancellation -------------------------
    def plan(self, queries, rings, tuning, chunk=4, progress=None, cancel=None,
             guides=None):
        """Plan every query, reporting progress between chunks.

        ``progress(done, total)`` is called after each chunk; ``cancel`` is a
        ``ctypes.c_int`` the caller may set from another thread and the DLL will
        notice between queries. Returns {(int qid): result dict}.
        """
        total = len(queries)
        results = {}
        if not total:
            return results
        chunk = int(chunk) if chunk and int(chunk) > 0 else \
            default_chunk(total, tuning.batch_threads)
        cancel = cancel if cancel is not None else ctypes.c_int(0)

        done = 0
        while done < total:
            if cancel.value:
                break
            part = queries[done:done + chunk]
            for record in self._call(part, rings, tuning, guides=guides,
                                     cancel=cancel):
                results[record["qid"]] = record
            done += len(part)
            if progress is not None:
                try:
                    progress(done, total)
                except Exception:
                    pass
        return results


def default_chunk(n_queries, threads=0):
    """How many queries per call.

    THE POINT OF THIS FUNCTION. The DLL is itself a thread pool: it hands queries
    to threads as they finish. A call with ONE query therefore has nothing to
    parallelise -- ``nth = min(batch_threads, query_count)`` is 1 -- so chunking
    too finely silently serialises the whole batch. Measured on the 20-group real
    fixture: chunk=1 gave 16.77 s at 1 thread and 18.13 s at 8 threads, i.e. no
    speedup plus overhead.

    So a chunk must be at least ``threads`` queries, and no more steps than the
    progress bar can usefully show. The obstacle field is built once per call, and
    that cost is trivial next to a search.
    """
    n = max(1, int(n_queries or 1))
    t = max(1, int(threads or 1))
    steps = max(1, (n + 7) // 8)          # at most ~8 progress steps
    return max(t, min(n, max(steps, t)))


def straight_length(path):
    """Path length in metres, for the report and the loop check."""
    total = 0.0
    for i in range(1, len(path)):
        ax, ay = path[i - 1][0], path[i - 1][1]
        bx, by = path[i][0], path[i][1]
        total += math.hypot(bx - ax, by - ay)
    return total


def straight_distance(a, b):
    """Straight-line distance between two poses, for the "is this a loop" test."""
    return math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
