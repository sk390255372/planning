# -*- coding: utf-8 -*-
"""bench_plan -- measure the thing the port was for.

WHAT IT ANSWERS
---------------
1. **Does threading actually pay on this machine?** Same DLL, same groups, only
   ``batch_threads`` changes. The batch code is already a thread pool with an
   atomic work counter, so this measures the pool, not our wrapper.
2. **Is the answer the same at 1 and 8 threads?** It must be -- the search is
   deterministic per query and threads only decide which query runs where. A
   difference here is a bug, not noise.
3. **What does dual_pass cost in memory and buy in time?** The ArcMap build had it
   switched off because a 32-bit process could not afford the peak.

HOW TO READ THE OUTPUT
----------------------
``expanded`` is the node count: it should be IDENTICAL across thread counts, which
is what makes the timing comparison honest. If it moves, the box or the tuning
changed, not just the parallelism.

Run it with the QGIS Python (it reads shapefiles through qgis.core):

    tools\\run_tests.bat --only nothing        (just to sanity-check the env)
    "<QGIS>\\apps\\Python312\\python.exe" tools\\bench_plan.py --groups N

or simply:

    tools\\bench_plan.bat
"""
from __future__ import print_function

import argparse
import io
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
PARENT = os.path.dirname(PLUGIN)
for _path in (PARENT, HERE):
    if _path not in sys.path:
        sys.path.insert(0, _path)

BASELINE = os.path.join(PARENT, "baseline")


def _groups(count):
    """Groups from the frozen ledger, or synthetic ones derived from the FE."""
    path = os.path.join(BASELINE, "groups_db496ff633.json")
    if os.path.exists(path):
        data = json.loads(io.open(path, "rb").read().decode("utf-8"))
        groups = [g for g in (data.get("groups") or [])
                  if "start" in g and "end" in g]
        if groups:
            return groups[:count] if count else groups

    # Fallback: a grid of short manoeuvres inside the FE's own extent.
    from qgis.core import QgsVectorLayer
    layer = QgsVectorLayer(os.path.join(BASELINE, "FE.shp"), "FE", "ogr")
    ext = layer.extent()
    cx, cy = ext.center().x(), ext.center().y()
    out = []
    for i in range(count or 4):
        out.append({"group_no": i + 1,
                    "start": [cx - 20.0 + 4.0 * i, cy - 20.0, 0.0],
                    "end": [cx + 20.0 + 4.0 * i, cy - 15.0, 0.0],
                    "trailer_phi": None})
    return out


def _rings():
    from qgis.core import QgsVectorLayer
    from port_planner.qgisio import read as READ
    layer = QgsVectorLayer(os.path.join(BASELINE, "FE.shp"), "FE", "ogr")
    if not layer.isValid():
        raise SystemExit(u"找不到 %s" % os.path.join(BASELINE, "FE.shp"))
    return READ.read_rings(layer)


def _tuning(threads, dual_pass):
    from port_planner.core import config as CFG
    from port_planner.planner import tuning as TUNING
    store = CFG.DictStore({"threads": int(threads),
                           "dual_pass": bool(dual_pass),
                           "fast_box": True})
    return TUNING.build(CFG.Config(store))


def _signature(results):
    """A cheap fingerprint of the answer, to compare runs."""
    parts = []
    for qid in sorted(results):
        record = results[qid]
        parts.append(u"%d:%d:%.9f:%d"
                     % (qid, record["code"],
                        float(record.get("length") or 0.0),
                        int(record.get("expanded") or 0)))
    return u"|".join(parts)


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--groups", type=int, default=0,
                        help=u"用前 N 组（0 = 全部）")
    parser.add_argument("--threads", default="1,2,4,8",
                        help=u"要对比的线程数，逗号分隔")
    parser.add_argument("--per-group", action="store_true",
                        help=u"打印每个组的展开次数，看时间集中在哪几组")
    parser.add_argument("--no-dual", action="store_true",
                        help=u"全部关掉双趟")
    parser.add_argument("--chunk", type=int, default=0,
                        help=u"每次调用几条查询（0 = 按线程数自动）")
    args = parser.parse_args(argv)

    from qgis.core import QgsApplication
    if QgsApplication.instance() is None:
        QgsApplication.setPrefixPath(os.environ.get("QGIS_PREFIX_PATH", u""), True)
        app = QgsApplication([], True)
        app.initQgis()

    from port_planner.planner import bridge as BRIDGE
    from port_planner.planner import abi as ABI
    from port_planner.services import plan as PLAN

    rings = _rings()
    groups = _groups(args.groups)
    queries, skipped = PLAN.groups_to_queries(groups, rings, snap=True)
    print(u"FE 环 %d 个；组 %d 个（跳过 %d）；ABI %s"
          % (len(rings), len(queries), len(skipped),
             u", ".join(u"%s=%d" % (k, v)
                        for k, v in sorted(ABI.read_layout(
                            BRIDGE.Core().lib).items()))))
    if not queries:
        print(u"没有可跑的查询")
        return 1

    baseline_signature = None
    rows = []
    for threads in [int(t) for t in args.threads.split(",") if t.strip()]:
        tuning = _tuning(threads, not args.no_dual)
        core = BRIDGE.Core()
        started = time.time()
        results = core.plan(queries, rings, tuning,
                            chunk=(args.chunk or None))
        elapsed = time.time() - started
        total_expanded = sum(int(r.get("expanded") or 0)
                             for r in results.values())
        ok = sum(1 for r in results.values() if r["code"] == 0)
        signature = _signature(results)
        if baseline_signature is None:
            baseline_signature = signature
        same = (signature == baseline_signature)
        rows.append((threads, elapsed, ok, total_expanded, same))
        print(u"threads=%-2d  %7.2f s  %2d/%d 成功  展开 %s  与 1 线程一致：%s"
              % (threads, elapsed, ok, len(queries),
                 u"{:,}".format(total_expanded),
                 u"是" if same else u"**否**"))

    if args.per_group and rows:
        tuning = _tuning(4, not args.no_dual)
        core = BRIDGE.Core()
        results = core.plan(queries, rings, tuning, chunk=None)
        detail = sorted(((int(r.get("expanded") or 0), r.get("code"),
                          r.get("group_no"))
                         for r in results.values()), reverse=True)
        total = sum(d[0] for d in detail) or 1
        print(u"\n按展开次数排序（前 8）：")
        for expanded, code, group_no in detail[:8]:
            print(u"  组 %-4s code=%-3s 展开 %10s  %5.1f%%"
                  % (group_no, code, u"{:,}".format(expanded),
                     100.0 * expanded / total))
        top = detail[0][0]
        print(u"最重的一组占 %.1f%% —— 单条查询在 DLL 内部是串行的，"
              u"所以线程只能压缩其余部分。" % (100.0 * top / total))

    if len(rows) > 1:
        first = rows[0][1]
        best = min(row[1] for row in rows)
        print(u"\n最快 %.2f s（threads=%d），相对单线程 %.2fx"
              % (best, [r[0] for r in rows if r[1] == best][0], first / best))
        if not all(row[4] for row in rows):
            print(u"\n注意：不同线程数结果不一致 —— 这是 bug，不是噪声。")
            return 2

    print(u"\n| threads | wall (s) | ok | expanded | 与 1 线程一致 |")
    print(u"|---|---|---|---|---|")
    for threads, elapsed, ok, expanded, same in rows:
        print(u"| %d | %.2f | %d/%d | %s | %s |"
              % (threads, elapsed, ok, len(queries), u"{:,}".format(expanded),
                 u"是" if same else u"否"))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
