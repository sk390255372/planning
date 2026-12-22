# -*- coding: utf-8 -*-
"""The Run pipeline, without the DLL.

``plan_groups`` and ``write_results`` are separate for exactly this reason: the
planning half can be driven by a fake core, and the writing half by synthetic
results, so everything except "call the C++ library" is under test before the
compiler is even installed.

The fake core returns what the real one returns -- a dict per qid with code, path,
frames and counters -- so the code under test is the real code, not a stub.
"""
from __future__ import print_function

import math
import os
import shutil
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsApplication, QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.core import convention as K
from port_planner.planner import abi
from port_planner.qgisio import crs as CRS
from port_planner.qgisio import output as OUT
from port_planner.qgisio import read as READ
from port_planner.services import plan as PLAN
from port_planner.services import report as REPORT
from port_planner.services import store as STORE

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.path.dirname(HERE)
BASELINE = os.path.join(os.path.dirname(PLUGIN), "baseline")

_STATE = {"tmp": None, "fe": None}


def _setup():
    """A project with the real FE, an empty output path, and a scratch store."""
    if _STATE["tmp"] is not None:
        return _STATE["tmp"]
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-plan-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")

    fe_src = os.path.join(BASELINE, "FE.shp")
    assert os.path.exists(fe_src), fe_src
    fe_dir = os.path.join(tmp, "data")
    os.makedirs(fe_dir)
    for suffix in (".shp", ".shx", ".dbf", ".prj", ".cpg"):
        src = os.path.join(BASELINE, "FE" + suffix)
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(fe_dir, "FE" + suffix))
    _STATE["fe"] = os.path.join(fe_dir, "FE.shp")

    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))
    STORE.reset_settings()
    layer = QgsVectorLayer(_STATE["fe"], u"围栏", "ogr")
    assert layer.isValid()
    project.addMapLayer(layer)
    CRS.ensure_project_crs()

    cfg = STORE.config()
    cfg.set("out", os.path.join(tmp, "forward_paths.gpkg"))
    return tmp


def _fe_extent_centre():
    layer = QgsVectorLayer(_STATE["fe"], u"FE", "ogr")
    ext = layer.extent()
    return (ext.center().x(), ext.center().y())


class FakeCore(object):
    """Returns a straight 4-frame path for every query that is asked to succeed."""

    def __init__(self, succeed=True, code=0):
        self.succeed = succeed
        self.code = code
        self.calls = []

    def plan(self, queries, rings, tuning, chunk=None, progress=None,
             cancel=None, guides=None):
        self.calls.append({"n": len(queries), "rings": len(rings),
                           "chunk": chunk,
                           "threads": tuning.batch_threads,
                           "max_expanded": tuning.max_expanded,
                           "dual_pass": tuning.dual_pass})
        out = {}
        for q in queries:
            if not self.succeed:
                out[q["qid"]] = {"qid": q["qid"], "code": self.code,
                                 "path": [], "vehicle": [], "trailer": [],
                                 "expanded": 10, "anytime_stop": 0,
                                 "cost": 0.0, "best_dist": 5.0}
                continue
            start = (q["sx"], q["sy"])
            end = (q["ex"], q["ey"])
            steps = 8
            path = []
            for i in range(steps + 1):
                t = float(i) / steps
                path.append((start[0] + (end[0] - start[0]) * t,
                             start[1] + (end[1] - start[1]) * t, q["sphi"]))
            frames = [[(p[0], p[1]), (p[0] + 1.0, p[1]),
                       (p[0] + 1.0, p[1] + 1.0), (p[0], p[1] + 1.0)]
                      for p in path[:4]]
            out[q["qid"]] = {"qid": q["qid"], "code": 0, "path": path,
                             "vehicle": frames, "trailer": frames,
                             "expanded": 1234, "anytime_stop": 0,
                             "cost": 42.0, "best_dist": 0.0}
        if progress is not None:
            progress(len(queries), len(queries))
        return out


def _fresh(name):
    """A private output path and an empty group queue for one test.

    The tests share a scratch folder, so a test that writes must not inherit the
    rows (or the "already written" flags) of the test before it -- otherwise the
    count assertion measures the test order, not the behaviour.
    """
    tmp = _setup()
    cfg = STORE.config()
    cfg.set("out", os.path.join(tmp, "out_%s.gpkg" % name))
    ledger = STORE.ledger(cfg)
    if os.path.exists(ledger.path):
        os.remove(ledger.path)
    return cfg, ledger


def _groups(n=3):
    cx, cy = _fe_extent_centre()
    groups = []
    for i in range(n):
        groups.append({
            "group_no": i + 1,
            "start": [cx - 20.0 + i * 3.0, cy - 20.0, 0.0],
            "end": [cx + 20.0 + i * 3.0, cy - 18.0, math.radians(2.0)],
            "trailer_phi": None,
            "written": False,
            "ever_written": False,
        })
    return groups


# ---------------------------------------------------------------------------
def test_uturn_is_not_classified_as_tight_pose():
    queries = [
        {u"group": {u"start": [0.0, 0.0, 0.0],
                    u"end": [0.0, 12.0, math.pi]}},
    ]
    tight, uturn = PLAN._tight_counts(queries)
    assert tight == 0 and uturn == 1, (tight, uturn)
    queries = [
        {u"group": {u"start": [0.0, 0.0, 0.0],
                    u"end": [12.0, 0.0, math.pi / 2.0]}},
    ]
    tight, uturn = PLAN._tight_counts(queries)
    assert tight == 1 and uturn == 0, (tight, uturn)


def test_obstacles_come_from_the_real_fe():
    _setup()
    cfg = STORE.config()
    rings, layer, problem = PLAN.obstacles(cfg)
    assert problem is None, problem
    assert len(rings) >= 95, len(rings)
    assert layer is not None and READ.is_polygon(layer)


def test_a_project_without_polygons_refuses_instead_of_planning_nothing():
    """No polygon in the project must be an ERROR, not "no obstacles".

    The layer is HIDDEN, not removed: QgsProject.removeMapLayer() takes ownership
    and DELETES the layer, so re-adding it raises "wrapped C/C++ object has been
    deleted" -- and in a shared process that also breaks every later test.
    Renaming it to a product name is enough: discovery skips those.
    """
    _setup()
    from port_planner.qgisio import layers as LAYERS
    polygon = None
    for layer in LAYERS.project_layers():
        if READ.is_polygon(layer):
            polygon = layer
            break
    assert polygon is not None, "the fixture must give us a polygon layer"
    original = polygon.name()
    polygon.setName(u"forward_paths_preview")      # a product name: skipped
    try:
        rings, layer, problem = PLAN.obstacles(STORE.config())
        assert rings == [] and layer is None
        assert u"多边形" in problem, problem
    finally:
        polygon.setName(original)


def test_goal_heading_is_snapped_to_the_fence():
    _setup()
    rings = [[(0.0, 0.0), (100.0, 0.0)]]
    group = {"group_no": 1, "start": [10.0, 10.0, 0.0],
             "end": [50.0, 1.0, math.radians(2.0)], "trailer_phi": None}
    queries, skipped = PLAN.groups_to_queries([group], rings, snap=True)
    assert not skipped
    q = queries[0]
    assert abs(q["ephi"]) < 1e-9, q["ephi"]
    assert u"摆正" in q["note"], q["note"]


def test_a_far_fence_does_not_move_the_heading():
    _setup()
    rings = [[(0.0, 0.0), (100.0, 0.0)]]
    group = {"group_no": 1, "start": [10.0, 40.0, 0.0],
             "end": [50.0, 40.0, math.radians(2.0)], "trailer_phi": None}
    queries, _sk = PLAN.groups_to_queries([group], rings, snap=True)
    assert abs(queries[0]["ephi"] - math.radians(2.0)) < 1e-12
    assert queries[0]["note"] == u""


def test_a_group_with_a_broken_pose_is_reported_not_planned():
    _setup()
    groups = [{"group_no": 1, "start": [0.0, 0.0], "end": [1.0, 1.0, 0.0]},
              {"group_no": 2, "start": [0.0, 0.0, 0.0],
               "end": [float("nan"), 1.0, 0.0]}]
    queries, skipped = PLAN.groups_to_queries(groups, [], snap=False)
    assert queries == []
    assert len(skipped) == 2, skipped


def test_planning_without_the_dll_reports_how_to_build_it():
    """The message a missing DLL must produce -- checked by hiding it, not by
    hoping the machine has not built one yet (it has)."""
    _setup()
    from port_planner.planner import abi as ABI
    original = ABI.default_dll_path
    ABI.default_dll_path = lambda: os.path.join(tempfile.gettempdir(),
                                                "definitely_not_built.dll")
    # this test is about the missing-DLL path: a cache hit would answer instead.
    # `cache` is a FORCED key now (its stored value is ignored), so it cannot be turned
    # off; the test clears the cache file instead.
    import os as _os
    from port_planner.services import cache as _CACHE
    _path = _CACHE.cache_path(STORE.config())
    if _path and _os.path.exists(_path):
        _os.remove(_path)
    try:
        results, rep = PLAN.plan_groups(STORE.config(), _groups(2))
    finally:
        ABI.default_dll_path = original
    assert results == {}
    joined = u"\n".join(rep.errors)
    assert u"build_x64" in joined, joined


def test_plan_groups_uses_the_fake_core_and_measures_paths():
    _setup()
    core = FakeCore()
    results, rep = PLAN.plan_groups(STORE.config(), _groups(3), core=core)
    assert not rep.errors, rep.errors
    assert len(results) == 3
    assert core.calls and core.calls[0]["n"] == 3
    for record in results.values():
        assert record["code"] == 0
        assert record["length"] > 0.0
        assert record["group_no"] in (1, 2, 3)


def test_a_loop_is_refused_as_code_7():
    """A path longer than 2x the straight distance is a planner driving in
    circles, not a solution -- the old build rejected it for the same reason."""

    class LoopCore(FakeCore):
        def plan(self, queries, rings, tuning, chunk=None, progress=None,
                 cancel=None, guides=None):
            out = {}
            for q in queries:
                path = [(q["sx"] + 30.0 * math.cos(t / 10.0),
                         q["sy"] + 30.0 * math.sin(t / 10.0), q["sphi"])
                        for t in range(60)]
                out[q["qid"]] = {"qid": q["qid"], "code": 0, "path": path,
                                 "vehicle": [], "trailer": [], "expanded": 5,
                                 "anytime_stop": 0, "cost": 1.0,
                                 "best_dist": 0.0}
            return out

    _setup()
    results, _rep = PLAN.plan_groups(STORE.config(), _groups(1), core=LoopCore())
    record = list(results.values())[0]
    assert record["code"] == abi.CODE_ODD_PATH, record["code"]
    assert record.get("loop_ratio", 0) > 2.0


def test_run_writes_the_layer_and_stamps_the_groups():
    cfg, ledger = _fresh("stamp")
    for group in _groups(3):
        ledger.add_group(group["start"], group["end"], group["trailer_phi"])

    rep, summary = PLAN.run(cfg, core=FakeCore())
    assert not rep.errors, rep.errors
    assert summary.get("written") == 3, summary

    layer, _created = OUT.ensure_output(cfg.get("out"))
    rows = OUT.read_rows(layer)
    assert len(rows) == 3, len(rows)
    assert sorted(int(r["GROUP_NO"]) for r in rows) == [1, 2, 3]
    assert all(int(r["CODE_NO"]) == 0 for r in rows)

    stamped = [g for g in ledger.load() if g.get("written")]
    assert len(stamped) == 3, stamped


def test_a_second_run_plans_nothing():
    cfg, ledger = _fresh("second")
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])

    PLAN.run(cfg, core=FakeCore())
    rep, summary = PLAN.run(cfg, core=FakeCore())
    assert summary == {}
    assert any(u"没有待规划的组" in m for m in rep.warnings), rep.warnings


def test_a_failed_plan_writes_no_row_and_leaves_the_group_pending():
    cfg, ledger = _fresh("failed")
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    before = len(OUT.read_rows(OUT.ensure_output(cfg.get("out"))[0]))

    rep, summary = PLAN.run(cfg, core=FakeCore(succeed=False, code=3))
    assert summary == {}
    assert any(u"未成功" in m for m in rep.warnings), rep.items
    after = len(OUT.read_rows(OUT.ensure_output(cfg.get("out"))[0]))
    assert after == before, (before, after)
    assert not [g for g in ledger.load() if g.get("written")]


def test_an_fe_with_drivable_types_is_called_out():
    """The Wanhai OB export mixes 限速区/空隙 into the obstacle layer; a pose
    inside one of those comes back code 2 with no explanation. Say it up front."""
    _setup()
    from qgis.core import (QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer)

    layer = QgsVectorLayer("Polygon?crs=EPSG:3857&field=area_type:string(32)",
                           "fe_mixed", "memory")
    for kind, x in ((u"static_obstacle", 0.0), (u"speed_limit_area", 20.0),
                    (u"gap", 40.0)):
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolygonXY(
            [[QgsPointXY(x, 0.0), QgsPointXY(x + 5, 0.0),
              QgsPointXY(x + 5, 5.0), QgsPointXY(x, 5.0)]]))
        feature["area_type"] = kind
        layer.dataProvider().addFeatures([feature])

    warnings = PLAN.fe_warnings(layer)
    assert warnings, "a warning is required"
    text = u" ".join(message for _level, message in warnings)
    assert u"speed_limit_area" in text, text
    assert u"gap" in text, text
    assert u"可行驶" in text, text


def test_a_clean_fe_produces_no_warning():
    _setup()
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer
    layer = QgsVectorLayer("Polygon?crs=EPSG:3857&field=area_type:string(32)",
                           "fe_clean", "memory")
    feature = QgsFeature(layer.fields())
    feature.setGeometry(QgsGeometry.fromPolygonXY(
        [[QgsPointXY(0, 0), QgsPointXY(5, 0), QgsPointXY(5, 5)]]))
    feature["area_type"] = u"static_obstacle"
    layer.dataProvider().addFeatures([feature])
    assert PLAN.fe_warnings(layer) == []


def test_a_collision_is_explained_with_the_ring_count():
    """"终点位姿撞障碍" alone is unactionable; the report must say where."""
    _setup()
    rings = [[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]]
    count, nearest = PLAN.explain_collision((5.0, 5.0), rings)
    assert count == 1, count
    assert nearest is not None and nearest < 10.0
    count_outside, nearest_outside = PLAN.explain_collision((40.0, 5.0), rings)
    assert count_outside == 0
    assert abs(nearest_outside - 30.0) < 1e-9


def test_code_2_is_explained_instead_of_crashing():
    """THE bug: the collision note read query["end"], which does not exist, so a
    group coming back as code 2 turned the whole Run into "规划失败: 'end'".
    A diagnostic must never break the run it diagnoses."""
    cfg, ledger = _fresh("code2")
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    rep, summary = PLAN.run(cfg, core=FakeCore(succeed=False, code=2))
    assert summary.get("written", 0) == 0
    text = u"\n".join(m for _l, m in rep.items)
    assert u"终点" in text, text
    assert u"撞障碍" in text, text


def test_code_1_is_explained_instead_of_crashing():
    cfg, ledger = _fresh("code1")
    ledger.add_group([0.2, 0.2, 0.0], [10.0, 0.0, 0.0])
    rep, summary = PLAN.run(cfg, core=FakeCore(succeed=False, code=1))
    assert summary.get("written", 0) == 0
    text = u"\n".join(m for _l, m in rep.items)
    assert u"起点" in text, text
    assert u"撞障碍" in text, text


def test_a_clear_point_that_the_rig_cannot_hold_is_explained_by_the_dll():
    """The case that made the operator ask "why does ArcMap do this?": the goal
    POINT is 2 m from an obstacle, but the 6.37 m tractor + 14.14 m trailer at that
    heading still overlaps it. The report must say so with DLL evidence, not guess."""
    cfg, ledger = _fresh("rig")
    # a goal well OUTSIDE the fence, so the "inside a ring" branch does not fire
    # and the rig-level branch is the one under test
    ledger.add_group([0.0, 0.0, 0.0], [5000.0, 5000.0, 0.0])

    class _RigCore(object):
        """Answers code 2 for the plan, code 1 for the zero-length pose probe."""

        def plan(self, queries, rings, tuning, **kwargs):
            out = {}
            for query in queries:
                zero = (abs(query["sx"] - query["ex"]) < 1e-9 and
                        abs(query["sy"] - query["ey"]) < 1e-9)
                code = 1 if zero else 2
                out[query["qid"]] = {"code": code, "path": [], "length": 0.0,
                                     "expanded": 0, "reason": u""}
            return out

    rep, _summary = PLAN.run(cfg, core=_RigCore())
    text = u"\n".join(m for _l, m in rep.items)
    assert u"整车" in text, text
    assert u"6.37" in text and u"14.14" in text, text
    assert u"往路中间挪" in text, text


def test_the_summary_carries_the_layer_so_the_view_can_follow_it():
    """A path can be written correctly and still be invisible: the operator is
    looking at another corner, or the layer was open before the write. The GUI can
    only fix that if finish() hands it the layer."""
    cfg, ledger = _fresh("summary")
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    rep, summary = PLAN.run(cfg, core=FakeCore(succeed=True))
    assert summary.get("written") == 1, summary
    layer = summary.get("layer")
    assert layer is not None, summary
    assert layer.featureCount() == 1
    assert summary.get("out_path"), summary


def test_describe_output_lists_each_path_in_words():
    """The operator asked "how do I see this line's attributes" while looking at a
    selected path. One button must answer it without opening an attribute table."""
    cfg, ledger = _fresh("describe")
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    rep, summary = PLAN.run(cfg, core=FakeCore(succeed=True))
    assert summary.get("written") == 1, summary

    rep2, rows = PLAN.describe_output(cfg)
    assert len(rows) == 1, rows
    text = u"\n".join(m for _l, m in rep2.items)
    assert u"1 条路径" in text, text
    assert u"组 1" in text, text
    assert u"PATH_ID" in text, text
    assert u"m " in text or u" m" in text, text


def test_describe_output_says_so_when_there_is_nothing_yet():
    cfg, _ledger = _fresh("describe-empty")
    rep, rows = PLAN.describe_output(cfg)
    assert rows == []
    text = u"\n".join(m for _l, m in rep.items)
    assert u"空的" in text, text


class _GuidedCore(object):
    """Records whether a corridor was handed over, and answers a fixed code."""

    def __init__(self, code=0, retry_code=0):
        self.code = code
        self.retry_code = retry_code
        self.calls = []

    def plan(self, queries, rings, tuning, **kwargs):
        guided = kwargs.get("guides") is not None
        self.calls.append(guided)
        code = self.code if guided else self.retry_code
        return dict((q["qid"], {"code": code, "path": [(0.0, 0.0, 0.0),
                                                      (5.0, 0.0, 0.0)],
                                "length": 5.0, "expanded": 1, "reason": u""})
                    for q in queries)


def _cfg_with_corridor(tag):
    from port_planner.services import guide as GUIDE
    cfg, ledger = _fresh(tag)
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    cfg.set("guide_mode", u"auto")
    layer = GUIDE.guide_layer(cfg, create=True)
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    feature = QgsFeature(layer.fields())
    feature.setGeometry(QgsGeometry.fromPolylineXY(
        [QgsPointXY(0.0, 0.0), QgsPointXY(5.0, 0.0), QgsPointXY(10.0, 0.0)]))
    feature[u"GROUP_NO"] = 1
    layer.dataProvider().addFeatures([feature])
    return cfg


def test_a_successful_guided_run_says_the_corridor_was_used():
    """The count was only computed when something FAILED, so the normal case --
    every group solved through its corridor -- reported "0 组用了走廊"."""
    cfg = _cfg_with_corridor("guided-ok")
    core = _GuidedCore(code=0)
    rep, _summary = PLAN.run(cfg, core=core)
    text = u"\n".join(m for _l, m in rep.items)
    assert core.calls and core.calls[0] is True, core.calls
    assert u"1 组带走廊" in text and u"1 组由引导直接求出" in text, text
    assert u"0 组用了走廊" not in text, text


def test_a_fallback_run_is_reported_as_a_fallback():
    cfg = _cfg_with_corridor("guided-fallback")
    core = _GuidedCore(code=5, retry_code=0)
    rep, _summary = PLAN.run(cfg, core=core)
    text = u"\n".join(m for _l, m in rep.items)
    assert u"回退自由搜索" in text, text


def test_a_cached_group_skips_the_planner_entirely():
    """The point of the cache: on the second Run of unchanged groups the core is not
    called at all."""
    cfg, ledger = _fresh("cache-hit")
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    cfg.set("cache", True)

    first = FakeCore(succeed=True)
    rep, summary = PLAN.run(cfg, core=first)
    assert summary.get("written") == 1, summary
    assert first.calls, "the first run must plan"

    # a Run only takes pending groups; redrawing the very same line is what a user
    # does when they want it re-planned -- and with identical poses the cache must
    # answer instead of the planner
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    second = FakeCore(succeed=True)
    rep2, summary2 = PLAN.run(cfg, core=second)
    assert second.calls == [], "a cache hit must not touch the planner"
    assert summary2.get("written") == 1, summary2
    text = u"\n".join(m for _l, m in rep2.items)
    assert u"命中缓存" in text, text


def test_a_u_turn_is_not_rejected_as_a_loop():
    """The real yard produced two 掉头 groups (127 deg -> -52 deg) whose paths are
    several times the straight distance. That is a trailer sweeping a circle, not a
    loop, and the old fixed ratio threw both away."""
    from port_planner.planner import abi as ABI

    def _record(ratio):
        start = [0.0, 0.0, 2.2]          # ~127 degrees
        end = [13.0, -12.0, -0.9]        # ~-52 degrees, a U-turn
        straight = math.hypot(end[0] - start[0], end[1] - start[1])
        path = [(start[0] + straight * ratio * t / 10.0, 0.0, 0.0)
                for t in range(11)]
        query = {"qid": 0, "group": {"group_no": 1, "start": start, "end": end}}
        record = {"qid": 0, "code": 0, "path": path, "expanded": 1}
        from port_planner.services import report as REPORT
        report = REPORT.Report(u"t")
        return PLAN._postprocess([query], {0: record}, report)[0]

    assert _record(4.0)["code"] == 0, "a 4x path on a U-turn must be accepted"
    assert _record(10.5)["code"] == 0, "a 10.5x U-turn sweep must be accepted"
    assert _record(12.0)["code"] == ABI.CODE_ODD_PATH, "12x is still a loop"


def test_copying_groups_and_rerunning_with_the_same_fence_hits_the_cache():
    """The point of 复制组 is an FE comparison, and the first half of that comparison
    (same fence, same poses) must not re-plan: the cache key covers the fence's
    identity, so an unchanged fence is a hit and only a changed one costs a run."""
    from port_planner.services import groups as GROUPS

    cfg, ledger = _fresh("copy-cache")
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    cfg.set("cache", True)

    first = FakeCore(succeed=True)
    PLAN.run(cfg, core=first)
    assert first.calls, "the first run must plan"

    numbers = [r["group_no"] for r in GROUPS.history_rows(cfg)]
    assert numbers, "history must remember the group"
    GROUPS.copy_to_pending(cfg, numbers)

    second = FakeCore(succeed=True)
    PLAN.run(cfg, core=second)
    assert second.calls == [], "same fence + same poses must be a cache hit"


def test_a_short_manoeuvre_is_allowed_to_wander():
    """Turning a 14 m trailer through 90 degrees inside a 20 m gap needs room to swing;
    the ratio that is right over 100 m called a 30 m path a loop and threw the group
    away."""
    from port_planner.planner import abi as ABI
    from port_planner.services import report as REPORT

    def _code(distance, ratio, turn_deg=90.0):
        start = [0.0, 0.0, 0.0]
        end = [distance, 0.0, math.radians(turn_deg)]
        straight = math.hypot(end[0] - start[0], end[1] - start[1])
        path = [(start[0] + straight * ratio * t / 10.0, 0.0, 0.0)
                for t in range(11)]
        query = {"qid": 0, "group": {"group_no": 1, "start": start, "end": end}}
        record = {"qid": 0, "code": 0, "path": path, "expanded": 1}
        return PLAN._postprocess([query], {0: record}, REPORT.Report(u"t"))[0]["code"]

    # 18 m move, 5x the straight distance: allowed (was rejected as a loop).
    # The allowance at 18 m is 2 + 2 + 4*(1-18/25) = 5.12, just above 5.
    assert _code(18.0, 5.0) == 0
    # the same ratio over a long move is still a loop
    assert _code(120.0, 8.0) == ABI.CODE_ODD_PATH


def test_a_flatbed_goal_behind_gets_a_fast_single_pass():
    """The user's one-group run spent 260 s: a flatbed with the goal behind the
    start heading, no reverse, and a start in a narrow slot. The behind pass is
    bounded and single-threaded so that class answers in seconds, and the report
    says what to move. Normal flatbed groups keep the full tuning."""
    cfg, _ledger = _fresh("behind-fast")
    cfg.set("vehicle_profile", "flatbed")
    group = {"group_no": 1, "start": [0.0, 0.0, 0.0],
             "end": [-20.0, 0.0, 0.0], "trailer_phi": None, "written": False}
    core = FakeCore(succeed=False, code=5)
    results, rep = PLAN.plan_groups(cfg, [group], core=core)
    assert results and results[0]["code"] == 5, results
    assert core.calls, "the query must still reach the planner"
    call = core.calls[0]
    assert call["max_expanded"] == PLAN.BEHIND_FLATBED_MAX_EXPANDED, call
    assert call["dual_pass"] == 0, call
    text = u"\n".join(message for _level, message in rep.items)
    assert u"车头后方" in text, text
    assert u"快速预算" in text or u"快速判定" in text, text
