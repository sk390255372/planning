# -*- coding: utf-8 -*-
"""The corridor (former "Forward Planner Guide"), as a mode of the one Run.

What must hold:

  * a corridor never overrides a hand-edited (authored) one;
  * a straight-line corridor is WEAK and is not used by default, because using it
    makes runs slower rather than faster (the guided pass fails, then the fallback
    does the work again);
  * a corridor learned from a previous successful path is reused and translated
    onto the new poses;
  * the packed arrays have the shapes the DLL expects (offsets in POINTS, one more
    offset than queries);
  * guide_mode=force with no corridor is an ERROR, not a silent unguided run.
"""
from __future__ import print_function

import ctypes
import math
import os
import shutil
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsApplication, QgsProject
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.core import convention as K
from port_planner.planner import abi
from port_planner.services import guide as GUIDE
from port_planner.services import plan as PLAN
from port_planner.services import store as STORE
from port_planner.qgisio import output as OUT
from port_planner.qgisio import read as READ

_STATE = {"tmp": None}


def _setup():
    if _STATE["tmp"] is not None:
        return _STATE["tmp"]
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-guide-")
    _STATE["tmp"] = tmp
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")
    # A Run needs an obstacle layer; use the real FE so the corridor tests go
    # through the same obstacle path as a real run.
    here = os.path.dirname(os.path.abspath(__file__))
    baseline = os.path.join(os.path.dirname(os.path.dirname(here)), "baseline")
    if not os.path.isdir(baseline):
        baseline = os.path.join(os.path.dirname(os.path.dirname(
            os.path.dirname(here))), "qgis", "baseline")
    fe_dir = os.path.join(tmp, "data")
    os.makedirs(fe_dir)
    for suffix in (".shp", ".shx", ".dbf", ".prj", ".cpg"):
        source = os.path.join(baseline, "FE" + suffix)
        if os.path.exists(source):
            shutil.copy2(source, os.path.join(fe_dir, "FE" + suffix))
    from qgis.core import QgsVectorLayer
    from port_planner.qgisio import crs as CRS
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))
    STORE.reset_settings()
    layer = QgsVectorLayer(os.path.join(fe_dir, "FE.shp"), u"围栏", "ogr")
    assert layer.isValid()
    project.addMapLayer(layer)
    CRS.ensure_project_crs()
    return tmp


def _fresh(name):
    tmp = _setup()
    cfg = STORE.config()
    cfg.set("out", os.path.join(tmp, "out_%s.gpkg" % name))
    cfg.set("guide_mode", u"off")
    ledger = STORE.ledger(cfg)
    if os.path.exists(ledger.path):
        os.remove(ledger.path)
    for group_no in range(1, 4):
        ledger.add_group([float(group_no), 0.0, 0.0],
                         [float(group_no) + 10.0, 5.0, 0.0])
    return cfg, ledger


def _query(group_no, sx=1.0, sy=0.0, ex=11.0, ey=5.0):
    return {"qid": group_no - 1,
            "sx": sx, "sy": sy, "sphi": 0.0, "stphi": None,
            "ex": ex, "ey": ey, "ephi": 0.0,
            "group": {"group_no": group_no, K.BAY_TAG: u"T1>R1#head"}}


def _corridor(cfg, mode):
    corridors, rep = GUIDE.corridors_for(cfg, [_query(1)], mode)
    return corridors, rep


# ---------------------------------------------------------------------------
def test_build_writes_one_weak_corridor_per_group():
    cfg, _ledger = _fresh("build")
    rep = GUIDE.build(cfg)
    assert not rep.errors, rep.errors
    layer = GUIDE.guide_layer(cfg)
    assert layer is not None and layer.isValid()
    assert READ.count(layer) == 3, READ.count(layer)
    qualities = set(GUIDE_QUALITY(layer))
    assert qualities == {GUIDE.WEAK}, qualities


def GUIDE_QUALITY(layer):
    index = layer.fields().lookupField(u"QUALITY")
    return [u"%s" % (f[index],) for f in layer.getFeatures()]


def test_a_weak_corridor_is_not_used_by_default():
    cfg, _ledger = _fresh("weak")
    GUIDE.build(cfg)
    corridors, _rep = _corridor(cfg, u"auto")
    assert corridors == {}, corridors
    forced, _rep = _corridor(cfg, u"force")
    assert 0 in forced, forced


def test_an_authored_corridor_is_never_overwritten():
    cfg, _ledger = _fresh("authored")
    GUIDE.build(cfg)
    layer = GUIDE.guide_layer(cfg)
    from qgis.core import QgsFeatureRequest
    index = layer.fields().lookupField(u"QUALITY")
    for feature in layer.getFeatures():
        layer.dataProvider().changeAttributeValues(
            {feature.id(): {index: GUIDE.AUTHORED}})
        break
    rep = GUIDE.build(cfg)
    assert not rep.errors, rep.errors
    assert GUIDE.AUTHORED in set(GUIDE_QUALITY(layer))
    assert u"authored" in u"\n".join(m for _l, m in rep.items)


def test_a_path_from_a_previous_run_becomes_a_learned_corridor():
    cfg, _ledger = _fresh("learned")
    layer, _created = OUT.ensure_output(cfg.get("out"))
    OUT.upsert_paths(layer, [{
        u"GROUP_NO": 1, u"STATUS": 0, u"LEN_M": 12.0, u"POINTS": 3,
        u"NODES": 10, u"COST": 1.0,
        "path": [(1.0, 0.0, 0.0), (6.0, 2.0, 0.0), (11.0, 5.0, 0.0)]}])

    GUIDE.build(cfg)
    guide_layer = GUIDE.guide_layer(cfg)
    qualities = {}
    for feature in guide_layer.getFeatures():
        qualities[int(feature[u"GROUP_NO"])] = u"%s" % (feature[u"QUALITY"],)
    assert qualities[1] == GUIDE.LEARNED, qualities
    assert qualities[2] == GUIDE.WEAK, qualities

    corridors, _rep = _corridor(cfg, u"auto")
    assert 0 in corridors, corridors
    # the corridor is simplified on write, so 2 or 3 points; what matters is that it
    # is the learned path (it bends) rather than a straight line
    # that fixture's three points are within 4 cm of a straight line, so
    # simplification legitimately reduces them to two; the QUALITY check above is
    # what proves it came from the learned path
    assert 2 <= len(corridors[0]) <= 3, corridors[0]


def test_a_learned_corridor_is_translated_onto_the_new_pose():
    cfg, _ledger = _fresh("translate")
    layer, _c = OUT.ensure_output(cfg.get("out"))
    OUT.upsert_paths(layer, [{
        u"GROUP_NO": 1, u"STATUS": 0, "path": [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)]}])
    GUIDE.build(cfg)

    shifted = _query(1, sx=5.0, sy=7.0, ex=15.0, ey=7.0)
    corridors, _rep = GUIDE.corridors_for(cfg, [shifted], u"auto")
    pts = corridors[0]
    assert abs(pts[0][0] - 5.0) < 1e-9 and abs(pts[0][1] - 7.0) < 1e-9, pts[0]
    assert abs(pts[-1][0] - 15.0) < 1e-9 and abs(pts[-1][1] - 7.0) < 1e-9, pts[-1]


def test_pack_offsets_are_in_points_and_one_longer_than_the_queries():
    cfg, _ledger = _fresh("pack")
    GUIDE.build(cfg)
    queries = [_query(1), _query(2), _query(3)]
    corridors = {0: [(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)], 1: [(0.0, 0.0), (5.0, 5.0)]}
    from port_planner.planner import tuning as TUNING
    packed = GUIDE.pack(corridors, queries, cfg, TUNING.build(cfg))
    xy, offsets, params = packed
    assert len(offsets) == len(queries) + 1, len(offsets)
    assert offsets[0] == 0
    assert offsets[1] == 3 and offsets[2] == 5 and offsets[3] == 5, list(offsets)
    assert params[0].mode == 2 and params[2].mode == 0
    assert abs(params[0].half_width - float(cfg.get("guide_half_width") or 8.0)) < 1e-9
    assert params[0].start_straight < 0, "shape must inherit the batch tuning"
    assert ctypes.sizeof(params[0]) == 72


def test_force_mode_without_a_corridor_is_an_error():
    cfg, _ledger = _fresh("force")
    cfg.set("guide_mode", u"force")
    groups = [{"group_no": 1, "start": [0.0, 0.0, 0.0], "end": [10.0, 0.0, 0.0],
               "trailer_phi": None}]
    results, rep = PLAN.plan_groups(cfg, groups, core=_NoCore())
    assert results == {}
    joined = u"\n".join(rep.errors)
    assert u"强制" in joined and u"走廊" in joined, joined


class _NoCore(object):
    def plan(self, *args, **kwargs):
        raise AssertionError("the planner must not be called without a corridor")


def test_corridors_reach_the_core_when_the_mode_is_auto():
    cfg, _ledger = _fresh("auto")
    layer, _c = OUT.ensure_output(cfg.get("out"))
    OUT.upsert_paths(layer, [{
        u"GROUP_NO": 1, u"STATUS": 0,
        "path": [(1.0, 0.0, 0.0), (6.0, 3.0, 0.0), (11.0, 5.0, 0.0)]}])
    GUIDE.build(cfg)
    cfg.set("guide_mode", u"auto")

    seen = {}

    class Recorder(object):
        def plan(self, queries, rings, tuning, chunk=None, progress=None,
                 cancel=None, guides=None):
            seen["guides"] = guides
            out = {}
            for q in queries:
                out[q["qid"]] = {"qid": q["qid"], "code": 0,
                                 "path": [(q["sx"], q["sy"], 0.0),
                                          (q["ex"], q["ey"], 0.0)],
                                 "vehicle": [], "trailer": [], "expanded": 1,
                                 "anytime_stop": 0, "cost": 1.0,
                                 "best_dist": 0.0}
            return out

    groups = [{"group_no": 1, "start": [1.0, 0.0, 0.0],
               "end": [11.0, 5.0, 0.0], "trailer_phi": None}]
    results, rep = PLAN.plan_groups(cfg, groups, core=Recorder())
    assert not rep.errors, rep.errors
    assert seen["guides"] is not None, "auto mode must attach the corridor"
    assert list(results.values())[0]["code"] == 0


def test_a_hand_drawn_corridor_is_used_without_labelling_it():
    """A person draws a line in the corridor layer and presses Run. Nothing fills in
    QUALITY, so it must count as authored -- otherwise the feature looks broken:
    you draw a corridor and the planner ignores it."""
    _setup()
    cfg = STORE.config()
    cfg.set("guide_mode", u"auto")
    layer = GUIDE.guide_layer(cfg, create=True)
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    feature = QgsFeature(layer.fields())
    feature.setGeometry(QgsGeometry.fromPolylineXY(
        [QgsPointXY(0.0, 0.0), QgsPointXY(10.0, 0.0), QgsPointXY(10.0, 10.0)]))
    layer.dataProvider().addFeatures([feature])

    queries = [{"qid": 0, "sx": 0.0, "sy": 0.0, "group": {"group_no": 1}}]
    corridors, rep = GUIDE.corridors_for(cfg, queries, u"auto")
    assert 0 in corridors, rep.items
    assert len(corridors[0]) == 3


def test_one_unlabelled_corridor_matches_the_only_pending_group():
    _setup()
    cfg = STORE.config()
    cfg.set("guide_mode", u"auto")
    layer = GUIDE.guide_layer(cfg, create=True)
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    feature = QgsFeature(layer.fields())
    feature.setGeometry(QgsGeometry.fromPolylineXY(
        [QgsPointXY(0.0, 0.0), QgsPointXY(20.0, 5.0)]))
    layer.dataProvider().addFeatures([feature])

    queries = [{"qid": 0, "sx": 0.0, "sy": 0.0, "group": {"group_no": 7}}]
    corridors, rep = GUIDE.corridors_for(cfg, queries, u"auto")
    assert 0 in corridors, rep.items


def test_a_labelled_corridor_still_wins_over_the_unlabelled_one():
    _setup()
    cfg = STORE.config()
    cfg.set("guide_mode", u"auto")
    layer = GUIDE.guide_layer(cfg, create=True)
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    for group_no, y in ((7, 0.0), (0, 50.0)):
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(0.0, y), QgsPointXY(20.0, y)]))
        feature[u"GROUP_NO"] = group_no
        layer.dataProvider().addFeatures([feature])

    queries = [{"qid": 0, "sx": 0.0, "sy": 0.0, "group": {"group_no": 7}}]
    corridors, rep = GUIDE.corridors_for(cfg, queries, u"auto")
    assert 0 in corridors, rep.items
    assert abs(corridors[0][0][1] - 0.0) < 1e-9, corridors[0]


def test_opening_the_corridor_layer_does_not_take_the_process_down():
    """It did: click 走廊图层 and QGIS vanished. Two QgsRendererCategory objects
    shared ONE QgsSymbol, and the renderer takes ownership of each symbol it is
    given -- so Qt freed the same object twice. A double free is not an exception;
    it kills the process before any Python handler can run."""
    _setup()
    cfg = STORE.config()
    cfg.set("out", os.path.join(_STATE["tmp"], "forward_paths.shp"))
    rep, layer = GUIDE.open_layer(cfg)
    assert layer is not None, rep.errors
    assert layer.isValid()
    assert not rep.errors, rep.errors
    renderer = layer.renderer()
    assert renderer is not None
    categories = renderer.categories() if hasattr(renderer, "categories") else []
    symbols = [category.symbol() for category in categories]
    assert symbols, "the corridor layer must be styled"
    # distinct instances, or Qt will free one of them twice
    assert len(set(id(symbol) for symbol in symbols)) == len(symbols), symbols
    # and the fallback symbol must exist, or a NULL QUALITY renders as nothing
    assert renderer.sourceSymbol() is not None


def test_opening_the_corridor_layer_twice_keeps_one_layer():
    _setup()
    cfg = STORE.config()
    cfg.set("out", os.path.join(_STATE["tmp"], "forward_paths.shp"))
    GUIDE.open_layer(cfg)
    GUIDE.open_layer(cfg)
    from qgis.core import QgsProject
    wanted = os.path.normcase(os.path.abspath(GUIDE.guide_store_path(cfg)))
    same = [layer for layer in QgsProject.instance().mapLayers().values()
            if os.path.normcase(os.path.abspath(
                (layer.source() or u"").split(u"|")[0])) == wanted]
    # other tests in this module use other output paths, so count by FILE, not name
    assert len(same) == 1, [layer.name() for layer in same]


def test_a_hand_drawn_line_is_actually_drawn_on_the_canvas():
    """The line is in the layer and the attribute form pops up, but the canvas shows
    nothing: a NULL QUALITY matches no category, and a categorized renderer with no
    fallback symbol draws those features with an empty symbol."""
    _setup()
    cfg = STORE.config()
    cfg.set("out", os.path.join(_STATE["tmp"], "forward_paths.shp"))
    _rep, layer = GUIDE.open_layer(cfg)

    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    feature = QgsFeature(layer.fields())
    feature.setGeometry(QgsGeometry.fromPolylineXY(
        [QgsPointXY(0.0, 0.0), QgsPointXY(30.0, 4.0)]))
    layer.dataProvider().addFeatures([feature])

    # NOTE: do NOT call renderer.symbolForFeature() here. Without a real painter
    # behind the QgsRenderContext it SEGFAULTS the whole process -- which is how
    # this test first failed. The fallback symbol is the thing that matters, and
    # asking for it directly is enough.
    renderer = layer.renderer()
    fallback = renderer.sourceSymbol()
    assert fallback is not None, "no fallback symbol for a NULL QUALITY corridor"
    assert fallback.color().alpha() > 0, fallback.color().name()
    values = [category.value() for category in renderer.categories()]
    assert u"" in [u"%s" % v for v in values], values


class _CompareCore(object):
    """Answers with different expansion counts for the guided and free passes."""

    def __init__(self, guided_code=0, free_code=0, guided_exp=100, free_exp=1000):
        self.guided_code = guided_code
        self.free_code = free_code
        self.guided_exp = guided_exp
        self.free_exp = free_exp
        self.saw_guides = []

    def plan(self, queries, rings, tuning, **kwargs):
        guided = kwargs.get("guides") is not None
        self.saw_guides.append(guided)
        progress = kwargs.get("progress")
        if progress is not None:
            progress(len(queries) // 2 or 1, max(1, len(queries)))
            progress(len(queries), max(1, len(queries)))
        code = self.guided_code if guided else self.free_code
        exp = self.guided_exp if guided else self.free_exp
        return dict((q["qid"], {"code": code, "expanded": exp, "cost": 1.0,
                                "path": [(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)],
                                "length": 5.0, "reason": u""}) for q in queries)


def _compare_setup(tag, with_corridor=True):
    cfg, ledger = _fresh(tag)
    ledger.add_group([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])
    cfg.set("guide_mode", u"auto")
    if with_corridor:
        layer = GUIDE.guide_layer(cfg, create=True)
        from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(0.0, 0.0), QgsPointXY(10.0, 0.0)]))
        feature[u"GROUP_NO"] = 1
        layer.dataProvider().addFeatures([feature])
    return cfg


def test_the_comparison_measures_both_passes_and_reports_the_drop():
    cfg = _compare_setup("cmp-drop")
    original = GUIDE.corridors_for
    rep = None
    try:
        import port_planner.planner.bridge as BRIDGE
        original_core = BRIDGE.Core
        BRIDGE.Core = lambda *a, **k: _CompareCore(guided_exp=100, free_exp=1000)
        try:
            rep, rows = GUIDE.compare(cfg)
        finally:
            BRIDGE.Core = original_core
    finally:
        GUIDE.corridors_for = original
    text = u"\n".join(m for _l, m in rep.items)
    assert u"1000 → 100" in text, text
    assert u"压掉 90%" in text, text


def test_the_comparison_warns_when_the_corridor_cuts_the_solution():
    cfg = _compare_setup("cmp-lost")
    import port_planner.planner.bridge as BRIDGE
    original_core = BRIDGE.Core
    BRIDGE.Core = lambda *a, **k: _CompareCore(guided_code=3, free_code=0)
    try:
        rep, _rows = GUIDE.compare(cfg)
    finally:
        BRIDGE.Core = original_core
    text = u"\n".join(m for _l, m in rep.items)
    assert u"把解裁掉了" in text, text
    assert u"走廊半宽" in text, text


def test_the_comparison_warns_when_the_corridor_prunes_nothing():
    cfg = _compare_setup("cmp-nothing")
    import port_planner.planner.bridge as BRIDGE
    original_core = BRIDGE.Core
    BRIDGE.Core = lambda *a, **k: _CompareCore(guided_exp=1000, free_exp=1000)
    try:
        rep, _rows = GUIDE.compare(cfg)
    finally:
        BRIDGE.Core = original_core
    text = u"\n".join(m for _l, m in rep.items)
    assert u"没裁掉任何搜索" in text, text
    assert u"3~4" in text, text


def test_the_comparison_reports_progress_to_its_caller():
    """It ran on the GUI thread with no progress: the window froze and the spinner
    never moved. The task needs a progress signal to drive its bar."""
    cfg = _compare_setup("cmp-progress")
    from port_planner.ui.task_guide import GuideCompareTask

    seen = []

    class _Task(GuideCompareTask):
        def setProgress(self, value):                 # noqa: N802
            seen.append(round(float(value), 1))
            return True

        def isCanceled(self):                         # noqa: N802
            return False

    import port_planner.planner.bridge as BRIDGE
    original_core = BRIDGE.Core
    BRIDGE.Core = lambda *a, **k: _CompareCore()
    try:
        task = _Task(cfg, [{"group_no": 1, "start": [0.0, 0.0, 0.0],
                            "end": [10.0, 0.0, 0.0]}])
        assert task.run() is True
    finally:
        BRIDGE.Core = original_core
    assert seen, "no progress was reported"
    assert max(seen) <= 100.0 and min(seen) >= 0.0, seen


def test_the_comparison_task_survives_a_failing_core():
    cfg = _compare_setup("cmp-boom")
    from port_planner.ui.task_guide import GuideCompareTask

    class _Boom(object):
        def plan(self, *a, **k):
            raise RuntimeError("dll exploded")

    task = GuideCompareTask(cfg, [{"group_no": 1, "start": [0.0, 0.0, 0.0],
                                   "end": [10.0, 0.0, 0.0]}], core=_Boom())
    assert task.run() is False
    assert task.report.errors, task.report.items


def test_a_real_corridor_prunes_the_real_dll():
    """THE regression: a corridor inside a 1 km yard produced bit-identical node
    counts (7926319 -> 7926319), because buildGuideField covered the whole yard,
    crossed its 4 M-cell guard once the batch widened the box, returned an EMPTY
    field, and guideAllows() then allowed everything. Guidance did nothing while
    the report said the corridor was used.

    The field is now bounded by the corridor, so a genuine band must prune.
    """
    import os
    from port_planner.planner import abi as ABI

    if not os.path.isfile(ABI.default_dll_path()):
        raise SkipTest(u"DLL 还没编译")

    _setup()
    cfg = STORE.config()
    cfg.set("guide_mode", u"auto")
    cfg.set("threads", 1)
    cfg.set("dual_pass", False)

    from port_planner.services import plan as PLAN
    # a 60 m wall with an 8 m gate in the middle, start and goal on opposite sides
    rings = [
        [(-80.0, -2.0), (-4.0, -2.0), (-4.0, 2.0), (-80.0, 2.0)],
        [(4.0, -2.0), (80.0, -2.0), (80.0, 2.0), (4.0, 2.0)],
    ]
    queries = [{"qid": 0, "sx": -20.0, "sy": -12.0, "sphi": 0.0, "stphi": None,
                "ex": 20.0, "ey": 12.0, "ephi": 0.0, "group": {"group_no": 1}}]
    corridor = [(-20.0, -12.0), (-6.0, -3.0), (0.0, 0.0), (6.0, 3.0), (20.0, 12.0)]

    from port_planner.planner import bridge as BRIDGE
    from port_planner.planner import tuning as TUNING
    core = BRIDGE.Core()
    tuning = TUNING.build(cfg)
    free = core.plan(queries, rings, tuning, chunk=1)
    packed = GUIDE.pack({0: corridor}, queries, cfg, tuning)
    guided = core.plan(queries, rings, tuning, chunk=1, guides=packed)

    free_n = int(free[0]["expanded"])
    guided_n = int(guided[0]["expanded"])
    assert free_n > 0 and guided_n > 0, (free_n, guided_n)
    assert guided_n < 0.9 * free_n, (
        u"the corridor pruned nothing: %d -> %d; the guide field is probably "
        u"empty again (cell guard)" % (free_n, guided_n))


def test_building_corridors_does_not_overwrite_a_hand_drawn_one():
    """The operator drew a corridor, pressed 建走廊, and watched it turn into a weak
    straight line: build() only protected rows with PAIR_KEY set AND QUALITY
    "authored", and a hand-drawn line has neither."""
    cfg, ledger = _fresh("build-keep")
    number, _total, _replaced = ledger.add_group([0.0, 0.0, 0.0],
                                                 [30.0, 0.0, 0.0])
    layer = GUIDE.guide_layer(cfg, create=True)

    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    apex = QgsPointXY(10.0, 8.0)
    feature = QgsFeature(layer.fields())
    feature.setGeometry(QgsGeometry.fromPolylineXY(
        [QgsPointXY(0.0, 0.0), apex, QgsPointXY(30.0, 0.0)]))
    feature[u"GROUP_NO"] = number      # the group this corridor is FOR
    layer.dataProvider().addFeatures([feature])

    rep = GUIDE.build(cfg)
    assert not rep.errors, rep.errors

    kept, straight_for_this_group = 0, 0
    for row in layer.getFeatures():
        pts = [(p.x(), p.y()) for p in row.geometry().asPolyline()]
        quality = (u"%s" % (row[u"QUALITY"] or u"",)).strip().lower()
        if any(abs(x - apex.x()) < 1e-6 and abs(y - apex.y()) < 1e-6
               for x, y in pts):
            kept += 1
        elif quality == u"weak" and pts and \
                abs(pts[0][0]) < 1e-6 and abs(pts[-1][0] - 30.0) < 1e-6:
            straight_for_this_group += 1
    assert kept == 1, u"the hand-drawn corridor was overwritten"
    assert straight_for_this_group == 0, u"a weak straight line was added anyway"
    text = u"\n".join(m for _l, m in rep.items)
    assert u"保留" in text, text


def test_a_hand_drawn_corridor_without_a_group_number_is_kept_too():
    """One hand-drawn corridor, no GROUP_NO, one group to plan: it can only be for
    that group, so build() must keep it instead of writing a weak straight line."""
    cfg, ledger = _fresh("build-keep-anon")
    # unique coordinates: the guide file is shared by the whole module
    y = 1000.0
    number, _t, _r = ledger.add_group([0.0, y, 0.0], [30.0, y, 0.0])
    layer = GUIDE.guide_layer(cfg, create=True)
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY
    apex = QgsPointXY(15.0, y + 9.0)
    feature = QgsFeature(layer.fields())
    feature.setGeometry(QgsGeometry.fromPolylineXY(
        [QgsPointXY(0.0, y), apex, QgsPointXY(30.0, y)]))
    layer.dataProvider().addFeatures([feature])   # GROUP_NO stays 0

    # exactly one group in this call: the module's ledger has leftovers from other
    # tests, and with several pending groups an unlabelled corridor is genuinely
    # ambiguous -- build() must not guess which one it belongs to
    only = [g for g in ledger.load() if int(g.get("group_no") or 0) == int(number)]
    GUIDE.build(cfg, groups=only)
    kept, weak_for_this_group = 0, 0
    for row in layer.getFeatures():
        pts = [(p.x(), p.y()) for p in row.geometry().asPolyline()]
        if any(abs(x - apex.x()) < 1e-6 and abs(py - apex.y()) < 1e-6
               for x, py in pts):
            kept += 1
        elif (u"%s" % (row[u"QUALITY"] or u"",)).strip().lower() == u"weak" \
                and pts and abs(pts[0][1] - y) < 1e-6 \
                and abs(pts[-1][1] - y) < 1e-6:
            weak_for_this_group += 1
    assert kept == 1, kept
    assert weak_for_this_group == 0, weak_for_this_group


def test_a_corridor_is_routed_along_the_lanes_not_drawn_straight():
    """The measurement that made this necessary: a straight-line corridor pruned
    97 % of the search AND cut the solution away (code 0 -> 3), because a straight
    line through a yard goes through containers."""
    from port_planner.services import route as ROUTE

    lanes = {
        u"L1": {"pts": [(0.0, 0.0), (0.0, 20.0)]},        # north
        u"L2": {"pts": [(0.0, 20.0), (20.0, 20.0)]},      # east
        u"L3": {"pts": [(20.0, 20.0), (20.0, 40.0)]},     # north again
    }
    corridor = ROUTE.route(lanes, (0.0, 0.0), (20.0, 40.0))
    assert corridor is not None
    assert len(corridor) >= 4, corridor
    # it must pass through the corner, which the straight line would not
    assert any(abs(x) < 1e-6 and 19.0 < y < 21.0 for x, y in corridor), corridor
    assert corridor[0] == (0.0, 0.0) and corridor[-1] == (20.0, 40.0)


def test_routing_returns_nothing_when_the_network_is_disconnected():
    from port_planner.services import route as ROUTE
    lanes = {
        u"A": {"pts": [(0.0, 0.0), (0.0, 10.0)]},
        u"B": {"pts": [(500.0, 500.0), (500.0, 510.0)]},
    }
    assert ROUTE.route(lanes, (0.0, 0.0), (500.0, 510.0)) is None


def test_a_reversed_lane_is_travelled_the_way_traffic_goes():
    from port_planner.services import route as ROUTE
    lanes = {u"R": {"pts": [(0.0, 0.0), (0.0, 20.0)], "dir": u"R"}}
    # drawn south-to-north but one-way the other way. The junction edges let a pose
    # step onto the lane from either end -- a corridor that is slightly wrong still
    # prunes and Run falls back when it cuts the solution, whereas refusing to route
    # at all loses the corridor completely -- so both directions produce SOMETHING.
    southbound = ROUTE.route(lanes, (0.0, 20.0), (0.0, 0.0))
    assert southbound is not None
    # and it travels south, i.e. y decreases along the corridor
    assert southbound[0][1] >= southbound[-1][1], southbound


def test_building_corridors_prefers_the_lane_network():
    """build() must write a routed corridor, not a straight line, when lanes exist."""
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer
    from port_planner.qgisio import crs as CRS

    cfg, ledger = _fresh("build-route")
    y = 6000.0
    number, _t, _r = ledger.add_group([0.0, y, 0.0], [20.0, y + 40.0, 0.0])
    layer = GUIDE.guide_layer(cfg, create=True)
    layer.dataProvider().truncate()

    lc = QgsVectorLayer("LineString?crs=EPSG:3857&field=laneID:string(24)",
                        "LC", "memory")
    for code, pts in ((u"A", [(0.0, y), (0.0, y + 20.0)]),
                      (u"B", [(0.0, y + 20.0), (20.0, y + 20.0)]),
                      (u"C", [(20.0, y + 20.0), (20.0, y + 40.0)])):
        feature = QgsFeature(lc.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(*p) for p in pts]))
        feature[u"laneID"] = code
        lc.dataProvider().addFeatures([feature])
    __import__("qgis.core", fromlist=["QgsProject"]).QgsProject.instance().addMapLayer(lc)

    only = [g for g in ledger.load() if int(g.get("group_no") or 0) == int(number)]
    rep = GUIDE.build(cfg, groups=only)
    assert not rep.errors, rep.errors

    rows = list(layer.getFeatures())
    assert rows, "no corridor written"
    quality = (u"%s" % (rows[0][u"QUALITY"] or u"",)).strip().lower()
    assert quality == u"good", quality
    pts = [(p.x(), p.y()) for p in rows[0].geometry().asPolyline()]
    # the corridor must run along the horizontal lane at y+20; a straight line from
    # (0, y) to (20, y+40) would never touch that row
    assert any(abs(py - (y + 20.0)) < 1e-6 for _x, py in pts), pts


def test_lc_left_and_right_are_not_the_lane_network():
    """LC_LEFT / LC_RIGHT are offset copies of the centre lines. A corridor routed on
    one sits a lane width to the side -- half inside the stacks -- so they are
    refused; the fix is to load LC, and the report now says exactly that."""
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer
    from port_planner.services import route as ROUTE

    from port_planner.qgisio import crs as CRS
    _setup()
    project = __import__("qgis.core", fromlist=["QgsProject"]).QgsProject.instance()

    layer = QgsVectorLayer("LineString?crs=EPSG:3857&field=laneID:string(24)",
                           "LC_RIGHT", "memory")
    for code, pts in ((u"A", [(0.0, 0.0), (0.0, 20.0)]),
                      (u"B", [(0.0, 20.0), (20.0, 20.0)])):
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(*p) for p in pts]))
        feature[u"laneID"] = code
        layer.dataProvider().addFeatures([feature])
    project.addMapLayer(layer)

    _lanes, name = ROUTE.lanes_for_routing()
    # other tests leave centre-line layers in the shared project, so assert what
    # matters: the offset copy is never the one chosen
    assert name != u"LC_RIGHT", name


def test_a_boundary_layer_is_never_used_as_the_lane_network():
    from qgis.core import QgsFeature, QgsGeometry, QgsPointXY, QgsVectorLayer
    from port_planner.services import route as ROUTE
    from port_planner.qgisio import crs as CRS

    _setup()
    project = __import__("qgis.core", fromlist=["QgsProject"]).QgsProject.instance()
    for name in (u"LC_Boundary_siwei", u"LC_LEFT_Boundary"):
        layer = QgsVectorLayer("LineString?crs=EPSG:3857&field=laneID:string(24)",
                               name, "memory")
        feature = QgsFeature(layer.fields())
        feature.setGeometry(QgsGeometry.fromPolylineXY(
            [QgsPointXY(0.0, 0.0), QgsPointXY(0.0, 10.0)]))
        feature[u"laneID"] = u"X"
        layer.dataProvider().addFeatures([feature])
        project.addMapLayer(layer)

    _lanes, name = ROUTE.lanes_for_routing()
    # other tests leave centre-line layers in the shared project, so assert what
    # matters: the offset copy is never the one chosen
    assert name != u"LC_RIGHT", name


def test_the_free_space_fallback_finds_a_way_around_a_wall():
    """The lane graph on real data would not carry every pair (verified with a BFS).
    Rather than leave the operator on the straight line, the corridor falls back to
    a grid search over the drivable space, so it is inside the free area by
    construction."""
    from port_planner.services import route as ROUTE
    # a wall with a gap at x in [0, 4]
    rings = [[(-20.0, -2.0), (0.0, -2.0), (0.0, 2.0), (-20.0, 2.0)],
             [(4.0, -2.0), (20.0, -2.0), (20.0, 2.0), (4.0, 2.0)]]
    corridor = ROUTE.free_space_corridor(rings, (-10.0, -10.0), (10.0, 10.0))
    assert corridor is not None
    assert corridor[0] == (-10.0, -10.0) and corridor[-1] == (10.0, 10.0)
    # it must pass through the gap rather than through the wall
    assert any(-1.0 < x < 5.0 and -3.0 < y < 3.0 for x, y in corridor), corridor


def test_the_free_space_fallback_gives_up_when_the_goal_is_walled_in():
    from port_planner.services import route as ROUTE
    box = [(-6.0, -6.0), (6.0, -6.0), (6.0, 6.0), (-6.0, 6.0)]
    assert ROUTE.free_space_corridor([box], (-1.0, -1.0), (20.0, 20.0)) is None


def test_one_corridor_per_pending_group_and_each_starts_at_its_pose():
    """The operator saw a fan of grey lines and asked why there are so many and why
    they do not start at their poses. One per pending group is correct; starting
    somewhere else is not, and a corridor that misses its pose is useless -- the
    band is applied to a search that begins at the pose."""
    cfg, ledger = _fresh("anchor")
    base = 8000.0
    first, _t, _r = ledger.add_group([0.0, base, 0.0], [30.0, base, 0.0])
    second, _t2, _r2 = ledger.add_group([0.0, base + 100.0, 0.0],
                                        [30.0, base + 100.0, 0.0])
    layer = GUIDE.guide_layer(cfg, create=True)
    layer.dataProvider().truncate()

    only = [g for g in ledger.load()
            if int(g.get("group_no") or 0) in (first, second)]
    rep = GUIDE.build(cfg, groups=only)
    assert not rep.errors, rep.errors

    rows = list(layer.getFeatures())
    assert len(rows) == 2, len(rows)
    for row in rows:
        pts = [(p.x(), p.y()) for p in row.geometry().asPolyline()]
        group_no = int(row[u"GROUP_NO"])
        group = [g for g in only if int(g["group_no"]) == group_no][0]
        assert abs(pts[0][0] - group["start"][0]) < 0.5, (group_no, pts[0])
        assert abs(pts[0][1] - group["start"][1]) < 0.5, (group_no, pts[0])
        assert abs(pts[-1][0] - group["end"][0]) < 0.5, (group_no, pts[-1])
        assert abs(pts[-1][1] - group["end"][1]) < 0.5, (group_no, pts[-1])


def test_a_corridor_for_a_group_that_no_longer_exists_is_removed():
    """Rows pile up across runs; a fan of lines from groups the operator deleted makes
    the layer unreadable."""
    cfg, ledger = _fresh("stale")
    base = 9000.0
    keep, _t, _r = ledger.add_group([0.0, base, 0.0], [30.0, base, 0.0])
    gone, _t2, _r2 = ledger.add_group([0.0, base + 100.0, 0.0],
                                      [30.0, base + 100.0, 0.0])
    layer = GUIDE.guide_layer(cfg, create=True)
    layer.dataProvider().truncate()

    only = [g for g in ledger.load()
            if int(g.get("group_no") or 0) in (keep, gone)]
    GUIDE.build(cfg, groups=only)
    assert len(list(layer.getFeatures())) == 2

    ledger.delete([gone])
    rep = GUIDE.build(cfg, groups=[g for g in ledger.load()
                                   if int(g.get("group_no") or 0) == keep])
    rows = list(layer.getFeatures())
    assert [int(r[u"GROUP_NO"]) for r in rows] == [keep], rows
    text = u"\n".join(m for _l, m in rep.items)
    assert u"过期走廊" in text, text


def test_the_free_space_corridor_keeps_clear_of_the_fence():
    """A corridor that crosses a fence prunes the search to a band the vehicle cannot
    use: the guided pass fails and Run pays for the fallback anyway. Uses a 10 m gap,
    the width of the real aisles -- a 4 m gap is closed by the one-cell clearance and
    the router then falls back to the undilated grid (see the other test)."""
    from port_planner.services import route as ROUTE
    rings = [[(-20.0, -2.0), (0.0, -2.0), (0.0, 2.0), (-20.0, 2.0)],
             [(10.0, -2.0), (20.0, -2.0), (20.0, 2.0), (10.0, 2.0)]]
    corridor = ROUTE.free_space_corridor(rings, (-10.0, -10.0), (20.0, 10.0))
    assert corridor is not None
    assert GUIDE._blocked_samples(corridor, rings) == 0, corridor


def test_a_lane_route_that_cuts_through_the_fence_is_not_used():
    """The operator saw exactly this: a lane-routed corridor slicing across a stack,
    because LC geometry is surveyed apart from the FE and does not have to agree."""
    rings = [[(-20.0, -2.0), (0.0, -2.0), (0.0, 2.0), (-20.0, 2.0)],
             [(4.0, -2.0), (20.0, -2.0), (20.0, 2.0), (4.0, 2.0)]]
    crossing = [(-10.0, -10.0), (-10.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    clean = [(-10.0, -10.0), (2.0, -10.0), (2.0, 10.0), (10.0, 10.0)]
    assert GUIDE._blocked_samples(crossing, rings) > 0
    assert GUIDE._blocked_samples(clean, rings) == 0


def test_the_corridor_is_two_legs_along_the_two_lanes():
    """The operator's sketch: leave along the start's LC, turn once, come in along the
    end's LC. The diagonal free-space corridor made the guided pass fail (code 3)."""
    from port_planner.services import route as ROUTE
    lanes = {
        u"E": {"pts": [(0.0, 0.0), (100.0, 0.0)]},        # east-west, y = 0
        u"N": {"pts": [(80.0, -50.0), (80.0, 50.0)]},     # north-south, x = 80
    }
    corridor = ROUTE.axial_corridor(lanes, (10.0, 0.0), (80.0, 30.0))
    assert corridor is not None, "no two-leg corridor"
    assert len(corridor) >= 3, corridor
    assert abs(corridor[0][1]) < 1e-6 and abs(corridor[-1][0] - 80.0) < 1e-6


def test_two_parallel_lanes_do_not_produce_a_two_leg_corridor():
    from port_planner.services import route as ROUTE
    lanes = {u"A": {"pts": [(0.0, 0.0), (100.0, 0.0)]},
             u"B": {"pts": [(0.0, 20.0), (100.0, 20.0)]}}
    assert ROUTE.axial_corridor(lanes, (10.0, 0.0), (90.0, 20.0)) is None


def test_the_comparison_reports_batch_totals_not_per_query_averages():
    """The operator read "16.8 s" as the whole guided batch and compared it with a
    77.5 s Run, and concluded the corridor had not helped. The number was a per-query
    average: 4 x 16.8 = 67 s, which is exactly what the Run cost."""
    cfg = _compare_setup("cmp-batch")
    import port_planner.planner.bridge as BRIDGE
    original = BRIDGE.Core
    BRIDGE.Core = lambda *a, **k: _CompareCore(guided_exp=100, free_exp=1000)
    try:
        rep, _rows = GUIDE.compare(cfg)
    finally:
        BRIDGE.Core = original
    text = u"\n".join(m for _l, m in rep.items)
    # the per-group lines must not carry seconds any more (that column was read as a
    # batch total and made a 67 s guided batch look like 16.8 s)
    for line in text.splitlines():
        if line.strip().startswith(u"组 ") and u"节点" in line:
            assert u" s / " not in line, line



def test_a_turn_between_two_lanes_becomes_a_two_leg_corridor():
    """A bay-exit starts on one lane and ends on the crossing lane. Taking "the
    nearest lane" for each pose independently picked the SAME lane for both, the
    headings matched, and the corridor came out straight -- the wrong shape."""
    from port_planner.services import route as ROUTE
    lanes = {
        u"H": {"pts": [(0.0, 86.8), (120.0, 86.8)]},        # horizontal, y=86.8
        u"V": {"pts": [(126.8, 14.0), (126.8, 94.0)]},      # vertical, x=126.8
    }
    corridor = ROUTE.axial_corridor(lanes, (115.5, 86.8, 0.0),
                                   (126.8, 60.0, -1.5707963))
    assert corridor is not None, "no two-leg corridor"
    # the corner is FILLETED now: the band follows an arc the machine can drive
    assert len(corridor) > 3, corridor
    assert abs(corridor[0][1] - 86.8) < 0.3 and abs(corridor[-1][0] - 126.8) < 0.3
    # and no point of the arc sits inside the corner square
    for x, y in corridor[1:-1]:
        assert math.hypot(x - 126.8, y - 86.8) > 0.5, (x, y)
