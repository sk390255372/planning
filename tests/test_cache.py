# -*- coding: utf-8 -*-
"""cache -- solved groups must survive a re-run, and stop surviving when the inputs move.

WHY THESE TESTS LOOK OBSESSED WITH INVALIDATION
-----------------------------------------------
A cache that returns a stale answer is worse than no cache: the operator nudges a
goal, presses Run, and gets the OLD path back with no hint. So every test here is
either "the same inputs hit" or "these inputs changed, so it must miss":

    pose moved             -> miss
    FE re-exported (mtime) -> miss
    shape constraint moved -> miss
    corridor changed       -> miss

The frames (vehicle / trailer) are stored too, because the sweep layers are built
from them: a hit that lost them would write empty sweeps and look like success.
"""
from __future__ import print_function

import os
import tempfile

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsProject, QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.qgisio import crs as CRS
from port_planner.qgisio import write as WRITE
from port_planner.services import cache as CACHE
from port_planner.services import store as STORE

_STATE = {"cfg": None}


def _setup():
    if _STATE["cfg"] is not None:
        return _STATE["cfg"]
    qgis_app.ensure_app()
    tmp = tempfile.mkdtemp(prefix="pp-cache-")
    os.environ["PORT_PLANNER_DATA_DIR"] = os.path.join(tmp, "store")
    project = QgsProject.instance()
    project.clear()
    project.setFileName(os.path.join(tmp, "wanhai.qgz"))
    STORE.reset_settings()
    CRS.ensure_project_crs()

    path = os.path.join(tmp, "FE.gpkg")
    WRITE.create_feature_layer(path, "FE", u"polygon",
                               ((u"name", u"TEXT", 32),),
                               CRS.local_metric_crs(),
                               [("POLYGON ((0 0, 40 0, 40 40, 0 40, 0 0))",
                                 [u"block"])])
    layer = QgsVectorLayer(path + u"|layername=FE", "FE", "ogr")
    layer.setCrs(CRS.local_metric_crs())
    project.addMapLayer(layer)
    cfg = STORE.config()
    cfg.set("fe", path + u"|layername=FE")
    cfg.set("out", os.path.join(tmp, "forward_paths.shp"))
    _STATE["cfg"] = cfg
    return cfg


def _group(number=1, shift=0.0):
    return {"group_no": number,
            "start": [0.0 + shift, 0.0, 0.0],
            "end": [20.0 + shift, 20.0, 0.0],
            "trailer_phi": None,
            "written": False}


def _record():
    return {"qid": 0, "code": 0, "expanded": 1234, "cost": 5.5,
            "path": [(0.0, 0.0, 0.0), (10.0, 10.0, 0.5), (20.0, 20.0, 0.0)],
            "vehicle": [[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]],
            "trailer": [[[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]]}


def test_a_solved_group_is_reused_with_its_frames():
    cfg = _setup()
    group = _group()
    query = {"qid": 0, "group": group, "sx": 0.0, "sy": 0.0}
    stored = CACHE.store(cfg, {0: _record()}, {0: group})
    assert stored == 1

    hits, misses = CACHE.lookup(cfg, [query])
    assert not misses, misses
    hit = hits[0]
    assert hit["code"] == 0 and hit["cached"] is True
    assert len(hit["path"]) == 3, hit["path"]
    # the sweep layers read these; a hit without them would write empty sweeps
    assert hit["vehicle"] and hit["trailer"], hit


def test_moving_a_pose_misses():
    cfg = _setup()
    group = _group()
    CACHE.store(cfg, {0: _record()}, {0: group})

    moved = dict(group, end=[20.5, 20.0, 0.0])
    hits, misses = CACHE.lookup(cfg, [{"qid": 0, "group": moved}])
    assert not hits and misses, hits


def test_reexporting_the_fence_misses():
    cfg = _setup()
    group = _group()
    CACHE.store(cfg, {0: _record()}, {0: group})
    assert CACHE.lookup(cfg, [{"qid": 0, "group": group}])[0], "should hit first"

    fe_path = cfg.get("fe").split(u"|")[0]
    stat = os.stat(fe_path)
    os.utime(fe_path, (stat.st_atime, stat.st_mtime + 5))
    hits, misses = CACHE.lookup(cfg, [{"qid": 0, "group": group}])
    assert not hits and misses, "a re-exported FE must invalidate the cache"


def test_changing_a_shape_constraint_misses():
    cfg = _setup()
    group = _group()
    CACHE.store(cfg, {0: _record()}, {0: group})
    assert CACHE.lookup(cfg, [{"qid": 0, "group": group}])[0]

    cfg.set("goal_straight", 15.0)
    hits, misses = CACHE.lookup(cfg, [{"qid": 0, "group": group}])
    assert not hits and misses, "shape constraints change the answer, so they key it"


def test_threads_do_not_invalidate_a_good_entry():
    """The planner is deterministic across thread counts (a DLL test asserts it), so
    keying on them would throw away good entries for nothing."""
    cfg = _setup()
    group = _group()
    CACHE.store(cfg, {0: _record()}, {0: group})
    cfg.set("threads", 8)
    cfg.set("dual_pass", False)
    hits, _misses = CACHE.lookup(cfg, [{"qid": 0, "group": group}])
    assert hits, "thread settings must not invalidate"


def test_a_failed_record_is_never_cached():
    cfg = _setup()
    group = _group()
    bad = dict(_record(), code=3, path=[])
    assert CACHE.store(cfg, {0: bad}, {0: group}) == 0
    assert CACHE.lookup(cfg, [{"qid": 0, "group": group}])[1], "no hit expected"


def test_the_cache_file_lives_beside_the_output():
    cfg = _setup()
    path = CACHE.cache_path(cfg)
    assert path.endswith(u"_cache.json"), path
    assert os.path.dirname(os.path.abspath(path)) == os.path.dirname(
        os.path.abspath(cfg.get("out").split(u"|")[0]))


def test_the_new_wh_truck_geometry_does_not_hit_old_cache_entries():
    """The truck profile kept its name but its geometry changed on 2026-12-22."""
    cfg = _setup()
    fp = CACHE.fingerprint(cfg)
    assert fp.endswith(u"|truck/tractor_trailer/wh20261222"), fp


def test_pruning_drops_entries_for_groups_that_are_gone():
    cfg = _setup()
    group = _group()
    CACHE.store(cfg, {0: _record()}, {0: group})
    keep = CACHE.key_for(CACHE.fingerprint(cfg), group)
    assert CACHE.prune(cfg, []) >= 1
    assert CACHE.lookup(cfg, [{"qid": 0, "group": group}])[1], "pruned entry still hit"
    CACHE.store(cfg, {0: _record()}, {0: group})
    assert CACHE.prune(cfg, [keep]) == 0


def test_opening_the_settings_dialog_does_not_invalidate_the_cache():
    """The dialog writes floats (0.0) where the defaults are ints (0). Before the
    fingerprint normalised them, those were two different keys and the cache never hit
    again after the dialog had been opened -- which is exactly what the operator saw:
    copy the same group, same fence, and it re-planned anyway."""
    cfg = _setup()
    group = _group()
    # The VALUE must not change between the two halves -- only its Python type. Read it
    # back instead of assuming 0: h_trailer ships ON now, and forcing every field to 0
    # would change the key for a reason that has nothing to do with this test.
    values = dict((name, cfg.get(name)) for name in CACHE.SHAPE_FIELDS)
    CACHE.store(cfg, {0: _record()}, {0: group})
    for name in CACHE.SHAPE_FIELDS:
        cfg.set(name, int(values[name] or 0))
    assert CACHE.lookup(cfg, [{"qid": 0, "group": group}])[0], "ints must hit"
    for name in CACHE.SHAPE_FIELDS:
        cfg.set(name, float(values[name] or 0))
    assert CACHE.lookup(cfg, [{"qid": 0, "group": group}])[0], "floats must hit too"
