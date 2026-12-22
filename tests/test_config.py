# -*- coding: utf-8 -*-
"""Settings and the thread/memory policy.

The policy is the part worth testing: on a 10-core/16 GB machine, threads x
(1 + dual_pass) above the core count makes the batch SLOWER than serial, and too
many dual-pass queries exhaust memory -- which surfaces as code 99, i.e. "no
path", not as "out of memory". Both ceilings are computed here so the UI can
refuse a bad combination instead of letting the operator discover it 40 minutes
into a batch.
"""
from __future__ import print_function

import os

from port_planner.core import config as CFG


def test_auto_threads_on_this_machine_dual_pass():
    """4, not 8: measured on the 20-group real batch, 1 thread 14.84 s, 4 threads
    9.13 s, 8 threads 12.86 s. One group is 60% of the work and a single query is
    serial inside the DLL, so extra threads only contend for bandwidth."""
    threads, why = CFG.thread_budget(threads=0, dual_pass=True,
                                     cores=16, ram_gb=16.0)
    assert threads == CFG.THREADS_DEFAULT_CAP, threads
    assert why == u"", why


def test_auto_threads_respects_a_small_machine():
    threads, _why = CFG.thread_budget(threads=0, dual_pass=True,
                                      cores=4, ram_gb=16.0)
    assert threads == 2, threads          # 4 cores // 2, below the 4-thread cap


def test_auto_threads_single_pass_is_capped():
    threads, _why = CFG.thread_budget(threads=0, dual_pass=False,
                                      cores=16, ram_gb=16.0)
    assert threads == CFG.THREADS_HARD_CAP, threads


def test_an_explicit_thread_count_inside_the_limits_is_kept():
    threads, why = CFG.thread_budget(threads=4, dual_pass=True,
                                     cores=16, ram_gb=16.0)
    assert (threads, why) == (4, u""), (threads, why)


def test_an_explicit_thread_count_over_the_limit_is_reduced_with_a_reason():
    threads, why = CFG.thread_budget(threads=20, dual_pass=True,
                                     cores=16, ram_gb=16.0)
    assert threads == CFG.THREADS_DEFAULT_CAP, threads
    assert why, "a reduced thread count must explain itself"


def test_memory_alone_can_be_the_limit():
    threads, _why = CFG.thread_budget(threads=0, dual_pass=True,
                                      cores=32, ram_gb=4.0)
    assert threads == 2, threads          # 4 GB * 0.6 / 1.16


def test_single_core_never_asks_for_zero_threads():
    threads, _why = CFG.thread_budget(threads=0, dual_pass=True,
                                      cores=1, ram_gb=16.0)
    assert threads == 1, threads


def test_force_single_thread_wins_over_everything():
    store = CFG.DictStore({"force_single_thread": True, "threads": 8})
    cfg = CFG.Config(store)
    threads, why = cfg.threads()
    assert threads == 1 and u"单线程" in why, (threads, why)
    assert any(u"强制单线程" in p for p in cfg.problems())


def test_defaults_and_roundtrip():
    store = CFG.DictStore({})
    cfg = CFG.Config(store)
    assert cfg.get("fe") == u""
    assert cfg.get("threads") == 0
    assert cfg.get("sweep") is False
    assert cfg.get("guide_mode") == u"off"
    cfg.set("fe", r"C:\data\FE.shp")
    assert cfg.get("fe") == r"C:\data\FE.shp"
    d = cfg.as_dict()
    assert d["fe"] == r"C:\data\FE.shp"
    assert set(d) == set(CFG.DEFAULT_CONFIG)


def test_job_keys_are_never_taken_from_the_shared_store():
    """The bug this prevents: a stale shared `fe` outranking the project's own
    layer, which is how one yard's obstacles planned another yard's poses."""
    shared = CFG.DictStore({"fe": r"C:\old\DEADEND\fe.shp", "threads": 6})
    local = CFG.DictStore({})
    cfg = CFG.Config(local, shared=shared)
    assert cfg.get("fe") == u"", "a job path must not come from the shared file"
    assert cfg.get("threads") == 6, "a machine setting may"


def test_shape_tuning_translates_auto():
    store = CFG.DictStore({"start_straight": "auto", "goal_straight": 15.0,
                           "turn_span": 15.0, "turn_radius": 15.0,
                           "h_trailer": 1})
    t = CFG.Config(store).shape_tuning()
    assert t["start_straight"] == -1.0, t
    assert t["goal_straight"] == 15.0
    assert t["h_trailer"] == 1
    assert t["turn_radius"] == 15.0


def test_shape_tuning_defaults_are_all_off():
    t = CFG.Config(CFG.DictStore({})).shape_tuning()
    # The four SHAPE CONSTRAINTS start off: they can only turn "solvable" into
    # "unsolvable", so nothing is imposed without the operator asking.
    for key in ("start_straight", "goal_straight", "turn_span", "turn_radius"):
        assert t[key] == 0.0, (key, t[key])
    # h_trailer is NOT one of them: it is an admissible heuristic bound, which cannot
    # change the answer -- only how much of the graph is expanded (measured -19% on the
    # 90 deg truck query, identical path). It ships ON.
    assert t["h_trailer"] == 1


def test_sidecar_path_is_per_project():
    a = CFG.sidecar_path(r"C:\cfg", r"C:\maps\wanhai.qgz")
    b = CFG.sidecar_path(r"C:\cfg", r"C:\maps\other.qgz")
    assert a != b
    assert os.path.basename(a).startswith("config_")
    assert CFG.sidecar_path(r"C:\cfg", u"").endswith("config_unsaved.json")


def test_merge_shared_copies_only_machine_settings():
    local = CFG.DictStore({"fe": r"C:\job\fe.shp"})
    other = CFG.DictStore({"threads": 5, "fe": r"C:\other\fe.shp",
                           "sweep": True})
    n = local.merge_shared(other)
    assert n >= 2, n
    assert local.get("threads") == 5
    assert local.get("sweep") is True
    assert local.get("fe") == r"C:\job\fe.shp", (
        "a job path must never be copied between scopes")


def test_default_output_path_sits_beside_the_project():
    """Beside the .qgz, as a SHAPEFILE: that is what the ArcMap workflow produced
    and what downstream readers consume. Every PATH_SCHEMA_FIELDS name fits a
    DBF, so nothing is lost; GeoPackage stays available in the dialog."""
    got = CFG.default_output_path(r"C:\maps\wanhai.qgz")
    assert got == os.path.join(r"C:\maps", "forward_paths.shp"), got


def test_a_boolean_comes_back_as_a_boolean():
    """QgsProject.readEntry hands a stored bool back as the STRING "false", and
    bool("false") is True. Without flag(), unchecking 扫掠 once would leave it
    permanently on."""
    assert CFG.Config(CFG.DictStore({"sweep": "false"})).flag("sweep") is False
    assert CFG.Config(CFG.DictStore({"sweep": "False"})).flag("sweep") is False
    assert CFG.Config(CFG.DictStore({"sweep": "0"})).flag("sweep") is False
    assert CFG.Config(CFG.DictStore({"sweep": False})).flag("sweep") is False
    assert CFG.Config(CFG.DictStore({"sweep": "true"})).flag("sweep") is True
    assert CFG.Config(CFG.DictStore({"sweep": True})).flag("sweep") is True
    assert CFG.Config(CFG.DictStore({"sweep": 1})).flag("sweep") is True
    assert CFG.Config(CFG.DictStore({})).flag("sweep") is False
    assert CFG.Config(CFG.DictStore({"sweep": "off"})).flag("sweep") is False


def test_force_single_thread_is_read_through_flag():
    cfg = CFG.Config(CFG.DictStore({"force_single_thread": "false"}))
    threads, why = cfg.threads()
    assert why == u"", why
    assert threads >= 1


def test_the_worker_count_follows_the_batch_size():
    """Four threads was a fixed cap measured on one batch dominated by a single
    group. The parallelism is across queries, so the cap must follow the batch:
    identical queries scaled 3.77x on four threads."""
    # a big batch on this machine: cores/2, up to the cap
    threads, _why = CFG.thread_budget(threads=0, dual_pass=True,
                                      cores=16, ram_gb=16.0, queries=40)
    assert threads == CFG.THREADS_DEFAULT_CAP, threads
    # a two-group batch cannot use more than two workers
    threads, _why = CFG.thread_budget(threads=0, dual_pass=True,
                                      cores=16, ram_gb=16.0, queries=2)
    assert threads == 2, threads
    # and a single heavy group gets one worker: a query is serial inside the DLL
    threads, _why = CFG.thread_budget(threads=0, dual_pass=True,
                                      cores=16, ram_gb=16.0, queries=1)
    assert threads == 1, threads


def test_memory_still_caps_the_worker_count():
    """A bad_alloc inside the DLL surfaces as code 99, which reads as "no path"."""
    threads, _why = CFG.thread_budget(threads=0, dual_pass=True, cores=16,
                                      ram_gb=8.0, queries=40)
    assert threads < CFG.THREADS_DEFAULT_CAP, threads
    # an EXPLICIT request over the limit is clamped with a reason that names memory
    threads, why = CFG.thread_budget(threads=32, dual_pass=True, cores=16,
                                     ram_gb=8.0, queries=40)
    assert threads < 32, threads
    assert u"内存" in why, why
