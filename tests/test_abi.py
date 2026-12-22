# -*- coding: utf-8 -*-
"""The real DLL: the ABI probe, and one actual plan.

This module is the reason ``planner/abi.py`` exists. ``BatchTuning`` carries a
version number and the DLL's response to a mismatch is to SILENTLY keep every
default -- a caller that asked for 8 threads and a 1.5M budget would run
single-threaded at the default budget and never be told. So the first thing any
consumer does is ask the DLL for its own layout and compare it with the mirror.

Skipped (not failed) when the DLL has not been built yet.
"""
from __future__ import print_function

import ctypes
import os

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsApplication
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.planner import abi
from port_planner.planner import bridge as BRIDGE
from port_planner.planner import tuning as TUNING


def _dll():
    path = abi.default_dll_path()
    if not os.path.isfile(path):
        raise SkipTest(u"DLL 还没编译：%s" % path)
    return path


def test_the_dll_exists_and_exports_the_abi():
    path = _dll()
    lib = ctypes.CDLL(path)
    for name in ("PlanForwardPath", "FreeBridgeResult",
                 "PlanForwardPathsBatch", "PlanForwardPathsGuided",
                 "FreeBatchOutput", "FpAbiLayout"):
        assert hasattr(lib, name), name


def test_the_layout_matches_the_python_mirror():
    lib = abi.load(_dll())          # raises AbiMismatch on any disagreement
    got = abi.read_layout(lib)
    assert got["version"] == abi.FP_BATCH_TUNING_VERSION, got["version"]
    assert got["void*"] == 8, "this must be the 64-bit build"
    assert got["BatchItem"] == 72
    # version 7: the vehicle model and its geometry added 40 bytes;
    # version 9: ten doubles of tractor/trailer geometry for model 0;
    # version 10: the h_obstacle flag (+8 bytes with its pad)
    assert got["BatchTuning"] == 216


def test_the_file_is_64_bit():
    """A 32-bit DLL cannot be loaded by the 64-bit QGIS Python at all, but say so
    with a readable message instead of a bare WinError."""
    path = _dll()
    with open(path, "rb") as handle:
        header = handle.read(0x100)
    assert header[:2] == b"MZ", "not a PE file"
    machine = int.from_bytes(header[0x3C:0x40], "little")
    with open(path, "rb") as handle:
        handle.seek(machine)
        pe = handle.read(6)
    signature, machine_id = pe[:4], int.from_bytes(pe[4:6], "little")
    assert signature == b"PE\0\0", signature
    assert machine_id == 0x8664, "expected x86-64 (0x8664), got %#x" % machine_id


def test_a_trivial_query_plans_and_returns_a_path():
    """One open-space manoeuvre: the answer must be a path, not a crash."""
    qgis_app.ensure_app()
    core = BRIDGE.Core(_dll())
    queries = [{"qid": 0, "sx": 0.0, "sy": 0.0, "sphi": 0.0, "stphi": None,
                "ex": 15.0, "ey": 0.0, "ephi": 0.0}]
    from port_planner.core import config as CFG
    tuning = TUNING.build(CFG.Config(CFG.DictStore({"threads": 1})))
    results = core.plan(queries, [], tuning)
    record = results[0]
    assert record["code"] == 0, abi.CODE_MEANING.get(record["code"], record["code"])
    assert len(record["path"]) > 2
    assert abs(record["path"][0][0]) < 0.5
    assert abs(record["path"][-1][0] - 15.0) < 0.6


def test_a_query_inside_an_obstacle_returns_code_1():
    qgis_app.ensure_app()
    core = BRIDGE.Core(_dll())
    ring = [(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)]
    queries = [{"qid": 0, "sx": 0.0, "sy": 0.0, "sphi": 0.0, "stphi": None,
                "ex": 30.0, "ey": 0.0, "ephi": 0.0}]
    from port_planner.core import config as CFG
    tuning = TUNING.build(CFG.Config(CFG.DictStore({"threads": 1})))
    results = core.plan(queries, [ring], tuning)
    assert results[0]["code"] == abi.CODE_START_COLLIDES, results[0]["code"]


def test_the_answer_does_not_depend_on_the_thread_count():
    """Determinism is a hard requirement: threads decide which query runs where,
    never what the search does."""
    qgis_app.ensure_app()
    ring = [(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)]
    queries = [{"qid": i, "sx": -20.0 + 3.0 * i, "sy": -20.0, "sphi": 0.0,
                "stphi": None, "ex": 20.0 + 3.0 * i, "ey": 12.0, "ephi": 0.0}
               for i in range(4)]
    from port_planner.core import config as CFG
    core = BRIDGE.Core(_dll())
    signatures = []
    for threads in (1, 4):
        tuning = TUNING.build(CFG.Config(CFG.DictStore({"threads": threads,
                                                        "dual_pass": False})))
        results = core.plan(queries, [ring], tuning)
        signatures.append([(r["code"], round(r.get("length") or 0.0, 9),
                            int(r.get("expanded") or 0))
                           for _qid, r in sorted(results.items())])
    assert signatures[0] == signatures[1], signatures
