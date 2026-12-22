# -*- coding: utf-8 -*-
"""ctypes mirror of ``native/src/planner_batch.h`` + the load-time layout check.

WHY THIS FILE EXISTS AT ALL
---------------------------
The C++ side is a plain C ABI of POD structs. The original ArcMap build had the
mirror written three times (fp_batch_core.py, planner_batch_worker.py,
tests/test_abi_version.py) and the sizes in the comments had already drifted
("40 bytes" for an 80-byte struct). On top of that, ``BatchTuning`` carries a
version number and the DLL's response to a mismatch is to *silently* keep every
default -- so a bad mirror does not crash, it quietly plans single-threaded with
a smaller budget and reports a plausible-looking result.

Therefore: one mirror, in one place, and it is CHECKED against the DLL's own
``FpAbiLayout()`` export before the first call. A mismatch raises and names the
field, instead of degrading quietly.

The offsets here are the x86-64 ones (size_t = 8). The 32-bit ArcMap DLL is a
different build of the same source; its ``BatchItem`` is 64 bytes, not 72.
"""
from __future__ import print_function

import ctypes
import os

#: Must equal FP_BATCH_TUNING_VERSION in planner_batch.h. A call whose tuning
#: struct says otherwise is IGNORED wholesale by the DLL (paramsFor, :49-64).
FP_BATCH_TUNING_VERSION = 10

#: Sentinel meaning "keep the PlannerParams default" for int fields that have a
#: meaningful 0 or negative value (anytime_expansions < 0 means OFF).
FP_BATCH_KEEP_INT = -2147483647 - 1

#: Return codes. The per-query outcomes share this vocabulary.
CODE_OK = 0
CODE_START_COLLIDES = 1
CODE_GOAL_COLLIDES = 2
CODE_NO_PATH_PROVEN = 3     # reachable set exhausted: this is a conclusion
CODE_BAD_PARAMS = 4
CODE_NO_PATH_UNCERTAIN = 5  # budget ran out, or a shape constraint blocked it
CODE_FOLD_LIMIT = 6
CODE_ODD_PATH = 7           # Python side only: path runs a loop (>2x straight)
CODE_INTERNAL = 99          # OOM / an exception that must not cross the ABI

CODE_MEANING = {
    CODE_OK: u"成功",
    CODE_START_COLLIDES: u"起点位姿撞障碍",
    CODE_GOAL_COLLIDES: u"终点位姿撞障碍",
    CODE_NO_PATH_PROVEN: u"已证明无前向可行路径（可达集穷尽）",
    CODE_BAD_PARAMS: u"参数非法",
    CODE_NO_PATH_UNCERTAIN: u"不确定：预算耗尽或形状约束太紧",
    CODE_FOLD_LIMIT: u"起步挂车折角超限（72°）",
    CODE_ODD_PATH: u"路径成环，已拒收",
    CODE_INTERNAL: u"DLL 内部错误（内存/异常）",
}


class AbiMismatch(RuntimeError):
    """The Python mirror and the DLL disagree. Never work around this."""


# --------------------------------------------------------------------------
# The structs, field for field from planner_batch.h.
# --------------------------------------------------------------------------
class PlanQuery(ctypes.Structure):
    _fields_ = [
        ("sx", ctypes.c_double), ("sy", ctypes.c_double),
        ("sphi", ctypes.c_double),
        # stphi may be NaN, meaning "the trailer starts in line with the
        # tractor". Only infinity is rejected (planner_bridge.cpp:105-109).
        ("stphi", ctypes.c_double),
        ("ex", ctypes.c_double), ("ey", ctypes.c_double),
        ("ephi", ctypes.c_double),
        ("query_id", ctypes.c_int),
        ("_pad", ctypes.c_int),
    ]


class BatchPoint(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double),
                ("phi", ctypes.c_double)]


class BatchFrame(ctypes.Structure):
    """One oriented bounding box: x[0..3] then y[0..3], frame-major."""
    _fields_ = [("x", ctypes.c_double * 4), ("y", ctypes.c_double * 4)]


class BatchItem(ctypes.Structure):
    _fields_ = [
        ("query_id", ctypes.c_int),
        ("code", ctypes.c_int),
        ("path_count", ctypes.c_int),
        ("vehicle_count", ctypes.c_int),
        ("trailer_count", ctypes.c_int),
        ("expanded", ctypes.c_int),
        ("anytime_stop", ctypes.c_int),
        ("_pad", ctypes.c_int),
        ("cost", ctypes.c_double),      # the search's own cost, NOT metres
        ("best_dist", ctypes.c_double),  # closest approach, diagnostics
        ("path_off", ctypes.c_size_t),   # element offsets into the arenas
        ("vehicle_off", ctypes.c_size_t),
        ("trailer_off", ctypes.c_size_t),
    ]


class BatchOutput(ctypes.Structure):
    _fields_ = [
        ("items", ctypes.POINTER(BatchItem)),
        ("item_count", ctypes.c_int),
        ("_pad0", ctypes.c_int),
        ("points", ctypes.POINTER(BatchPoint)),
        ("point_count", ctypes.c_size_t),
        ("frames", ctypes.POINTER(BatchFrame)),
        ("frame_count", ctypes.c_size_t),
    ]


class BatchTuning(ctypes.Structure):
    _fields_ = [
        ("version", ctypes.c_int),
        ("batch_threads", ctypes.c_int),     # 0 = auto, 1 = serial, N = N
        ("dual_pass", ctypes.c_int),         # -1 = keep default (true)
        ("max_expanded", ctypes.c_int),      # 0 = keep default (6,000,000)
        ("anytime_expansions", ctypes.c_int),  # FP_BATCH_KEEP_INT = default
        ("box_mode", ctypes.c_int),          # 0 = legacy union, 1 = query-only
        ("_pad", ctypes.c_int),
        ("bound_margin", ctypes.c_double),   # 0 = keep default (40.0)
        ("start_straight", ctypes.c_double),
        ("goal_straight", ctypes.c_double),
        ("turn_span", ctypes.c_double),
        ("turn_radius", ctypes.c_double),
        ("h_trailer", ctypes.c_int),
        # version 7: which machine. 0 = tractor+trailer, 1 = rear-axle steered,
        # 2 = flatbed IGV (bicycle + crab, no trailer).
        ("vehicle_model", ctypes.c_int),
        ("steer_max_deg", ctypes.c_double),
        ("body_length", ctypes.c_double),
        ("body_width", ctypes.c_double),
        ("body_wheelbase", ctypes.c_double),
        ("_pad2", ctypes.c_int),
        # version 8: crab steering limit, degrees each way (model 2 only).
        ("crab_max_deg", ctypes.c_double),
        # version 9: tractor + trailer geometry (model 0). 0 keeps the core's
        # built-in truck, so only a profile that sends geometry changes.
        ("truck_length", ctypes.c_double),
        ("truck_width", ctypes.c_double),
        ("truck_wheelbase", ctypes.c_double),
        ("truck_rear_axle_to_rear", ctypes.c_double),
        ("trailer_length", ctypes.c_double),
        ("trailer_width", ctypes.c_double),
        ("trailer_rear_axle_to_rear", ctypes.c_double),
        ("trailer_hinge_offset", ctypes.c_double),
        ("trailer_hinge_to_axle", ctypes.c_double),
        ("truck_min_turn_radius", ctypes.c_double),
        # version 10: obstacle-aware heuristic (admissible; off = default).
        ("h_obstacle", ctypes.c_int),
        ("_pad3", ctypes.c_int),
    ]


class PlanGuideParams(ctypes.Structure):
    _fields_ = [
        ("mode", ctypes.c_int),          # 0 off, 1 prune grid, 2 prune Dubins
        ("_pad", ctypes.c_int),
        ("half_width", ctypes.c_double),
        ("start_free", ctypes.c_double),
        ("goal_free", ctypes.c_double),
        ("start_straight", ctypes.c_double),  # <0 = use the batch tuning
        ("goal_straight", ctypes.c_double),
        ("turn_span", ctypes.c_double),
        ("turn_radius", ctypes.c_double),
        ("single_pass", ctypes.c_int),
        ("dual_pass", ctypes.c_int),
    ]


#: What FpAbiLayout must report on this platform. x86-64.
EXPECTED_SIZES = {
    "PlanQuery": 64,
    "BatchPoint": 24,
    "BatchFrame": 64,
    "BatchItem": 72,
    "BatchOutput": 48,
    "BatchTuning": 216,   # version 10: + h_obstacle flag (4 bytes + pad)
    "PlanGuideParams": 72,
    "void*": 8,
    "size_t": 8,
    "int": 4,
}

#: Field order FpAbiLayout fills (see planner_batch.cpp).
_LAYOUT_ORDER = ("PlanQuery", "BatchPoint", "BatchFrame", "BatchItem",
                 "BatchOutput", "BatchTuning", "PlanGuideParams",
                 "void*", "size_t", "int")


# --------------------------------------------------------------------------
# Loading
# --------------------------------------------------------------------------
def default_dll_path():
    """``native/planner_bridge_x64.dll`` inside the plugin package."""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(here, "native", "planner_bridge_x64.dll")


def load(path=None):
    """Load the DLL, wire every prototype, and verify the layout.

    Raises AbiMismatch when the mirror and the binary disagree, FileNotFoundError
    with build instructions when the DLL is simply missing.
    """
    path = path or default_dll_path()
    if not os.path.isfile(path):
        raise FileNotFoundError(
            u"规划核心 DLL 不存在：%s\n"
            u"请先运行 native\\build_x64.bat 编译（需要 MSVC x64 工具链）。" % path)

    lib = ctypes.CDLL(path)      # CDLL, not PyDLL: the call must release the GIL

    dptr, iptr, tptr, gptr, optr = (
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(BatchTuning), ctypes.POINTER(PlanGuideParams),
        ctypes.POINTER(BatchOutput))

    lib.PlanForwardPathsBatch.restype = ctypes.c_int
    lib.PlanForwardPathsBatch.argtypes = [
        ctypes.POINTER(PlanQuery), ctypes.c_int, tptr,
        ctypes.POINTER(dptr), ctypes.POINTER(dptr), iptr, ctypes.c_int,
        ctypes.POINTER(ctypes.c_int), optr]

    lib.PlanForwardPathsGuided.restype = ctypes.c_int
    lib.PlanForwardPathsGuided.argtypes = [
        ctypes.POINTER(PlanQuery), ctypes.c_int, tptr,
        dptr, iptr, gptr,
        ctypes.POINTER(dptr), ctypes.POINTER(dptr), iptr, ctypes.c_int,
        ctypes.POINTER(ctypes.c_int), optr]

    lib.FreeBatchOutput.restype = None
    lib.FreeBatchOutput.argtypes = [optr]

    lib.FpAbiLayout.restype = ctypes.c_int
    lib.FpAbiLayout.argtypes = [iptr]

    check_layout(lib, path)
    return lib


def read_layout(lib):
    """The sizes the DLL reports, as a dict."""
    buf = (ctypes.c_int * 11)()
    rc = lib.FpAbiLayout(buf)
    if rc != 0:
        raise AbiMismatch(u"FpAbiLayout 返回 %d（参数非法）" % rc)
    got = {"version": buf[0]}
    for i, name in enumerate(_LAYOUT_ORDER, start=1):
        got[name] = buf[i]
    return got


def check_layout(lib, path=None):
    """Assert the mirror matches the binary. Raises AbiMismatch."""
    got = read_layout(lib)
    problems = []
    if got["version"] != FP_BATCH_TUNING_VERSION:
        problems.append(u"tuning 版本：DLL=%s，镜像=%s"
                        % (got["version"], FP_BATCH_TUNING_VERSION))
    for name in _LAYOUT_ORDER:
        want = EXPECTED_SIZES[name]
        if got[name] != want:
            problems.append(u"%s 尺寸：DLL=%s，镜像期望=%s"
                            % (name, got[name], want))
    # The mirror's own ctypes sizes are what actually get passed; check them too
    # so a wrong _fields_ list cannot hide behind a right-looking table.
    local = {"PlanQuery": ctypes.sizeof(PlanQuery),
             "BatchPoint": ctypes.sizeof(BatchPoint),
             "BatchFrame": ctypes.sizeof(BatchFrame),
             "BatchItem": ctypes.sizeof(BatchItem),
             "BatchOutput": ctypes.sizeof(BatchOutput),
             "BatchTuning": ctypes.sizeof(BatchTuning),
             "PlanGuideParams": ctypes.sizeof(PlanGuideParams),
             "void*": ctypes.sizeof(ctypes.c_void_p),
             "size_t": ctypes.sizeof(ctypes.c_size_t),
             "int": ctypes.sizeof(ctypes.c_int)}
    for name in _LAYOUT_ORDER:
        if local[name] != got[name]:
            problems.append(u"%s：ctypes=%s，DLL=%s"
                            % (name, local[name], got[name]))
    if problems:
        raise AbiMismatch(
            u"ABI 不匹配（%s）：\n  %s\n"
            u"这通常意味着用了 32 位的旧 DLL，或镜像没有跟上头文件。"
            u"不要绕过这个检查——版本号不匹配时 DLL 会静默使用默认值。"
            % (path or u"planner_bridge_x64.dll", u"\n  ".join(problems)))
    return got


def describe(path=None):
    """Human-readable layout report, for the settings dialog and the log."""
    lib = load(path)
    got = read_layout(lib)
    lines = [u"tuning 版本 %s" % got["version"]]
    for name in _LAYOUT_ORDER:
        lines.append(u"%-16s %d 字节" % (name, got[name]))
    return u"\n".join(lines)
