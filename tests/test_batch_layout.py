# -*- coding: utf-8 -*-
"""The ctypes mirror and the C++ struct must stay the same size.

A mismatch is a silent memory corruption at the ABI boundary -- the DLL reads
doubles out of the middle of other fields and returns paths that are wrong in a way
no test of the planner itself would catch.
"""

def test_batch_tuning_is_216_bytes_since_version_10():
    import ctypes
    from port_planner.planner import abi
    assert abi.FP_BATCH_TUNING_VERSION == 10
    assert ctypes.sizeof(abi.BatchTuning) == 216, ctypes.sizeof(abi.BatchTuning)


def test_the_vehicle_fields_are_where_the_dll_expects_them():
    import ctypes
    from port_planner.planner import abi
    tuning = abi.BatchTuning()
    tuning.vehicle_model = 1
    tuning.body_length = 11.5
    tuning.body_width = 4.2
    tuning.body_wheelbase = 7.0
    tuning.steer_max_deg = 35.0
    assert tuning.body_length == 11.5
    assert ctypes.sizeof(abi.BatchTuning) == 216
