# -*- coding: utf-8 -*-
"""planner -- the ctypes bridge to the C++ Hybrid A* core.

Modules:
    abi      the ctypes mirror of native/src/planner_batch.h + layout assertion
    tuning   Config -> BatchTuning, with the thread/memory policy applied
    bridge   the actual call: pack, plan (chunked, cancellable), unpack

Nothing in this package imports qgis, and nothing in the rest of the plugin talks
to ctypes directly. That keeps the dangerous part (a raw pointer ABI) in three
small files that can be read in one sitting.
"""
