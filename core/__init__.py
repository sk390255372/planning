# -*- coding: utf-8 -*-
"""Core logic for the QGIS port of the port-planner toolchain.

Everything in this package is plain Python: no QGIS, no arcpy, no ctypes. That is
what makes it testable in any interpreter, and it is also the layer that has to
stay bit-for-bit faithful to the ArcMap implementation -- the geometry and the
derivation rules are what decide which manoeuvres exist, and they were tuned
against real yards.

Modules:
    convention   field names, layer roles, output schema, magic strings
    bay_core     the 车道/贝位/连接表 convention: merge, validate, derive groups
    bay_infer    the reverse derivation (贝位 -> start pose) used by 反推入栏组
    lane_core    the lane connector's graph walk (pure half only)
    ledger       the group queue: one JSON file per project
    config       per-project settings, with the machine/job split kept intact
    mawan_virtual  learn the map virtual=1 routes (lane pairs, sides, confidence)
    mawan_rules    import/resolve/select the MW rule sidecar
"""
