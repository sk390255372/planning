# -*- coding: utf-8 -*-
"""The QGIS side of the plugin: everything that imports ``qgis.core``.

Only this package may touch QGIS types. ``core/`` stays GIS-free so the
convention, the derivation and the ledger can be tested without an application,
and ``planner/`` only knows about ctypes and plain numbers.

Modules:
    crs      the local metric CRS, and the checks that refuse degrees
    layers   discovery: which layer plays which role, and what its extent is
    read     layer -> plain python (lane polylines, bay points, link rows, rings)
    write    plain python -> layer (paths, sweeps, the link table)
"""
