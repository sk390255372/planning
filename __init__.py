# -*- coding: utf-8 -*-
"""QGIS entry point for the port-planner toolchain.

QGIS imports this module and calls ``classFactory(iface)`` once. Everything the
plugin owns lives inside it, so unloading is complete and two installs cannot
half-share state.
"""
from __future__ import print_function


def classFactory(iface):                     # noqa: N802 (QGIS API)
    from .plugin import PortPlannerPlugin
    return PortPlannerPlugin(iface)


def name():
    return u"港口集卡路径规划"


def description():
    return u"入栏规划器 + Forward Planner：电子围栏入/出栏路径规划"


def version():
    return u"0.2.0"


def qgisMinimumVersion():
    return u"3.28"


def authorName():
    return u"port_planner"
