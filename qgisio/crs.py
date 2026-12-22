# -*- coding: utf-8 -*-
"""crs -- the one CRS this toolchain plans in, and the checks that refuse others.

The planner's tolerances (0.5 m position, 2.86 deg heading), the vehicle box and
the fast-box margins are all METRES. A layer in degrees does not fail loudly: it
plans, and the result is nonsense at a scale nobody notices until the path is
drawn 400 m from the yard. So geography is refused up front, in one place, with
one message.

The data this tool actually works on is a local grid: x/y in metres with an
arbitrary origin (the Wanhai export sits at 0..940 m). There is no projection to
reproject FROM, and the planner must never reproject -- it uses raw coordinates.
So the contract is "planar metres", and the CRS below is the marker that says so.
"""
from __future__ import print_function

from qgis.core import (QgsCoordinateReferenceSystem, QgsProject, QgsUnitTypes)

#: A local, transverse Mercator grid whose coordinates ARE metres. There is no
#: false origin and no datum shift we care about: the tool never reprojects, it
#: only needs QGIS to agree that one map unit is one metre. PROJ 9 rejects
#: "+datum=none" with "Unknown value for datum", so a plain ellipsoid is named --
#: what makes the grid local is the origin and the absence of any transformation,
#: not the ellipsoid.
LOCAL_METRIC_PROJ = (
    u"+proj=tmerc +lat_0=0 +lon_0=0 +k=1 +x_0=0 +y_0=0 "
    u"+ellps=WGS84 +units=m +no_defs +type=crs")

_AUTHID = u"PORT_LOCAL_METRIC"
_cached = None


def local_metric_crs():
    """The shared QgsCoordinateReferenceSystem instance for this session."""
    global _cached
    if _cached is not None:
        return _cached
    crs = QgsCoordinateReferenceSystem.fromProj(LOCAL_METRIC_PROJ)
    if not crs.isValid():                     # pragma: no cover - proj missing
        crs = QgsCoordinateReferenceSystem.fromProj(
            u"+proj=utm +zone=51 +ellps=WGS84 +units=m +no_defs +type=crs")
    if not crs.isValid():                     # pragma: no cover
        crs = QgsCoordinateReferenceSystem("EPSG:32651")
    _cached = crs
    return crs


def layer_crs():
    """The CRS a NEW layer should be created with.

    The PROJECT's own CRS when it is metric -- not the local-metric marker. The
    marker only says "+units=m"; a project whose data sits in another metric grid
    (the Adani local metric: UTM 43N shifted by -719576/-925298) had its outputs
    labelled with the marker instead, so QGIS reprojected the written path and
    corridor from one grid to the other and drew them nowhere near the poses.
    Wanhai's project CRS IS the marker, so its behaviour is unchanged.
    """
    try:
        project_crs = QgsProject.instance().crs()
        if is_metric(project_crs):
            return project_crs
    except Exception:                                  # noqa: BLE001
        pass
    return local_metric_crs()


def is_metric(crs):
    """True when one map unit is one metre."""
    if crs is None or not crs.isValid():
        return False
    try:
        if crs.mapUnits() == QgsUnitTypes.DistanceMeters:
            return True
    except Exception:
        pass
    # A custom CRS built from +units=m answers the same question through proj.
    return u"+units=m" in (crs.toProj() or u"")


def is_geographic(crs):
    try:
        return bool(crs is not None and crs.isValid() and crs.isGeographic())
    except Exception:
        return False


def crs_problem(crs, role):
    """A message when this layer cannot be planned in at all, else None.

    Mirrors the ArcMap build's _sr_problem: geography is refused, undefined is
    only a prompt (the caller offers to assign the local metric CRS), and metres
    pass regardless of which metric CRS it is.
    """
    if crs is None or not crs.isValid():
        return (u"%s 没有坐标系。规划器按原始坐标直接计算，请给它指定本地米制坐标系"
                u"（工具条：设置 → 修复工程坐标系）。" % role)
    if is_geographic(crs):
        return (u"%s「%s」是地理坐标系（度）。规划器的容差和车辆尺寸都是米，"
                u"请先投影到米制坐标系。" % (role, crs.authid() or crs.description()))
    if not is_metric(crs):
        return (u"%s「%s」的坐标单位不是米（%s）。规划器的容差和车辆尺寸都是米。"
                % (role, crs.authid() or crs.description(),
                   _unit_name(crs)))
    return None


def _unit_name(crs):
    try:
        return QgsUnitTypes.toString(crs.mapUnits())
    except Exception:
        return u"?"


def cross_crs_problem(crs_a, role_a, crs_b, role_b):
    """Why two inputs cannot be merged, when their CRSs differ.

    The planner uses raw coordinates, so merging a lane from one grid with bays
    from another produces poses that look valid and are hundreds of metres away.
    Same failure shape as reading another project's data, so it gets the same
    kind of answer rather than a warning that scrolls past.
    """
    if crs_a is None or crs_b is None:
        return None
    if not (crs_a.isValid() and crs_b.isValid()):
        return None
    if crs_a == crs_b:
        return None
    if not (is_metric(crs_a) and is_metric(crs_b)):
        return None                            # crs_problem already refused it
    return (u"%s 和 %s 使用不同的坐标系（%s vs %s）。规划器直接使用原始坐标，"
            u"不会重投影；请把两者放到同一个坐标系。"
            % (role_a, role_b, crs_a.authid() or crs_a.description(),
               crs_b.authid() or crs_b.description()))


def ensure_project_crs(iface=None):
    """Set the project CRS to the local metric one, and report what changed.

    A .qgz that was built by dragging shapefiles in often carries EPSG:4326,
    because that is the default project CRS -- and every length the user measures
    in it is then in degrees. Fixing the project is not cosmetic.
    """
    project = QgsProject.instance()
    changed = []
    if not is_metric(project.crs()):
        project.setCrs(local_metric_crs())
        changed.append(u"工程坐标系 -> 本地米制")
    for layer in project.mapLayers().values():
        crs = layer.crs()
        if is_geographic(crs) or not crs.isValid():
            try:
                layer.setCrs(local_metric_crs())
                changed.append(u"%s -> 本地米制" % layer.name())
            except Exception:
                pass
    return changed


def project_crs_problem():
    """A message when the project's own CRS is not metric, else None."""
    crs = QgsProject.instance().crs()
    if is_metric(crs):
        return None
    return (u"工程坐标系不是米制（%s）。长度、容差和车辆尺寸都会算错，"
            u"请用「设置 → 修复工程坐标系」。" % (crs.authid() or u"未定义"))
