# -*- coding: utf-8 -*-
"""lc_replace -- put a planned forward path into the LC layer.

The operator's workflow is two clicks: select one forward path in the output
layer, select the LC line it should replace, then press one button. The final
state must be the LC row with the forward path's geometry and the LC row's own
attributes -- the LC lane id, direction, speed, etc. are what the rest of the
map reads, and they must not be lost just because the geometry came from the
planner.

Design choices worth spelling out:

* The selected LC feature is EDITED IN PLACE.  Its FID stays, so anything that
  references it keeps working.  Deleting it and adding a new row would produce
  the same picture but a new FID, which silently breaks joins.
* The forward path stays in the output layer.  This is a "promote a planned
  path into the lane network" action, not a move.
* Exactly one feature must be selected in each layer.  Guessing which of two
  selected paths was meant is how the wrong lane gets overwritten.
"""
from __future__ import print_function

try:
    from qgis.core import (QgsCoordinateTransform, QgsGeometry, QgsProject,
                           QgsWkbTypes)
except ImportError:                                      # pragma: no cover
    QgsCoordinateTransform = None

from . import report as REPORT
from . import store as STORE
from ..core import convention as K
from ..qgisio import layers as LAYERS
from ..qgisio import output as OUT


def _one_selected(layer):
    try:
        features = layer.selectedFeatures()
    except Exception:                                    # noqa: BLE001
        return None
    return features[0] if len(features) == 1 else None


def _target_layer(out_layer):
    """The one selected line layer that is not the output layer."""
    project = QgsProject.instance()
    candidates = []
    for layer in project.mapLayers().values():
        if out_layer is not None and layer.id() == out_layer.id():
            continue
        try:
            if LAYERS.geom_kind(layer) != u"line":
                continue
            if layer.selectedFeatureCount() != 1:
                continue
        except Exception:                                  # noqa: BLE001
            continue
        candidates.append(layer)
    if len(candidates) == 1:
        return candidates[0], None
    if not candidates:
        return None, (u"没有选中的 LC 线。QGIS 的选择是按图层独立保存的：\n"
                      u"1) 先把 LC 图层设为当前图层，用「选择要素」选中 1 条 LC；\n"
                      u"2) 再点输出图层名，用「选择要素」选中 1 条 forward path。\n"
                      u"两边都会各自保留选择；也可以在两个属性表里各选一行。")
    return None, (u"有 %d 个线图层各选中了 1 条（%s）；请只保留 LC 图层的选择。"
                  % (len(candidates),
                     u"、".join(l.name() for l in candidates[:5])))


def _normalise_geometry(geom, target):
    """A single LineString in the target layer's single/multi type."""
    if geom is None or geom.isEmpty():
        return None, u"选中的 forward path 几何是空的。"
    if QgsWkbTypes.isMultiType(geom.wkbType()):
        parts = geom.asMultiPolyline()
        if len(parts) != 1:
            return None, (u"选中的 forward path 不是一条连续线（%d 段）；"
                          u"LC 替换只接受单条连续线。" % len(parts))
        geom = QgsGeometry.fromPolylineXY(parts[0])
    if geom.isEmpty():
        return None, u"选中的 forward path 几何是空的。"
    try:
        if QgsWkbTypes.isMultiType(target.wkbType()):
            geom = QgsGeometry.fromMultiPolylineXY([geom.asPolyline()])
    except Exception as exc:                            # noqa: BLE001
        return None, u"几何类型转换失败：%s" % (exc,)
    return geom, u""


def replace_selected(cfg=None, iface=None):
    """Replace the selected LC feature's geometry with the selected path."""
    cfg = cfg or STORE.config()
    rep = REPORT.Report(u"Forward Planner：换入 LC")

    path = u"%s" % (cfg.get("out") or u"")
    if not path:
        rep.error(u"还没有设置输出图层。")
        return rep
    out_layer = OUT.project_output(path)
    if out_layer is None:
        rep.error(u"输出图层没有打开：%s" % path)
        return rep
    forward = _one_selected(out_layer)
    if forward is None:
        rep.error(u"请先在输出图层里只选中 1 条 forward path（当前选中 %d 条）。"
                  % out_layer.selectedFeatureCount())
        return rep

    target, problem = _target_layer(out_layer)
    if target is None:
        rep.error(problem)
        return rep
    lc = _one_selected(target)
    if lc is None:
        rep.error(u"LC 图层「%s」没有正好选中 1 条线。" % target.name())
        return rep

    geom = QgsGeometry(forward.geometry())
    if out_layer.crs().isValid() and target.crs().isValid() \
            and out_layer.crs() != target.crs():
        try:
            transform = QgsCoordinateTransform(out_layer.crs(), target.crs(),
                                               QgsProject.instance())
            geom.transform(transform)
        except Exception as exc:                        # noqa: BLE001
            rep.error(u"坐标系转换失败（%s → %s）：%s"
                      % (out_layer.crs().authid(), target.crs().authid(), exc))
            return rep

    geom, problem = _normalise_geometry(geom, target)
    if geom is None:
        rep.error(problem)
        return rep

    was_editing = target.isEditable()
    if not was_editing and not target.startEditing():
        rep.error(u"LC 图层不可编辑：%s" % target.name())
        return rep
    target.beginEditCommand(u"换入 forward path")
    if not target.changeGeometry(lc.id(), geom):
        target.destroyEditCommand()
        if not was_editing:
            target.rollback()
        rep.error(u"写入选中的 LC 要素失败（FID %s）。" % lc.id())
        return rep
    target.endEditCommand()
    if not target.commitChanges():
        target.rollback()
        rep.error(u"提交 LC 图层修改失败：%s" % target.name())
        return rep

    try:
        if iface is not None:
            iface.mapCanvas().refresh()
    except Exception:                                    # noqa: BLE001
        pass

    rep.info(u"已用 forward path 替换 LC：图层「%s」，FID %s；"
             u"LC 的 %d 个属性字段保留。"
             % (target.name(), K.text(lc.id()), lc.fields().count()))
    rep.info(u"输出图层里的 forward path 保留不动；LC 图层仍是 %d 条线。"
             % target.featureCount())
    return rep
