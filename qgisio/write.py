# -*- coding: utf-8 -*-
"""write -- plain Python to layers, once, at the boundary.

Two reasons this is not done with QgsVectorLayer everywhere:

  * a NEW layer (the link table, the output layer) has to be created with an
    explicit schema, and OGR says exactly what it will create -- a QGIS provider
    guesses, and a shapefile guess silently truncates a text field at 254 bytes;
  * the output layer is written once per Run with a few hundred features, and a
    single ``create + insert`` is far cheaper than a provider session.

Existing layers ARE edited through the QGIS provider (addAttributes /
deleteFeatures / changeAttributeValues) because that is what keeps the legend,
the project and the undo stack consistent.

The field-kind vocabulary is deliberately small and shared with core/convention.py:
INT, SHORT, DOUBLE, TEXT.
"""
from __future__ import print_function

import os

from qgis.core import QgsVectorLayer, QgsFeatureRequest, QgsWkbTypes
from osgeo import ogr, osr

_KIND_TO_OGR = {
    u"INT": ogr.OFTInteger,
    u"SHORT": ogr.OFTInteger,
    u"DOUBLE": ogr.OFTReal,
    u"TEXT": ogr.OFTString,
}

_GEOM_TO_OGR = {
    u"line": ogr.wkbLineString,
    u"polygon": ogr.wkbPolygon,
    # A footprint layer holds ONE multipart polygon per path (one ring per swept
    # frame). Declared as POLYGON, GDAL silently keeps only the first ring, which
    # reads back as "the sweep is one rectangle long".
    u"multipolygon": ogr.wkbMultiPolygon,
    u"point": ogr.wkbPoint,
    u"none": ogr.wkbNone,
}

_GEOM_TO_QGIS = {
    u"line": "LineString",
    u"polygon": "Polygon",
    u"multipolygon": "MultiPolygon",
    u"point": "Point",
    u"none": "None",
}


def is_gpkg(path):
    return os.path.splitext(u"%s" % (path,))[1].lower() == ".gpkg"


def layer_uri(path, layer_name=None):
    """The URI QgsVectorLayer wants for a table inside a GPKG (or a bare .dbf)."""
    if is_gpkg(path) and layer_name:
        return u"%s|layername=%s" % (path, layer_name)
    return u"%s" % (path,)


def open_layer(path, layer_name=None, name=None):
    layer = QgsVectorLayer(layer_uri(path, layer_name), name or layer_name
                           or os.path.basename(u"%s" % (path,)), u"ogr")
    return layer if layer.isValid() else None


def _srs(crs):
    if crs is None:
        return None
    try:
        if not crs.isValid():
            return None
        wkt = crs.toWkt()
    except Exception:
        return None
    if not wkt:
        return None
    srs = osr.SpatialReference()
    try:
        srs.ImportFromWkt(wkt)
        srs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    except Exception:
        return None
    return srs


def _create(path, layer_name, kind, fields, crs):
    """Create (or replace) one layer and return (driver, ds, layer)."""
    ext = os.path.splitext(u"%s" % (path,))[1].lower()
    driver_name = "GPKG" if ext == ".gpkg" else "ESRI Shapefile"
    if driver_name == "ESRI Shapefile" and ext == ".dbf":
        # A shapefile DATASOURCE is addressed by a .shp name; asking GDAL to
        # create "x.dbf" returns NULL and the failure reads as "cannot create
        # datasource" with no hint. Creating "x.shp" with a wkbNone layer yields
        # exactly the .dbf the convention wants, and nothing else.
        path = os.path.splitext(u"%s" % (path,))[0] + u".shp"
    driver = ogr.GetDriverByName(driver_name)
    if driver is None:
        raise RuntimeError(u"没有 OGR 驱动：%s" % driver_name)
    if ext == ".gpkg":
        # CreateDataSource REFUSES a path that already exists, which makes
        # "add a layer to this GeoPackage" impossible -- and that is what creating
        # the fixture twice (or re-running a tool) does. Open in update mode when
        # the file is already there.
        if os.path.exists(u"%s" % (path,)):
            ds = driver.Open(u"%s" % (path,), 1)
        else:
            ds = driver.CreateDataSource(u"%s" % (path,))
        target_name = layer_name or u"layer"
    else:
        # A shapefile's datasource path IS the file; layer name is the stem.
        stem = os.path.splitext(os.path.basename(u"%s" % (path,)))[0]
        ds = driver.CreateDataSource(u"%s" % (path,))
        target_name = layer_name or stem
    if ds is None:
        raise RuntimeError(u"无法创建数据源：%s" % path)
    try:
        ds.DeleteLayer(target_name)
    except Exception:
        pass
    layer = ds.CreateLayer(target_name, _srs(crs),
                           _GEOM_TO_OGR.get(kind, ogr.wkbNone))
    if layer is None:
        raise RuntimeError(u"无法创建图层：%s" % target_name)
    for name, fkind, width in fields:
        fdef = ogr.FieldDefn(u"%s" % (name,), _KIND_TO_OGR.get(fkind, ogr.OFTString))
        if fkind == u"TEXT" and width:
            fdef.SetWidth(int(width))
        layer.CreateField(fdef)
    return driver, ds, layer


def create_table(path, layer_name, fields, rows):
    """Create a geometry-free table (the link table) and fill it.

    ``rows`` is a list of tuples matching ``fields``. Returns the row count.
    """
    _driver, ds, layer = _create(path, layer_name, u"none", fields, None)
    n = 0
    try:
        for row in rows:
            feature = ogr.Feature(layer.GetLayerDefn())
            for i, value in enumerate(row):
                if value is None:
                    continue
                if isinstance(value, int) and fields[i][1] in (u"INT", u"SHORT"):
                    feature.SetField(i, int(value))
                elif isinstance(value, float):
                    feature.SetField(i, float(value))
                else:
                    feature.SetField(i, u"%s" % (value,))
            if layer.CreateFeature(feature) == 0:
                n += 1
            feature = None
    finally:
        ds = None
    return n


def create_feature_layer(path, layer_name, kind, fields, crs, features):
    """Create a layer from (geometry_wkt, [values]) pairs.

    ``geometry_wkt`` may be None for a table. Returns the row count.
    """
    _driver, ds, layer = _create(path, layer_name, kind, fields, crs)
    n = 0
    try:
        for geom_wkt, values in features:
            feature = ogr.Feature(layer.GetLayerDefn())
            if geom_wkt:
                geom = ogr.CreateGeometryFromWkt(geom_wkt)
                if geom is not None:
                    feature.SetGeometry(geom)
            for i, value in enumerate(values):
                if value is None:
                    continue
                if isinstance(value, (int, float)) and \
                        fields[i][1] in (u"INT", u"SHORT", u"DOUBLE"):
                    feature.SetField(i, value)
                else:
                    feature.SetField(i, u"%s" % (value,))
            if layer.CreateFeature(feature) == 0:
                n += 1
            feature = None
    finally:
        ds = None
    return n


# ---------------------------------------------------------------------------
# Existing layers
# ---------------------------------------------------------------------------
def ensure_fields(layer, fields):
    """Add the convention's fields that are missing. Idempotent.

    Returns the names added. A layer built by an older version can be missing a
    column, and the failure mode would be a silent no-op write, so every writer
    calls this first.
    """
    from qgis.core import QgsField

    # QGIS 3.44 runs PyQt6, where QVariant.String is a Type ENUM and QgsField()
    # refuses it ("argument 2 has unexpected type 'Type'"). The portable way is a
    # QMetaType, which PyQt6 accepts; old builds fall back to QVariant.
    try:
        from qgis.PyQt.QtCore import QMetaType
        TYPE_TEXT = QMetaType.Type.QString
        TYPE_DOUBLE = QMetaType.Type.Double
        TYPE_INT = QMetaType.Type.Int
    except Exception:                                  # noqa: BLE001
        from qgis.PyQt.QtCore import QVariant
        TYPE_TEXT = QVariant.String
        TYPE_DOUBLE = QVariant.Double
        TYPE_INT = QVariant.Int

    have = set((u"%s" % (f.name(),)).upper() for f in layer.fields())
    to_add = []
    for name, fkind, width in fields:
        if (u"%s" % (name,)).upper() in have:
            continue
        if fkind == u"TEXT":
            to_add.append(QgsField(u"%s" % (name,), TYPE_TEXT))
            to_add[-1].setLength(int(width or 254))
        elif fkind == u"DOUBLE":
            to_add.append(QgsField(u"%s" % (name,), TYPE_DOUBLE))
        else:
            to_add.append(QgsField(u"%s" % (name,), TYPE_INT))
    if not to_add:
        return []
    if not layer.dataProvider().addAttributes(to_add):
        return []
    layer.updateFields()
    return [f.name() for f in to_add]


def delete_by_value(layer, field_name, values):
    """Delete every feature whose ``field_name`` is in ``values``. Returns count."""
    names = layer.fields().names()
    if field_name not in names:
        return 0
    wanted = set(values)
    doomed = []
    request = QgsFeatureRequest().setSubsetOfAttributes([field_name], layer.fields())
    for feature in layer.getFeatures(request):
        value = feature[field_name]
        try:
            if int(value) in wanted or value in wanted:
                doomed.append(feature.id())
        except (TypeError, ValueError):
            if value in wanted:
                doomed.append(feature.id())
    if doomed:
        layer.dataProvider().deleteFeatures(doomed)
        layer.updateExtents()
    return len(doomed)


def add_features(layer, rows):
    """Append (geometry, {field: value}) rows. Returns how many were added."""
    from qgis.core import QgsFeature
    fields = layer.fields()
    names = fields.names()
    features = []
    for geom, values in rows:
        feature = QgsFeature(fields)
        if geom is not None:
            feature.setGeometry(geom)
        for key, value in (values or {}).items():
            if key not in names:
                continue
            # An empty string written into a DBF comes back as the literal "NULL"
            # (see convention.text). Leave it null instead, so the round trip is
            # blank -> blank.
            feature[key] = None if value == u"" else value
        features.append(feature)
    if not features:
        return 0
    ok, _added = layer.dataProvider().addFeatures(features)
    if ok:
        layer.updateExtents()
    return len(features) if ok else 0


def geom_type_name(kind):
    return _GEOM_TO_QGIS.get(kind, "None")
