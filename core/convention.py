# -*- coding: utf-8 -*-
"""convention -- the one place the field names, layer roles and magic strings live.

Everything in this module is knowledge that used to be spread over four files
(bay_core, fp_batch_core, ForwardPlanner_addin, BayPlanner_addin) and had already
drifted once. When two modules disagree about a field name the failure is silent:
the layer is "not found", or a column is written that nothing reads.

Nothing here imports QGIS or arcpy, so it is importable from a unit test.
"""
from __future__ import print_function

# ---------------------------------------------------------------------------
# Layer roles
# ---------------------------------------------------------------------------
#: The lane layer produced by the lane connector. Design B: it carries ONLY the
#: connector's own fields, and the human-readable code lives in LANE_NAME.
LANE_CODE_FIELD = u"LANE_NAME"

#: Field names an LC layer may use for the lane's identifier, in preference order.
#: The connector writes LANE_NAME; the yards' own drawing uses laneID / name /
#: laneNo (measured on the Wanhai export: name, laneID, laneIdEx, laneNo). Reading
#: only LANE_NAME made a layer WITH attributes look like a layer with none, and the
#: drawing tool then silently fell back to the segment between two clicks.
LANE_CODE_FIELDS = (u"LANE_NAME", u"LANE_ID", u"LANEID", u"LANE_CODE",
                    u"LANECODE", u"LANENO", u"LANE_NO", u"NAME", u"ID")

#: The Bay Planner's own id field -- deliberately NOT called LANE_ID, because
#: the connector already has a LANE_ID that is a serial (L001, L002...) and has
#: nothing to do with the code a person types. If the convention had reused it,
#: every reference would silently point at the wrong column.
ID_FIELD = u"LANE_CODE"

#: Bay points.
BAY_FIELDS = ((u"ROW", u"TEXT", 32), (u"SEQ", u"LONG", 0),
              (u"HEADING", u"DOUBLE", 0), (u"LANE_CODE", u"TEXT", 32))

#: What the lane connector writes on the lane layer.
LANE_OUT_FIELDS = ((u"LANE_ID", u"TEXT", 32),
                   (u"LANE_NAME", u"TEXT", 64),
                   (u"FROM_NODE", u"TEXT", 32),
                   (u"TO_NODE", u"TEXT", 32),
                   (u"N_NODES", u"INT", 0),
                   (u"LEN_M", u"DOUBLE", 0),
                   (u"CLOSED", u"INT", 0),
                   (u"NODE_LIST", u"TEXT", 254))

#: Survey points: the connector's INPUT.
POINT_FIELDS = (u"NODE_ID", u"PARENT_ID", u"CHILD_ID")

#: The link table -- the only thing a person types.
LINK_FIELDS = ((u"LANE_CODE", u"TEXT", 32), (u"DIR", u"TEXT", 1),
               (u"OUT_IDS", u"TEXT", 254), (u"NOTE", u"TEXT", 128))

LINK_TABLE_NAME = u"lane_links"

#: What the connector writes on the lane layer (used to recognise it).
LANE_RAW = (u"LANE_ID", u"LANE_NAME", u"FROM_NODE", u"TO_NODE")
BAY_RAW = (u"SEQ", u"HEADING")

#: Where those layers live by default, next to the map's own data.
LANE_BASENAME = u"lane_lines"
BAY_BASENAME = u"bay_points"

#: DIR values, relative to the digitised direction of the line.
DIR_FORWARD = u"F"
DIR_REVERSE = u"R"

# ---------------------------------------------------------------------------
# Output layer
# ---------------------------------------------------------------------------
#: (field name, kind, text width) for the planned-path layer. The kind is a
#: neutral token -- qgisio.write maps it to a QVariant type, and the shapefile
#: writer to a DBF type. Keeping one list means the GPKG and the SHP never
#: disagree about a column.
PATH_SCHEMA_FIELDS = (
    (u"GROUP_NO", u"INT", 0),
    (u"PATH_ID", u"INT", 0),
    (u"RUN_ID", u"TEXT", 32),
    (u"SRC_OID", u"INT", 0),
    (u"PAIR_KEY", u"TEXT", 64),
    # Internal return code. It was called STATUS once; the lane table needs a TEXT
    # column with that name and shapefile names are case-insensitive, so this numeric
    # one moved aside for good (writing/reading code uses CODE_NO).
    (u"CODE_NO", u"SHORT", 0),
    (u"COST", u"DOUBLE", 0),
    (u"LEN_M", u"DOUBLE", 0),
    (u"POINTS", u"INT", 0),
    (u"NODES", u"INT", 0),
    (u"ANYTIME", u"SHORT", 0),
    # --- what the line asks the machine to do --------------------------------
    # A full-eight flatbed travels in two modes. The path layer used to carry
    # x,y only, so a crab section and an arc looked identical. These three
    # summarise the line; the two sidecar layers (below) carry the geometry.
    (u"CRAB_M", u"DOUBLE", 0),      # metres travelled in crab mode
    (u"CRAB_N", u"INT", 0),         # number of crab runs
    (u"STOPS", u"INT", 0),          # stops / re-steers (mode switches)
    #: full8 = arcs only (no crab); hybrid = full-eight + crab. Set per group from
    #: the Forward Planner mode buttons and written on the row for readability.
    (u"DRIVE_MODE", u"TEXT", 12),
    # --- lane-table attributes carried by every planned path -------------------
    # The downstream lane table wants a full row, not just geometry, so the fixed
    # values live with the path instead of being joined in later. Names are kept to
    # ten characters because these land in a SHAPEFILE, whose field names are capped.
    (u"name", u"TEXT", 12),
    (u"laneID", u"TEXT", 12),
    (u"laneIdEx", u"TEXT", 12),
    (u"laneNo", u"INT", 0),
    (u"roadID", u"TEXT", 12),
    (u"direct", u"TEXT", 12),
    (u"virtual", u"INT", 0),
    (u"laneKeep", u"INT", 0),
    (u"priority", u"INT", 0),
    (u"width", u"DOUBLE", 0),
    (u"type", u"TEXT", 12),
    (u"reverse", u"INT", 0),
    (u"maxSpeed", u"INT", 0),
    (u"minSpeed", u"INT", 0),
    (u"sLaneID", u"TEXT", 12),
    (u"eLaneID", u"TEXT", 12),
    (u"travelMode", u"TEXT", 12),
    (u"status", u"TEXT", 12),
    (u"color", u"TEXT", 12),
)

#: Fixed values for the lane-table attributes. Anything not listed here is written
#: empty (text) or 0 (numbers), which is the requested default.
PATH_DEFAULTS = {
    u"direct": u"FORWARD",
    u"virtual": 1,
    u"priority": 3,
    u"width": 3.6,
    u"type": u"NORMAL",
    u"maxSpeed": 5,
    u"travelMode": u"EIGHT",
    u"status": u"OPEN",
    u"DRIVE_MODE": u"",
}

#: The two footprint layers, written next to the output by appending the suffix.
SWEEP_VEHICLE_SUFFIX = u"_vehicle_sweep"
SWEEP_TRAILER_SUFFIX = u"_trailer_sweep"

#: Mode sidecars for a crab machine, written next to the output. `_crab` is one
#: line per crab run (the part of the path the body travels sideways); `_stops`
#: is one point per stop/re-steer, with the body heading it must hold.
CRAB_SUFFIX = u"_crab"
STOPS_SUFFIX = u"_stops"

#: Fields of the crab-run layer. HEAD_DEG is the BODY heading, which is constant
#: along the run and is NOT the line's direction; that is the whole point.
CRAB_FIELDS = (
    (u"GROUP_NO", u"INT", 0),
    (u"PATH_ID", u"INT", 0),
    (u"CRAB_DEG", u"DOUBLE", 0),
    (u"LEN_M", u"DOUBLE", 0),
    (u"HEAD_DEG", u"DOUBLE", 0),
    (u"S0_M", u"DOUBLE", 0),
    (u"S1_M", u"DOUBLE", 0),
)

#: Fields of the stop-point layer. MODE_FROM/MODE_TO are ARC / CRAB / START.
#: ANGLE_DEG is the crab angle the machine must hold AFTER the stop (0 = arc).
STOP_FIELDS = (
    (u"GROUP_NO", u"INT", 0),
    (u"PATH_ID", u"INT", 0),
    (u"MODE_FROM", u"TEXT", 8),
    (u"MODE_TO", u"TEXT", 8),
    (u"ANGLE_DEG", u"DOUBLE", 0),
    (u"HEAD_DEG", u"DOUBLE", 0),
    (u"S_M", u"DOUBLE", 0),
)

#: Sweep layers written by a rebuild carry no GROUP_NO (only QUERY_ID), so a
#: delete has to check the field rather than assume it.
SWEEP_FIELDS = ((u"GROUP_NO", u"INT", 0), (u"QUERY_ID", u"INT", 0))

# ---------------------------------------------------------------------------
# Group ledger keys
# ---------------------------------------------------------------------------
#: Stamped on every group the Bay Planner derives, so a regeneration can tell
#: its own rows from the operator's hand-drawn ones.
BAY_TAG = u"bay"

#: Which generator owns a derived group.  Rows written before this field existed
#: have no family and belong to the original 入栏规划器 (bay).  The MW planner
#: writes family=mawan, so the two generators can share one Forward Planner
#: queue without either regeneration replacing the other's groups.
FAMILY_FIELD = u"family"
BAY_FAMILY = u"bay"
MW_FAMILY = u"mawan"

#: The MW rule sidecar.  One GeoPackage, two tables: the virtual=1 evidence
#: and the active rules.  Nothing here is written into LC/BP/FE.
MW_RULES_BASENAME = u"mawan_rules"

#: Virtual routes imported from the map virtual=1 lines (evidence only).
MW_VIRTUAL_FIELDS = (
    (u"ROUTE_ID", u"TEXT", 64),
    (u"SRC", u"TEXT", 64),
    (u"DST", u"TEXT", 64),
    (u"SRC_SIDE", u"TEXT", 2),
    (u"DST_SIDE", u"TEXT", 2),
    (u"V1_IDS", u"TEXT", 512),
    (u"V1_COUNT", u"INT", 0),
    (u"STATUS", u"TEXT", 8),
    (u"PATH_LEN", u"DOUBLE", 0),
    (u"MAX_TURN", u"DOUBLE", 0),
    (u"CONFIDENCE", u"DOUBLE", 0),
    (u"ENABLED", u"INT", 0),
    (u"NOTE", u"TEXT", 254),
    (u"GUIDE_PATH", u"TEXT", 8000),
)

#: Active rules.  PARAMS is JSON; the column list is deliberately short so a
#: future rule type does not have to add a permanent field.
MW_RULE_FIELDS = (
    (u"RULE_ID", u"TEXT", 64),
    (u"SCOPE", u"TEXT", 8),
    (u"KEY", u"TEXT", 128),
    (u"ACTION", u"TEXT", 8),
    (u"PARAMS", u"TEXT", 1024),
    (u"PRIORITY", u"INT", 0),
    (u"ENABLED", u"INT", 0),
    (u"SOURCE", u"TEXT", 16),
    (u"CONFIDENCE", u"DOUBLE", 0),
    (u"EVIDENCE", u"TEXT", 254),
    (u"NOTE", u"TEXT", 254),
    (u"CREATED", u"TEXT", 32),
)

#: Provenance: the project this pose was derived for. The Forward Planner
#: refuses a group whose stamp is not the project it has open.
SRC_MAP = u"src_map"

#: Ledger schema. 2 = QGIS (a .qgz job key instead of a .mxd one). Readers must
#: accept 1/absent: those are ArcMap-era files with the same group keys.
SCHEMA_VERSION = 2

# ---------------------------------------------------------------------------
# Geometry constants that must stay in step with the C++ core
# ---------------------------------------------------------------------------
#: The rig's longitudinal span (WH 2026-12-22 geometry: 18.258 m), used to
#: decide whether a lane is long enough for a whole vehicle. bay_core owns the
#: number; it is repeated here only so a test can assert they agree.
RIG_SPAN_M = 18.258

#: How far back from the turn point the start pose sits, and how far into the
#: target lane the goal sits. Both measured, not chosen.
STANDOFF_M = 23.0
GOAL_INTO_M = 23.0

#: No-lane-code sentinel in a text field (shapefile pads with spaces).
#: Text values that a DBF/GPKG round trip turns an empty string into. QGIS writes
#: a QVariant null into a DBF as NULL and hands it back as the literal string
#: "NULL", which is truthy -- so an OUT_IDS the operator left blank came back as a
#: lane named NULL, and validate() reported 542 dangling references on real data.
_NULL_TEXT = (u"NULL", u"NONE", u"<NULL>")


def text(value):
    """Decode-if-bytes, strip, and map the null literals to an empty string.

    Shapefile TEXT fields come back space padded and u" " is truthy -- `if field:`
    then treats "no bay row" as "has a bay row". Stripping and null-mapping once,
    here, is why that whole class of bug cannot come back.
    """
    if value is None:
        return u""
    if isinstance(value, bytes):
        value = value.decode("utf-8", "replace")
    out = (u"%s" % (value,)).strip()
    if out.upper() in _NULL_TEXT:
        return u""
    return out
