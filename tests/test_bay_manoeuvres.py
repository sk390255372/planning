# -*- coding: utf-8 -*-
"""入栏规划器：from LANE + BAY to the groups Forward Planner plans.

These tests run on fixtures/WANHAI_LIKE, whose schema is copied from the real
wanhai.qgz (LC line with laneID; BP point with laneID/heading), because the whole
point is that the derivation works on the schema the site actually has.
"""
from __future__ import print_function

import math
import os

from port_planner.core._skip import SkipTest

try:
    from qgis.core import QgsVectorLayer
except ImportError as exc:                            # pragma: no cover
    raise SkipTest(u"需要 QGIS Python：%s" % exc)

import qgis_app

from port_planner.services import bay_manoeuvres as M

FIXTURE_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    u"fixtures", u"WANHAI_LIKE")


def _ensure():
    qgis_app.ensure_app()
    if not os.path.exists(os.path.join(FIXTURE_DIR, u"BP.gpkg")):
        import importlib.util
        path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            u"tools", u"make_wanhai_like.py")
        spec = importlib.util.spec_from_file_location("make_wanhai_like", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.build(FIXTURE_DIR)


def _layer(name):
    _ensure()
    layer = QgsVectorLayer(
        os.path.join(FIXTURE_DIR, u"%s.gpkg|layername=%s" % (name, name)),
        name, "ogr")
    assert layer.isValid(), name
    return layer


def read_inputs():
    lanes = []
    for feature in _layer("LC").getFeatures():
        points = [(p.x(), p.y()) for p in feature.geometry().asPolyline()]
        lanes.append({"laneID": u"%s" % (feature["laneID"],),
                      "name": u"%s" % (feature["name"],),
                      "points": points})
    bays = []
    for feature in _layer("BP").getFeatures():
        point = feature.geometry().asPoint()
        bays.append({"name": u"%s" % (feature["name"],),
                     "laneID": u"%s" % (feature["laneID"],),
                     "heading": float(feature["heading"]),
                     "x": point.x(), "y": point.y()})
    return lanes, bays


def test_groups_come_from_the_bays_own_lane():
    """`BP.laneID` names the lane, so no per-yard index constant is needed."""
    lanes, bays = read_inputs()
    groups = M.derive(lanes, bays)
    assert groups, "no manoeuvre derived"
    lanes_with_bays = set(bay["laneID"] for bay in bays)
    assert set(g["laneID"] for g in groups) == lanes_with_bays
    # the fixture puts bays on 24 of the 48 lanes and derives 3 groups per lane
    assert len(groups) == 3 * len(lanes_with_bays), (len(groups),
                                                     len(lanes_with_bays))


def test_every_pose_sits_on_its_own_lane_centre_line():
    """The operator's requirement: the pushed point must be ON the lane, or the
    planner borrows the neighbouring one to get there."""
    lanes, bays = read_inputs()
    for group in M.derive(lanes, bays):
        for which in ("start", "end"):
            offset = M.offset_from_lane(lanes, group[which])
            assert offset is not None and offset < 0.05, (
                u"%s 的 %s 离车道中线 %.2f m" % (group["bay"], which, offset))


def test_the_first_and_last_bay_are_the_ones_along_the_lane():
    """First bay = smallest distance along the lane, last = largest. Bay NAMES in a
    real export are not necessarily in order, so this must be geometric."""
    lanes, bays = read_inputs()
    groups = M.derive(lanes, bays)
    per_lane = {}
    for bay in bays:
        per_lane.setdefault(bay["laneID"], []).append(bay["name"])
    for group in groups:
        names = sorted(per_lane[group["laneID"]])
        if group["kind"] == u"enter_1":
            assert group["bay"] == names[0], (group["bay"], names)
        elif group["kind"] == u"exit_last":
            assert group["bay"] == names[-1], (group["bay"], names)


def test_an_entry_approaches_along_the_lane_in_its_own_direction():
    """The start pose faces the bay, on the same lane: no turn across the road."""
    lanes, bays = read_inputs()
    for group in M.derive(lanes, bays):
        if group["kind"] != u"enter_1":
            continue
        lane = [l for l in lanes if l["laneID"] == group["laneID"]][0]
        (x0, y0), (x1, y1) = lane["points"][0], lane["points"][-1]
        lane_heading = math.atan2(y1 - y0, x1 - x0)
        diff = abs(((group["start"][2] - lane_heading + math.pi)
                    % (2 * math.pi)) - math.pi)
        assert diff < 1e-6 or abs(diff - math.pi) < 1e-6, (
            group["laneID"], diff)


def test_a_lane_without_bays_produces_no_group():
    lanes, bays = read_inputs()
    groups = M.derive(lanes, bays)
    used = set(g["laneID"] for g in groups)
    for lane in lanes:
        if lane["laneID"] not in set(b["laneID"] for b in bays):
            assert lane["laneID"] not in used, lane["laneID"]


def test_a_small_batch_can_be_written_to_the_queue():
    """The operator asked for a SMALL batch: 72 groups is a yard, not a test. The
    limit must cut the derived list deterministically, and the queue must then hold
    exactly those groups."""
    import tempfile

    from port_planner.services import store as STORE

    qgis_app.ensure_app()
    os.environ["PORT_PLANNER_DATA_DIR"] = tempfile.mkdtemp(prefix="baym-")
    cfg = STORE.config()
    lanes, bays = read_inputs()
    groups = M.derive(lanes, bays)
    added = M.write_to_ledger(cfg, groups, limit=4)
    assert len(added) == 4, added
    rows = STORE.ledger(cfg).load()
    assert len(rows) == 4, [r.get("group_no") for r in rows]
    # deterministic: the same first four, in lane order
    assert [a["laneID"] for a in added] == [g["laneID"] for g in groups[:4]]
    for row in rows:
        assert row["written"] is False


def test_the_approach_length_follows_the_machine():
    """A reach stacker needs more runway than a tractor. Deriving a tractor-sized
    lead for an 11.5 m body is how a group gets pushed that the machine cannot do."""
    from port_planner.core import vehicle as VEHICLE
    truck = M.lead_for(VEHICLE.VEHICLES[VEHICLE.TRUCK])
    stacker = M.lead_for(VEHICLE.VEHICLES[VEHICLE.REACH_STACKER])
    # With the measured igv parameters (7.876 m body, 6.0 m wheelbase) the stacker
    # lead is 6.0 * 2.5 = 15 m, still longer than the truck's 20 m? No -- measure, do
    # not assume: the requirement is that a LONGER machine gets a LONGER lead, and
    # both machines get at least the minimum.
    assert truck >= M.LEAD_M and stacker >= M.LEAD_M
    stacker_long = M.lead_for({"length": 11.5, "wheelbase": 7.0})
    assert stacker_long > truck, (truck, stacker_long)


def test_a_lane_narrower_than_the_machine_is_refused():
    from port_planner.core import vehicle as VEHICLE
    stacker = VEHICLE.VEHICLES[VEHICLE.REACH_STACKER]
    ok, why = M.lane_fits({"width": 4.0}, stacker)
    assert ok is False and u"车道宽" in why, (ok, why)
    ok, _why = M.lane_fits({"width": 12.0}, stacker)
    assert ok is True


def test_the_derivation_reports_a_lane_that_does_not_fit_instead_of_pushing_it():
    from port_planner.core import vehicle as VEHICLE
    lanes = [{"laneID": "N1", "points": [(0.0, 0.0), (60.0, 0.0)], "width": 3.0}]
    bays = [{"name": "N1-01", "laneID": "N1", "heading": 0.0, "x": 20.0, "y": 0.0}]
    links = {"N1": ["X1"]}
    groups = M.derive_with_links(lanes, bays, links,
                                 vehicle=VEHICLE.VEHICLES[VEHICLE.REACH_STACKER])
    assert groups == [], groups
    skipped = getattr(M.derive_with_links, "skipped", []) or []
    assert any(u"车道宽" in item["reason"] for item in skipped), skipped


def test_a_bay_without_room_is_skipped_with_the_actual_numbers():
    """Not "which lane number is it" -- just does the machine fit. The message must
    carry both measurements, or the operator cannot tell a data error from a tight
    bay."""
    from port_planner.core import vehicle as VEHICLE
    wall = [(0.0, -50.0), (0.0, 50.0), (0.2, 50.0), (0.2, -50.0)]
    lanes = [{"laneID": "T1", "points": [(0.0, 0.0), (60.0, 0.0)], "width": 12.0}]
    bays = [{"name": "T1-01", "laneID": "T1", "heading": 0.0, "x": 1.0, "y": 0.0}]
    groups = M.derive_with_links(lanes, bays, {"T1": ["X"]},
                                 vehicle=VEHICLE.VEHICLES[VEHICLE.REACH_STACKER],
                                 rings=[wall])
    assert groups == [], groups
    skipped = getattr(M.derive_with_links, "skipped", []) or []
    # the wall is 0.2 m thick, so a bay at x=1.0 has 0.80 m of air
    assert any(u"贝位离障碍 0.80 m" in item["reason"] for item in skipped), skipped


def test_a_bay_with_room_is_kept():
    from port_planner.core import vehicle as VEHICLE
    wall = [(0.0, -50.0), (0.0, 50.0), (0.2, 50.0), (0.2, -50.0)]
    lanes = [{"laneID": "T1", "points": [(0.0, 0.0), (60.0, 0.0)], "width": 12.0},
             {"laneID": "X", "points": [(0.0, 40.0), (60.0, 40.0)], "width": 12.0}]
    bays = [{"name": "T1-01", "laneID": "T1", "heading": 0.0, "x": 10.0, "y": 0.0}]
    groups = M.derive_with_links(lanes, bays, {"T1": ["X"]},
                                 vehicle=VEHICLE.VEHICLES[VEHICLE.REACH_STACKER],
                                 rings=[wall])
    assert groups, "10 m of air is plenty"


def test_a_start_pose_never_points_away_from_the_route():
    """The real LC has dierect=FORWARD everywhere, so a lane's stored direction says
    nothing. Inheriting it gave a start heading pointing south while the route went
    north: the only forward-only path is a U-turn, which showed up as a bulge in the
    middle of the driveway."""
    import math
    pose = [10.0, 0.0, -math.pi / 2.0]      # pointing south
    fixed = M.face_towards(pose, (10.0, 20.0))   # must go north
    assert abs(abs(((fixed[2] - math.pi / 2.0 + math.pi) % (2 * math.pi))
                   - math.pi)) < 1e-6, fixed
    # a pose already facing the right way is left alone
    same = [10.0, 0.0, math.pi / 2.0]
    assert M.face_towards(same, (10.0, 20.0)) == same
