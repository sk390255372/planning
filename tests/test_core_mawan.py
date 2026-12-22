# -*- coding: utf-8 -*-
"""入栏规划器 MW版: the input model and the counting rules, without QGIS.

The rules under test are the ones confirmed with the operator:

    * virtual=1 is ignored, even if it has bays;
    * laneID starting with P is a berth lane and is excluded;
    * CLOSE is excluded;
    * a BP belongs to the line named by its own laneID -- no nearest repair;
    * a BP farther than 2 m from that line is still used and only reported;
    * direction comes from the LC arrow, not from BP heading.
"""
from __future__ import print_function

from port_planner.core import mawan as C
from port_planner.core import vehicle as VEHICLE


def _lane(lane_id, points, virtual=u"0", status=u"OPEN",
          direction=u"FORWARD", reverse=u"0"):
    return {
        "laneID": lane_id, "name": lane_id, "roadID": lane_id,
        "virtual": virtual, "status": status, "direction": direction,
        "reverse": reverse, "width": u"3.6", "type": u"WORK",
        "travelMode": u"EIGHT", "priority": u"0", "laneNo": u"0",
        "maxSpeed": u"6.1", "minSpeed": u"0", "laneKeep": u"0",
        "laneIDEx": u"", "color": u"", "pts": list(points),
    }


def _bp(name, lane_id, x, y, heading=0.0):
    return {"name": name, "laneID": lane_id, "heading": heading,
            "x": float(x), "y": float(y)}


def _model():
    lanes = [
        _lane(u"L1", [(0.0, 0.0), (100.0, 0.0)]),
        _lane(u"L2", [(110.0, 0.0), (110.0, 100.0)]),
        _lane(u"P900", [(200.0, 0.0), (200.0, 50.0)]),
        _lane(u"V900", [(300.0, 0.0), (300.0, 50.0)], virtual=u"1"),
        _lane(u"C900", [(400.0, 0.0), (400.0, 50.0)], status=u"CLOSE"),
    ]
    bays = [
        _bp(u"R.1", u"L1", 50.0, 0.0),
        _bp(u"R.2", u"L1", 50.0, 5.0, heading=3.14),   # far; heading is not direction
        _bp(u"P.1", u"P900", 200.0, 10.0),
        _bp(u"V.1", u"V900", 300.0, 10.0),
        _bp(u"C.1", u"C900", 400.0, 10.0),
        _bp(u"M.1", u"NOPE", 0.0, 0.0),
    ]
    return C.prepare(lanes, bays)


def test_lc_buckets_exclude_virtual1_p_and_fe_but_keep_close():
    model = _model()
    lc = model[u"lc"]
    assert lc[u"total"] == 5, lc
    assert lc[u"virtual1"] == 1, lc
    assert lc[u"closed"] == 1, lc             # reported...
    assert lc[u"closed_usable"] == 1, lc      # ...and now usable
    assert lc[u"p"] == 1, lc
    assert lc[u"fe_overlap"] == 0, lc
    assert lc[u"usable"] == 3, lc
    assert sorted(lane[u"laneID"] for lane in model[u"lanes"]) == \
        [u"C900", u"L1", u"L2"]
    assert model[u"p_lanes"] == [u"P900"]
    assert model[u"closed_lanes"] == [u"C900"]
    assert model[u"closed_usable"] == [u"C900"]


def test_bp_uses_its_own_lane_id_and_never_repairs():
    model = _model()
    bp = model[u"bp"]
    assert bp[u"total"] == 6, bp
    assert bp[u"usable"] == 3, bp            # two on L1, one on CLOSE C900
    assert bp[u"p"] == 1, bp                 # P line
    assert bp[u"v1"] == 1, bp                # virtual=1 line
    assert bp[u"fe_overlap"] == 0, bp
    assert bp[u"on_closed"] == 1, bp         # CLOSE C900 participates
    assert bp[u"missing"] == 1, bp           # NOPE is not in LC
    assert bp[u"far"] == 1, bp               # R.2 is 5 m from L1
    assert bp[u"far_list"][0][u"name"] == u"R.2"
    assert bp[u"lanes_with"] == 2, bp
    assert bp[u"lanes_without"] == 1, bp


def test_first_bay_is_first_ahead_along_the_arrow():
    model = _model()
    lane = [item for item in model[u"lanes"] if item["laneID"] == u"L1"][0]
    assert lane["first_bay"][u"name"] == u"R.1"
    assert abs(lane["first_bay"][u"s"] - 50.0) < 1e-6
    lane2 = [item for item in model[u"lanes"] if item["laneID"] == u"L2"][0]
    assert lane2["first_bay"] is None


def test_target_pairs_use_target_start_and_direction():
    model = _model()
    target = model[u"target"]
    # L1 end (100,0) -> L2 start (110,0): 10 m, 90 deg turn -> one pair.
    assert target[u"candidates"] == 1, target
    assert target[u"already_connected"] == 0, target
    assert target[u"pairs"] == 1, target
    assert target[u"sources_zero"] == 2, target
    assert target[u"sources_one"] == 1, target
    assert target[u"sources_many"] == 0, target
    assert u"L2" in target[u"zero_ids"], target


def test_short_lc_path_also_counts_as_connected():
    lanes = [_lane(u"A", [(0.0, 0.0), (10.0, 0.0)]),
             _lane(u"M", [(10.0, 0.0), (15.0, 3.0)]),
             _lane(u"B", [(15.0, 3.0), (25.0, 3.0)])]
    model = C.prepare(lanes, [])
    target = model[u"target"]
    assert target[u"path_connected"] >= 1, target
    assert target[u"pairs"] == 0, target
    pairs, _connected, path_connected, _candidates = C._candidate_pairs(
        model[u"lanes"], target[u"radius_m"], target[u"cone_deg"],
        target[u"max_turn_deg"], target[u"connected_tol_m"],
        target[u"max_lateral_m"], model[u"successors"])
    assert not [item for item in pairs
                if item[u"source"][u"laneID"] == u"A"
                and item[u"target"][u"laneID"] == u"B"], pairs


def test_already_connected_pair_is_skipped():
    lanes = [_lane(u"A", [(0.0, 0.0), (100.0, 0.0)]),
             _lane(u"B", [(100.0, 0.0), (100.0, 100.0)])]
    model = C.prepare(lanes, [])
    target = model[u"target"]
    assert target[u"candidates"] == 1, target
    assert target[u"already_connected"] == 1, target
    assert target[u"pairs"] == 0, target
    assert target[u"sources_zero"] == 2, target


def test_lateral_offset_limit_drops_far_parallel_lane():
    lanes = [_lane(u"S", [(0.0, 0.0), (100.0, 0.0)]),
             _lane(u"T", [(110.0, 10.0), (110.0, 110.0)])]
    close = C.prepare(lanes, [], max_lateral_m=8.0)
    far = C.prepare(lanes, [], max_lateral_m=20.0)
    assert close[u"target"][u"candidates"] == 0, close[u"target"]
    assert far[u"target"][u"candidates"] == 1, far[u"target"]


def test_fe_overlap_lane_is_excluded():
    lanes = [_lane(u"A", [(0.0, 20.0), (100.0, 20.0)]),
             _lane(u"B", [(50.0, -10.0), (50.0, 10.0)])]
    ring = [(40.0, -5.0), (60.0, -5.0), (60.0, 5.0), (40.0, 5.0)]
    model = C.prepare(lanes, [], fe_rings=[ring])
    assert model[u"lc"][u"fe_overlap"] == 1, model[u"lc"]
    assert model[u"fe_overlap_lanes"] == [u"B"], model[u"fe_overlap_lanes"]
    assert sorted(lane[u"laneID"] for lane in model[u"lanes"]) == [u"A"]


def test_direction_is_the_lc_arrow_not_bp_heading():
    """R.2's heading is 180 deg, but it is still a bay on L1; the LC arrow
    decides the lane direction."""
    model = _model()
    lane = [item for item in model[u"lanes"] if item["laneID"] == u"L1"][0]
    assert lane["h_end"] == 0.0
    assert len(lane["bays"]) == 2


def test_backward_direction_swaps_start_and_end():
    lanes = [_lane(u"B1", [(0.0, 0.0), (100.0, 0.0)],
                   direction=u"BACKWARD")]
    model = C.prepare(lanes, [])
    lane = model[u"lanes"][0]
    assert lane["start"] == (100.0, 0.0), lane["start"]
    assert lane["end"] == (0.0, 0.0), lane["end"]
    assert abs(lane["h_start"] - 3.141592653589793) < 1e-6, lane["h_start"]


def test_p_prefix_is_case_insensitive():
    lanes = [_lane(u"p231", [(0.0, 0.0), (10.0, 0.0)])]
    model = C.prepare(lanes, [])
    assert model[u"lc"][u"p"] == 1, model[u"lc"]
    assert model[u"lc"][u"usable"] == 0, model[u"lc"]


def test_duplicate_lane_ids_are_reported_not_double_counted():
    lanes = [_lane(u"L1", [(0.0, 0.0), (10.0, 0.0)]),
             _lane(u"L1", [(20.0, 0.0), (30.0, 0.0)])]
    model = C.prepare(lanes, [])
    assert model[u"lc"][u"total"] == 1, model[u"lc"]
    assert model[u"lc"][u"duplicates"] == [u"L1"], model[u"lc"]


def test_empty_input_is_a_zero_model_not_an_exception():
    model = C.prepare([], [])
    assert model[u"lc"][u"total"] == 0
    assert model[u"bp"][u"total"] == 0
    assert model[u"target"][u"pairs"] == 0


def _truck():
    return VEHICLE.VEHICLES[VEHICLE.TRUCK]


def test_queue_order_is_top_to_bottom_then_left_to_right():
    def group(name, x, y):
        return {"src": name, "dst": name,
                "start": [x, y, 0.0], "end": [x, y, 0.0]}
    groups = [group(u"low-left", 0.0, 0.0),
              group(u"top-left", 0.0, 100.0),
              group(u"low-right", 100.0, 0.0),
              group(u"top-right", 100.0, 100.0)]
    ordered = sorted(groups, key=lambda g: C._queue_key(g, 50.0))
    assert [g["src"] for g in ordered] == [
        u"top-left", u"top-right", u"low-left", u"low-right"], ordered


def test_retract_pose_walks_back_along_the_lane():
    model = C.prepare([_lane(u"L", [(0.0, 0.0), (100.0, 0.0)])], [])
    lane = model[u"lanes"][0]
    pose, at, moved = C.retract_pose(lane, 100.0, 2.0)
    assert abs(at - 98.0) < 1e-9, at
    assert abs(moved - 2.0) < 1e-9, moved
    assert abs(pose[0] - 98.0) < 1e-9, pose
    assert abs(pose[1]) < 1e-9, pose
    pose, at, moved = C.retract_pose(lane, 1.0, 2.0)
    assert at == 0.0 and abs(moved - 1.0) < 1e-9, (at, moved)


def test_group_key_fits_pair_key_and_is_stable():
    group = {"src": u"a" * 32, "dst": u"b" * 32, "target_has_bay": True}
    key = C.group_key(group)
    assert key.startswith(u"MW:")
    assert len(key) <= 64, key
    assert key == C.group_key(group)


def test_generate_groups_turn_takes_bay_after_lead():
    # Source heads east, target heads north: a 90-degree turn.  The first bay
    # at 20 m along the target is inside the 25 m lead; the goal must be R.2.
    lanes = [_lane(u"L1", [(0.0, 0.0), (100.0, 0.0)]),
             _lane(u"L2", [(110.0, 0.0), (110.0, 100.0)])]
    bays = [_bp(u"R.1", u"L2", 110.0, 20.0, heading=1.55),
            _bp(u"R.2", u"L2", 110.0, 40.0, heading=1.55)]
    model = C.prepare(lanes, bays)
    groups, queued, stats = C.generate_groups(
        model, _truck(), rings=[], limit=5)
    assert stats[u"derived"] == 1, stats
    assert len(queued) == 1, stats
    group = groups[0]
    assert group[u"target_has_bay"] is True
    assert group[u"first_bay"] == u"R.2"
    assert abs(group[u"end"][0] - 110.0) < 1e-6
    assert abs(group[u"end"][1] - 40.0) < 1e-6


def test_straight_continuation_keeps_the_first_bay():
    lanes = [_lane(u"L1", [(0.0, 0.0), (100.0, 0.0)]),
             _lane(u"L2", [(110.0, 0.0), (210.0, 0.0)])]
    bays = [_bp(u"R.1", u"L2", 115.0, 0.0, heading=0.0)]
    model = C.prepare(lanes, bays)
    groups, _queued, stats = C.generate_groups(
        model, _truck(), rings=[], limit=5)
    assert stats[u"derived"] == 1, stats
    group = groups[0]
    assert group[u"first_bay"] == u"R.1", group
    assert abs(group[u"end"][0] - 115.0) < 1e-6, group
    assert abs(group[u"end"][1]) < 1e-6, group


def test_generate_groups_retracts_start_out_of_fe():
    # The source ends 2 m before the fence; the rig's nose reaches into it, so
    # the start must walk back.  The lane itself does not overlap the fence, so
    # the FE-overlap exclusion does not remove it.
    lanes = [_lane(u"L1", [(0.0, 0.0), (98.0, 0.0)]),
             _lane(u"L2", [(120.0, 0.0), (120.0, 100.0)])]
    ring = [(100.0, -5.0), (110.0, -5.0), (110.0, 5.0), (100.0, 5.0)]
    model = C.prepare(lanes, [], fe_rings=[ring])
    assert model[u"lc"][u"fe_overlap"] == 0, model[u"lc"]
    groups, queued, stats = C.generate_groups(
        model, _truck(), rings=[ring], limit=5)
    assert stats[u"derived"] == 1, stats
    assert groups[0][u"retract_m"] > 0.0, groups[0]
    assert groups[0][u"start"][0] < 98.0, groups[0][u"start"]


def test_generate_groups_skips_connected_pair():
    lanes = [_lane(u"A", [(0.0, 0.0), (100.0, 0.0)]),
             _lane(u"B", [(100.0, 0.0), (100.0, 100.0)])]
    model = C.prepare(lanes, [])
    groups, queued, stats = C.generate_groups(model, _truck(), rings=[])
    assert stats[u"derived"] == 0, stats
    assert stats[u"already_connected"] == 1, stats
    assert not groups and not queued
