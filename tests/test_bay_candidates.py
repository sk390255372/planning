# -*- coding: utf-8 -*-
"""bay_candidates: action grid around one 原版入栏规划器 group.

Snapping/lead rule under test: every start/end lies ON its own LC and heads
along the LC: exit end = lead_m from the junction along the outgoing lane away
from it (clamped to the lane END when the lane is shorter than the lead);
enter start = lead_m before the junction on the incoming lane, heading towards
it (clamped to the lane end); bay ends are the bay point projected onto the
bay lane.
"""
import math

from port_planner.services import bay_candidates as BC


def _lanes(c_end=100.0, a_end=40.0):
    return [
        {"laneID": u"A", "name": u"A", "points": [(0.0, 0.0), (a_end, 0.0)]},
        {"laneID": u"B", "name": u"B", "points": [(20.0, 0.0), (60.0, 0.0)]},
        {"laneID": u"C", "name": u"C", "points": [(60.0, 0.0), (c_end, 0.0)]},
    ]


def _bays(bays=(("B1", 30.0), ("B2", 40.0), ("B3", 50.0))):
    return [{"name": name, "laneID": u"B", "heading": 0.0,
             "x": float(x), "y": 0.0} for name, x in bays]


def _enter(lane=u"B", bay=u"B1", start=(15.0, 0.0, 0.0), end=(30.0, 0.0, 0.0),
           source=u"A", kind=u"enter_1"):
    return {"laneID": lane, "kind": kind, "bay": bay,
            "start": list(start), "end": list(end), "turn_from": source}


def _exit(lane=u"B", bay=u"B3", start=(50.0, 0.0, 0.0), end=(65.0, 0.0, 0.0),
          target=u"C"):
    return {"laneID": lane, "kind": u"exit_last", "bay": bay,
            "start": list(start), "end": list(end), "turn_to": target}


def test_base_first_for_enter_and_exit():
    lanes = _lanes()
    for group in (_enter(), _exit()):
        cands, _skipped = BC.variants(group, lanes, _bays())
        assert cands[0]["action"] == {"kind": u"base"}
        assert cands[0]["candidate_id"].endswith(u"|base")


def test_enter_start_is_lead_before_junction_on_its_own_lane():
    """Lane A runs 0..40, junction (closest to bay B1 at x=30) at x=30 ->
    start = 30 - 20 = x=10, heading +x (towards the junction)."""
    lanes = _lanes()
    group = _enter()
    cands, _skipped = BC.variants(group, lanes, _bays())
    base = cands[0]
    assert abs(base["start"][0] - 10.0) < 1e-6 and abs(base["start"][1]) < 1e-6, base
    assert abs(base["start"][2]) < 1e-6, base
    assert abs(base["end"][0] - 30.0) < 1e-6, base
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = base["group_key"]
    assert key == u"BAY:A>B#enter_1:B1", key
    back = by_id[u"%s|start_back%+g" % (key, 2.0)]
    assert abs(back["start"][0] - 8.0) < 1e-6, back
    fwd = by_id[u"%s|goal_fwd%+g" % (key, 10.0)]
    assert abs(fwd["end"][0] - 40.0) < 1e-6, fwd      # bay x=30 -> x=40 on B


def test_enter_next_bay_goes_to_the_following_bay():
    lanes = _lanes()
    group = _enter()
    cands, _skipped = BC.variants(group, lanes, _bays())
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = cands[0]["group_key"]
    nxt = by_id[u"%s|next_bay" % (key,)]
    assert abs(nxt["end"][0] - 40.0) < 1e-6, nxt
    assert nxt["bay"] == u"B2"
    cands2, skipped2 = BC.variants(_enter(bay=u"B3", end=(50.0, 0.0, 0.0)),
                                   lanes, _bays(),
                                   actions=((u"next_bay", None),))
    assert len(cands2) == 1
    assert skipped2[0][1] == u"no_next_bay"


def test_exit_end_follows_lead_along_outgoing_lane_away_from_junction():
    """Lane C runs 60..100, junction at 60 -> goal 20 m along = x=80, +x."""
    lanes = _lanes()
    group = _exit()
    cands, skipped = BC.variants(group, lanes, _bays())
    base = cands[0]
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = base["group_key"]
    assert key == u"BAY:B>C#exit_last:B3", key
    assert abs(base["end"][0] - 80.0) < 1e-3, base
    assert abs(base["end"][2]) < 1e-6, base
    back = by_id[u"%s|start_back%+g" % (key, 2.0)]
    assert abs(back["start"][0] - 48.0) < 1e-6, back
    fwd = by_id[u"%s|goal_fwd%+g" % (key, 10.0)]
    assert abs(fwd["end"][0] - 90.0) < 1e-3, fwd
    assert not any(cid.endswith(u"|next_bay") for cid in by_id), by_id
    assert any(a["kind"] == u"next_bay" and why == u"not_enter"
               for a, why in skipped), skipped


def test_exit_end_is_clamped_to_lane_end_when_lane_is_shorter_than_lead():
    """C only 10 m long: the goal goes to the lane's far END (x=70), never to
    half the lane nor extrapolated past it."""
    lanes = _lanes(c_end=70.0)
    cands, _skipped = BC.variants(_exit(), lanes, _bays())
    base = cands[0]
    assert abs(base["end"][0] - 70.0) < 1e-6, base
    assert abs(base["end"][2]) < 1e-6, base


def test_enter_start_is_clamped_to_lane_end_when_lane_is_shorter_than_lead():
    lanes = _lanes(a_end=10.0)          # lane A only 10 m
    cands, _skipped = BC.variants(_enter(), lanes, _bays())
    base = cands[0]
    assert abs(base["start"][0] - 0.0) < 1e-6, base      # far end of A
    assert abs(base["start"][2]) < 1e-6, base            # heading +x to junction


def test_off_lane_bay_point_is_snapped_onto_the_bay_lane():
    bays = _bays()
    bays[0]["y"] = 0.12                 # BP point 12 cm off the lane line
    cands, _skipped = BC.variants(_enter(end=(30.0, 0.12, 0.0)), _lanes(), bays)
    base = cands[0]
    assert abs(base["end"][0] - 30.0) < 1e-6 and abs(base["end"][1]) < 1e-6, base
    assert abs(base["snap"]["end_m"] - 0.12) < 1e-6, base["snap"]


def test_no_room_is_skipped_not_clamped():
    lanes = _lanes()
    group = _enter()
    cands, skipped = BC.variants(group, lanes, _bays(),
                                 actions=((u"start_back", 30.0),))
    assert len(cands) == 1, cands        # start at x=10; 30 m back would be x=-20
    assert skipped[0][1] == u"no_room"


def test_group_keys_unique_per_kind_and_bay():
    a = BC.group_key(_enter(kind=u"enter_1", bay=u"B1"))
    b = BC.group_key(_enter(kind=u"enter_2", bay=u"B2"))
    c = BC.group_key(_exit())
    assert len(set([a, b, c])) == 3, (a, b, c)
