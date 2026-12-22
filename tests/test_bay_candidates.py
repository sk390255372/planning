# -*- coding: utf-8 -*-
"""bay_candidates: action grid around one 原版入栏规划器 group."""
from port_planner.services import bay_candidates as BC


def _lanes():
    return [
        {"laneID": u"A", "name": u"A", "points": [(0.0, 0.0), (20.0, 0.0)]},
        {"laneID": u"B", "name": u"B", "points": [(20.0, 0.0), (60.0, 0.0)]},
        {"laneID": u"C", "name": u"C", "points": [(60.0, 0.0), (60.0, 20.0)]},
    ]


def _bays(bays=(("B1", 30.0), ("B2", 40.0), ("B3", 50.0))):
    return [{"name": name, "laneID": u"B", "heading": 0.0,
             "x": float(x), "y": 0.0} for name, x in bays]


def _enter(lane=u"B", bay=u"B1", start=(15.0, 0.0, 0.0), end=(30.0, 0.0, 0.0),
           source=u"A", kind=u"enter_1"):
    return {"laneID": lane, "kind": kind, "bay": bay,
            "start": list(start), "end": list(end), "turn_from": source}


def _exit(lane=u"B", bay=u"B3", start=(50.0, 0.0, 0.0), end=(55.0, 0.0, 0.0),
          target=u"C"):
    return {"laneID": lane, "kind": u"exit_last", "bay": bay,
            "start": list(start), "end": list(end), "turn_to": target}


def test_base_first_for_enter_and_exit():
    lanes = _lanes()
    for group in (_enter(), _exit()):
        cands, skipped = BC.variants(group, lanes, _bays())
        assert cands[0]["action"] == {"kind": u"base"}
        assert cands[0]["start"] == group["start"]
        assert cands[0]["end"] == group["end"]
        assert cands[0]["candidate_id"].endswith(u"|base")


def test_enter_start_back_and_goal_fwd_move_along_their_lanes():
    lanes = _lanes()
    group = _enter()
    cands, _skipped = BC.variants(group, lanes, _bays())
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = cands[0]["group_key"]
    assert key == u"BAY:A>B#enter_1:B1", key
    back = by_id[u"%s|start_back%+g" % (key, 2.0)]
    assert abs(back["start"][0] - 13.0) < 1e-6, back
    assert abs(back["start"][2]) < 1e-6, back        # faces the bay
    fwd = by_id[u"%s|goal_fwd%+g" % (key, 10.0)]
    assert abs(fwd["end"][0] - 40.0) < 1e-6, fwd     # from x=30 to x=40
    assert fwd["start"] == group["start"]


def test_enter_next_bay_goes_to_the_following_bay():
    lanes = _lanes()
    group = _enter()
    cands, _skipped = BC.variants(group, lanes, _bays())
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = cands[0]["group_key"]
    nxt = by_id[u"%s|next_bay" % (key,)]
    assert abs(nxt["end"][0] - 40.0) < 1e-6, nxt
    assert nxt["bay"] == u"B2"
    # last bay -> no next bay, reported not clamped
    cands2, skipped2 = BC.variants(_enter(bay=u"B3", end=(50.0, 0.0, 0.0)),
                                   lanes, _bays(),
                                   actions=((u"next_bay", None),))
    assert len(cands2) == 1
    assert skipped2[0][1] == u"no_next_bay"


def test_exit_actions_and_next_bay_not_offered():
    lanes = _lanes()
    group = _exit()
    cands, skipped = BC.variants(group, lanes, _bays())
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = cands[0]["group_key"]
    assert key == u"BAY:B>C#exit_last:B3", key
    back = by_id[u"%s|start_back%+g" % (key, 2.0)]
    assert abs(back["start"][0] - 48.0) < 1e-6, back
    fwd = by_id[u"%s|goal_fwd%+g" % (key, 10.0)]
    assert abs(fwd["end"][0] - 60.0) < 1e-6, fwd     # clamped to lane C start
    assert not any(cid.endswith(u"|next_bay") for cid in by_id), by_id
    assert any(a["kind"] == u"next_bay" and why == u"not_enter"
               for a, why in skipped), skipped


def test_no_room_is_skipped_not_clamped():
    lanes = _lanes()
    # start at the very start of lane A: cannot go back
    group = _enter(start=(0.1, 0.0, 0.0))
    cands, skipped = BC.variants(group, lanes, _bays(),
                                 actions=((u"start_back", 2.0),))
    assert len(cands) == 1, cands
    assert skipped[0][1] == u"no_room"


def test_group_keys_unique_per_kind_and_bay():
    a = BC.group_key(_enter(kind=u"enter_1", bay=u"B1"))
    b = BC.group_key(_enter(kind=u"enter_2", bay=u"B2"))
    c = BC.group_key(_exit())
    assert len(set([a, b, c])) == 3, (a, b, c)
