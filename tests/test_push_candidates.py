# -*- coding: utf-8 -*-
"""push_candidates: the discrete action grid around a baseline push point."""
from port_planner.core import vehicle as VEHICLE
from port_planner.services import push_candidates as PC

PARAMS = VEHICLE.get(VEHICLE.FLATBED)


def _lane(lane_id, x0, x1, bays=()):
    pts = [(float(x0), 0.0), (float(x1), 0.0)]
    return {
        "laneID": lane_id, "pts": pts, "len": float(x1 - x0),
        "start": pts[0], "end": pts[-1], "h_start": 0.0, "h_end": 0.0,
        "usable": True,
        "bays": [{"name": name, "s": float(s), "foot": (float(x0) + float(s),
                                                        0.0)}
                 for name, s in bays],
    }


def _model(bays=((u"B1", 5.0), (u"B2", 12.0), (u"B3", 30.0)), t_end=70.0):
    src = _lane(u"S", 0.0, 30.0)
    dst = _lane(u"T", 30.0, t_end, bays)
    return {"lanes": [src, dst]}


def _group(start_s=30.0, goal_s=12.0, retract_m=0.0):
    return {
        "src": u"S", "dst": u"T", "kind": u"bay", "target_has_bay": True,
        "first_bay": u"B2",
        "start": [float(start_s), 0.0, 0.0],
        "end": [30.0 + float(goal_s), 0.0, 0.0],
        "start_lane": u"S", "start_s": float(start_s),
        "retract_m": float(retract_m), "goal_s": float(goal_s),
        "distance": 0.0, "turn_deg": 0.0, "status": u"OK",
    }


def test_base_candidate_is_always_first_and_untouched():
    model = _model()
    cands, skipped = PC.variants(_group(), model, PARAMS, [])
    assert skipped == [], skipped
    assert cands[0]["action"] == {"kind": u"base"}
    assert cands[0]["start"] == [30.0, 0.0, 0.0]
    assert cands[0]["end"] == [42.0, 0.0, 0.0]
    assert cands[0]["candidate_id"].endswith(u"|base")
    # the original group dict must not be mutated
    group = _group()
    PC.variants(group, model, PARAMS, [])
    assert "candidate_id" not in group and "action" not in group


def test_start_back_moves_along_start_lane():
    model = _model()
    cands, _skipped = PC.variants(_group(), model, PARAMS, [])
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = cands[0]["group_key"]
    for delta in (2.0, 4.0):
        cand = by_id[u"%s|start_back%+g" % (key, delta)]
        assert abs(cand["start"][0] - (30.0 - delta)) < 1e-6, cand
        assert abs(cand["start_s"] - (30.0 - delta)) < 1e-6, cand
        assert abs(cand["retract_m"] - delta) < 1e-6, cand
        # goal untouched
        assert cand["end"] == [42.0, 0.0, 0.0]


def test_goal_fwd_moves_along_target_lane():
    model = _model()
    cands, _skipped = PC.variants(_group(), model, PARAMS, [])
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = cands[0]["group_key"]
    cand = by_id[u"%s|goal_fwd%+g" % (key, 10.0)]
    assert abs(cand["end"][0] - 52.0) < 1e-6, cand
    assert abs(cand["goal_s"] - 22.0) < 1e-6, cand
    assert abs(cand["end"][2] - 0.0) < 1e-6, cand
    # start untouched
    assert cand["start"] == [30.0, 0.0, 0.0]


def test_next_bay_picks_the_bay_after_the_base_goal():
    model = _model()
    cands, _skipped = PC.variants(_group(), model, PARAMS, [])
    by_id = dict((c["candidate_id"], c) for c in cands)
    key = cands[0]["group_key"]
    cand = by_id[u"%s|next_bay" % (key,)]
    assert abs(cand["end"][0] - 60.0) < 1e-6, cand
    assert abs(cand["goal_s"] - 30.0) < 1e-6, cand
    assert cand["first_bay"] == u"B3"


def test_no_room_is_skipped_not_clamped():
    model = _model()
    cands, skipped = PC.variants(_group(start_s=1.0), model, PARAMS, [])
    ids = [c["candidate_id"] for c in cands]
    assert not any("start_back" in cid for cid in ids), ids
    reasons = dict(((a["kind"], a.get("delta_m")), why)
                   for a, why in skipped)
    assert reasons[(u"start_back", 2.0)] == u"no_room"
    assert reasons[(u"start_back", 4.0)] == u"no_room"


def test_goal_fwd_clamps_only_to_the_lane_and_reports_no_room_past_it():
    model = _model(t_end=50.0)          # target length 20
    # base goal at s=12; +10 -> 22 clamped to len - 0.5 = 19.5 (moved 7.5)
    cands, skipped = PC.variants(_group(), model, PARAMS,
                                 actions=((u"goal_fwd", 10.0),))
    assert len(cands) == 2, (cands, skipped)
    assert abs(cands[1]["goal_s"] - 19.5) < 1e-6, cands[1]
    # base already at the end of the lane -> nothing to move
    cands, skipped = PC.variants(_group(goal_s=19.5), model, PARAMS,
                                 actions=((u"goal_fwd", 10.0),))
    assert len(cands) == 1, (cands, skipped)
    assert skipped[0][1] == u"no_room"


def test_next_bay_skipped_when_pose_hits_fe():
    model = _model()
    # a fence ring straddling B3 at x=60 (and clear of B2 at x=42)
    rings = [[(60.0, -2.0), (62.0, -2.0), (62.0, 2.0), (60.0, 2.0)]]
    cands, skipped = PC.variants(_group(), model, PARAMS, rings)
    ids = [c["candidate_id"] for c in cands]
    assert not any(cid.endswith("|next_bay") for cid in ids), ids
    assert any(a["kind"] == u"next_bay" and why == u"goal_fe"
               for a, why in skipped), skipped


def test_target_without_bays_reports_no_bays():
    model = _model(bays=())
    cands, skipped = PC.variants(_group(), model, PARAMS,
                                 actions=((u"next_bay", None),))
    assert len(cands) == 1
    assert skipped[0][1] == u"no_bays"


def test_apply_action_rebuilds_the_same_candidate_as_variants():
    model = _model()
    base = _group()
    cands, _skipped = PC.variants(base, model, PARAMS, [])
    by_action = dict((c["action"]["kind"] + (
        u"%+g" % c["action"]["delta_m"]
        if "delta_m" in c["action"] else u""), c) for c in cands)
    for action in ({"kind": u"base"},
                   {"kind": u"start_back", "delta_m": 2.0},
                   {"kind": u"goal_fwd", "delta_m": 10.0},
                   {"kind": u"next_bay"}):
        rebuilt, why = PC.apply_action(base, action, model, PARAMS, [])
        assert why == u"", why
        label = action["kind"] + (
            u"%+g" % action["delta_m"] if "delta_m" in action else u"")
        assert rebuilt["start"] == by_action[label]["start"]
        assert rebuilt["end"] == by_action[label]["end"]


def test_candidate_ids_are_unique_and_stable():
    model = _model()
    cands, _skipped = PC.variants(_group(), model, PARAMS, [])
    ids = [c["candidate_id"] for c in cands]
    assert len(ids) == len(set(ids)), ids
    again, _skipped = PC.variants(_group(), model, PARAMS, [])
    assert ids == [c["candidate_id"] for c in again]
