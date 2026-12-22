# -*- coding: utf-8 -*-
"""The Bay Planner's pure derivation, checked against the ArcMap build's numbers.

Ported from ``generate_new/tests/test_bay_planner.py`` section A. Every assertion
here corresponds to a number or a promise the original recorded, so a regression
in the port shows up as a named failure rather than "the paths look odd".
"""
from __future__ import print_function

import math

from port_planner.core import bay_core as C
import fixtures_geom as FG


def test_merge_produces_sixteen_lanes():
    lanes, links, bays = FG.trial_lanes()
    assert len(lanes) == 16, len(lanes)


def test_in_ids_is_the_reverse_of_out_ids_everywhere():
    lanes, _links, _bays = FG.trial_lanes()
    bad = []
    for code, v in lanes.items():
        for ref in C.parse_ids(v["out_ids"]):
            if code not in C.parse_ids(lanes[ref]["in_ids"]):
                bad.append((code, ref))
    assert not bad, bad


def test_in_ids_order_is_stable():
    lanes, _l, _b = FG.trial_lanes()
    assert lanes["R1"]["in_ids"] == u"T1;T2;T3;T4", lanes["R1"]["in_ids"]


def test_bay_row_is_derived_from_the_bay_layer():
    lanes, _l, _b = FG.trial_lanes()
    assert lanes["R1"]["bay_row"] == u"YC.A", lanes["R1"]["bay_row"]
    assert lanes["B1"]["bay_row"] == u"", lanes["B1"]["bay_row"]


def test_validate_has_no_errors_on_the_trial_yard():
    lane_rows, links, bays = FG.trial()
    lanes = C.merge_lanes(lane_rows, links, bays)
    rep = C.validate(lanes, bays, links, lane_rows.keys())
    errs = C.errors(rep)
    assert not errs, errs


def test_derive_groups_gives_72_with_no_skips():
    lanes, _l, bays = FG.trial_lanes()
    groups, skipped = C.derive_groups(lanes, bays)
    assert len(groups) == 72, len(groups)
    assert not skipped, skipped


def test_group_cases_are_8_head_8_second_56_plain():
    lanes, _l, bays = FG.trial_lanes()
    groups, _sk = C.derive_groups(lanes, bays)
    kinds = {}
    for g in groups:
        kinds[g["case"]] = kinds.get(g["case"], 0) + 1
    assert kinds.get("head") == 8, kinds
    assert kinds.get("second") == 8, kinds
    assert kinds.get("lane") == 56, kinds


def test_every_group_key_is_unique():
    lanes, _l, bays = FG.trial_lanes()
    groups, _sk = C.derive_groups(lanes, bays)
    keys = [C.group_key(g) for g in groups]
    assert len(set(keys)) == len(keys), len(keys) - len(set(keys))


def test_every_turn_is_ninety_degrees():
    lanes, _l, _b = FG.trial_lanes()
    turns = set()
    for s in lanes:
        for d in C.parse_ids(lanes[s]["out_ids"]):
            turns.add(round(C._turn_deg(lanes[s], lanes[d])))
    assert turns == set([90]), sorted(turns)


def test_start_pose_sits_23m_east_of_r1_facing_west():
    lanes, _l, bays = FG.trial_lanes()
    groups, _sk = C.derive_groups(lanes, bays)
    g = [x for x in groups if x["src"] == "T1" and x["dst"] == "R1"][0]
    sx, sy, sh = g["start"]
    assert abs(sx - 433.0) < 0.5, sx
    assert abs(sy - 310.0) < 0.5, sy
    assert abs(math.degrees(sh) + 180.0) < 0.5, math.degrees(sh)


def test_goal_is_the_head_bay_not_the_row_mouth():
    lanes, _l, bays = FG.trial_lanes()
    groups, _sk = C.derive_groups(lanes, bays)
    g = [x for x in groups if x["src"] == "T1" and x["dst"] == "R1"][0]
    head, _second = C.heads_of_row([b for b in bays if b["row"] == "YC.A"])
    assert head["seq"] == C.HEAD_BAY_INDEX, head["seq"]
    assert abs(g["end"][0] - head["pt"][0]) < 1e-9, (g["end"], head["pt"])
    assert abs(g["end"][1] - head["pt"][1]) < 1e-9, (g["end"], head["pt"])


def test_second_case_is_the_next_point():
    lanes, _l, bays = FG.trial_lanes()
    groups, _sk = C.derive_groups(lanes, bays)
    g = [x for x in groups
         if x["src"] == "T1" and x["dst"] == "R1" and x["case"] == "second"][0]
    _head, second = C.heads_of_row([b for b in bays if b["row"] == "YC.A"])
    assert abs(g["end"][0] - second["pt"][0]) < 1e-9, (g["end"], second["pt"])
    assert abs(g["end"][1] - second["pt"][1]) < 1e-9, (g["end"], second["pt"])


def test_heads_of_row_refuses_to_guess_when_the_row_is_short():
    _lanes, _l, bays = FG.trial_lanes()
    row = [b for b in bays if b["row"] == "YC.A"]
    head, second = C.heads_of_row(row[:2], 4)
    assert head is None and second is None, (head, second)


def test_head_index_is_configurable():
    _lanes, _l, bays = FG.trial_lanes()
    row = [b for b in bays if b["row"] == "YC.A"]
    head, second = C.heads_of_row(row, 5)
    assert head["seq"] == 5, head["seq"]
    assert second["seq"] == 6, second["seq"]


def test_plain_lane_goal_is_inside_the_target_not_at_its_mouth():
    """A goal in the junction costs several times a goal 23 m in, and the whole
    point of GOAL_INTO_M is that the vehicle has ENTERED the lane."""
    lanes, _l, bays = FG.trial_lanes()
    groups, _sk = C.derive_groups(lanes, bays)
    plain = [g for g in groups if g["case"] == "lane"]
    assert plain, "no plain-lane groups to check"
    for g in plain[:20]:
        dst = lanes[g["dst"]]
        cross = C.junction_of(lanes[g["src"]], dst)
        s_j = C.arc_length_of_projection(dst, cross) or 0.0
        s_goal = C.arc_length_of_projection(dst, g["end"][:2])
        assert s_goal > s_j + 1.0, (g["src"], g["dst"], s_goal, s_j)
