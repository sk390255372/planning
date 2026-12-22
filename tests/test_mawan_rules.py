# -*- coding: utf-8 -*-
"""mawan_rules: V1 import, precedence, policy merge, manual override."""
from __future__ import print_function

from port_planner.core import mawan_rules as R


def _route(src=u"A", dst=u"B", enabled=True, confidence=1.0, side_e=u"E",
           side_s=u"S", route_id=None):
    return {
        u"src": src, u"dst": dst, u"src_side": side_e, u"dst_side": side_s,
        u"route_id": route_id or u"%s>%s#%s>%s" % (src, dst, side_e, side_s),
        u"v1_ids": [u"V-%s-%s" % (src, dst)], u"v1_count": 1,
        u"status": u"OPEN", u"path_len": 30.0, u"max_turn": 10.0,
        u"confidence": confidence, u"enabled": enabled, u"note": u"",
    }


def test_rule_from_virtual_keeps_pair_side_and_provenance():
    rule = R.rule_from_virtual(_route())
    assert rule[u"scope"] == R.SCOPE_PAIR, rule
    assert rule[u"key"] == u"A>B", rule
    assert rule[u"action"] == R.ACTION_ALLOW, rule
    assert rule[u"source"] == R.SOURCE_MAP_VIRTUAL, rule
    assert rule[u"enabled"] == 1, rule
    assert rule[u"confidence"] == 1.0, rule
    assert rule[u"params"][u"start"][u"side"] == u"E", rule
    assert rule[u"params"][u"goal"][u"side"] == u"S", rule
    assert rule[u"params"][u"goal"][u"mode"] == u"v1_target_start", rule
    assert rule[u"evidence"] == u"A>B#E>S", rule


def test_rule_from_virtual_disabled_route_stays_disabled():
    rule = R.rule_from_virtual(_route(enabled=False, confidence=0.6))
    assert rule[u"enabled"] == 0, rule
    assert rule[u"confidence"] == 0.6, rule


def test_parse_rule_normalises_uppercase_gpkg_row_and_json_params():
    row = {
        u"RULE_ID": u"ignored", u"SCOPE": u"pair", u"KEY": u"A>B",
        u"ACTION": u"deny", u"PARAMS": u"{\"start\": {\"mode\": \"standoff\", \"m\": 10}}",
        u"PRIORITY": u"2", u"ENABLED": u"0", u"SOURCE": u"manual",
        u"CONFIDENCE": u"1.0", u"EVIDENCE": u"test", u"NOTE": u"n",
    }
    rule = R.parse_rule(row)
    assert rule[u"scope"] == u"pair", rule
    assert rule[u"key"] == u"A>B", rule
    assert rule[u"action"] == u"deny", rule
    assert rule[u"enabled"] == 0, rule
    assert rule[u"priority"] == 2, rule
    assert rule[u"params"][u"start"][u"m"] == 10, rule


def test_validate_rule_rejects_bad_scope_action_and_source():
    problems = R.validate_rule(R.make_rule(u"nonsense", u"A>B", u"allow"))
    assert any(u"scope" in item for item in problems), problems
    problems = R.validate_rule(R.make_rule(u"pair", u"", u"allow"))
    assert any(u"key" in item for item in problems), problems
    bad_action = R.make_rule(u"pair", u"A>B", u"allow")
    bad_action[u"action"] = u"maybe"
    problems = R.validate_rule(bad_action)
    assert any(u"action" in item for item in problems), problems
    bad = R.make_rule(u"pair", u"A>B", u"allow", source=u"nonsense")
    assert any(u"source" in item for item in R.validate_rule(bad)), bad


def test_resolve_pair_beats_class():
    rules = [
        R.make_rule(R.SCOPE_CLASS, u"C1", R.ACTION_ALLOW),
        R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_DENY),
    ]
    decision = R.resolve(rules, u"A", u"B", {u"class_id": u"C1"})
    assert decision[u"action"] == R.ACTION_DENY, decision
    assert decision[u"source"] == R.SOURCE_MANUAL, decision


def test_resolve_deny_wins_same_precedence():
    rules = [
        R.make_rule(R.SCOPE_CLASS, u"C1", R.ACTION_ALLOW),
        R.make_rule(R.SCOPE_CLASS, u"C1", R.ACTION_DENY),
    ]
    # Same scope/key means one slot; make the deny a lane rule at the same
    # priority/source so the tie-break is exercised.
    rules = [
        R.make_rule(R.SCOPE_LANE, u"A", R.ACTION_ALLOW),
        R.make_rule(R.SCOPE_LANE, u"A", R.ACTION_DENY),
    ]
    decision = R.resolve(rules, u"A", u"B")
    assert decision[u"action"] == R.ACTION_DENY, decision


def test_resolve_merges_policy_fields_from_lower_precedence():
    rules = [
        R.make_rule(R.SCOPE_CLASS, u"C1", R.ACTION_ALLOW,
                    {u"start": {u"mode": u"standoff", u"m": 12}}),
        R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_ALLOW,
                    {u"goal": {u"mode": u"first_bay"}}),
    ]
    decision = R.resolve(rules, u"A", u"B", {u"class_id": u"C1"})
    assert decision[u"params"][u"start"][u"m"] == 12, decision
    assert decision[u"params"][u"goal"][u"mode"] == u"first_bay", decision


def test_resolve_lane_class_type_and_jct_scopes():
    lane = R.make_rule(R.SCOPE_LANE, u"A", R.ACTION_ALLOW)
    assert R.resolve([lane], u"A", u"B")[u"action"] == R.ACTION_ALLOW
    klass = R.make_rule(R.SCOPE_CLASS, u"C1", R.ACTION_ALLOW)
    assert R.resolve([klass], u"A", u"B",
                     {u"class_id": u"C1"})[u"action"] == R.ACTION_ALLOW
    jct = R.make_rule(R.SCOPE_JCT, u"J1", R.ACTION_DENY)
    assert R.resolve([jct], u"A", u"B",
                     {u"jct_id": u"J1"})[u"action"] == R.ACTION_DENY
    typ = R.make_rule(R.SCOPE_TYPE, u"T", R.ACTION_ALLOW)
    assert R.resolve([typ], u"A", u"B", {u"type": u"T"})[u"action"] == R.ACTION_ALLOW


def test_select_pairs_default_deny_allow_and_unruled():
    rules = [R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_ALLOW)]
    result = R.select_pairs([(u"A", u"B"), (u"B", u"A")], rules,
                            default_action=R.ACTION_DENY)
    assert result[u"allowed"] == [(u"A", u"B")], result
    assert result[u"denied"] == [(u"B", u"A")], result
    result = R.select_pairs([(u"A", u"B"), (u"B", u"A")], rules,
                            default_action=R.ACTION_ALLOW)
    assert len(result[u"allowed"]) == 2, result
    result = R.select_pairs([(u"A", u"B"), (u"B", u"A")], rules,
                            default_action=None)
    assert result[u"unruled"] == [(u"B", u"A")], result


def test_disabled_rule_is_ignored_and_manual_survives_v1_import():
    existing = [R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_DENY,
                            source=R.SOURCE_MANUAL)]
    incoming = [R.rule_from_virtual(_route())]
    merged, added, updated, skipped = R.merge_rules(existing, incoming)
    assert (added, updated, skipped) == (0, 0, 1), (added, updated, skipped)
    assert R.resolve(merged, u"A", u"B")[u"action"] == R.ACTION_DENY
    disabled = R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_ALLOW, enabled=False)
    assert R.resolve([disabled], u"A", u"B")[u"action"] == u"", disabled


def test_merge_updates_same_slot_without_duplicating():
    existing = [R.rule_from_virtual(_route())]
    incoming = [R.rule_from_virtual(_route(enabled=False, confidence=0.5))]
    merged, added, updated, skipped = R.merge_rules(existing, incoming)
    assert (added, updated, skipped) == (0, 1, 0), (added, updated, skipped)
    assert len(merged) == 1, merged
    assert merged[0][u"enabled"] == 0, merged


def test_rule_id_is_stable_and_slot_based():
    a = R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_ALLOW)
    b = R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_DENY)
    assert a[u"rule_id"] == b[u"rule_id"], (a, b)
    c = R.make_rule(R.SCOPE_PAIR, u"B>A", R.ACTION_ALLOW)
    assert c[u"rule_id"] != a[u"rule_id"], (a, c)


def test_summarize_counts():
    rules = [
        R.make_rule(R.SCOPE_PAIR, u"A>B", R.ACTION_ALLOW),
        R.make_rule(R.SCOPE_PAIR, u"C>D", R.ACTION_DENY, enabled=False),
    ]
    stats = R.summarize(rules)
    assert stats[u"total"] == 2, stats
    assert stats[u"enabled"] == 1 and stats[u"disabled"] == 1, stats
    assert stats[u"by_source"][R.SOURCE_MANUAL] == 2, stats
