# -*- coding: utf-8 -*-
"""mawan_rules -- the MW planner rules: import, resolve, select.

A rule is deliberately small: scope + key + action + a PARAMS dict.  The map
virtual=1 routes become pair/allow rules with the V0 lane pair and the start/
goal side they carried.  Manual rules may override them; later class/lane
patterns can expand to pairs.

Precedence (most specific first):

    pair > lane > jct > class > type

Within one scope the higher PRIORITY wins; then the source rank:

    manual > map_virtual > learned > auto_repair > auto

Action and policy are resolved separately: the first non-empty ACTION at the
top precedence decides allow/deny/prefer; policy fields fall through from lower
precedence rules when the higher rule left them blank.  At equal precedence a
deny beats an allow, because a safety rule should not be erased by accident.
"""
from __future__ import print_function

import hashlib
import json

from . import mawan_virtual as V

SCOPE_PAIR = u"pair"
SCOPE_LANE = u"lane"
SCOPE_JCT = u"jct"
SCOPE_CLASS = u"class"
SCOPE_TYPE = u"type"
SCOPES = (SCOPE_PAIR, SCOPE_LANE, SCOPE_JCT, SCOPE_CLASS, SCOPE_TYPE)
SCOPE_RANK = {SCOPE_PAIR: 5, SCOPE_LANE: 4, SCOPE_JCT: 3,
              SCOPE_CLASS: 2, SCOPE_TYPE: 1}

ACTION_ALLOW = u"allow"
ACTION_DENY = u"deny"
ACTION_PREFER = u"prefer"
ACTIONS = (ACTION_ALLOW, ACTION_DENY, ACTION_PREFER)

SOURCE_MANUAL = u"manual"
SOURCE_MAP_VIRTUAL = u"map_virtual"
SOURCE_LEARNED = u"learned"
SOURCE_AUTO_REPAIR = u"auto_repair"
SOURCE_AUTO = u"auto"
SOURCES = (SOURCE_MANUAL, SOURCE_MAP_VIRTUAL, SOURCE_LEARNED,
           SOURCE_AUTO_REPAIR, SOURCE_AUTO)
SOURCE_RANK = {SOURCE_MANUAL: 5, SOURCE_MAP_VIRTUAL: 4, SOURCE_LEARNED: 3,
               SOURCE_AUTO_REPAIR: 2, SOURCE_AUTO: 1}


def _text(value):
    if value is None:
        return u""
    if isinstance(value, bytes):
        value = value.decode("utf-8", "replace")
    out = (u"%s" % (value,)).strip()
    if out.upper() in (u"NULL", u"NONE", u"<NULL>"):
        return u""
    return out


def _bool(value, default=False):
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    text = _text(value).lower()
    if text in (u"1", u"true", u"yes", u"on"):
        return True
    if text in (u"0", u"false", u"no", u"off", u""):
        return False
    return default


def _number(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return float(default)


def _params(value):
    if isinstance(value, dict):
        return dict(value)
    text = _text(value)
    if not text:
        return {}
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def rule_id(scope, key):
    """Stable id for one (scope,key) rule; params/action changes update it."""
    digest = hashlib.md5((u"%s|%s" % (_text(scope), _text(key)))
                         .encode("utf-8")).hexdigest()[:12]
    return u"R-%s" % digest


def pair_key(src, dst):
    return u"%s>%s" % (_text(src), _text(dst))


def make_rule(scope, key, action=None, params=None, priority=0,
              enabled=True, source=SOURCE_MANUAL, confidence=0.0,
              evidence=u"", note=u""):
    scope = _text(scope)
    key = _text(key)
    action = _text(action).lower()
    return {
        u"rule_id": rule_id(scope, key),
        u"scope": scope,
        u"key": key,
        u"action": action if action in ACTIONS else u"",
        u"params": _params(params),
        u"priority": int(_number(priority, 0)),
        u"enabled": 1 if _bool(enabled, True) else 0,
        u"source": _text(source) or SOURCE_MANUAL,
        u"confidence": round(_number(confidence, 0.0), 3),
        u"evidence": _text(evidence),
        u"note": _text(note),
    }


def rule_from_virtual(route):
    """One V1 route -> one pair/allow rule with its side evidence."""
    src = _text(route.get(u"src"))
    dst = _text(route.get(u"dst"))
    key = pair_key(src, dst)
    params = {
        u"start": {u"mode": u"v1_source_end",
                     u"side": _text(route.get(u"src_side")) or u"E",
                     u"m": 0.0},
        u"goal": {u"mode": u"v1_target_start",
                    u"side": _text(route.get(u"dst_side")) or u"S",
                    u"m": 0.0},
        u"pattern": {u"type": u"single"},
        u"move_kind": u"through",
        u"vehicle": u"",
        u"route_id": _text(route.get(u"route_id")) or V.route_key(route),
        u"v1_ids": list(route.get(u"v1_ids") or ()),
        u"chain": list(route.get(u"chain") or ()),
    }
    return make_rule(
        SCOPE_PAIR, key, ACTION_ALLOW, params, priority=0,
        enabled=bool(route.get(u"enabled")), source=SOURCE_MAP_VIRTUAL,
        confidence=route.get(u"confidence", 0.0),
        evidence=_text(route.get(u"route_id")) or V.route_key(route),
        note=_text(route.get(u"note")))


def rules_from_virtual(routes):
    return [rule_from_virtual(route) for route in routes or ()]


def parse_rule(row):
    """Normalise a GPKG row/dict into the rule dict; never raises."""
    row = dict(row or {})
    scope = _text(row.get(u"scope") or row.get(u"SCOPE"))
    key = _text(row.get(u"key") or row.get(u"KEY"))
    action = _text(row.get(u"action") or row.get(u"ACTION")).lower()
    params = _params(row.get(u"params") if u"params" in row else row.get(u"PARAMS"))
    source = _text(row.get(u"source") or row.get(u"SOURCE")) or SOURCE_MANUAL
    return make_rule(
        scope, key, action, params,
        priority=row.get(u"priority", row.get(u"PRIORITY", 0)),
        enabled=row.get(u"enabled", row.get(u"ENABLED", 1)),
        source=source,
        confidence=row.get(u"confidence", row.get(u"CONFIDENCE", 0.0)),
        evidence=row.get(u"evidence", row.get(u"EVIDENCE", u"")),
        note=row.get(u"note", row.get(u"NOTE", u"")))


def validate_rule(rule):
    problems = []
    if rule.get(u"scope") not in SCOPES:
        problems.append(u"scope must be one of %s" % (u",".join(SCOPES),))
    if not rule.get(u"key"):
        problems.append(u"key is empty")
    if rule.get(u"action") and rule.get(u"action") not in ACTIONS:
        problems.append(u"action must be allow/deny/prefer or blank")
    if rule.get(u"source") not in SOURCES:
        problems.append(u"unknown source %s" % (rule.get(u"source"),))
    if not isinstance(rule.get(u"params"), dict):
        problems.append(u"params must be a JSON object")
    return problems


def _matches(rule, src, dst, context):
    scope = rule.get(u"scope")
    key = _text(rule.get(u"key"))
    if scope == SCOPE_PAIR:
        return key == pair_key(src, dst)
    if scope == SCOPE_LANE:
        return key == _text(src)
    if scope == SCOPE_JCT:
        return key == _text((context or {}).get(u"jct_id"))
    if scope == SCOPE_CLASS:
        return key == _text((context or {}).get(u"class_id"))
    if scope == SCOPE_TYPE:
        return key == _text((context or {}).get(u"type"))
    return False


def _precedence(rule):
    return (SCOPE_RANK.get(rule.get(u"scope"), 0),
            int(rule.get(u"priority", 0)),
            SOURCE_RANK.get(rule.get(u"source"), 0),
            _text(rule.get(u"rule_id")))


def _merge_params(target, incoming):
    for key, value in (incoming or {}).items():
        if key in (u"start", u"goal", u"pattern", u"turn") and \
                isinstance(value, dict) and isinstance(target.get(key), dict):
            for sub_key, sub_value in value.items():
                if target[key].get(sub_key) in (None, u"", {}, []):
                    target[key][sub_key] = sub_value
        elif target.get(key) in (None, u"", {}, []):
            target[key] = value
    return target


def resolve(rules, src, dst, context=None):
    """Resolve one candidate pair to action + fully merged policy.

    Returns a dict with action/rule/source/params/conflicts/matched.  It never
touches files or geometry; the caller decides what to do with the decision.
    """
    matched = [rule for rule in (rules or ())
               if rule.get(u"enabled") and _matches(rule, src, dst, context)]
    matched.sort(key=_precedence, reverse=True)
    if not matched:
        return {u"action": u"", u"rule": None, u"source": u"",
                u"params": {}, u"conflicts": [], u"matched": []}

    # The first precedence group that carries an action decides it.  A deny in
    # that same group wins; a lower-precedence deny that is overridden is
    # reported instead of disappearing.
    groups = []
    for rule in matched:
        group_key = (_precedence(rule)[0], _precedence(rule)[1],
                     _precedence(rule)[2])
        if not groups or groups[-1][0] != group_key:
            groups.append((group_key, [rule]))
        else:
            groups[-1][1].append(rule)
    action = u""
    action_rule = None
    for _group_key, group in groups:
        actions = [rule for rule in group if rule.get(u"action")]
        if not actions:
            continue
        denies = [rule for rule in actions if rule.get(u"action") == ACTION_DENY]
        chosen = denies[0] if denies else actions[0]
        action = chosen.get(u"action")
        action_rule = chosen
        break

    params = {}
    for rule in matched:
        _merge_params(params, rule.get(u"params") or {})
    conflicts = []
    if action_rule is not None:
        for rule in matched:
            if rule is action_rule:
                continue
            if rule.get(u"action") and rule.get(u"action") != action:
                conflicts.append({u"rule_id": rule.get(u"rule_id"),
                                  u"action": rule.get(u"action"),
                                  u"overridden_by": action_rule.get(u"rule_id")})
    return {
        u"action": action,
        u"rule": action_rule,
        u"source": action_rule.get(u"source") if action_rule else u"",
        u"params": params,
        u"conflicts": conflicts,
        u"matched": matched,
    }


def select_pairs(candidates, rules, default_action=ACTION_DENY):
    """Apply the rules to a candidate list.

    candidates may be (src,dst) pairs or dicts with src/dst.  Returns allowed /
    denied / unruled lists plus one decision per candidate.  The caller decides
    whether unruled is a deny (rules mode) or a base-group keep (hybrid).
    """
    allowed, denied, unruled = [], [], []
    decisions = []
    for candidate in candidates or ():
        if isinstance(candidate, dict):
            src = _text(candidate.get(u"src"))
            dst = _text(candidate.get(u"dst"))
            context = candidate.get(u"context") or {}
        else:
            src, dst = _text(candidate[0]), _text(candidate[1])
            context = {}
        decision = resolve(rules, src, dst, context)
        decision[u"src"] = src
        decision[u"dst"] = dst
        decision[u"candidate"] = candidate
        decisions.append(decision)
        action = decision.get(u"action")
        if action in (ACTION_ALLOW, ACTION_PREFER):
            allowed.append(candidate)
        elif action == ACTION_DENY:
            denied.append(candidate)
        elif default_action == ACTION_DENY:
            denied.append(candidate)
            decision[u"defaulted"] = True
        elif default_action == ACTION_ALLOW:
            allowed.append(candidate)
            decision[u"defaulted"] = True
        else:
            unruled.append(candidate)
    return {u"allowed": allowed, u"denied": denied, u"unruled": unruled,
            u"decisions": decisions}


def _index(rules):
    out = {}
    for rule in rules or ():
        out[(rule.get(u"scope"), _text(rule.get(u"key")))] = rule
    return out


def merge_rules(existing, incoming):
    """Merge imported rules without erasing manual work.

    One rule per (scope,key).  A manual rule always survives a map_virtual
    import; a map_virtual rule is replaced by a manual rule when one exists.
    Returns (rules, added, updated, skipped).
    """
    current = _index(existing)
    added = updated = skipped = 0
    for rule in incoming or ():
        key = (rule.get(u"scope"), _text(rule.get(u"key")))
        old = current.get(key)
        if old is not None and old.get(u"source") == SOURCE_MANUAL and \
                rule.get(u"source") != SOURCE_MANUAL:
            skipped += 1
            continue
        if old is None:
            added += 1
        else:
            updated += 1
        # Keep the stable id of the slot, not of the incoming payload.
        rule = dict(rule)
        rule[u"rule_id"] = rule_id(key[0], key[1])
        current[key] = rule
    merged = [current[key] for key in sorted(current)]
    return merged, added, updated, skipped


def summarize(rules):
    stats = {u"total": 0, u"enabled": 0, u"disabled": 0,
             u"by_source": {}, u"by_scope": {}, u"by_action": {}}
    for rule in rules or ():
        stats[u"total"] += 1
        if rule.get(u"enabled"):
            stats[u"enabled"] += 1
        else:
            stats[u"disabled"] += 1
        source = rule.get(u"source") or u""
        scope = rule.get(u"scope") or u""
        action = rule.get(u"action") or u"(policy)"
        stats[u"by_source"][source] = stats[u"by_source"].get(source, 0) + 1
        stats[u"by_scope"][scope] = stats[u"by_scope"].get(scope, 0) + 1
        stats[u"by_action"][action] = stats[u"by_action"].get(action, 0) + 1
    return stats
