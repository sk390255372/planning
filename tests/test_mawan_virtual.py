# -*- coding: utf-8 -*-
"""mawan_virtual: the pure V1 route extractor and the MW-vs-V1 diff."""
from __future__ import print_function

from port_planner.core import mawan_virtual as V


def _lane(lane_id, points, virtual=u"0", status=u"OPEN",
          direction=u"FORWARD", reverse=u"0"):
    return {"laneID": lane_id, "virtual": virtual, "status": status,
            "direction": direction, "reverse": reverse,
            "pts": list(points)}


def _base():
    return [
        _lane(u"A", [(0.0, 0.0), (100.0, 0.0)]),
        _lane(u"B", [(110.0, 0.0), (200.0, 0.0)]),
        _lane(u"V1", [(100.0, 0.0), (110.0, 0.0)], virtual=u"1"),
    ]


def test_direct_route_and_duplicate_variants():
    lanes = _base()
    lanes.append(_lane(u"V2", [(100.0, 0.0), (110.0, 0.0)],
                       virtual=u"1", status=u"CLOSE"))
    model = V.extract(lanes)
    stats = model[u"stats"]
    assert stats[u"v0"] == 2, stats
    assert stats[u"v1"] == 2, stats
    assert stats[u"direct"] == 2, stats
    assert stats[u"unique"] == 1, stats
    assert stats[u"duplicate_pairs"] == 1, stats
    assert stats[u"enabled"] == 1, stats
    route = model[u"routes"][0]
    assert route[u"src"] == u"A" and route[u"dst"] == u"B", route
    assert route[u"src_side"] == u"E" and route[u"dst_side"] == u"S", route
    assert route[u"status"] == u"MIXED", route
    assert route[u"variants"] == 2, route
    assert len(route[u"v1_ids"]) == 2, route
    assert route[u"enabled"] is True, route
    assert route[u"confidence"] == 1.0, route
    assert route[u"src_heading_diff"] == 0.0, route
    assert route[u"dst_heading_diff"] == 0.0, route


def test_reverse_side_is_disabled():
    lanes = _base()
    lanes.append(_lane(u"V3", [(110.0, 0.0), (100.0, 0.0)], virtual=u"1"))
    model = V.extract(lanes)
    reverse = [r for r in model[u"routes"]
               if r[u"src"] in (u"B", u"C") and r[u"dst"] in (u"A",)]
    # The reverse line is not silently promoted: it is disabled.
    assert any(not r[u"enabled"] for r in reverse), model[u"routes"]
    assert any(r[u"src_side"] != u"E" or r[u"dst_side"] != u"S"
               for r in reverse), model[u"routes"]


def test_heading_disambiguates_shared_mouth():
    lanes = [
        _lane(u"A", [(0.0, 0.0), (100.0, 0.0)]),
        _lane(u"B", [(110.0, 0.0), (200.0, 0.0)]),
        _lane(u"C", [(110.0, 0.0), (110.0, 100.0)]),
        _lane(u"V1", [(100.0, 0.0), (110.0, 0.0)], virtual=u"1"),
    ]
    model = V.extract(lanes)
    assert len(model[u"routes"]) == 1, model[u"routes"]
    route = model[u"routes"][0]
    assert route[u"src"] == u"A", route
    assert route[u"dst"] == u"B", route
    assert route[u"ambiguous"] is False, route
    assert route[u"enabled"] is True, route
    assert route[u"dst_heading_diff"] == 0.0, route


def test_interior_endpoint_is_not_guessed():
    lanes = [
        _lane(u"A", [(0.0, 0.0), (100.0, 0.0)]),
        _lane(u"B", [(110.0, 0.0), (200.0, 0.0)]),
        _lane(u"V4", [(50.0, 0.0), (110.0, 0.0)], virtual=u"1"),
    ]
    model = V.extract(lanes)
    assert not model[u"routes"], model[u"routes"]
    assert model[u"stats"][u"interior"] >= 1, model[u"stats"]
    assert any(d[u"kind"] == u"INTERIOR_START"
               for d in model[u"diagnostics"]), model[u"diagnostics"]


def test_no_v0_endpoint_is_reported():
    lanes = [
        _lane(u"A", [(0.0, 0.0), (100.0, 0.0)]),
        _lane(u"B", [(110.0, 0.0), (200.0, 0.0)]),
        _lane(u"V5", [(500.0, 500.0), (520.0, 500.0)], virtual=u"1"),
    ]
    model = V.extract(lanes)
    assert model[u"stats"][u"no_v0"] == 1, model[u"stats"]
    assert any(d[u"kind"] == u"NO_V0" for d in model[u"diagnostics"]), \
        model[u"diagnostics"]


def test_route_pairs_and_enabled_map():
    model = V.extract(_base())
    routes = model[u"routes"]
    assert V.route_pairs(routes) == set([(u"A", u"B")]), routes
    assert V.route_pairs(routes, enabled_only=True) == set([(u"A", u"B")]), routes
    enabled = V.enabled_route_map(routes)
    assert (u"A", u"B") in enabled, enabled


def test_diff_groups_reports_both_directions():
    model = V.extract(_base())
    routes = model[u"routes"]
    groups = [
        {"src": u"A", "dst": u"B", "kind": u"start", "target_has_bay": False},
        {"src": u"A", "dst": u"C", "kind": u"bay", "target_has_bay": True},
        {"src": u"", "dst": u"B", "kind": u"start"},
    ]
    diff = V.diff_groups(routes, groups)
    stats = diff[u"stats"]
    assert stats[u"supported"] == 1, stats
    assert stats[u"unsupported"] == 1, stats
    assert stats[u"missing"] == 0, stats
    assert stats[u"no_lane"] == 1, stats
    assert stats[u"supported_start"] == 1, stats
    assert stats[u"unsupported_bay"] == 1, stats
    assert diff[u"supported"][0][u"group"][u"src"] == u"A", diff


def test_route_key_is_stable_and_includes_sides():
    route = {u"src": u"A", u"dst": u"B", u"src_side": u"E", u"dst_side": u"S"}
    assert V.route_key(route) == u"A>B#E>S", V.route_key(route)
    assert V.route_key(route) == V.route_key(dict(route)), V.route_key(route)


def test_empty_input_is_zero_model():
    model = V.extract([])
    assert model[u"stats"][u"total"] == 0, model
    assert model[u"routes"] == [], model
    assert model[u"diagnostics"] == [], model
