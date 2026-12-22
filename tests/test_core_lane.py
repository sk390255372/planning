# -*- coding: utf-8 -*-
"""The lane connector's graph walk (pure half).

Ported from ``generate_new/tests/test_lane_connector.py`` section A, which is the
part that needs no ArcMap. The rules being pinned:

  * a chain runs while a node has exactly ONE outgoing edge;
  * a fork, a merge, a dead end or a return to the chain head ENDS the lane;
  * a link declared on one side only is a warning, never a dropped edge;
  * output order does not depend on the row order in the table.
"""
from __future__ import print_function


def _pt(nid, x, y, child="", parent=""):
    return {"NODE_ID": nid, "x": x, "y": y,
            "CHILD_ID": child, "PARENT_ID": parent}


def _lanes(result):
    return result["lanes"]


def _codes(result, level=None):
    out = []
    for issue in result["issues"]:
        if level is None or issue["level"] == level:
            out.append(issue["code"])
    return out


def _C():
    from port_planner.core import lane_core
    return lane_core


def test_a_three_node_chain_is_one_lane_twenty_metres_long():
    C = _C()
    pts = [_pt("N1", 0, 0, child="N2"), _pt("N2", 10, 0, child="N3"),
           _pt("N3", 20, 0)]
    res = C.build_lanes(pts)
    lanes = _lanes(res)
    assert len(lanes) == 1, len(lanes)
    lane = lanes[0]
    assert lane["FROM_NODE"] == "N1", lane["FROM_NODE"]
    assert lane["TO_NODE"] == "N3", lane["TO_NODE"]
    assert lane["N_NODES"] == 3, lane["N_NODES"]
    assert abs(lane["LEN_M"] - 20.0) < 1e-9, lane["LEN_M"]
    assert lane["CLOSED"] == 0


def test_a_fork_ends_the_lane_and_starts_two():
    C = _C()
    pts = [_pt("N1", 0, 0, child="N2;N3"), _pt("N2", 10, 0),
           _pt("N3", 10, 10)]
    res = C.build_lanes(pts)
    lanes = _lanes(res)
    assert len(lanes) == 2, [l["NODE_LIST"] for l in lanes]
    assert sorted(l["FROM_NODE"] for l in lanes) == ["N1", "N1"]


def test_a_child_only_link_still_connects_but_warns():
    C = _C()
    pts = [_pt("N1", 0, 0, child="N2"), _pt("N2", 10, 0)]
    res = C.build_lanes(pts)
    assert len(_lanes(res)) == 1
    assert "asymmetric_links" in _codes(res), _codes(res)


def test_a_parent_only_link_connects_the_other_way():
    C = _C()
    pts = [_pt("N1", 0, 0), _pt("N2", 10, 0, parent="N1")]
    res = C.build_lanes(pts)
    assert len(_lanes(res)) == 1
    assert _lanes(res)[0]["FROM_NODE"] == "N1"


def test_a_three_node_loop_is_marked_closed():
    C = _C()
    pts = [_pt("A", 0, 0, child="B"), _pt("B", 10, 0, child="C"),
           _pt("C", 0, 10, child="A")]
    res = C.build_lanes(pts)
    lanes = _lanes(res)
    assert len(lanes) == 1, [l["NODE_LIST"] for l in lanes]
    assert lanes[0]["CLOSED"] == 1


def test_an_unknown_reference_is_an_error():
    C = _C()
    pts = [_pt("N1", 0, 0, child="NOPE")]
    res = C.build_lanes(pts)
    assert "unknown_ref" in _codes(res, "error"), _codes(res)


def test_a_duplicate_node_id_is_an_error_and_the_first_wins():
    C = _C()
    pts = [_pt("N1", 0, 0, child="N2"), _pt("N1", 5, 5),
           _pt("N2", 10, 0)]
    res = C.build_lanes(pts)
    assert "duplicate_node_id" in _codes(res, "error"), _codes(res)
    assert len(_lanes(res)) == 1


def test_a_self_loop_is_ignored_with_a_warning():
    C = _C()
    pts = [_pt("N1", 0, 0, child="N1;N2"), _pt("N2", 10, 0)]
    res = C.build_lanes(pts)
    assert "self_loop" in _codes(res), _codes(res)
    assert len(_lanes(res)) == 1


def test_row_order_does_not_change_the_result():
    C = _C()
    pts = [_pt("N1", 0, 0, child="N2"), _pt("N2", 10, 0, child="N3"),
           _pt("N3", 20, 0)]
    a = C.build_lanes(list(pts))
    b = C.build_lanes(list(reversed(pts)))
    assert [l["NODE_LIST"] for l in _lanes(a)] == \
        [l["NODE_LIST"] for l in _lanes(b)]


def test_strict_turns_a_warning_into_an_error():
    """strict=True raises instead of collecting: the original contract, and the
    reason the connector button can refuse to write a half-tagged network."""
    C = _C()
    pts = [_pt("N1", 0, 0, child="N2"), _pt("N2", 10, 0)]
    try:
        C.build_lanes(pts, strict=True)
    except C.LaneError as exc:
        assert "CHILD_ID" in u"%s" % (exc,), exc
    else:
        raise AssertionError("strict=True must raise LaneError")


def test_stats_count_what_was_read():
    C = _C()
    pts = [_pt("N1", 0, 0, child="N2"), _pt("N2", 10, 0, child="N3"),
           _pt("N3", 20, 0)]
    s = C.build_lanes(pts)["stats"]
    assert s["n_nodes"] == 3, s
    assert s["n_edges"] == 2, s
    assert s["n_lanes"] == 1, s
    assert abs(s["total_len"] - 20.0) < 1e-9, s


def test_parse_refs_accepts_every_documented_separator():
    C = _C()
    assert C.parse_refs("a;b") == ["a", "b"]
    assert C.parse_refs("a,b") == ["a", "b"]
    assert C.parse_refs("a|b") == ["a", "b"]
    assert C.parse_refs("a b") == ["a", "b"]
    assert C.parse_refs("") == []
    assert C.parse_refs(None) == []
