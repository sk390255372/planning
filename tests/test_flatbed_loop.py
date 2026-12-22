# -*- coding: utf-8 -*-
"""The flatbed-specific acceptance rules: detours are not loops, and the
collision explanation names the right machine."""
from port_planner.core import config as CFG
from port_planner.core import vehicle as V
from port_planner.services import plan as PLAN
from port_planner.services import report as REPORT

import qgis_app


def _cfg(profile):
    return CFG.Config(CFG.DictStore({"vehicle_profile": profile}))


def _post(profile, start, end, length_m, steps=131):
    """A straight synthetic path of ``length_m`` for the loop-guard decision.

    _postprocess only uses the path's LENGTH, the two poses and the headings, so
    the shape is irrelevant here; the point is the allowance, not the geometry.
    """
    qgis_app.ensure_app()
    path = [(start[0] + length_m * i / (steps - 1), start[1], start[2])
            for i in range(steps)]
    query = {"qid": 0, "group": {"group_no": 1, "start": list(start),
                                 "end": list(end)}}
    record = {"qid": 0, "code": 0, "path": path, "expanded": 1,
              "vehicle": [], "trailer": [], "anytime_stop": 0,
              "cost": 1.0, "best_dist": 0.0}
    rep = REPORT.Report(u"t")
    out = PLAN._postprocess([query], {0: record}, rep, cfg=_cfg(profile))
    return out[0], rep


def test_a_flatbed_lateral_detour_is_not_rejected_as_a_loop():
    """15 m pure lateral: the planner's answer is a 270 degree loop of 65.25 m.
    The truck's ratio gave a 54 m ceiling and threw it away; the flatbed floor is
    two full turning circles (4*pi*7.99 = 100.4 m)."""
    record, _rep = _post("flatbed", (0.0, 0.0, 0.0), (0.0, 15.0, 0.0), 65.25)
    assert record["code"] == 0, record["code"]


def test_the_same_detour_still_fails_the_truck():
    """The floor is machine-specific: the truck's rule must not be loosened."""
    record, _rep = _post("truck", (0.0, 0.0, 0.0), (0.0, 15.0, 0.0), 65.25)
    assert record["code"] == 7, record["code"]


def test_a_short_base_u_turn_is_accepted_for_the_flatbed():
    """5 m apart with a 180 degree heading change: 60.43 m is a legal U-turn for
    a 7.99 m machine, and the old 11x cap still rejected it (12.09x)."""
    import math
    record, _rep = _post("flatbed", (0.0, 0.0, 0.0),
                         (0.0, -5.0, math.pi), 60.43)
    assert record["code"] == 0, record["code"]


def test_a_real_loop_is_still_rejected_for_the_flatbed():
    """Two turning circles is a floor, not a licence: 150 m for a 5 m goal."""
    import math
    record, rep = _post("flatbed", (0.0, 0.0, 0.0),
                        (0.0, -5.0, math.pi), 150.0)
    assert record["code"] == 7, record["code"]
    text = u"\n".join(message for _level, message in rep.items)
    assert u"后方" in text or u"掉头" in text, text


def test_a_rejected_lateral_goal_is_not_called_behind():
    """The old message called a pure lateral goal "侧方后方" and blamed reverse.
    A lateral goal with no forward component must say so."""
    record, rep = _post("flatbed", (0.0, 0.0, 0.0), (0.0, 15.0, 0.0), 150.0)
    assert record["code"] == 7
    text = u"\n".join(message for _level, message in rep.items)
    assert u"正侧方" in text, text


def test_the_collision_text_is_built_from_the_selected_machine():
    flat = V.collision_text(V.FLATBED)
    assert u"15.50" in flat and u"3.15" in flat and u"7.75" in flat, flat
    truck = V.collision_text(V.TRUCK)
    assert u"6.37" in truck and u"14.14" in truck, truck
