# -*- coding: utf-8 -*-
"""Smoothing must make the line prettier and NEVER less safe."""

import math


def _path():
    # a staircase like the search produces: chords with kinks
    out = []
    for step in range(12):
        out.append((float(step) * 3.0, 0.0 if step % 2 == 0 else 0.4, 0.0))
    return out


def test_smoothing_removes_the_staircase():
    from port_planner.services import smooth as S
    picked, ok = S.smooth_path(_path(), rings=None, length=7.876, width=4.188,
                               safety=0.05)
    assert ok is True
    assert len(picked) > len(_path()), "chaikin subdivides"
    # the extremes are cut, not the middle: the peak amplitude must shrink
    before = max(point[1] for point in _path())
    after = max(point[1] for point in picked)
    assert after <= before, (before, after)


def test_a_smoothed_line_that_would_hit_a_wall_is_refused():
    from port_planner.services import smooth as S
    # a wall right where the corner-cutting would go
    wall = [(4.0, 2.0), (8.0, 2.0), (8.0, 6.0), (4.0, 6.0)]
    path = [(0.0, 0.0, 0.0), (4.0, 0.0, 0.0), (8.0, 0.0, 0.0), (12.0, 0.0, 0.0)]
    picked, ok = S.smooth_path(path, rings=[wall], length=7.876, width=4.188,
                               safety=0.05)
    assert ok is False, "a smoothed line inside the wall must be rejected"
    assert picked == path


def test_headings_are_rebuilt_from_the_smoothed_geometry():
    from port_planner.services import smooth as S
    path = [(0.0, 0.0, math.pi), (5.0, 0.0, math.pi), (10.0, 0.0, math.pi),
            (15.0, 0.0, math.pi)]
    picked, ok = S.smooth_path(path, rings=None, length=7.876, width=4.188)
    assert ok is True
    for _x, _y, theta in picked:
        assert abs(theta) < 0.2, theta
