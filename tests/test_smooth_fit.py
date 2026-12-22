# -*- coding: utf-8 -*-
"""The fitted path must be one the machine can actually follow.

This is the invariant the operator stated and it does not move: a pretty line that
exceeds the vehicle's curvature limit is worse than an ugly one that respects it,
because it looks right.
"""
import math


def test_a_right_angle_turn_fits_with_the_machine_radius():
    from port_planner.services import smooth as S
    start = (0.0, 0.0, 0.0)          # heading east
    end = (40.0, 20.0, math.pi / 2)  # heading north
    path = S.fit_two_legs(start, end, radius=8.0, rings=None, length=7.876,
                          width=4.188, safety=0.05)
    assert path, "a plain 90 degree turn must fit"
    assert path[0][:2] == (0.0, 0.0)
    assert abs(path[-1][0] - 40.0) < 1e-6 and abs(path[-1][1] - 20.0) < 1e-6
    # curvature never exceeds 1/R, measured the same way the fit measures it:
    # the circumcircle of three consecutive samples
    limit = 1.0 / 8.0 * 1.10
    for index in range(1, len(path) - 1):
        ax, ay = path[index - 1][0], path[index - 1][1]
        bx, by = path[index][0], path[index][1]
        cx, cy = path[index + 1][0], path[index + 1][1]
        a = math.hypot(bx - ax, by - ay)
        b = math.hypot(cx - bx, cy - by)
        c = math.hypot(cx - ax, cy - ay)
        if min(a, b, c) <= 1e-6:
            continue
        area = 0.5 * abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
        assert 4.0 * area / (a * b * c) <= limit


def test_a_fit_that_would_turn_backwards_is_refused():
    """When the goal lies BEHIND the start heading, the two-leg construction would
    need a U-turn, which this machine cannot make."""
    from port_planner.services import smooth as S
    start = (0.0, 0.0, 0.0)             # heading east
    end = (-30.0, 10.0, math.pi / 2)    # behind it
    assert S.fit_two_legs(start, end, radius=8.0, rings=None, length=7.876,
                          width=4.188) is None


def test_a_fit_through_a_wall_is_refused():
    from port_planner.services import smooth as S
    wall = [(-10.0, 5.0), (50.0, 5.0), (50.0, 7.0), (-10.0, 7.0)]
    start = (0.0, 0.0, 0.0)
    end = (40.0, 20.0, math.pi / 2)
    assert S.fit_two_legs(start, end, radius=8.0, rings=[wall], length=7.876,
                          width=4.188, safety=0.05) is None
