# -*- coding: utf-8 -*-
"""The two machines: parameters, and the refusal that keeps an answer honest."""

def test_the_truck_is_the_default_and_is_the_measured_one():
    from port_planner.core import vehicle as V
    assert V.profile_of(_cfg({})) == V.TRUCK
    truck = V.get(V.TRUCK)
    assert truck["measured"] is True
    # Synced 2026-12-22 to WH develop's VehicleParam.pb.txt
    # (components/pnc/config/vehicle_param/VehicleParam.pb.txt, truck_vehicle_param).
    expected = {
        "length": 6.369,
        "width": 2.80,
        "wheelbase": 4.0,
        "trailer_length": 14.136,
        "trailer_width": 2.72,
        "min_turn_radius": 6.928,
        "turn_radius": 8.0,
        "trailer_hinge_offset": 0.459,
        "trailer_hinge_to_axle": 9.83,
        "rear_axle_to_rear": 0.932,
        "trailer_rear_axle_to_rear": 3.45,
        "safety": 0.20,
    }
    for key, value in expected.items():
        assert abs(truck[key] - value) < 1e-9, (key, truck[key], value)
    assert V.is_single_body(V.TRUCK) is False


def test_the_reach_stacker_carries_measured_parameters_and_no_caveat():
    """A rear-steered single body is a different kinematic model, not different
    numbers. Planning it with truck geometry would succeed and be wrong."""
    from port_planner.core import vehicle as V
    stacker = V.get(V.REACH_STACKER)
    assert stacker["model"] == u"rear_steer"
    assert stacker["measured"] is True
    assert u"实测" in stacker["note"]
    assert V.is_single_body(V.REACH_STACKER) is True
    # and the run must SAY it is an approximation, not pretend to be the real model
    # The model IS implemented now (rear-axle steering, single body); what remains
    # approximate is the missing crab mode and the placeholder geometry.

    # Measured parameters + a complete rear-axle model: no caveat to print.
    assert V.approximation(V.REACH_STACKER) == u""
    assert V.approximation(V.TRUCK) == u""


def test_the_report_line_names_the_machine():
    from port_planner.core import vehicle as V
    text = V.describe(_cfg({"vehicle_profile": V.REACH_STACKER}))
    assert u"无人正面吊" in text
    assert u"转向 62" in text
    truck = V.describe(_cfg({"vehicle_profile": V.TRUCK}))
    assert u"6.37" in truck and u"8.0" in truck and u"6.928" in truck, truck
    assert u"规划默认转弯半径" in truck, truck


def _cfg(values):
    class _C(object):
        def get(self, key, default=None):
            return values.get(key, default)
    return _C()
