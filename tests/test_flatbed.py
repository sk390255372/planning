# -*- coding: utf-8 -*-
"""The flatbed IGV: a third kinematic model, and the envelope it is planned with.

WHY THESE TESTS EXIST
---------------------
The flatbed is not "the truck with other numbers". It has no zero-radius spin, no
reverse, and its 90 degree heading change is a 7.99 m full-eight arc plus crab travel
of at most 28 degrees. Two things are easy to get wrong and both are silent:

    the envelope being padded TWICE (once by the caller, once by the core), which
    turns the requested 0.10 m gap into 0.28 m and makes real bays stop fitting;

    the model falling back to the tractor-trailer branch, which plans a rig that
    cannot exist and reports success.

So these tests pin the numbers and the model wiring, not the geometry of any one path.
"""


def _cfg(values):
    class _C(object):
        def __init__(self, data):
            self.data = dict(data)

        def get(self, key, default=None):
            return self.data.get(key, default)

        def set(self, key, value):
            self.data[key] = value

        def flag(self, key, default=False):
            return bool(self.data.get(key, default))

    return _C(values)


def test_the_flatbed_is_its_own_model_and_is_measured():
    from port_planner.core import vehicle as V
    flat = V.get(V.FLATBED)
    assert flat["model"] == u"flatbed"
    assert flat["measured"] is True
    assert V.is_flatbed(V.FLATBED) is True
    assert V.is_flatbed(V.TRUCK) is False
    assert V.is_flatbed(V.REACH_STACKER) is False
    # single body: the sweep writer and the pose preview key off this
    assert V.is_single_body(V.FLATBED) is True
    assert flat["trailer_length"] == 0.0


def test_the_full_eight_geometry_closes():
    """R = (axle_to_axle / 2) / tan(28 deg) = 7.99 m.

    The core is handed the EQUIVALENT wheelbase (4.25 = half the axle spacing), so its
    own rMin() reproduces this number. If these drift apart the planner would either
    plan arcs the machine cannot drive or refuse ones it can.
    """
    import math
    from port_planner.core import vehicle as V
    flat = V.get(V.FLATBED)
    assert abs(flat["wheelbase"] - flat["axle_to_axle"] * 0.5) < 1e-9
    radius = flat["wheelbase"] / math.tan(math.radians(flat["steer_max_deg"]))
    assert abs(radius - flat["turn_radius"]) < 0.02, radius
    # and the plan keeps 2 degrees of margin below the physical limit
    assert flat["steer_physical_deg"] > flat["steer_max_deg"]


def test_the_envelope_is_padded_exactly_once():
    """15.30 + 2*0.10 long, 2.95 + 2*0.10 wide. One place, one answer."""
    from port_planner.core import vehicle as V
    flat = V.get(V.FLATBED)
    length, width, half = V.envelope(V.FLATBED)
    assert abs(length - (flat["length"] + 2 * flat["safety"])) < 1e-9
    assert abs(width - (flat["width"] + 2 * flat["safety"])) < 1e-9
    assert abs(half - width * 0.5) < 1e-9
    # the numbers the plan was approved with
    assert abs(length - 15.50) < 1e-9
    assert abs(width - 3.15) < 1e-9
    assert abs(half - 1.575) < 1e-9


def test_the_tuning_hands_the_core_the_padded_body_and_the_crab_limit():
    from port_planner.core import vehicle as V
    from port_planner.planner import tuning as T
    cfg = _cfg({"vehicle_profile": V.FLATBED})
    t = T.build(cfg)
    assert t.vehicle_model == 2
    assert abs(t.body_length - 15.50) < 1e-9      # envelope, not the bare 15.30
    assert abs(t.body_width - 3.15) < 1e-9
    assert abs(t.body_wheelbase - 4.25) < 1e-9    # equivalent bicycle
    assert abs(t.steer_max_deg - 28.0) < 1e-9
    assert abs(t.crab_max_deg - 28.0) < 1e-9
    assert abs(t.turn_radius - 7.99) < 0.02


def test_the_other_two_machines_are_untouched_by_the_flatbed_wiring():
    from port_planner.core import vehicle as V
    from port_planner.planner import tuning as T
    truck = T.build(_cfg({"vehicle_profile": V.TRUCK}))
    assert truck.vehicle_model == 0
    assert abs(truck.body_length - 6.369) < 1e-9
    assert abs(truck.crab_max_deg) < 1e-9
    stacker = T.build(_cfg({"vehicle_profile": V.REACH_STACKER}))
    assert stacker.vehicle_model == 1
    assert abs(stacker.body_length - 7.876) < 1e-9
    assert abs(stacker.crab_max_deg) < 1e-9


def test_the_report_names_the_crab_and_the_arc():
    from port_planner.core import vehicle as V
    text = V.describe(_cfg({"vehicle_profile": V.FLATBED}))
    assert u"无人平板车" in text
    assert u"蟹行" in text and u"28" in text
    assert u"7.99" in text
    assert u"无原地旋转" in text


def test_the_cache_key_changes_with_the_machine():
    """The same two poses answered for three machines are three different paths.

    The machine used to be missing from the key, so switching it returned the previous
    machine's answer -- a wrong path that looks exactly like a planned one.
    """
    from port_planner.core import vehicle as V
    from port_planner.services import cache as CACHE

    cfg = _cfg({"vehicle_profile": V.TRUCK})
    seen = set()
    for name in (V.TRUCK, V.REACH_STACKER, V.FLATBED):
        cfg.set("vehicle_profile", name)
        seen.add(CACHE.fingerprint(cfg))
    assert len(seen) == 3, seen
