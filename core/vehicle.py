# -*- coding: utf-8 -*-
"""vehicle -- which machine Forward Planner is planning for.

THREE MACHINES, THREE MODELS (not just three sets of numbers)
-------------------------------------------------------------
    集卡 (truck)          tractor + trailer, front-wheel steered, forward only
    正面吊 (reach stacker) SINGLE body, REAR-AXLE steered and driven
    平板车 (flatbed IGV)   SINGLE body, FULL-EIGHT steering (equivalent bicycle on
                          4.25 m) + crab travel at up to 28 deg. No spin on the
                          spot, no reverse in the Maywan travel task.

That difference is geometric, not cosmetic. A rear-steered machine cannot follow the
same kinematic primitives as a tractor-trailer, and a flatbed cannot spin on the
spot: a 90 deg heading change is a 7.99 m arc. So a profile carries a `model`
field, and each model has to exist in the planner core before its numbers mean
anything (`vehicle_model` 0 / 1 / 2 in planner_batch.h).

THE NUMBERS BELOW
-----------------
The truck figures are the measured ones already in the planner. The reach-stacker
figures are SANY public datasheet values (SRSC45H class: ~11.5 m long, 4.2 m wide,
~7 m wheelbase, ~10 m turning radius) and are PLACEHOLDERS -- the operator will
replace them with the machine's real measurements. They are marked as such so nobody
mistakes a datasheet guess for a measurement.
"""
from __future__ import print_function

TRUCK = u"truck"
#: The Adani terminal tractor + one bomb cart (STT2500E2-D, SANY). Same kinematics
#: as TRUCK (front-steered articulated), different measured geometry.
TRUCK_ADANI = u"truck_adani"
REACH_STACKER = u"reach_stacker"
#: The flatbed IGV: one rigid body, full-eight steering + crab. NOT holonomic --
#: it cannot spin on the spot and it has no reverse in the Maywan travel task.
FLATBED = u"flatbed"

#: The profile the settings dialog offers.
PROFILES = (
    (TRUCK, u"无人集卡（车头 + 挂车）"),
    (TRUCK_ADANI, u"无人集卡（Adani 版，挂车 14.2 m）"),
    (REACH_STACKER, u"无人正面吊（单机、后轴驱动）"),
    (FLATBED, u"无人平板车（单机、全八 + 蟹行）"),
)

VEHICLES = {
    TRUCK: {
        "label": u"无人集卡",
        "model": u"tractor_trailer",
        # Current WH truck geometry (2026-12-22 sync): WH develop branch
        # components/pnc/config/vehicle_param/VehicleParam.pb.txt,
        # truck_vehicle_param (last changed 2025-08-02, commit 7e0242b0a):
        #   vehicle_length 6.369, vehicle_width 2.8, vehicle_wheelbase 4.0,
        #   vehicle_rearaxle_to_rear 0.932, vehicle_saddle_to_rearaxle 0.459,
        #   trailer_length 14.136, trailer_width 2.72,
        #   saddle_to_trailer_rearaxle 9.83, trailer_rearaxle_to_rear 3.45,
        #   steer_up_bound 30 deg.
        # The previous 7.48 / 4.395 / 1.425 ... values were WH's older geometry
        # (also left in the legacy PlannerConf.pb.txt that PlanningNode no
        # longer loads).  Do not restore them as "Wanhai truck".
        "length": 6.369,
        "width": 2.80,
        "wheelbase": 4.0,
        "trailer_length": 14.136,
        "trailer_width": 2.72,
        # 6.928 m is the rig's KINEMATIC minimum (4.0 / tan 30 deg) -- the arc
        # the truck traces at full steering lock.  It is stored here as
        # `min_turn_radius` so the C++ core derives the 30 deg steering limit
        # from WH's geometric wheelbase.  The planning DEFAULT is 8.0 m: full
        # lock leaves zero margin for tracking error, and followability comes
        # first (8.0 is about 15.5 % above the 6.928 m limit, the same policy
        # as the old 8.8 vs 7.613 and the Adani 8.1 vs 7.0).  WH's
        # VehicleParam.pb.txt has no planning-radius field; 8.0 m is the
        # plugin's own default, not a value claimed to come from WH.
        "min_turn_radius": 6.928,
        "turn_radius": 8.0,
        "trailer_hinge_offset": 0.459,
        "trailer_hinge_to_axle": 9.83,
        # Body-box geometry, so the pose preview and the sweeps are built from the
        # MACHINE rather than from constants copied into another module.
        "rear_axle_to_rear": 0.932,
        "trailer_rear_axle_to_rear": 3.45,
        # OPERATING RULE (2026-12): the avoidance distance is 0.20 m -- the body
        # expanded 0.20 m on every side must not overlap or touch the FE. It MUST
        # equal what the core pads with (vehicle_length_safety /
        # vehicle_width_safety = 0.20 in planner_core.h); the pose preview, the
        # sweeps and the collision report all read this number.
        "safety": 0.20,
        "measured": True,
        "note": u"WH 当前 VehicleParam.pb.txt（2026-12-22 同步；车头 6.369×2.80、轴距 4.0、挂车 14.136×2.72）",
    },
    TRUCK_ADANI: {
        "label": u"无人集卡（Adani 版）",
        "model": u"tractor_trailer",
        # Measured from STT2500E2-D_0withbombcart.dwg (SANY Marine Heavy Industry),
        # 2026-12-16. Drawing dimensions in mm:
        #   5792 bumper-to-tail length    (x 1689.8 -> 7481.9)
        #   17870 overall in the DR2 sheet = front frame 1388 -> trailer tail 19258,
        #         i.e. the forward-leaning bracket reaches 302 mm past the bumper.
        #         length below takes the LONGER envelope (6.094), per operator:
        #         the collision box may over-cover but must not under-cover.
        #   2552 tractor width
        #   3497 wheelbase                (front axle x 3050.3, rear axle x 6546.9)
        #   4533 overall height, 3140 cab roof height
        #   2548 trailer width
        #   R1723 is NOT a turning radius: supplier (2026-12-16) confirms it is the
        #   TRACTOR REAR SWING RADIUS, kingpin to vehicle tail, without the trailer.
        # Since ABI version 9 these numbers reach the C++ search too: tuning.py fills
        # BatchTuning.truck_* / trailer_* when model == tractor_trailer, and
        # paramsFor() applies them (planner_batch.cpp). Model 1/2 fields untouched.
        # Supplier-confirmed (2026-12-16):
        #   minimum turning radius 7 m, max speed 30 km/h,
        #   kerb 9.2 t, payload 75 t, tyres 12R22.5-18PR, FIXED fifth wheel (no lift).
        # Measured off the geometry: rear overhang 7481.9 - 6546.9 = 935;
        #   kingpin x 6062.1 -> 485 mm ahead of the rear axle;
        #   trailer front x 5058, rear x 19258 -> 14.200 m;
        #   trailer tandem at x 15471 / 16770 (1.299 m apart), tandem centre 16120.5.
        "length": 6.094,              # 5.792 bumper + 0.302 front bracket (DR2 17870)
        "width": 2.552,
        "wheelbase": 3.497,
        "trailer_length": 14.200,
        "trailer_width": 2.548,
        # 7 m is the supplier's minimum turning radius. It is used the same way the
        # current WH truck's 6.928 kinematic value is: as the machine's own limit.
        "min_turn_radius": 7.0,
        # Planning default keeps the same ~15 % margin the WH truck uses
        # (8.0 against a 6.928 minimum): 7.0 * 1.156 = 8.09 -> 8.1.
        "turn_radius": 8.1,
        # Supplier data, not read by the planner today (documentation only):
        "max_speed_kmh": 30.0,
        "mass_empty": 9200.0,
        "mass_payload": 75000.0,
        "mass_full": 84200.0,
        "tyre": u"12R22.5-18PR",
        "fifth_wheel": u"fixed",           # 固定鞍座，不举升
        "trailer_hinge_offset": 0.485,
        "trailer_hinge_to_axle": 10.058,
        "rear_axle_to_rear": 0.935,
        "trailer_rear_axle_to_rear": 3.138,
        "safety": 0.20,
        "measured": True,
        # H3 corridor relaxation: ON for this machine. Measured on the 3 tight
        # bay-head groups (1.5M, 1 thread): plain search 0/3 in 243 s, relaxation
        # + guided 2/3 in 126 s (9 groups: 1/9 -> 5/9). The three other profiles
        # measured no gain (their failures are not search-bound), so this default
        # is only here.
        "relax_guide_default": True,
        "note": u"图纸量取：牵引车 5.792×2.552 m、轴距 3.497、挂车 14.200×2.548 m、"
                u"牵引销在后轴前 0.485 m；厂家确认：最小转弯半径 7 m、30 km/h、"
                u"自重 9.2 t / 载重 75 t、轮胎 12R22.5-18PR、固定鞍座",
    },
    REACH_STACKER: {
        "label": u"无人正面吊",
        "model": u"rear_steer",
        # MEASURED -- the machine's own parameter file (vehicle_type "igv"):
        #   vehicle_length 7.876, vehicle_width 4.188,
        #   vehicle_wheel_base 6.0, steer bounds +-62 deg (rear axle),
        #   cororigin_tofront 0.788 / cororigin_torear 7.088 with the origin at the
        #   front axle, so the rear overhang beyond the rear axle is 7.088 - 6.0.
        # The first placeholders (11.5 m long, 35 deg) are gone: they made the machine
        # longer AND less manoeuvrable than the truck it replaces, which is backwards.
        # CHASSIS ONLY, by decision: the machine travels with the boom/stretcher
        # carried, so the 7.876 m chassis is the footprint used for planning at this
        # stage. The datasheet's 11.321 m 外形尺寸 (chassis + boom + spreader) is kept
        # as `envelope_length` rather than thrown away, so switching to it later is a
        # one-line change instead of a re-derivation.
        "length": 7.876,
        "envelope_length": 11.321,
        "height": 4.850,
        "width": 4.188,
        "wheelbase": 6.0,
        "rear_overhang": 1.088,     # 7.088 - 6.0
        "front_overhang": 0.788,
        "steer_max_deg": 62.0,      # steer_up_bound, rear equivalent
        # MEASURED turning radius from the datasheet: 8.0 m (最小转弯半径). The
        # kinematic 6.0/tan(62 deg) = 3.19 m is the rear-axle path only; the machine's
        # real swept circle is the 8 m figure, and it is the one that decides whether a
        # corner can be taken.
        "turn_radius": 8.0,
        "spreader_length": 6.10,
        "spreader_width": 2.50,
        "spreader_reach": 4.50,
        "trailer_length": 0.0,
        "trailer_width": 0.0,
        # Safety inflation per body, in metres. The margin is the physical gap the
        # planner GUARANTEES: a padded box that just touches leaves exactly this much
        # real clearance.
        #
        # It MUST equal what the core pads with. The truck now uses the 0.20 m
        # operating rule; THIS machine keeps 0.08 because the core overrides its
        # padding to 0.08 for rear_steer (planner_batch.cpp) -- the chosen bay
        # leaves 2.21 m for a 2.094 m half-width, so 0.08 (2.174 m) fits while the
        # truck's 0.20 (2.294 m) would not. Before the 0.20 rule both vehicles
        # were 0.08; the 3 cm mismatch the old comment warned about was fixed by
        # making both sides read the same value.
        "safety": 0.08,
        # drive-train facts from the same file, kept because a planner that ever
        # prices time or braking will need them
        "max_speed": 10.0,          # igv limit (software), m/s
        "speed_empty_kmh": 20.0,    # datasheet 最大行驶速度 空载
        "speed_full_kmh": 14.0,     # datasheet 最大行驶速度 满载
        "brake_distance_empty_30": 8.5,
        "brake_distance_full_30": 15.0,
        "lift_height": 15.1,
        "mass_machine": 13000.0,    # datasheet 整机重量, no load
        "max_brake": 3.7,
        "brake_to_stop_acc": 1.0,
        "wheel_radius": 0.788,
        "wheel_tread_rear": 2.77,
        "wheel_tread_front": 3.032,
        "steer_ratio_lr": 1.0,
        "mass_empty": 20000.0,
        "mass_half": 52500.0,
        "mass_full": 85000.0,
        "max_torque": 2600.0,
        "crab": False,
        #: Straight lead-in/lead-out this machine needs, in metres.
        #:
        #: It cannot reverse, so the only way into a bay is to arrive STRAIGHT. That
        #: means getting aligned in the open first and then driving in -- which is what
        #: PlannerParams::goal_straight enforces (the search must arrive with this much
        #: straight run). Without it the search tries to turn INTO the bay and finds
        #: nothing: the swept body cannot fit the corner, and the answer is "budget
        #: exhausted" on a manoeuvre a driver does every day.
        #: 1.5 body lengths: enough to be straight and stop, short enough to fit.
        "start_straight_default": 12.0,
        "goal_straight_default": 12.0,
        "measured": True,
        "note": u"实测参数（三一 IGV：底盘 7.876×4.188 m、轴距 6.0、后轴转向 62°、"
                u"最小转弯半径 8.0 m；整机包络含吊具 11.321 m，暂不使用）",
    },
    FLATBED: {
        "label": u"无人平板车",
        # A third model, not different numbers. The machine turns as a FULL-EIGHT
        # (front axles one way, rear axles the other), so its centre traces a circle
        # of radius (axle_to_axle/2)/tan(delta) -- a front-wheel bicycle on the
        # machine's own "equivalent wheelbase" of 4.25 m -- and it can also CRAB,
        # travelling along heading +- crab_max_deg with the heading unchanged.
        # It has NO zero-radius spin (that would need 90 deg of wheel angle) and no
        # reverse in the Maywan travel task, so the successor set is:
        #     bicycle arc (|delta| <= 28 deg)  +  crab translation (|alpha| <= 28 deg)
        "model": u"flatbed",
        # igv_vehicle_param (measured)
        "length": 15.30,
        "width": 2.95,              # incl. sensors; the body alone is 2.70
        "body_width": 2.70,
        "height": 0.75,
        # The pose origin is the BODY CENTRE: cororigin_toFront = cororigin_toRear
        # = 7.65, and the axles sit +-equivalent_wheel_base from there.
        "rear_overhang": 7.65,
        "front_overhang": 7.65,
        "axle_to_axle": 8.5,        # vehicle_wheel_base: axle 1 to axle 4
        #: Half the axle spacing. This is the wheelbase of the EQUIVALENT bicycle,
        #: and the number the core must use: rMin() = 4.25 / tan(28 deg) = 7.99 m.
        "wheelbase": 4.25,
        "axle_group_gap": 1.6,      # axle 1-2 / 3-4; affects inner wheel angle only
        "wheel_tread": 2.166,
        "wheel_radius": 0.655,
        #: Steering reference limit: +/-30 deg. Planning uses 28 so the plan keeps
        #: 2 deg of margin; the machine cannot reach past 30 at all.
        "steer_max_deg": 28.0,
        "steer_physical_deg": 30.0,
        "crab_max_deg": 28.0,
        "turn_radius": 7.99,        # 4.25 / tan(28 deg)
        "trailer_length": 0.0,
        "trailer_width": 0.0,
        # CLEARANCE: the envelope below already includes it, so the planner must not
        # add it a second time. Only the FE electronic fence matters here.
        "safety": 0.10,
        "envelope_width": 3.15,     # 2.95 + 2 * 0.10 -> half width 1.575
        "envelope_length": 15.50,   # 15.30 + 2 * 0.10
        "half_width": 1.575,
        "measured": True,
        "note": u"实测参数（IGV：15.30×2.95 m 含传感器、等效轴距 4.25、全八 R 7.99 m、"
                u"蟹行 ±28°、无原地旋转/无倒车；包络 3.15×15.50 m 对齐 FE 电子围栏）",
    },
}


def profile_of(cfg):
    """The vehicle profile name from the config, defaulting to the truck."""
    try:
        name = u"%s" % (cfg.get("vehicle_profile") or TRUCK,)
    except Exception:                                  # noqa: BLE001
        return TRUCK
    return name if name in VEHICLES else TRUCK


def relax_guide_default(cfg):
    """Whether the H3 corridor relaxation is ON for this project's machine.

    The config key is tri-state: None / "" means "follow the MACHINE's default"
    (True for the Adani truck only -- see its relax_guide_default); a stored
    bool is the operator's own decision and wins.
    """
    try:
        value = cfg.get("relax_guide")
    except Exception:                                  # noqa: BLE001
        value = None
    if value is None:
        return bool(get(cfg).get("relax_guide_default", False))
    if isinstance(value, (bool, int, float)):
        return bool(value)
    text = (u"%s" % (value,)).strip().lower()
    if text in (u"", u"auto", u"default", u"machine"):
        return bool(get(cfg).get("relax_guide_default", False))
    return text in (u"1", u"true", u"yes", u"on")


def get(cfg_or_name):
    """The parameter dict for a config object or a profile name."""
    name = (cfg_or_name if isinstance(cfg_or_name, str)
            else profile_of(cfg_or_name))
    return VEHICLES.get(name, VEHICLES[TRUCK])


def label(cfg_or_name):
    return get(cfg_or_name)["label"]


def describe(cfg):
    """One line for the Run report: which machine, and whether it is a placeholder."""
    params = get(cfg)
    if params.get("model") == u"flatbed":
        return (u"%s：长 %.2f m、宽 %.2f m（含传感器，包络 %.2f m）、"
                u"全八 δ=%.0f° → R=%.2f m、蟹行 ±%.0f°、单刚体（无原地旋转/无倒车）"
                % (params["label"], params["length"], params["width"],
                   params.get("envelope_width") or params["width"],
                   params["steer_max_deg"], params["turn_radius"],
                   params["crab_max_deg"]))
    text = u"%s：长 %.2f m、宽 %.2f m、轴距 %.2f m" % (
        params["label"], params["length"], params["width"],
        params["wheelbase"])
    if params.get("steer_max_deg"):
        text += u"、后轴转向 %.0f°" % params["steer_max_deg"]
    if params.get("min_turn_radius") and params.get("turn_radius"):
        text += u"、规划默认转弯半径 %.1f m（运动学极限 %.3f m）" % (
            params["turn_radius"], params["min_turn_radius"])
    elif params.get("turn_radius"):
        text += u"、最小转弯半径 %.1f m（实测）" % params["turn_radius"]
    if params.get("height") and not params.get("trailer_length"):
        text += u"、高 %.2f m" % params["height"]
    if params["trailer_length"]:
        text += u"、挂车 %.2f m" % params["trailer_length"]
    if not params["measured"]:
        text += u"（%s）" % params["note"]
    return text


def is_flatbed(cfg_or_name):
    """True for the flatbed IGV: full-eight bicycle plus crab, single body."""
    return get(cfg_or_name).get("model") == u"flatbed"


def envelope(cfg_or_name):
    """(effective length, effective width, half width) the collision box must use.

    The flatbed is padded ONCE, here: 15.30 + 0.10 per end and 2.95 + 0.10 per side.
    The core switches its own padding off for this model (planner_batch.cpp), because
    adding it in both places would silently produce a 0.28 m gap instead of 0.10 --
    the sort of number nobody re-derives until a real bay stops fitting.
    """
    params = get(cfg_or_name)
    return (float(params.get("envelope_length") or params["length"]),
            float(params.get("envelope_width") or params["width"]),
            float(params.get("half_width")
                  or (params["width"] * 0.5 + float(params.get("safety") or 0.0))))


def collision_text(cfg_or_name):
    """The machine's real footprint, in the words the collision report uses.

    This used to be a constant in plan.py ("车头 7.48 m、挂车 14.14 m ... 往前
    6.05 m、往后 1.43 m"). A flatbed collision was then explained with the
    truck's geometry -- 15.50 m against 7.48 + 14.14, and +-7.75 m against
    6.05/1.43 -- which is worse than no explanation: it sends the operator to
    move the wrong end of the vehicle.
    """
    params = get(cfg_or_name)
    if params.get("model") == u"tractor_trailer":
        front = float(params["length"]) - float(params["rear_axle_to_rear"])
        rear = float(params["rear_axle_to_rear"])
        return (u"车头 %.2f m、挂车 %.2f m、宽 %.2f/%.2f m（各加 %.2f m 安全余量），"
                u"从参考点往前 %.2f m、往后 %.2f m"
                % (params["length"], params["trailer_length"],
                   params["width"], params["trailer_width"],
                   params.get("safety") or 0.0, front, rear))
    length = float(params.get("envelope_length") or params["length"])
    width = float(params.get("envelope_width") or params["width"])
    return (u"车身包络 %.2f × %.2f m（含余量，参考点前后各 %.2f m、左右各 %.2f m）"
            % (length, width, length * 0.5, width * 0.5))


def is_single_body(cfg_or_name):
    """True when the machine is ONE rigid body -- no towed trailer.

    This is what the sweep writer, the pose preview and the fitting code actually ask:
    "is there a second body to draw, collide and fold". It used to be called
    ``needs_core_support``, from back when the core could not model anything but the
    truck; the name outlived that and read as "this machine is unsupported", which was
    the opposite of the truth once models 1 and 2 existed.
    """
    return get(cfg_or_name).get("model") != u"tractor_trailer"


#: Deprecated alias. Kept so an older call site (or a saved snippet) keeps working;
#: new code should ask ``is_single_body``.
needs_core_support = is_single_body


def approximation(cfg_or_name):
    """A caveat the run must print, or u"" when there is none.

    The rear-axle model and the machine's own measured parameters are both in place
    now (vehicle_type "igv"), and this machine has no crab mode, so there is nothing
    left to warn about. Returning a caveat that is no longer true makes the operator
    distrust the warnings that still matter.
    """
    params = get(cfg_or_name)
    if not params.get("measured"):
        return (u"几何参数是占位值，实测到位前结果不能作为现场依据。")
    return u""
