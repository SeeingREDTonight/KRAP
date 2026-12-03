import collections, copy, types, pytest, fakes, krap

def test_homing_defaults():
    k, _ = fakes.make_krap(fakes.BASE_INI)
    assert (k.homing_clearance, k.homing_axis, k.homing_z_hop, k.home_y_first) == ("refuse", None, 10.0, False)

def test_homing_z_hop_follows_safe_z_home_and_option_wins():
    k, _ = fakes.make_krap(fakes.BASE_INI + "\n[safe_z_home]\nhome_xy_position: 125,125\nz_hop: 5\n")
    assert k.homing_z_hop == 5.0
    k, _ = fakes.make_krap(fakes.BASE_INI.replace("[krap]", "[krap]\nhoming_z_hop: 7") +
                           "\n[safe_z_home]\nhome_xy_position: 125,125\nz_hop: 5\n")
    assert k.homing_z_hop == 7.0

def test_move_needs_axes():
    with pytest.raises(Exception) as e:
        fakes.make_krap(fakes.BASE_INI.replace("[krap]", "[krap]\nhoming_clearance: move"))
    assert "needs homing_clearance_axes (x or y)" in str(e.value)

def test_axes_xy_is_an_error():
    ini = fakes.BASE_INI.replace("[krap]", "[krap]\nhoming_clearance: move\nhoming_clearance_axes: xy")
    with pytest.raises(Exception) as e:
        fakes.make_krap(ini)
    assert "must be x or y" in str(e.value)

def test_axes_y_and_home_y_first():
    ini = fakes.BASE_INI.replace("[krap]", "[krap]\nhoming_clearance: move\nhoming_clearance_axes: y")
    k, _ = fakes.make_krap(ini + "\n[safe_z_home]\nhome_xy_position: 1,1\nhome_y_before_x: True\n")
    assert k.homing_axis == 1 and k.home_y_first is True

from fakes import box
POST = box("post", x=(60, 150), y=(200, None))

def test_sweep_hits_zone_between_start_and_endstop():
    assert krap.sweep_hit([POST], 1, 100.0, 250.0, (100.0, 100.0, 0.0), False) is POST

def test_sweep_clear_column_and_face():
    assert krap.sweep_hit([POST], 1, 100.0, 250.0, (40.0, 100.0, 0.0), False) is None
    assert krap.sweep_hit([POST], 1, 100.0, 250.0, (60.0, 100.0, 0.0), False) is None   # on the face

def test_real_start_beyond_bounded_zone_passes():
    band = box("band", x=(60, 150), y=(150, 200))
    assert krap.sweep_hit([band], 1, 220.0, 250.0, (100.0, 220.0, 0.0), False) is None

def test_far_bound_zone_is_open_from_the_travel_limit():
    mount = box("mount", x=(None, 19), y=(0, 27))
    assert krap.sweep_hit([mount], 1, 0.0, 250.0, (5.0, 0.0, 0.0), False, far_limit=0.0) is None
    assert krap.sweep_hit([mount], 1, 0.0, 250.0, (5.0, 0.0, 0.0), False) is mount

def test_far_bound_open_on_a_downward_sweep():
    right = box("right", x=(230, 250), y=(None, None))
    assert krap.sweep_hit([right], 0, 250.0, 0.0, (0.0, 100.0, 0.0), False, far_limit=250.0) is None

def test_low_zone_respects_z_only_when_z_is_used():
    clip = box("clip", x=(60, 150), y=(200, None), z=(None, 5))
    assert krap.sweep_hit([clip], 1, 100.0, 250.0, (100.0, 100.0, 10.0), True) is None
    assert krap.sweep_hit([clip], 1, 100.0, 250.0, (100.0, 100.0, 10.0), False) is clip

def test_fmt_range():
    assert krap.fmt_range(POST, 0) == "X60.00..150.00"
    assert krap.fmt_range(box("m", x=(None, 20)), 0) == "X-..20.00"

def test_homing_zones_now():
    wiper = box("wiper", x=(100, 140), y=(None, 10), enforce="printing", probing="allow")
    off = box("off", x=(0, 5), enabled=False)
    k, _ = fakes.make_krap(fakes.BASE_INI, zones=[POST, wiper, off], print_state="standby")
    assert [z.name for z in k._homing_zones()] == ["post"]
    k, _ = fakes.make_krap(fakes.BASE_INI, zones=[POST, wiper, off], print_state="printing")
    assert sorted(z.name for z in k._homing_zones()) == ["post", "wiper"]

def homed_krap(zones, pos, homed="xyz", ini=fakes.BASE_INI, **kw):
    k, p = fakes.make_krap(ini, zones=zones, **kw)
    th = p.lookup_object("toolhead"); th.position[:3] = list(pos); th.get_kinematics().homed = set(homed)
    return k, p, th

def test_backstop_refuses_y_home_through_zone():
    k, p, th = homed_krap([POST], (100, 100, 5))
    with pytest.raises(p.command_error) as e:
        p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[1]])
    msg = str(e.value)
    assert msg.startswith("KRAP: homing Y at X100.00 would cross red zone 'post' (X60.00..150.00)")
    assert msg.endswith("(the home was stopped, so the motors are off; home again)")

def test_backstop_ignores_foreign_and_z_rails():
    k, p, th = homed_krap([POST], (100, 100, 5))
    p.send_event("homing:home_rails_begin", None, [object()])
    p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[2]])

def test_backstop_skips_when_cross_axis_unknown():
    k, p, th = homed_krap([POST], (100, 100, 5), homed="")
    p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[1]])

def test_backstop_off_when_disabled():                    # Review Focus 2
    k, p, th = homed_krap([POST], (100, 100, 5)); k.enabled = False
    p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[1]])

def test_backstop_fault_fails_closed(monkeypatch):
    k, p, th = homed_krap([POST], (40, 100, 5))
    monkeypatch.setattr(k, "_home_sweep", lambda *a, **k: (_ for _ in ()).throw(ValueError("boom")))
    with pytest.raises(p.command_error) as e:
        p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[1]])
    assert "the homing check failed (boom)" in str(e.value) and "KRAP_SET ENABLE=0" in str(e.value)

def test_second_pass_is_exempt_but_retract_is_checked():
    k, p, th = homed_krap([box("mid", x=(70, 110), y=(200, None))], (30, 230, 5))
    fakes.simulate_home(p, th.get_kinematics().rails[0])          # 2nd pass judged from X120: exempt
    assert th.position[0] == 0.0
    k, p, th = homed_krap([box("near", x=(20, 50), y=(200, None))], (10, 230, 5))
    with pytest.raises(p.command_error, match="move enters red zone 'near'"):
        fakes.simulate_home(p, th.get_kinematics().rails[0])      # real retract 0->60 crosses it

def test_z_home_and_probe_moves_keep_the_check():
    clip = box("clip", x=(100, 140), y=(100, 140), z=(None, 5))
    k, p, th = homed_krap([clip], (120, 120, 20))
    with pytest.raises(p.command_error, match="move enters red zone 'clip'"):
        fakes.simulate_home(p, th.get_kinematics().rails[2])
    with pytest.raises(p.command_error, match="move enters red zone 'clip'"):
        th.drip_move([120, 120, 0, 0], 5, None)                    # a probing move: no home_rails

def test_exemption_does_not_outlive_a_failed_home():
    k, p, th = homed_krap([box("near", x=(20, 50), y=(200, 240))], (60, 245, 5))
    p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[0]])  # sweep at Y245 clear
    assert k._xy_home_axis == 0
    p.send_event("stepper_enable:motor_off", 0.0)                  # cmd_G28's failure path (our fork)
    assert k._xy_home_axis is None
    th.get_kinematics().homed = set("xyz")
    with pytest.raises(p.command_error, match="move enters red zone 'near'"):
        th.drip_move([0, 230, 5, 0], 50, None)                     # (60,245)->(0,230) enters 'near'

def test_motor_off_handler_takes_both_signatures():                # chat P1
    k, p, th = homed_krap([POST], (40, 100, 5))
    p.send_event("stepper_enable:motor_off")                       # mainline, Kalico
    p.send_event("stepper_enable:motor_off", 12.5)                 # our fork

def test_stale_axis_never_exempts_a_z_move():                      # chat P2
    clip = box("clip", x=(100, 140), y=(100, 140), z=(None, 5))
    k, p, th = homed_krap([clip], (120, 120, 20))
    k._xy_home_axis = 0                                            # as if a home failed unseen
    with pytest.raises(p.command_error, match="move enters red zone 'clip'"):
        th.drip_move([120, 120, 0, 0], 5, None)                    # a probe: moves Z

def test_home_rails_begin_clears_a_stale_axis():                   # chat P2
    k, p, th = homed_krap([POST], (40, 100, 5))
    k._xy_home_axis = 0
    p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[2]])  # a Z home
    assert k._xy_home_axis is None

def test_kinematics_check_still_runs_during_an_exempt_pass():
    k, p, th = homed_krap([box("mid", x=(70, 110), y=(200, None))], (30, 230, 5))
    kin = th.get_kinematics()
    fakes.simulate_home(p, kin.rails[0])        # both passes cross 'mid' from their forced starts
    passes = [(m.start_pos[0], m.end_pos[0]) for m in kin.checked if m.end_pos[0] == 0.0]
    assert passes == [(375.0, 0.0), (120.0, 0.0)]

class NamedRail(fakes.FakeRail):
    """A FakeRail whose get_name() is given, not stepper_<axis>."""
    def __init__(self, name, *args, **kw):
        fakes.FakeRail.__init__(self, *args, **kw)
        self.name = name

    def get_name(self):
        return self.name

def test_rails_not_named_stepper_x_and_y_turn_homing_checks_off():
    rails = fakes.default_rails()
    rails[0] = NamedRail("stepper_a", "x", 0., 0., 250., 60., False)
    rails[1] = NamedRail("stepper_b", "y", 250., 0., 250., 10., True)
    held = {}

    def before_ready(p):
        held["base"] = BaseG28(p)
        p.lookup_object("gcode").register_command("G28", held["base"])
    k, p = fakes.make_krap(fakes.BASE_INI, zones=[POST], rails=rails, before_ready=before_ready)
    th = p.lookup_object("toolhead"); th.position[:3] = [100, 100, 5]; th.get_kinematics().homed = set("xyz")
    assert k._homing_supported is False and "drip_move" not in vars(th)
    p.send_event("homing:home_rails_begin", None, [rails[1]])      # backstop: nothing
    assert k._xy_home_axis is None
    p.lookup_object("gcode").run_script_from_command("G28 Y")      # G28 check: nothing
    assert len(held["base"].calls) == 1

# ---- the check at G28 ------------------------------------------------------
SensorlessInfo = collections.namedtuple(
    "SensorlessInfo", fakes.HomingInfoKalico._fields + ("use_sensorless_homing",))

class SensorlessRail(fakes.FakeRail):
    """A Kalico rail homed with use_sensorless_homing: real Kalico then ends
    the home retract_dist off the endstop (fakes.simulate_home does too)."""
    def get_homing_info(self):
        return SensorlessInfo(*fakes.FakeRail.get_homing_info(self),
                              use_sensorless_homing=True)

def sensorless_kalico_rails():
    rails = fakes.default_rails(kalico=True)
    rails[0] = SensorlessRail("x", 0., 0., 250., 60., False, kalico=True)
    return rails

class BaseG28:
    """The G28 under KRAP's wrapper: records each call. With
    raise_after_begin set it starts a Y home and then fails, as a home that
    errors part-way does."""
    def __init__(self, printer):
        self.printer, self.calls, self.raise_after_begin = printer, [], False

    def __call__(self, gcmd):
        self.calls.append(gcmd)
        if self.raise_after_begin:
            rails = self.printer.lookup_object("toolhead").get_kinematics().rails
            self.printer.send_event("homing:home_rails_begin", None, [rails[1]])
            raise self.printer.command_error("base failed")

def g28_krap(zones, pos, homed="xyz", ini=fakes.BASE_INI, extra_objects=(), kalico_rails=False):
    """fakes.make_krap with before_ready that: adds each (name, obj) in extra_objects; registers
    `base`, a recording callable (.calls list; when .raise_after_begin is set it sends
    homing:home_rails_begin for the Y rail and then raises command_error("base failed")),
    as "G28", or as "G28.1" with a pass-through macro handler as "G28" when a
    ("gcode_macro G28", obj) is given. kalico_rails swaps in FakeRail(..., kalico=True) rails.
    Then sets the position and homed axes like homed_krap. Returns (k, p, th, base)."""
    held = {}

    def before_ready(p):
        for name, obj in extra_objects:
            p.add_object(name, obj)
        gc = p.lookup_object("gcode")
        base = held["base"] = BaseG28(p)
        if any(name == "gcode_macro G28" for name, _ in extra_objects):
            gc.register_command("G28.1", base)
            gc.register_command("G28", lambda gcmd: gc.run_script_from_command(
                " ".join(["G28.1"] + ["%s%s" % kv for kv in
                                      gcmd.get_command_parameters().items()])))
        else:
            gc.register_command("G28", base)

    # KRAP gets copies: KRAP_SET ENABLE=0 must not switch off the shared POST
    k, p = fakes.make_krap(ini, zones=[copy.copy(z) for z in zones], before_ready=before_ready,
                           rails=sensorless_kalico_rails() if kalico_rails else None)
    th = p.lookup_object("toolhead"); th.position[:3] = list(pos); th.get_kinematics().homed = set(homed)
    return k, p, th, held["base"]

class FakeSafeZHome:
    """[safe_z_home] as KRAP reads it: z_hop, and cmd_G28, whose bound method a test registers
    as G28. cmd_G28 records each call, then runs `during` with the command if set. It doesn't
    lift Z or home anything."""
    def __init__(self, z_hop=10.0):
        self.z_hop, self.calls, self.during = z_hop, [], None

    def cmd_G28(self, gcmd):
        self.calls.append(gcmd)
        if self.during is not None:
            self.during(gcmd)

def szh_krap(zones, pos, homed, ini=fakes.BASE_INI, z_hop=10.0, handler=None):
    """fakes.make_krap with a FakeSafeZHome (z_hop given) added as "safe_z_home" and its bound
    cmd_G28 registered as G28, or `handler` in its place when given. Then sets the position and
    homed axes like homed_krap. Returns (k, p, th, szh)."""
    szh = FakeSafeZHome(z_hop)

    def before_ready(p):
        p.add_object("safe_z_home", szh)
        p.lookup_object("gcode").register_command("G28", handler or szh.cmd_G28)
    k, p = fakes.make_krap(ini, zones=[copy.copy(z) for z in zones], before_ready=before_ready)
    th = p.lookup_object("toolhead"); th.position[:3] = list(pos); th.get_kinematics().homed = set(homed)
    return k, p, th, szh

def test_g28_axes_counts_parameters_with_values():            # Review Focus 4
    p = fakes.FakePrinter()
    assert krap.g28_axes(fakes.FakeGCmd(p, {})) == "xyz"
    assert krap.g28_axes(fakes.FakeGCmd(p, {"Y": ""})) == "y"
    assert krap.g28_axes(fakes.FakeGCmd(p, {"X": "0", "Y": "0"})) == "xy"

def test_g28_plan():
    assert krap.g28_plan("xyz", "xyz", False) == [(0, 1, "known"), (1, 0, "earlier")]
    assert krap.g28_plan("y", "xyz", False) == [(1, 0, "known")]
    assert krap.g28_plan("xyz", "", False) == [(0, 1, "unknown"), (1, 0, "earlier")]
    assert krap.g28_plan("xy", "", True) == [(1, 0, "unknown"), (0, 1, "earlier")]
    assert krap.g28_plan("x", "xy", False) == [(0, 1, "known")]

def test_g28_refuses_known_cross_before_anything_moves():
    k, p, th, base = g28_krap([POST], (100, 100, 5))
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value) == ("KRAP: homing Y at X100.00 would cross red zone 'post' (X60.00..150.00); "
        "move X out of that range first, or set homing_clearance: move with homing_clearance_axes: y")
    assert base.calls == [] and th.moves == []

def test_bare_g28_on_homed_printer_is_left_to_the_backstop():   # chat F1
    k, p, th, base = g28_krap([POST], (98, 100, 5))
    p.lookup_object("gcode").run_script_from_command("G28")
    assert len(base.calls) == 1

def test_no_zones_no_wrapper():
    k, p, th, base = g28_krap([], (98, 100, 5))
    assert p.lookup_object("gcode").ready_gcode_handlers["G28"] is base
    assert "drip_move" not in vars(th)

def test_wraps_renamed_command_of_g28_macro():
    macro = types.SimpleNamespace(alias="G28", rename_existing="G28.1")
    k, p, th, base = g28_krap([POST], (100, 100, 5), extra_objects=[("gcode_macro G28", macro)])
    # g28_krap registers base as G28.1 and a macro handler as G28 when a macro is given
    assert p.lookup_object("gcode").ready_gcode_handlers["G28.1"] is not base
    with pytest.raises(p.command_error):
        p.lookup_object("gcode").run_script_from_command("G28.1 Y")

def test_override_outer_not_judged_inner_judged():
    ov = types.SimpleNamespace(in_script=False, axes="XYZ")
    k, p, th, base = g28_krap([POST], (100, 100, 5), extra_objects=[("homing_override", ov)])
    p.lookup_object("gcode").run_script_from_command("G28 Y")      # outer: passed through
    ov.in_script = True
    with pytest.raises(p.command_error):
        p.lookup_object("gcode").run_script_from_command("G28 Y")  # inner: judged

def test_override_that_wont_script_is_judged():                    # chat R4
    ov = types.SimpleNamespace(in_script=False, axes="Z")
    k, p, th, base = g28_krap([POST], (100, 100, 5), extra_objects=[("homing_override", ov)])
    with pytest.raises(p.command_error):
        p.lookup_object("gcode").run_script_from_command("G28 Y")

def test_disabled_zone_is_not_judged_at_g28():                     # Review Focus 2
    k, p, th, base = g28_krap([POST], (100, 100, 5))
    p.lookup_object("gcode").run_script_from_command("KRAP_SET ENABLE=0 ZONE=post")
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert len(base.calls) == 1

def test_another_wrapper_on_top_still_judged():                    # Review Focus 1
    k, p, th, base = g28_krap([POST], (100, 100, 5))
    gc = p.lookup_object("gcode"); inner = gc.register_command("G28", None)
    gc.register_command("G28", lambda gcmd: inner(gcmd))
    with pytest.raises(p.command_error):
        gc.run_script_from_command("G28 Y")

def test_flag_cleared_after_g28_even_on_error():
    k, p, th, base = g28_krap([POST], (40, 100, 5))
    base.raise_after_begin = True        # base sends home_rails_begin for Y, then raises
    with pytest.raises(p.command_error):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert k._xy_home_axis is None

# ---- move mode ---------------------------------------------------------------
MOVE_INI = fakes.BASE_INI.replace("[krap]", "[krap]\nhoming_clearance: move\nhoming_clearance_axes: y")

def test_post_home_prediction():                                   # amendment: sensorless only
    k, _ = fakes.make_krap(fakes.BASE_INI)
    assert k._predict_post_home(fakes.FakeRail("x", 0., 0., 250., 60., False)) == 0.0
    assert k._predict_post_home(fakes.FakeRail("x", 0., 0., 250., 60., False, kalico=True)) == 0.0
    assert k._predict_post_home(SensorlessRail("x", 0., 0., 250., 60., False, kalico=True)) == 60.0
    assert k._predict_post_home(SensorlessRail("x", 0., 0., 250., 0., False, kalico=True)) == 0.0
    assert k._predict_post_home(SensorlessRail("y", 250., 0., 250., 10., True, kalico=True)) == 240.0

def test_clearance_target_is_the_homing_side_face():
    k, _ = fakes.make_krap(fakes.BASE_INI)
    rails = fakes.default_rails()
    assert k._clearance_target(0, rails[0], POST) == 60.0          # X homes to its low end
    assert k._clearance_target(1, rails[1], box("b", y=(90, 110))) == 110.0   # Y to its high end

def test_move_mode_lifts_moves_x_to_the_face_then_homes():
    k, p, th, base = g28_krap([POST], (100, 100, 0), ini=MOVE_INI)
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves[:2] == [("move", (100.0, 100.0, 10.0)), ("move", (60.0, 100.0, 10.0))]
    assert len(base.calls) == 1
    assert "KRAP: X 100.00 -> 60.00 before homing Y (red zone 'post')" in p.lookup_object("gcode").info

def test_move_target_is_the_homing_side_face_not_the_nearest():
    k, p, th, base = g28_krap([POST], (140, 100, 10), ini=MOVE_INI)
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.position[0] == 60.0

def test_face_target_passes_recheck():                             # Review Focus 3
    k, p, th, base = g28_krap([POST], (61, 100, 10), ini=MOVE_INI)
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.position[0] == 60.0 and len(base.calls) == 1

def test_move_refused_when_straight_move_crosses_a_zone():         # D2
    island = box("island", x=(70, 90), y=(180, 195))
    k, p, th, base = g28_krap([POST, island], (100, 190, 10), ini=MOVE_INI)
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value).startswith("KRAP: moving X to 60.00 at Y190.00 would cross red zone 'island'")
    assert th.moves == []

def test_move_refused_when_a_unknown():
    k, p, th, base = g28_krap([POST], (100, 100, 10), homed="xz", ini=MOVE_INI)
    with pytest.raises(p.command_error, match="Y is not homed, so moving X could cross red zone 'post'"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves == [] and base.calls == []

def test_move_refused_when_z_not_homed():
    k, p, th, base = g28_krap([POST], (100, 100, 10), homed="xy", ini=MOVE_INI)
    with pytest.raises(p.command_error, match="Z is not homed, so X can't be moved clear"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves == [] and base.calls == []

def test_move_mode_b_unknown_refused():
    k, p, th, base = g28_krap([POST], (100, 100, 10), homed="", ini=MOVE_INI)
    with pytest.raises(p.command_error, match="home X first"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")

def test_move_mode_b_unknown_passes_with_the_zone_off():           # Review Focus 2
    k, p, th, base = g28_krap([POST], (100, 100, 10), homed="", ini=MOVE_INI)
    p.lookup_object("gcode").run_script_from_command("KRAP_SET ENABLE=0 ZONE=post")
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert len(base.calls) == 1

def test_cold_g28_open_face_zone_gives_post_home_inside():          # chat P3
    low = box("low", x=(None, 20), y=(200, None))
    k, p, th, base = g28_krap([low], (0, 0, 0), homed="", ini=MOVE_INI)  # mainline-style rail: ends at 0
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value).startswith("KRAP: X ends its home at X0.00, inside red zone 'low' (X-..20.00)")
    assert "inf" not in str(e.value)
    assert th.moves == [] and base.calls == []

def test_cold_g28_finite_face_gives_cold_blocked():                # chat P3
    mid = box("mid", x=(40, 150), y=(200, None))
    k, p, th, base = g28_krap([mid], (0, 0, 0), homed="", ini=MOVE_INI, kalico_rails=True)  # ends at 60
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert "X ends its home at X60.00, and homing Y from there would cross red zone 'mid'" in str(e.value)
    assert "home X, move it to 40.00, then home Y" in str(e.value)
    assert "inf" not in str(e.value)
    assert th.moves == [] and base.calls == []

def test_second_zone_at_target_refuses_before_any_move():          # chat P5
    side = box("side", x=(50, 65), y=(150, 230))
    k, p, th, base = g28_krap([POST, side], (100, 100, 0), ini=MOVE_INI)
    with pytest.raises(p.command_error, match="homing Y at X60.00 would cross red zone 'side'"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves == [] and base.calls == []

def test_margin_puts_post_home_inside_zone():                      # Review Focus 5, chat R6
    ini = MOVE_INI.replace("[krap]", "[krap]\nmargin: 1")
    k, p, th, base = g28_krap([POST], (100, 100, 10), ini=ini, kalico_rails=True)  # X ends at 60
    with pytest.raises(p.command_error, match="X ends its home at X60.00, inside red zone 'post'"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves == [] and base.calls == []

def test_x_home_in_move_mode_with_axes_y_keeps_refuse_rules():
    band = box("band", x=(None, 30), y=(90, 110))
    k, p, th, base = g28_krap([band], (100, 100, 10), ini=MOVE_INI)
    with pytest.raises(p.command_error, match="homing X at Y100.00 would cross red zone 'band'"):
        p.lookup_object("gcode").run_script_from_command("G28 X")

def test_hop_clamped_to_z_travel():
    ini = MOVE_INI.replace("[krap]", "[krap]\nhoming_z_hop: 500")
    k, p, th, base = g28_krap([POST], (100, 100, 0), ini=ini)
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves[0] == ("move", (100.0, 100.0, 200.0))

def test_face_beyond_travel_refuses():                             # step 2
    low = box("low", x=(None, 20), y=(200, None))
    k, p, th, base = g28_krap([low], (10, 100, 10), ini=MOVE_INI, kalico_rails=True)  # X ends at 60
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value).startswith("KRAP: homing Y at X10.00 would cross red zone 'low' (X-..20.00)")
    assert "inf" not in str(e.value) and th.moves == []

def test_recheck_after_the_move_refuses(monkeypatch):              # step 8
    k, p, th, base = g28_krap([POST], (100, 100, 10), ini=MOVE_INI)
    monkeypatch.setattr(th, "manual_move", lambda coord, speed: None)   # the move doesn't land
    with pytest.raises(p.command_error, match="homing Y at X100.00 would cross red zone 'post'"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert base.calls == []

def test_move_blocked_at_the_lifted_z():                           # Ruling 11, step 4
    w = box("W", x=(70, 90), y=(90, 110), z=(5, None))             # clear at Z2, hit at the hop Z10
    k, p, th, base = g28_krap([POST, w], (100, 100, 2), ini=MOVE_INI)
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value).startswith("KRAP: moving X to 60.00 at Y100.00 would cross red zone 'W'")
    assert th.moves == [] and base.calls == []

def test_sweep_at_target_judged_at_the_lifted_z():                 # Ruling 11, step 6 (chat P5)
    w2 = box("W2", x=(55, 65), y=(150, 230), z=(5, None))
    k, p, th, base = g28_krap([POST, w2], (100, 100, 2), ini=MOVE_INI)
    with pytest.raises(p.command_error, match="homing Y at X60.00 would cross red zone 'W2'"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves == [] and base.calls == []

def test_lift_into_a_zone_is_move_blocked():                       # Ruling 11, the lift segment
    shelf = box("shelf", x=(90, 110), y=(90, 110), z=(5, 8))       # above the nozzle, below the hop
    k, p, th, base = g28_krap([POST, shelf], (100, 100, 2), ini=MOVE_INI)
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value).startswith("KRAP: moving X to 60.00 at Y100.00 would cross red zone 'shelf'")
    assert th.moves == [] and base.calls == []

def test_no_lift_segment_when_already_at_the_hop():
    # inside the post at the hop height: the move along X only leaves it
    k, p, th, base = g28_krap([POST], (100, 210, 10), ini=MOVE_INI)
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves == [("move", (60.0, 210.0, 10.0))] and len(base.calls) == 1

def test_move_mode_fault_fails_closed(monkeypatch):
    k, p, th, base = g28_krap([POST], (100, 100, 0), ini=MOVE_INI)
    monkeypatch.setattr(k, "_clearance_target", lambda *a: (_ for _ in ()).throw(ValueError("boom")))
    with pytest.raises(p.command_error, match=r"the homing check failed \(boom\)"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert th.moves == [] and base.calls == []

# ---- A': low zones at safe_z_home's lift while Z isn't homed ------------------
def test_sweep_at_the_lift_blocks_only_tops_above_it():
    def hit(lo=None, hi=None, use_z=False):
        zone = box("c", x=(60, 150), y=(200, None), z=(lo, hi))
        return krap.sweep_hit([zone], 1, 100.0, 250.0, (100.0, 100.0, 50.0), use_z, lift_z=10.0) is zone
    assert not hit(hi=5) and not hit(hi=10)                   # a top equal to the lift doesn't block
    assert hit(hi=15)                                         # judged at the lift, not the reported Z50
    assert hit(lo=30) and hit(lo=12, hi=20)                   # z_min only; a band above the lift
    assert not hit(hi=15, use_z=True)                         # Z homed: the reported Z, lift ignored

def test_sweep_at_the_lift_counts_the_margin():
    ini = fakes.BASE_INI.replace("[krap]", "[krap]\nmargin: 3")
    k, _ = fakes.make_krap(ini, zones=[box("c", x=(60, 150), y=(200, None), z=(None, 8))])
    hit = krap.sweep_hit(k._homing_zones(), 1, 100.0, 250.0, (100.0, 100.0, 50.0), False, lift_z=10.0)
    assert hit is not None and hit.name == "c"                # top 8 + margin 3 = 11

BED_CLIP = box("bed_clip", x=(None, 20), y=(100, 140), z=(None, 5))

def test_backstop_judges_at_the_lift_only_if_it_happened():
    def begin(lift, z):
        k, p, th = homed_krap([copy.copy(BED_CLIP)], (0, 0, z), homed="x")   # X's home ended at X0
        k._lift_z = lift
        p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[1]])
    begin(10.0, 10.0)                                         # at the lift: the clip's top 5 is below
    # the lift didn't happen / no lift / a NaN reported Z: full height
    for lift, z in ((10.0, 50.0), (None, 10.0), (10.0, float("nan"))):
        with pytest.raises(fakes.CommandError) as e:
            begin(lift, z)
        assert str(e.value).startswith("KRAP: homing Y at X0.00 would cross red zone 'bed_clip'")
        assert str(e.value).endswith("(the home was stopped, so the motors are off; home again)")

def test_lift_z_only_for_safe_z_homes_own_lift(monkeypatch):
    assert g28_krap([POST], (0, 0, 0), homed="")[0]._g28_lift_z() is None          # no safe_z_home
    for z_hop in (0.0, -5.0):                                                       # no lift, a drop
        assert szh_krap([POST], (0, 0, 0), "", z_hop=z_hop)[0]._g28_lift_z() is None
    assert szh_krap([POST], (0, 0, 0), "xyz")[0]._g28_lift_z() is None              # Z homed
    other = FakeSafeZHome()
    assert szh_krap([POST], (0, 0, 0), "", handler=other.cmd_G28)[0]._g28_lift_z() is None
    assert szh_krap([POST], (0, 0, 0), "", handler=lambda gcmd: None)[0]._g28_lift_z() is None
    k = szh_krap([POST], (0, 0, 0), "")[0]
    assert k._g28_lift_z() == 10.0
    monkeypatch.setattr(k.kin, "get_status", lambda *a: (_ for _ in ()).throw(ValueError("boom")))
    assert k._g28_lift_z() is None                                                  # a fault: full height

def test_lift_z_restored_after_the_g28_returns_or_raises():
    k, p, th, szh = szh_krap([POST], (0, 0, 0), "")
    gc, seen = p.lookup_object("gcode"), []
    szh.during = lambda gcmd: seen.append(k._lift_z)
    gc.run_script_from_command("G28")
    assert seen == [10.0] and k._lift_z is None

    def fail(gcmd):
        seen.append(k._lift_z)
        raise p.command_error("base failed")
    szh.during = fail
    k._lift_z = 7.0                                           # as if an outer call had set it
    with pytest.raises(p.command_error, match="base failed"):
        gc.run_script_from_command("G28")
    assert seen == [10.0, 10.0] and k._lift_z == 7.0

def test_nested_g28_restores_the_outer_lift_z():
    k, p, th, szh = szh_krap([POST], (0, 0, 0), "")
    gc, seen = p.lookup_object("gcode"), []

    def outer(gcmd):
        szh.during = None
        th.get_kinematics().homed.add("z")                    # the inner G28 gets no lift (None)
        gc.run_script_from_command("G28 X")
        seen.append(k._lift_z)
    szh.during = outer
    gc.run_script_from_command("G28")
    assert seen == [10.0] and k._lift_z is None and len(szh.calls) == 2

def tall(top):
    return box("tall", x=(60, 150), y=(200, None), z=(None, top))

def test_g28_check_judges_at_the_lift_while_z_is_unhomed():
    k, p, th, szh = szh_krap([tall(20)], (100, 100, 50), "xy")
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value).startswith("KRAP: homing Y at X100.00 would cross red zone 'tall'")
    assert "the home was stopped" not in str(e.value) and szh.calls == []
    k, p, th, szh = szh_krap([tall(5)], (100, 100, 50), "xy")
    p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert len(szh.calls) == 1
    k, p, th, base = g28_krap([tall(5)], (100, 100, 50), homed="xy")       # no safe_z_home: full height
    with pytest.raises(p.command_error, match="homing Y at X100.00 would cross red zone 'tall'"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert base.calls == []

def low(top):
    return box("low", x=(None, 20), y=(200, None), z=(None, top))

def test_move_mode_cold_g28_judges_at_the_lift():
    k, p, th, szh = szh_krap([low(5)], (0, 0, 0), "", ini=MOVE_INI)       # X ends its home at X0
    p.lookup_object("gcode").run_script_from_command("G28")
    assert len(szh.calls) == 1 and th.moves == []
    k, p, th, szh = szh_krap([low(15)], (0, 0, 0), "", ini=MOVE_INI)
    with pytest.raises(p.command_error, match="X ends its home at X0.00, inside red zone 'low'"):
        p.lookup_object("gcode").run_script_from_command("G28")
    assert szh.calls == [] and th.moves == []
    k, p, th, base = g28_krap([low(5)], (0, 0, 0), homed="", ini=MOVE_INI)  # no safe_z_home
    with pytest.raises(p.command_error, match="X ends its home at X0.00, inside red zone 'low'"):
        p.lookup_object("gcode").run_script_from_command("G28")
    assert base.calls == [] and th.moves == []

def test_move_mode_known_path_at_the_lift():
    post = lambda top: box("post", x=(60, 150), y=(200, None), z=(None, top))
    k, p, th, szh = szh_krap([post(5)], (100, 100, 50), "xy", ini=MOVE_INI)
    p.lookup_object("gcode").run_script_from_command("G28 Y")         # no hit: no move, no Z_UNKNOWN
    assert len(szh.calls) == 1 and th.moves == []
    k, p, th, szh = szh_krap([post(15)], (100, 100, 50), "xy", ini=MOVE_INI)
    with pytest.raises(p.command_error, match="Z is not homed, so X can't be moved clear of red zone 'post'"):
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert szh.calls == [] and th.moves == []

# ---- Beacon's homing ([beacon] home_xy_position): its G28's lift and home order --------
class FakeBeaconHelper(FakeSafeZHome):
    """Beacon's BeaconHomingHelper as KRAP reads it: z_hop (home_z_hop, Beacon's default 0),
    home_y_before_x, and cmd_G28, whose bound method a test registers as G28. cmd_G28 records
    each call, then runs `during` with the command if set. It doesn't lift Z or home anything."""
    def __init__(self, z_hop=0.0, home_y_before_x=False):
        FakeSafeZHome.__init__(self, z_hop)
        self.home_y_before_x = home_y_before_x

BEACON_INI = fakes.BASE_INI + "\n[beacon]\nhome_xy_position: 125,125\nhome_z_hop: 10\n"

def beacon_krap(zones, pos, homed, ini=BEACON_INI, z_hop=10.0, helper=True):
    """fakes.make_krap with a FakeBeaconHelper (z_hop given) whose bound cmd_G28 is registered
    as G28, and a "beacon" object whose homing_helper is that helper, or None when helper is
    False (Beacon without home_xy_position). Then sets the position and homed axes like
    homed_krap. Returns (k, p, th, h)."""
    h = FakeBeaconHelper(z_hop)

    def before_ready(p):
        p.add_object("beacon", types.SimpleNamespace(homing_helper=h if helper else None))
        p.lookup_object("gcode").register_command("G28", h.cmd_G28)
    k, p = fakes.make_krap(ini, zones=[copy.copy(z) for z in zones], before_ready=before_ready)
    th = p.lookup_object("toolhead"); th.position[:3] = list(pos); th.get_kinematics().homed = set(homed)
    return k, p, th, h

def test_lift_z_for_beacons_homing():
    assert beacon_krap([POST], (0, 0, 0), "")[0]._g28_lift_z() == 10.0
    assert beacon_krap([POST], (0, 0, 0), "", z_hop=0.0)[0]._g28_lift_z() is None     # Beacon's default
    assert beacon_krap([POST], (0, 0, 0), "", helper=False)[0]._g28_lift_z() is None  # not Beacon's helper
    assert beacon_krap([POST], (0, 0, 0), "xyz")[0]._g28_lift_z() is None             # Z homed

def test_cold_g28_under_beacons_lift_passes_a_low_zone():
    def cold(z_hop):
        k, p, th, h = beacon_krap([BED_CLIP], (0, 0, 0), "", z_hop=z_hop)
        rails = th.get_kinematics().rails

        def home(gcmd):                       # Beacon's _maybe_zhop, then X and Y
            if h.z_hop > 0:
                th.position[2] = h.z_hop      # Z set to 0, lifted, and left unhomed
            fakes.simulate_home(p, rails[0])  # X ends its home at X0
            fakes.simulate_home(p, rails[1])
        h.during = home
        p.lookup_object("gcode").run_script_from_command("G28")
        return th
    assert cold(10.0).get_kinematics().homed == set("xy")    # the clip's top 5 is below the lift
    with pytest.raises(fakes.CommandError) as e:
        cold(0.0)                                             # no lift: full height
    assert str(e.value) == ("KRAP: homing Y at X0.00 would cross red zone 'bed_clip' (X-..20.00); move X"
                            " out of that range first, or set homing_clearance: move with"
                            " homing_clearance_axes: y" + STOPPED)

def test_home_y_first_and_homing_z_hop_from_beacons_homing():
    ini = fakes.BASE_INI + "\n[beacon]\nhome_xy_position: 125,125\nhome_y_before_x: True\nhome_z_hop: 5\n"
    k, _ = fakes.make_krap(ini)
    assert (k.home_y_first, k.homing_z_hop) == (True, 5.0)
    k, _ = fakes.make_krap(ini.replace("home_xy_position: 125,125\n", ""))   # Beacon doesn't home
    assert (k.home_y_first, k.homing_z_hop) == (False, 10.0)
    k, _ = fakes.make_krap(fakes.BASE_INI + "\n[beacon]\nhome_xy_position: 125,125\n")
    assert (k.home_y_first, k.homing_z_hop) == (False, 10.0)                # home_z_hop not set
    k, _ = fakes.make_krap(ini.replace("[krap]", "[krap]\nhoming_z_hop: 7"))
    assert k.homing_z_hop == 7.0

def test_bare_g28_in_beacons_home_order():
    band = box("band", x=(None, 30), y=(90, 110))             # X's home crosses it at Y100
    k, p, th, base = g28_krap([band], (100, 100, 10))
    with pytest.raises(p.command_error, match="homing X at Y100.00 would cross red zone 'band'"):
        p.lookup_object("gcode").run_script_from_command("G28")
    ini = BEACON_INI + "home_y_before_x: True\n"              # Y homes first: X is left to the backstop
    k, p, th, h = beacon_krap([band], (100, 100, 10), "xyz", ini=ini)
    p.lookup_object("gcode").run_script_from_command("G28")
    assert len(h.calls) == 1

# ---- per zone: a zone counts once the axes it limits are homed (Red's _homed) ---------
BAR = box("bar", x=(100, 140), z=(None, 8))                   # full depth: no Y bounds

def x_sweep(zone, homed, z, ini=fakes.BASE_INI):
    """_home_sweep's zone for a home of X from X0 Y0 at Z z, with `homed` homed."""
    k, p, th = homed_krap([copy.copy(zone)], (0, 0, z), homed=homed, ini=ini)
    return k._home_sweep(0, th.get_kinematics().rails[0], th.get_position(), homed)[0]

def test_sweep_judges_a_zone_once_the_axes_it_limits_are_homed():
    assert x_sweep(BAR, "z", 5).name == "bar"                 # limits X and Z: Z homed, X homing
    assert x_sweep(BAR, "z", 10) is None                      # above its top
    post = box("post", x=(100, 140), y=(None, 50))            # covers the sweep's Y0
    assert x_sweep(post, "z", 5) is None                      # limits Y: not judged
    assert x_sweep(post, "yz", 5).name == "post"              # judged once Y is homed
    zonly = box("zonly", z=(None, 8))
    assert x_sweep(zonly, "z", 5).name == "zonly"
    assert x_sweep(zonly, "", 5) is None                      # Z unhomed: not judged

def test_zone_limited_only_by_the_homing_axis_is_judged_cold():
    hit = x_sweep(box("xonly", x=(100, 140)), "", 0)          # sweep from X250, nothing homed
    assert hit is not None and hit.name == "xonly"

def test_backstop_refuses_a_full_depth_bar_with_y_unhomed():
    k, p, th = homed_krap([copy.copy(BAR)], (0, 0, 5), homed="z")
    with pytest.raises(p.command_error) as e:
        p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[0]])
    assert str(e.value) == ("KRAP: homing X would cross red zone 'bar' (X100.00..140.00 Z-..8.00), which"
                            " spans all of Y (the home was stopped, so the motors are off; home again)")
    k, p, th = homed_krap([copy.copy(BAR)], (0, 0, 10), homed="z")
    p.send_event("homing:home_rails_begin", None, [th.get_kinematics().rails[0]])
    assert k._xy_home_axis == 0                               # passed: the home goes on

def test_require_homed_xyz_judges_per_zone_while_z_is_unhomed():
    ini = fakes.BASE_INI.replace("[krap]", "[krap]\nrequire_homed: xyz")
    k, p, th = homed_krap([copy.copy(POST)], (100, 100, 0), homed="xy", ini=ini)
    assert k._home_sweep(1, th.get_kinematics().rails[1], th.get_position(), "xy")[0].name == "post"
    clip = box("clip", x=(60, 150), y=(200, None), z=(None, 5))   # limits Z: needs Z homed
    k, p, th = homed_krap([clip], (100, 100, 0), homed="xy", ini=ini)
    assert k._home_sweep(1, th.get_kinematics().rails[1], th.get_position(), "xy")[0] is None

STOPPED = " (the home was stopped, so the motors are off; home again)"

def test_refuse_text_for_a_zone_that_spans_the_other_axis():    # chat F8: no advice that can't work
    span = "KRAP: homing X would cross red zone 'bar' (X100.00..140.00 Z-..8.00), which spans all of Y"
    assert krap.refuse_text(krap.REFUSE_G28, 0, (0, 0, 5), BAR) == span
    assert krap.refuse_text(krap.REFUSE_BACKSTOP, 0, (0, 0, 5), BAR) == span + STOPPED
    strip = box("strip", y=(100, 120))                        # homing Y: spans all of X
    assert krap.refuse_text(krap.REFUSE_G28, 1, (50, 0, 0), strip) == (
        "KRAP: homing Y would cross red zone 'strip' (Y100.00..120.00), which spans all of X")

def test_refuse_text_for_a_zone_bounded_on_the_other_axis_is_unchanged():
    post = box("post", x=(100, 140), y=(200, None))           # one-sided on Y still bounds it
    old = ("KRAP: homing X at Y150.00 would cross red zone 'post' (Y200.00..-); move Y out of that range"
           " first, or set homing_clearance: move with homing_clearance_axes: x")
    assert krap.refuse_text(krap.REFUSE_G28, 0, (0, 150, 5), post) == old
    assert krap.refuse_text(krap.REFUSE_BACKSTOP, 0, (0, 150, 5), post) == old + STOPPED

# ---- move mode's advice: Z homed below a low zone; a zone that spans the other axis ------
def test_move_mode_z_homed_below_a_low_zone_says_lift_z():         # I3
    inside = ("KRAP: X ends its home at X0.00, inside red zone 'bed_clip' (X-..20.00);"
              " lift Z to Z5.00 or higher first")
    k, p, th, base = g28_krap([BED_CLIP], (100, 50, 2), ini=MOVE_INI)       # "earlier": a bare G28
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value) == inside and th.moves == [] and base.calls == []
    k, p, th, base = g28_krap([BED_CLIP], (10, 50, 2), ini=MOVE_INI)        # "known": G28 Y
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value) == inside and th.moves == [] and base.calls == []
    mid = box("mid", x=(40, 150), y=(100, 140), z=(None, 5))
    k, p, th, base = g28_krap([mid], (100, 50, 2), ini=MOVE_INI, kalico_rails=True)  # X ends at 60
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value) == ("KRAP: X ends its home at X60.00, and homing Y from there would cross red"
                            " zone 'mid' (X40.00..150.00); home X, move it to 40.00, then home Y,"
                            " or lift Z to Z5.00 or higher first")
    assert "check the zone's bounds" not in str(e.value)
    assert th.moves == [] and base.calls == []

def test_lift_z_advice_only_for_a_top_within_z_travel():
    bounds = ("KRAP: X ends its home at X0.00, inside red zone 'tall' (X-..20.00);"
              " check the zone's bounds and [krap] margin")
    tall = box("tall", x=(None, 20), y=(200, None), z=(None, 300))   # top above the 250 travel
    k, p, th, base = g28_krap([tall], (100, 50, 2), ini=MOVE_INI)    # "earlier": a bare G28
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value) == bounds and th.moves == [] and base.calls == []
    k, p, th, base = g28_krap([tall], (10, 50, 2), ini=MOVE_INI)     # "known": G28 Y
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value) == bounds and th.moves == [] and base.calls == []
    mid = box("mid", x=(40, 150), y=(100, 140), z=(None, 300))
    k, p, th, base = g28_krap([mid], (100, 50, 2), ini=MOVE_INI, kalico_rails=True)
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value) == ("KRAP: X ends its home at X60.00, and homing Y from there would cross red"
                            " zone 'mid' (X40.00..150.00); home X, move it to 40.00, then home Y,"
                            " or check the zone's bounds and [krap] margin")

def test_lift_z_advice_counts_the_margin_and_a_top_equal_to_z_passes():
    ini = MOVE_INI.replace("[krap]", "[krap]\nmargin: 1")
    k, p, th, base = g28_krap([BED_CLIP], (100, 50, 2), ini=ini)
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value) == ("KRAP: X ends its home at X0.00, inside red zone 'bed_clip' (X-..21.00);"
                            " lift Z to Z6.00 or higher first")
    k, p, th, base = g28_krap([BED_CLIP], (100, 50, 5), ini=MOVE_INI)       # at the top: clear
    p.lookup_object("gcode").run_script_from_command("G28")
    assert len(base.calls) == 1

def test_bounds_advice_kept_without_a_top_or_with_z_unhomed():
    bounds = ("KRAP: X ends its home at X0.00, inside red zone 'low' (X-..20.00);"
              " check the zone's bounds and [krap] margin")
    k, p, th, base = g28_krap([box("low", x=(None, 20), y=(200, None))], (100, 100, 2), ini=MOVE_INI)
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value) == bounds                             # Z homed, no top
    k, p, th, base = g28_krap([low(5)], (0, 0, 0), homed="", ini=MOVE_INI)
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28")
    assert str(e.value) == bounds                             # a top, Z unhomed: full height

STRIP = box("strip", y=(100, 120))                            # no X bound: spans all of X

def test_move_mode_zone_spanning_the_other_axis_gives_the_span_text():   # M6
    span = "KRAP: homing Y would cross red zone 'strip' (Y100.00..120.00), which spans all of X"
    for g28 in ("G28", "G28 Y"):                              # "earlier", then "known"
        k, p, th, base = g28_krap([STRIP], (100, 50, 10), ini=MOVE_INI)
        with pytest.raises(p.command_error) as e:
            p.lookup_object("gcode").run_script_from_command(g28)
        assert str(e.value) == span and th.moves == [] and base.calls == []
    low_strip = box("low_strip", y=(100, 120), z=(None, 5))   # the span text wins over "lift Z"
    for g28 in ("G28", "G28 Y"):
        k, p, th, base = g28_krap([low_strip], (100, 50, 2), ini=MOVE_INI)
        with pytest.raises(p.command_error) as e:
            p.lookup_object("gcode").run_script_from_command(g28)
        assert str(e.value) == ("KRAP: homing Y would cross red zone 'low_strip' (Y100.00..120.00"
                                " Z-..5.00), which spans all of X")

# ---- require_homed: xyz, clearance axis x, a fault at G28 --------------------------------
REFUSE_POST = ("KRAP: homing Y at X100.00 would cross red zone 'post' (X60.00..150.00); move X out"
               " of that range first, or set homing_clearance: move with homing_clearance_axes: y")

def test_require_homed_xyz_with_z_unhomed_at_g28():               # Task 14 review, Minor 1
    xyz = "[krap]\nrequire_homed: xyz"
    k, p, th, base = g28_krap([POST], (100, 100, 0), homed="xy", ini=MOVE_INI.replace("[krap]", xyz))
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value) == ("KRAP: Z is not homed, so X can't be moved clear of red zone 'post' before"
                            " homing Y; home Z, or move X by hand")
    assert th.moves == [] and base.calls == []
    k, p, th, base = g28_krap([POST], (100, 100, 0), homed="xy", ini=fakes.BASE_INI.replace("[krap]", xyz))
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value) == REFUSE_POST and th.moves == [] and base.calls == []

def test_move_mode_clearance_axis_x_moves_y_to_the_face():
    ini = fakes.BASE_INI.replace("[krap]", "[krap]\nhoming_clearance: move\nhoming_clearance_axes: x")
    band = box("band", x=(None, 30), y=(90, 110))             # X's home crosses it at Y100
    k, p, th, base = g28_krap([band], (100, 100, 10), ini=ini)
    p.lookup_object("gcode").run_script_from_command("G28 X")
    assert th.moves == [("move", (100.0, 110.0, 10.0))]       # Y homes to its high end: face y_max
    assert len(base.calls) == 1
    assert "KRAP: Y 100.00 -> 110.00 before homing X (red zone 'band')" in p.lookup_object("gcode").info

def test_refuse_mode_fault_at_g28_fails_closed(monkeypatch):
    k, p, th, base = g28_krap([POST], (100, 100, 5))
    monkeypatch.setattr(k, "_home_sweep", lambda *a, **kw: (_ for _ in ()).throw(ValueError("boom")))
    with pytest.raises(p.command_error) as e:
        p.lookup_object("gcode").run_script_from_command("G28 Y")
    assert str(e.value) == ("KRAP: the homing check failed (boom); homing refused. KRAP_SET ENABLE=0"
                            " turns the red zones off")
    assert th.moves == [] and base.calls == []
