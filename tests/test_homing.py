import pytest, fakes, krap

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
    monkeypatch.setattr(k, "_home_sweep", lambda *a: (_ for _ in ()).throw(ValueError("boom")))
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
