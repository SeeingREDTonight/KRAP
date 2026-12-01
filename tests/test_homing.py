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
