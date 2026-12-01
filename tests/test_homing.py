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
