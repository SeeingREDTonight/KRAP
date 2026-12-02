import fakes, krap

def test_make_krap_with_no_zones_loads():
    k, p = fakes.make_krap(fakes.BASE_INI)
    assert k.zones == {}
    kin = p.lookup_object("toolhead").get_kinematics()
    assert getattr(kin.check_move, "_krap_wrapped", False)      # KRAP wrapped it at connect

def test_simulate_home_drip_and_retract_order():
    k, p = fakes.make_krap(fakes.BASE_INI)
    th = p.lookup_object("toolhead"); rail = th.get_kinematics().rails[0]
    fakes.simulate_home(p, rail)
    assert [m[0] for m in th.moves] == ["drip", "move", "drip"]
    assert th.position[0] == 0.0

def test_simulate_home_positive_dir_y_rail():
    k, p = fakes.make_krap(fakes.BASE_INI)
    th = p.lookup_object("toolhead"); rail = th.get_kinematics().rails[1]
    fakes.simulate_home(p, rail)
    assert th.moves == [("drip", (0.0, 250.0, 0.0)), ("move", (0.0, 240.0, 0.0)),
                        ("drip", (0.0, 250.0, 0.0))]
    assert th.position[1] == 250.0

def test_simulate_home_kalico_rail_ends_at_retract_point():
    rails = fakes.default_rails(kalico=True)
    k, p = fakes.make_krap(fakes.BASE_INI, rails=rails)
    th = p.lookup_object("toolhead")
    fakes.simulate_home(p, rails[0])
    assert [m[0] for m in th.moves] == ["drip", "move", "drip", "move"]
    assert th.position[0] == 60.0

def test_run_script_parses_bare_and_valued_params():
    p = fakes.FakePrinter(); g = p.lookup_object("gcode"); seen = []
    g.register_command("G28", lambda gc: seen.append(gc.get_command_parameters()))
    g.run_script_from_command("G28 Y0\nG28 Y\nG28 A=B")
    assert seen == [{"Y": "0"}, {"Y": ""}, {"A": "B"}]

def test_unknown_command_replies_and_does_not_raise():
    p = fakes.FakePrinter(); g = p.lookup_object("gcode")
    g.run_script_from_command("NOPE X=1")
    assert g.info == ['Unknown command:"NOPE"']

def test_unregister_keeps_help_and_duplicate_raises_config_error():
    import pytest
    p = fakes.FakePrinter(); g = p.lookup_object("gcode")
    f = lambda gc: None
    g.register_command("FOO", f, desc="help")
    assert g.register_command("FOO", None) is f
    assert g.gcode_help["FOO"] == "help"
    g.register_command("FOO", f)
    with pytest.raises(p.config_error):
        g.register_command("FOO", f)
