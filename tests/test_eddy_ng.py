import fakes, krap

EDDY_INI = fakes.BASE_INI + "\n[probe_eddy_ng btt]\nx_offset: 0\ny_offset: 22.5\n"

def test_probe_eddy_ng_offset_is_read():
    cfg = fakes.make_config(EDDY_INI)
    sec = cfg.getsection("krap")
    m = krap.Machine(sec, sec)
    assert m.offset == (0.0, 22.5)
    assert m.offset_src == "[probe_eddy_ng btt]"
