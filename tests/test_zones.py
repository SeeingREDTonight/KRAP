"""The move check, zone parsing, a mesh with KRAP off, the config-time QGL
plan, unreadable data files, the purge's G-code offset shift and its SVG
path parser."""
import copy
import importlib
import json
import os
import sys

import pytest

import fakes
import krap
from fakes import box

# krap_purge imports krap relative to its package: load it as klippy.krap_purge
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
krap_purge = importlib.import_module("klippy.krap_purge")

ZONE = box("tower", x=(None, 19), y=(None, 27))


@pytest.mark.parametrize("start, end, blocked", [
    ((19, 50, 0), (19, 0, 0), False),      # along the face
    ((0, 27, 0), (19, 27, 0), False),      # along the other face
    ((30, 40, 0), (19, 27, 0), False),     # to the corner
    ((30, 10, 0), (5, 40, 0), True),       # diagonal clipping the box
    ((10, 50, 0), (10, 26, 0), True),      # into it
    ((10, 10, 0), (30, 30, 0), False),     # out of it
])
def test_box_blocks(start, end, blocked):
    assert ZONE.blocks(start, end) is blocked


def test_active_hit_rules():
    wiper = box("wiper", x=(100, 140), y=(None, 10), probing="allow")
    k, p = fakes.make_krap(fakes.BASE_INI, zones=[copy.copy(ZONE), wiper])
    assert k._active_hit((10, 50, 0), (10, 20, 0))[0].name == "tower"
    k._probing = 1                          # a KRAP mesh or QGL runs
    assert k._active_hit((120, 50, 0), (120, 5, 0))[0] is None
    k._probing = 0
    assert k._active_hit((120, 50, 0), (120, 5, 0))[0].name == "wiper"
    k.zones["tower"].enabled = False
    assert k._active_hit((10, 50, 0), (10, 20, 0))[0] is None


def zone_ini(extra):
    return fakes.BASE_INI + "\n[krap_redzone front left]\nx_max: 19\n" + extra


def test_zone_name_with_a_space_is_refused():
    cfg = fakes.make_config(zone_ini(""))
    with pytest.raises(fakes.ConfigError, match="without spaces, e.g. front_left"):
        krap.parse_zone(cfg.getsection("krap_redzone front left"))


def test_parse_zone_reads_enforce_and_probing():
    ini = fakes.BASE_INI + ("\n[krap_redzone wiper]\nx_min: 100\nx_max: 140\n"
                            "y_max: 10\nenforce: printing\nprobing: allow\n")
    cfg = fakes.make_config(ini)
    assert krap.parse_zone(cfg.getsection("krap_redzone wiper"))[3:] == (
        "printing", "allow")


QGL = "\n[quad_gantry_level]\npoints: krap\n"
WIPER = "\n[krap_redzone wiper]\nx_min: 100\nx_max: 150\ny_max: 30\n"


def qgl_points(ini):
    k, p = fakes.make_krap(ini)
    return k.applied["quad_gantry_level.points"]


def test_config_qgl_points_pass_over_probing_allow_zones():
    alone = qgl_points(fakes.BASE_INI + QGL)
    assert qgl_points(fakes.BASE_INI + QGL + WIPER) != alone
    assert qgl_points(fakes.BASE_INI + QGL + WIPER + "probing: allow\n") == alone


def test_mesh_with_krap_off_still_avoids_the_zones():
    ini = fakes.BASE_INI.replace("[krap]", "[bed_mesh]\nprobe_count: 5,5\n\n[krap]")
    k, p = fakes.make_krap(ini, zones=[copy.copy(ZONE)])
    gc = p.lookup_object("gcode")
    sent = []
    k.mesh_base = "BASE_MESH"
    gc.register_command("BASE_MESH", lambda g: sent.append(g.get_command_parameters()))
    k.enabled = False
    k._run_mesh_inner(fakes.FakeGCmd(p, {}, "BED_MESH_CALIBRATE"))
    assert len(sent) == 1
    lo = [float(v) for v in sent[0]["MESH_MIN"].split(",")]
    assert lo[0] >= 19 or lo[1] >= 27        # not inside the tower
    assert any("KRAP is off" in m for m in gc.info)


def test_unreadable_data_file_is_set_aside(tmp_path):
    path = str(tmp_path / "krap_qgl.json")
    with open(path, "w") as f:
        f.write("{not json")
    assert krap.KRAP._json_load(path, {}) == {}
    assert not os.path.exists(path) and os.path.exists(path + ".bad")
    with open(path, "w") as f:
        json.dump([1, 2], f)                  # valid, but not a dict
    assert krap.KRAP._json_load(path, {}) == {}
    assert os.path.exists(path + ".bad")
    assert krap.KRAP._json_load(str(tmp_path / "missing.json"), {}) == {}


def test_qgl_holdout_calls_between_before_each_fit():
    calls = []
    krap.qgl_holdout([{"run": r, "pts": [], "a": [], "d": []} for r in range(3)],
                     (0, 300, 0, 300), between=lambda: calls.append(1))
    assert len(calls) == 3


def test_purge_shift_takes_out_the_gcode_offset():
    assert krap_purge._shift_xy("G1 X10 Y20 E1.5 F600", 2, -3) == \
        "G1 X8.000 Y23.000 E1.5 F600"
    assert krap_purge._shift_xy("G1 Z0.2 F600", 2, -3) == "G1 Z0.2 F600"
    assert krap_purge._shift_xy("M83", 2, -3) == "M83"


def test_svg_numbers_after_close_are_an_error_not_a_hang():
    # used to loop forever, freezing Klipper during PURGE_KRAP
    with pytest.raises(ValueError):
        krap_purge._path_strokes("M0 0 L10 0 L10 10 Z 5 5")
    # a new command after Z is fine
    assert len(krap_purge._path_strokes("M0 0 L10 0 L10 10 Z M20 0 L30 0")) == 2
