"""KRAP_FIRST_LAYER: rows around the zones, clear moves, the G-code it writes,
and the purge skipping itself for that file."""
import importlib
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
fl = importlib.import_module("klippy.krap_first_layer")
krap_purge = importlib.import_module("klippy.krap_purge")

INF = float("inf")
BED = (0., 0., 337., 346.)
# two front motor mounts, margin already applied (as KRAP holds them)
ZONES = [(-INF, -INF, 25., 33.), (312., -INF, INF, 33.)]
W = 0.55
ARGS = dict(bed=110, extruder=260, surface="Engineering Plate",
            filament="ABS", speed=80., accel=3000, accel_was=55000)


def _in_zone(x, y, pad):
    return any(z[0] - pad < x < z[2] + pad and z[1] - pad < y < z[3] + pad
               for z in ZONES)


def test_moves_stay_on_the_bed_and_out_of_the_zones():
    moves = fl.layer_moves(BED, ZONES, W)
    prev = None
    for x, y, ext in moves:
        assert BED[0] + W / 2 - 1e-6 <= x <= BED[2] - W / 2 + 1e-6
        assert BED[1] + W / 2 - 1e-6 <= y <= BED[3] - W / 2 + 1e-6
        if prev:
            for i in range(51):
                t = i / 50.
                px = prev[0] + (x - prev[0]) * t
                py = prev[1] + (y - prev[1]) * t
                # a bead keeps half its width clear; travel stays out
                assert not _in_zone(px, py, W / 2 - 1e-6 if ext else 0.)
        prev = (x, y)


def test_covers_the_back_edge_and_the_strip_between_the_zones():
    moves = fl.layer_moves(BED, ZONES, W)
    ys = sorted({round(m[1], 4) for m in moves})
    assert ys[0] < W and ys[-1] > BED[3] - W
    assert all(abs((b - a) - W) < 1e-6 for a, b in zip(ys, ys[1:]))
    strip = [m[0] for m in moves if m[1] < 30 and m[2]]
    assert strip and min(strip) > 25 and max(strip) < 312
    assert moves[0][1] < W                 # starts at the front row
    assert 25 < moves[0][0] < 312          # arriving over its middle


def test_zone_in_the_middle_is_refused():
    with pytest.raises(ValueError):
        fl.layer_moves(BED, ZONES + [(100., 100., 120., 120.)], W)


def test_gcode_order_and_limits():
    moves = fl.layer_moves(BED, ZONES, W)
    g = fl.build_gcode(BED, moves, 0.042, ARGS)
    assert g.index("PRINT_START") \
        < g.index("SET_VELOCITY_LIMIT ACCEL=3000") \
        < g.index("SET_VELOCITY_LIMIT ACCEL=55000") < g.index("PRINT_END")
    assert 'SURFACE="Engineering Plate"' in g
    assert g.count("\nG1 X") == len(moves)
    # no objects: an ADAPTIVE mesh becomes KRAP's full-bed mesh, which
    # scans between the zones (a whole-bed object got only a rectangle)
    assert "EXCLUDE_OBJECT" not in g


def test_first_move_goes_via_krap_center():
    # the print start can leave the toolhead anywhere (after a mesh: X5, by a
    # front zone); a straight line from there to the front row hit a zone
    moves = fl.layer_moves(BED, ZONES, W)
    g = fl.build_gcode(BED, moves, 0.042, ARGS,
                       approach=[(168.5, 60.), moves[0][:2]]).splitlines()
    i = g.index("KRAP_CENTER")
    assert g[i - 1] == "G1 Z2 F600"
    assert g[i + 1].startswith("G1 X168.500 Y60.000")
    assert not any(ln.startswith("G1 X") for ln in g[:i])
    assert g.index("G1 Z0.20 F600") > i + 2       # still up while travelling


@pytest.mark.parametrize("word, ok", [
    ("Engineering Plate", True), ("PLA+", True),
    ('a"b', False), ("PLA\nG28", False), ("x;y", False), ("", False)])
def test_words_that_reach_the_file(word, ok):
    assert bool(fl.WORD.match(word)) == ok


def test_file_name_is_the_one_the_purge_skips():
    assert fl.FIRST_LAYER_FILE == krap_purge.FIRST_LAYER_FILE


class _Stub:
    def __init__(self, filename, room=True):
        ps = type("PS", (), {"filename": filename})()
        self.printer = type("P", (), {"lookup_object":
                                      lambda s, n, d=None: ps})()
        self.planned, self.room, self.front = False, room, None

    def plan(self, gcmd, need_room=True):
        self.planned = True
        if not self.room and not need_room:
            return None
        raise RuntimeError("planned")

    def _park_front(self, gcmd, why):
        self.front = why


class _Gcmd:
    def __init__(self):
        self.said = []

    def respond_info(self, msg):
        self.said.append(msg)


def test_purge_skips_only_for_the_first_layer_file():
    fn = krap_purge.KrapPurge.cmd_PURGE_KRAP
    stub, gcmd = _Stub("krap_first_layer.gcode"), _Gcmd()
    fn(stub, gcmd)
    assert not stub.planned and "skipped" in gcmd.said[0]
    stub = _Stub("benchy.gcode")
    with pytest.raises(RuntimeError):
        fn(stub, _Gcmd())
    assert stub.planned


def test_parking_goes_to_the_front_without_a_purge():
    # PRINT_START calls SMART_PARK too: planning it found no room and
    # cancelled the test print
    fn = krap_purge.KrapPurge.cmd_KRAP_PARKING
    stub = _Stub("krap_first_layer.gcode")
    fn(stub, _Gcmd())
    assert not stub.planned and "first-layer" in stub.front
    stub = _Stub("benchy.gcode", room=False)
    fn(stub, _Gcmd())
    assert stub.planned and "no room" in stub.front
    stub = _Stub("benchy.gcode")             # room: the normal park
    with pytest.raises(RuntimeError):
        fn(stub, _Gcmd())
    assert stub.front is None
