# KRAP - Klipper Red-zone Aware Purge: first-layer test
#
# [krap_first_layer] adds _KRAP_FIRST_LAYER, which prints one 0.2 mm layer
# over the whole bed, around the red zones (their margin included). It
# writes a G-code file and prints it, so the print start macro heats and
# meshes as for a real print, and pause/cancel/progress work. KRAP parks at
# the front and skips the purge for this file: the layer covers the bed, so there is nowhere
# to put one. The KRAP_FIRST_LAYER macro in krap.cfg gives Mainsail its
# input fields.
#
# Outside the area the probe can reach, the mesh holds its edge values.
# shortcut: each row must be one stretch (zones touching the bed's sides);
# a zone in the middle of the bed is refused, not routed around.
#
# Copyright (C) 2026 SeeingREDTonight (Red)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import os
import re

from . import krap
from .krap_purge import FIRST_LAYER_FILE

LAYER = 0.2
TRAVEL = 200.   # mm/s
# Words go into the G-code file and the print start line: no quotes,
# newlines or ';'
WORD = re.compile(r"^[A-Za-z0-9 _.+-]{1,40}$")
PRINT_START = ('PRINT_START EXTRUDER={extruder} BED={bed} LAYER={layer}'
               ' FILAMENT="{filament}" MATERIAL="{filament}" EXCLUDE=1'
               ' SURFACE="{surface}"')


def row_span(bed, zones, y, w):
    """(x0, x1) of bead centres for the row at y, or None if it is blocked."""
    lo, hi = bed[0] + w / 2, bed[2] - w / 2
    for zx0, zy0, zx1, zy1 in zones:
        if zy0 < y + w / 2 and zy1 > y - w / 2:      # zone crosses this row
            zx0, zx1 = zx0 - w / 2, zx1 + w / 2
            if zx0 <= lo and zx1 >= hi:
                return None
            if zx0 <= lo:
                lo = max(lo, zx1)
            elif zx1 >= hi:
                hi = min(hi, zx0)
            else:
                raise ValueError("a red zone splits the row at Y%.2f" % y)
    return (lo, hi) if hi - lo > w else None


def layer_moves(bed, zones, w):
    """[(x, y, extrude)] from the front row to the back, serpentine.
    The first travel arrives over the middle of the first row and runs
    along it to the start, so it doesn't cut past a zone beside that row.
    A row change extrudes only when it is a straight step; otherwise it
    travels along the row that holds the corner, which stays clear."""
    rows, y = [], bed[1] + w / 2
    while y <= bed[3] - w / 2 + 1e-9:
        span = row_span(bed, zones, y, w)
        if span:
            rows.append((y, span))
        y += w
    moves, x = [], None
    for y, (x0, x1) in rows:
        if x is None:
            start, end = x0, x1
            moves += [((x0 + x1) / 2, y, False), (start, y, False)]
        else:
            start, end = (x0, x1) if abs(x - x0) <= abs(x - x1) else (x1, x0)
            py = moves[-1][1]
            if abs(start - x) < 1e-6 and abs(py - y) < w + 1e-6:
                moves.append((start, y, True))
            else:
                # corner (x, y) is clear if x is in this row, else (start, py)
                if x0 - 1e-6 <= x <= x1 + 1e-6:
                    moves.append((x, y, False))
                else:
                    moves.append((start, py, False))
                moves.append((start, y, False))
        moves.append((end, y, True))
        x = end
    return moves


def build_gcode(bed, moves, e_per_mm, a, print_start=PRINT_START,
                exclude=True, approach=()):
    """approach: clear waypoints from KRAP_CENTER's spot to moves[0]; the
    file can't know where the print start leaves the toolhead, so it goes
    to that spot first, around the zones."""
    out = ["; KRAP_FIRST_LAYER %s"
           % " ".join("%s=%s" % kv for kv in sorted(a.items()))]
    if exclude:
        out.append(
            "EXCLUDE_OBJECT_DEFINE NAME=first_layer CENTER=%.2f,%.2f"
            " POLYGON=[[%.2f,%.2f],[%.2f,%.2f],[%.2f,%.2f],[%.2f,%.2f]]"
            % ((bed[0] + bed[2]) / 2, (bed[1] + bed[3]) / 2, bed[0], bed[1],
               bed[2], bed[1], bed[2], bed[3], bed[0], bed[3]))
    out += [print_start.format(layer=LAYER, **a),
            "SET_PRINT_STATS_INFO TOTAL_LAYER=1 CURRENT_LAYER=1",
            "G90", "M83",
            "SET_VELOCITY_LIMIT ACCEL=%d" % a["accel"]]
    if exclude:
        out.append("EXCLUDE_OBJECT_START NAME=first_layer")
    out += ["G1 Z2 F600", "KRAP_CENTER"]
    out += ["G1 X%.3f Y%.3f F%d" % (x, y, TRAVEL * 60) for x, y in approach]
    px = py = None
    for x, y, ext in moves:
        if not ext:
            out.append("G1 X%.3f Y%.3f F%d" % (x, y, TRAVEL * 60))
            if px is None:
                out.append("G1 Z%.2f F600" % LAYER)
        else:
            out.append("G1 X%.3f Y%.3f E%.5f F%d" % (
                x, y, math.hypot(x - px, y - py) * e_per_mm, a["speed"] * 60))
        px, py = x, y
    out.append("G1 Z2 F600")
    if exclude:
        out.append("EXCLUDE_OBJECT_END NAME=first_layer")
    out += ["SET_VELOCITY_LIMIT ACCEL=%d" % a["accel_was"], "PRINT_END", ""]
    return "\n".join(out)


class FirstLayer:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.print_start = config.get("print_start", PRINT_START)
        try:
            self.print_start.format(extruder=0, bed=0, layer=0, surface="",
                                    filament="", speed=0, accel=0,
                                    accel_was=0)
        except (KeyError, IndexError, ValueError) as e:
            raise config.error("KRAP: [krap_first_layer] print_start: %s"
                               " (fields: {extruder} {bed} {layer} {surface}"
                               " {filament})" % e)
        ext = config.getsection("extruder")
        self.width = ext.getfloat("nozzle_diameter", note_valid=False) * 1.1
        fil_d = ext.getfloat("filament_diameter", note_valid=False)
        # slicer bead cross-section: rectangle with round ends
        bead = (self.width - LAYER) * LAYER + math.pi * (LAYER / 2) ** 2
        self.e_per_mm = bead / (math.pi * (fil_d / 2) ** 2)
        self.printer.lookup_object("gcode").register_command(
            "_KRAP_FIRST_LAYER", self.cmd_KRAP_FIRST_LAYER,
            desc="Use the KRAP_FIRST_LAYER macro")

    def area(self):
        core = self.printer.lookup_object("krap")
        m = core.machine
        b = m.bed.intersect(m.travel)
        zones = [(z.lo[0], z.lo[1], z.hi[0], z.hi[1])
                 for z in core.zones.values() if z.enabled]
        return (b.x0, b.y0, b.x1, b.y1), zones

    def approach(self, first):
        """Waypoints from KRAP_CENTER's spot to the first move (inclusive)."""
        core = self.printer.lookup_object("krap")
        zones = [z for z in core.zones.values() if z.enabled]
        home = core.planner.centres(core._all_zones())[0]
        if home is None:
            return None
        t = core.machine.travel
        mid = ((t.x0 + t.x1) / 2., (t.y0 + t.y1) / 2.)
        return krap.clear_route(core.planner, zones, home[1], first, mid,
                                extra=True)

    def _word(self, gcmd, name):
        v = gcmd.get(name).strip()
        if not WORD.match(v):
            raise gcmd.error("KRAP_FIRST_LAYER: %s may use letters, digits,"
                             " spaces and _ . + - only" % name)
        return v

    def cmd_KRAP_FIRST_LAYER(self, gcmd):
        th = self.printer.lookup_object("toolhead")
        a = {"bed": gcmd.get_int("BED", minval=0, maxval=150),
             "extruder": gcmd.get_int("EXTRUDER", minval=150, maxval=350),
             "surface": self._word(gcmd, "SURFACE"),
             "filament": self._word(gcmd, "FILAMENT"),
             "speed": gcmd.get_float("SPEED", minval=5., maxval=500.),
             "accel": gcmd.get_int("ACCEL", minval=100, maxval=50000),
             "accel_was": int(th.max_accel)}
        # the attribute: get_status(None) breaks while paused
        state = self.printer.lookup_object("print_stats").state
        if state in ("printing", "paused"):
            raise gcmd.error("KRAP_FIRST_LAYER: a print is already %s" % state)
        bed, zones = self.area()
        try:
            moves = layer_moves(bed, zones, self.width)
        except ValueError as e:
            raise gcmd.error("KRAP_FIRST_LAYER: %s" % e)
        approach = self.approach(moves[0][:2])
        if approach is None:
            raise gcmd.error("KRAP_FIRST_LAYER: no clear route from the bed"
                             " centre to the first row")
        exclude = self.printer.lookup_object("exclude_object", None) is not None
        sd = self.printer.lookup_object("virtual_sdcard")
        with open(os.path.join(sd.sdcard_dirname, FIRST_LAYER_FILE), "w") as f:
            f.write(build_gcode(bed, moves, self.e_per_mm, a,
                                self.print_start, exclude, approach))
        length = sum(math.hypot(b[0] - p[0], b[1] - p[1])
                     for p, b in zip(moves, moves[1:]) if b[2])
        gcmd.respond_info(
            "KRAP_FIRST_LAYER: X%.1f-%.1f Y%.1f-%.1f around %d red zones,"
            " %.1f m of filament, about %.0f min after the print start"
            " (%.0f mm/s, accel %d)"
            % (bed[0], bed[2], bed[1], bed[3], len(zones),
               length * self.e_per_mm / 1000., length / a["speed"] / 60.,
               a["speed"], a["accel"]))
        self.printer.lookup_object("gcode").run_script_from_command(
            "SDCARD_PRINT_FILE FILENAME=%s" % FIRST_LAYER_FILE)


def load_config(config):
    return FirstLayer(config)
