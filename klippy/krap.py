# KRAP - Klipper Red-zone Aware Purge
#
# Red zones (keep-out zones): every kinematic move the toolhead accepts,
# except the passes of an X/Y home, is checked against the configured
# [krap_redzone] boxes, and a move whose path would enter one is refused
# before it is queued. X/Y homes are checked on their own: at G28, before
# anything moves, and at homing:home_rails_begin, inside the home.
#
# Planner: from the config (stepper travel, bed limits, probe offset, scan
# settings and red zones) it works out
#   - QGL points and bed mesh limits that respect the red zones. A value of
#     "krap" in [quad_gantry_level] points or [bed_mesh] mesh_min / mesh_max
#     is replaced with them while the config loads. [include krap.cfg] must
#     come above those sections (and above the probe section).
#   - KRAP_MESH: the largest mesh whose whole scan path stays clear of the
#     red zones (full bed, or ADAPTIVE=1 around the printed objects)
#
# Works on mainline Klipper and Kalico: it uses the config wrapper,
# printer.lookup_object(), object get_status(), the toolhead's kinematics
# object and Move.move_error(), toolhead.drip_move() and the homing events,
# gcode.register_command() to wrap G28 (or the command a G28 macro
# renamed), the toolhead's get_position(), manual_move() and wait_moves(),
# the kinematics rails' get_homing_info(), get_range() and get_name(), and
# the attributes of [homing_override] (in_script, axes) and [gcode_macro]
# (alias, rename_existing), and imports nothing from klippy itself.
#
# Copyright (C) 2026 SeeingREDTonight (Red)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import contextlib
import logging
import math
import re
import sys
import time
import os

AXES = "xyz"
INF = float("inf")
EDGE_PAD = 0.05  # mm kept between planned edges and zone faces (rounding)
PLACEHOLDER = "krap"
PROBE_SECTIONS = ("beacon", "probe", "bltouch", "smart_effector",
                  "probe_eddy_current", "probe_eddy_ng", "cartographer",
                  "scanner",
                  "load_cell_probe")
QGL_NAMES = ("front left", "rear left", "rear right", "front right")
DECLINE_NOTICE = ("KRAP: bed_mesh won't rapid-scan with %s here, so KRAP"
                  " meshes around the zones without it.")
DECLINE_EDDY_TIP = (" On mainline Klipper, eddy-ng's install.sh patches"
                    " bed_mesh.py to allow it.")


def rapid_scan_probe_ok(name):
    """True if KRAP may take over a rapid scan with this probe: mainline's
    own eddy probe, or any eddy probe (eddy-ng)."""
    return name.startswith("probe_eddy_current") or "eddy" in name


# ---- red zone geometry ---------------------------------------------------
def parse_zone(config):
    """(name, lo, hi, enforce, probing) from a [krap_redzone <name>]
    section."""
    parts = config.get_name().split(None, 1)
    if len(parts) != 2 or not parts[1].strip():
        raise config.error(
            "KRAP: use [krap_redzone <name>], e.g. [krap_redzone front_left]")
    name = parts[1].strip()
    if len(name.split()) > 1:
        # G-code splits ZONE=front left at the space: KRAP_SET couldn't reach it
        raise config.error("KRAP: red zone '%s': use a name without spaces,"
                           " e.g. %s" % (name, "_".join(name.split())))
    lo, hi, any_bound = [], [], False
    for a in AXES:
        vmin = config.getfloat(a + "_min", None)
        vmax = config.getfloat(a + "_max", None)
        any_bound |= vmin is not None or vmax is not None
        vmin = -INF if vmin is None else vmin
        vmax = INF if vmax is None else vmax
        if vmin >= vmax:
            raise config.error("KRAP: red zone '%s' has %s_min >= %s_max"
                               % (name, a, a))
        lo.append(vmin)
        hi.append(vmax)
    if not any_bound:
        raise config.error("KRAP: red zone '%s' has no bounds and would"
                           " block the whole machine" % name)
    enforce = config.getchoice(
        "enforce", {"always": "always", "printing": "printing"}, "always")
    probing = config.getchoice(
        "probing", {"avoid": "avoid", "allow": "allow"}, "avoid")
    return name, tuple(lo), tuple(hi), enforce, probing


class Box:
    """Open axis-aligned box: its faces are the last allowed positions."""

    def __init__(self, name, lo, hi, enabled=True, enforce="always",
                 probing="avoid"):
        self.name = name
        self.cfg_lo, self.cfg_hi = tuple(lo), tuple(hi)
        self.lo, self.hi = self.cfg_lo, self.cfg_hi
        self.enabled = enabled
        # "always", or "printing": only while a print is actively running
        # (not standby or paused), e.g. a nozzle wiper
        self.enforce = enforce
        # "avoid": mesh and QGL plan around it. "allow": they ignore it and
        # it doesn't block moves while KRAP runs a mesh or QGL (a low wiper
        # the probe can pass over)
        self.probing = probing

    def apply_margin(self, margin):
        self.lo = tuple(v - margin for v in self.cfg_lo)
        self.hi = tuple(v + margin for v in self.cfg_hi)

    def contains(self, p, naxes=3):
        return all(self.lo[i] < p[i] < self.hi[i] for i in range(naxes))

    def blocks(self, start, end, naxes=3):
        """True if the straight path start->end goes into the box.

        A move that starts inside the box and ends outside it is allowed:
        the box is convex, so that path only leaves. That way the toolhead
        can always be driven out of a zone it ended up in.
        naxes=2 ignores Z (used by the planner, which is conservative).
        """
        if self.contains(start, naxes):
            return self.contains(end, naxes)
        # Liang-Barsky clip of the segment against the open box.
        t0, t1 = 0.0, 1.0
        for i in range(naxes):
            p, d = start[i], end[i] - start[i]
            lo, hi = self.lo[i], self.hi[i]
            if d == 0.0:
                if p <= lo or p >= hi:
                    return False
                continue
            ta, tb = (lo - p) / d, (hi - p) / d
            if ta > tb:
                ta, tb = tb, ta
            if ta > t0:
                t0 = ta
            if tb < t1:
                t1 = tb
            if t0 >= t1:
                return False
        return True

    def describe(self):
        def fmt(v):
            return "-" if v in (INF, -INF) else "%.2f" % v
        return " ".join("%s[%s..%s]" % (a.upper(), fmt(self.lo[i]),
                                         fmt(self.hi[i]))
                        for i, a in enumerate(AXES)
                        if (self.lo[i], self.hi[i]) != (-INF, INF))

    def get_status(self, eventtime=None):
        st = {"enabled": self.enabled, "enforce": self.enforce,
              "probing": self.probing}
        for i, a in enumerate(AXES):
            # None instead of inf so Moonraker can JSON-encode it
            st[a + "_min"] = None if self.lo[i] == -INF else self.lo[i]
            st[a + "_max"] = None if self.hi[i] == INF else self.hi[i]
        return st


def find_hit(zones, start, end, naxes=3):
    for zone in zones:
        if zone.enabled and zone.blocks(start, end, naxes):
            return zone
    return None


def limited_axes(zone):
    """The axes a zone limits, as "xyz" letters: those with a configured
    bound (before margin), counted as KRAP._homed counts them."""
    return "".join(a for i, a in enumerate(AXES)
                   if zone.cfg_lo[i] != -INF or zone.cfg_hi[i] != INF)


def sweep_hit(zones, axis, a_start, a_end, pos, use_z, far_limit=None,
              lift_z=None):
    """The first zone a homing sweep along `axis` (0 or 1) from a_start to
    a_end crosses; the other coordinates come from pos = (x, y, z). Judged
    in 3D when use_z, else in X/Y. far_limit is the travel-limit start,
    given only when the axis is unhomed: a zone face at or beyond it is
    treated as open, since the real start is somewhere short of it.
    Without use_z, lift_z (the nozzle is at least that high) judges in 3D
    at lift_z with every zone reaching down: only a top above it blocks."""
    lifted = not use_z and lift_z is not None
    naxes = 3 if use_z or lifted else 2
    start, end = list(pos[:3]), list(pos[:3])
    if lifted:
        start[2] = end[2] = lift_z
    start[axis], end[axis] = a_start, a_end
    for z in zones:
        lo, hi = list(z.lo), list(z.hi)
        if lifted:
            lo[2] = -INF
        if far_limit is not None:
            if a_start <= a_end and lo[axis] <= far_limit:
                lo[axis] = -INF
            elif a_start > a_end and hi[axis] >= far_limit:
                hi[axis] = INF
        # z.lo/z.hi already include the margin; Box() takes them as is
        if Box(z.name, lo, hi).blocks(start, end, naxes):
            return z
    return None


def fmt_range(zone, axis):
    """A zone's range on one axis for a message, e.g. X60.00..150.00."""
    def fmt(v):
        return "-" if v in (INF, -INF) else "%.2f" % v
    return "%s%s..%s" % (AXES[axis].upper(), fmt(zone.lo[axis]),
                         fmt(zone.hi[axis]))


# A home refused at G28 or by the backstop inside the home (homing A, at
# B's position): A, B, B position, zone, zone's B range, B, A lowercase
REFUSE_G28 = ("KRAP: homing %s at %s%.2f would cross red zone '%s' (%s);"
              " move %s out of that range first, or set homing_clearance:"
              " move with homing_clearance_axes: %s")
REFUSE_BACKSTOP = REFUSE_G28 + (" (the home was stopped, so the motors are"
                                " off; home again)")
# The same for a zone with no bound on B, which moving B can't clear: A,
# zone, its bounded ranges (e.g. X100.00..140.00 Z-..8.00), B
REFUSE_SPAN_G28 = ("KRAP: homing %s would cross red zone '%s' (%s), which"
                   " spans all of %s")
REFUSE_SPAN_BACKSTOP = REFUSE_SPAN_G28 + (" (the home was stopped, so the"
                                          " motors are off; home again)")
# Anything but a command_error inside the homing check: refuse (fail safe)
FAULT = ("KRAP: the homing check failed (%s); homing refused. KRAP_SET"
         " ENABLE=0 turns the red zones off")
# homing_clearance: move, for a home of the clearance axis A with B the
# other of X/Y. MOVED: B, from, to, A, zone
MOVED = "KRAP: %s %.2f -> %.2f before homing %s (red zone '%s')"
# B, target, A, A position, blocking zone, A
MOVE_BLOCKED = ("KRAP: moving %s to %.2f at %s%.2f would cross red zone"
                " '%s'; move %s out of that range first")
# A, B, zone, B
A_UNKNOWN = ("KRAP: %s is not homed, so moving %s could cross red zone '%s';"
             " move %s by hand")
# B, zone, A, B
Z_UNKNOWN = ("KRAP: Z is not homed, so %s can't be moved clear of red zone"
             " '%s' before homing %s; home Z, or move %s by hand")
# B, A, B
B_UNKNOWN = ("KRAP: home %s first; homing %s with %s unknown could cross a"
             " red zone")
# B, B, predicted, A, zone, zone's B range, B, face target, A
COLD_BLOCKED = ("KRAP: %s ends its home at %s%.2f, and homing %s from there"
                " would cross red zone '%s' (%s); home %s, move it to %.2f,"
                " then home %s, or check the zone's bounds and [krap] margin")
# B, B, predicted, zone, zone's B range
POST_HOME_INSIDE = ("KRAP: %s ends its home at %s%.2f, inside red zone '%s'"
                    " (%s); check the zone's bounds and [krap] margin")
# The same two with Z homed and a zone with a top (z_max): the hit was at
# the current Z, below that top, so lifting Z clears it and the bounds can
# be right. Used only when the top is within Z's travel. B, B, predicted, A,
# zone, zone's B range, B, face target, A, top (margin included)
COLD_BLOCKED_LOW = ("KRAP: %s ends its home at %s%.2f, and homing %s from"
                    " there would cross red zone '%s' (%s); home %s, move it"
                    " to %.2f, then home %s, or lift Z to Z%.2f or higher"
                    " first")
# B, B, predicted, zone, zone's B range, top (margin included)
POST_HOME_INSIDE_LOW = ("KRAP: %s ends its home at %s%.2f, inside red zone"
                        " '%s' (%s); lift Z to Z%.2f or higher first")
HOMING_CLEARANCE_SPEED = 100.   # mm/s, B's move (sunny's guard: F6000)
HOMING_Z_HOP_SPEED = 15.        # mm/s, [safe_z_home]'s default z_hop_speed


def refuse_text(template, axis, pos, zone):
    """REFUSE_G28 or REFUSE_BACKSTOP for a home of axis (0 or 1) at pos;
    REFUSE_SPAN_* instead when the zone has no bound on the other axis."""
    b = 1 - axis
    if zone.lo[b] == -INF and zone.hi[b] == INF:
        span = (REFUSE_SPAN_BACKSTOP if template == REFUSE_BACKSTOP
                else REFUSE_SPAN_G28)
        ranges = " ".join(fmt_range(zone, i) for i in range(3)
                          if (zone.lo[i], zone.hi[i]) != (-INF, INF))
        return span % (AXES[axis].upper(), zone.name, ranges,
                       AXES[b].upper())
    return template % (AXES[axis].upper(), AXES[b].upper(), pos[b],
                       zone.name, fmt_range(zone, b), AXES[b].upper(),
                       AXES[axis])


def g28_axes(gcmd):
    """The axes a G28 homes, as a subset of "xyz": each one whose parameter
    is present, with or without a value (G28 Y0 homes Y, as in Klipper),
    or all three when none is."""
    axes = "".join(a for a in AXES if gcmd.get(a.upper(), None) is not None)
    return axes or AXES


def g28_plan(axes, homed, home_y_first):
    """[(A, B, kind)] for the X/Y axes a G28 of `axes` homes, in homing
    order: X then Y, or Y then X with home_y_before_x ([safe_z_home], or
    [beacon] when Beacon homes). B is the other of X/Y, and kind says what
    is known of it at A's home: "earlier" (B homes before A in this G28),
    "known" (B was homed before the G28 and doesn't home before A) or
    "unknown"."""
    plan, done = [], ""
    for a in ((1, 0) if home_y_first else (0, 1)):
        if AXES[a] not in axes:
            continue
        b = 1 - a
        if AXES[b] in done:
            kind = "earlier"
        elif AXES[b] in homed:
            kind = "known"
        else:
            kind = "unknown"
        plan.append((a, b, kind))
        done += AXES[a]
    return plan


# ---- planner geometry ----------------------------------------------------
# what a mesh scan prints as it goes (Beacon, bed_mesh, rapid scans): the
# scan tests keep these out of the console
SCAN_CHATTER = re.compile(
    r"Sampled \d+ total points|Samples binned in|Encountered \d+ invalid"
    r"|Mesh calibration complete|Mesh Bed Leveling Complete"
    r"|Bed Mesh state has been saved|for the current session"
    r"|SAVE_CONFIG command will|update the printer config"
    r"|Generating new points|probe at .* is z=|^\s*Probe made"
    r"|^\s*(x|y)?\s*-?\d+(\.\d+)?(\s+-?\d+(\.\d+)?)*\s*$", re.I)


class _Ctx(object):
    """A bag of named values passed between the steps of a test."""
    def __init__(self, **kw):
        self.__dict__.update(kw)


class Rect:
    def __init__(self, x0, y0, x1, y1):
        self.x0, self.y0, self.x1, self.y1 = x0, y0, x1, y1

    def valid(self, min_size=0.0):
        return self.x1 - self.x0 > min_size and self.y1 - self.y0 > min_size

    def area(self):
        return (self.x1 - self.x0) * (self.y1 - self.y0)

    def overlaps(self, o):
        # self closed, o open: touching faces is fine
        return (self.x0 < o.x1 and self.x1 > o.x0
                and self.y0 < o.y1 and self.y1 > o.y0)

    def intersect(self, o):
        return Rect(max(self.x0, o.x0), max(self.y0, o.y0),
                    min(self.x1, o.x1), min(self.y1, o.y1))

    def as_list(self):
        return [round(v, 3) for v in (self.x0, self.y0, self.x1, self.y1)]

    def fmt(self):
        return "%.2f,%.2f -> %.2f,%.2f" % (self.x0, self.y0, self.x1, self.y1)


def largest_clear_rect(region, obstacles, min_size=1.0):
    """Biggest axis-aligned rectangle inside region touching no obstacle.

    With axis-aligned obstacles the optimum always has its edges on the
    region's edges or on obstacle faces, so trying every combination of
    those is exact. Fine for a handful of zones.
    """
    xs, ys = {region.x0, region.x1}, {region.y0, region.y1}
    for o in obstacles:
        for v in (o.x0, o.x1):
            if region.x0 < v < region.x1:
                xs.add(v)
        for v in (o.y0, o.y1):
            if region.y0 < v < region.y1:
                ys.add(v)
    xs, ys = sorted(xs), sorted(ys)
    best = None
    for i, x0 in enumerate(xs):
        for x1 in xs[i + 1:]:
            for j, y0 in enumerate(ys):
                for y1 in ys[j + 1:]:
                    r = Rect(x0, y0, x1, y1)
                    if not r.valid(min_size):
                        continue
                    if best is not None and r.area() <= best.area():
                        continue
                    if any(r.overlaps(o) for o in obstacles):
                        continue
                    best = r
    return best


class Machine:
    """Everything the planner needs, read from the config at load time."""

    def __init__(self, config, krap_cfg):
        travel = []
        for axis in ("x", "y"):
            sect = "stepper_" + axis
            if not config.has_section(sect):
                raise config.error(
                    "KRAP: no [%s] section; the planner supports cartesian"
                    " and corexy style printers" % sect)
            sc = config.getsection(sect)
            travel.append((sc.getfloat("position_min", 0., note_valid=False),
                           sc.getfloat("position_max", note_valid=False)))
        self.travel = Rect(travel[0][0], travel[1][0],
                           travel[0][1], travel[1][1])
        # Z travel, for exporting zones as solids (open-ended heights)
        self.z_travel = (0.0, 250.0)
        if config.has_section("stepper_z"):
            sz = config.getsection("stepper_z")
            self.z_travel = (max(0.0, sz.getfloat("position_min", 0.,
                                                  note_valid=False)),
                             sz.getfloat("position_max", 250.,
                                         note_valid=False))
        bmin = krap_cfg.getfloatlist("bed_min", None, count=2)
        bmax = krap_cfg.getfloatlist("bed_max", None, count=2)
        self.bed_defined = bool(bmin or bmax)
        bmin = bmin or (self.travel.x0, self.travel.y0)
        bmax = bmax or (self.travel.x1, self.travel.y1)
        self.bed = Rect(bmin[0], bmin[1], bmax[0], bmax[1])
        self.inset = krap_cfg.getfloat("probe_inset", 5.0, minval=0.0)
        # probe offset
        off = krap_cfg.getfloatlist("probe_offset", None, count=2)
        if off is not None:
            self.offset, self.offset_src = tuple(off), "[krap] probe_offset"
        else:
            self.offset, self.offset_src = self._find_probe(config)
        # scan direction / overscan
        beacon = (config.getsection("beacon")
                  if config.has_section("beacon") else None)
        d = krap_cfg.get("mesh_direction", None)
        if d is None and beacon is not None:
            d = beacon.get("mesh_main_direction", "x", note_valid=False)
        self.direction = (d or "x").lower().strip()
        if self.direction not in ("x", "y"):
            raise config.error("KRAP: mesh_direction must be x or y")
        ovs = krap_cfg.getfloat("mesh_overscan", None, minval=0.)
        if ovs is not None:
            self.overscan, self.scan_src = ovs, "[krap] mesh_overscan"
        elif beacon is not None:
            ovs = beacon.getfloat("mesh_overscan", -1., note_valid=False)
            if ovs >= 0.:
                self.overscan, self.scan_src = ovs, "[beacon] mesh_overscan"
            else:
                # Beacon picks its own overscan when negative; assume a
                # generous value rather than copy its formula.
                self.overscan = 10.
                self.scan_src = "assumed (Beacon auto overscan)"
        elif config.has_section("bed_mesh"):
            self.overscan = config.getsection("bed_mesh").getfloat(
                "scan_overshoot", 0., note_valid=False)
            self.scan_src = "[bed_mesh] scan_overshoot"
        else:
            self.overscan, self.scan_src = 0., "none"

    @staticmethod
    def _find_probe(config):
        for sc in config.get_prefix_sections(""):
            name = sc.get_name()
            if name.split()[0] not in PROBE_SECTIONS:
                continue
            fc = config.fileconfig
            if not (fc.has_option(name, "x_offset")
                    or fc.has_option(name, "y_offset")):
                continue
            return ((sc.getfloat("x_offset", 0., note_valid=False),
                     sc.getfloat("y_offset", 0., note_valid=False)),
                    "[%s]" % name)
        return (0., 0.), "none found (0,0)"


class Planner:
    def __init__(self, machine):
        self.m = machine

    def probe_reach(self):
        """Area the probe can measure: on the bed (inset) and reachable."""
        m, (xo, yo), i = self.m, self.m.offset, self.m.inset
        return Rect(max(m.bed.x0 + i, m.travel.x0 + xo),
                    max(m.bed.y0 + i, m.travel.y0 + yo),
                    min(m.bed.x1 - i, m.travel.x1 + xo),
                    min(m.bed.y1 - i, m.travel.y1 + yo))

    def safe_point(self, zones, target, probe_on_bed=True, also=None):
        """target (nozzle X, Y) if it's safe, else the nearest safe point:
        nozzle inside travel and outside every zone, (probe_on_bed) the
        probe over the bed so it can home there, and also(x, y) if given.
        None if nowhere fits."""
        reach = self.probe_reach()
        xo, yo = self.m.offset

        def ok(x, y):
            if not self.nozzle_ok(zones, (x, y)):
                return False
            if also is not None and not also(x, y):
                return False
            if probe_on_bed:
                px, py = x + xo, y + yo
                return reach.x0 <= px <= reach.x1 and reach.y0 <= py <= reach.y1
            return True
        if ok(*target):
            return target
        # nearest safe point; among equally near ones, the one closest to
        # the middle of travel (so it doesn't drift sideways)
        t = self.m.travel
        mid = ((t.x0 + t.x1) / 2., (t.y0 + t.y1) / 2.)
        # a ring closer than the faces of a zone the target sits in lies
        # wholly inside that zone: start past those rings (same answer,
        # far fewer checks)
        skip = 0.
        for z in zones:
            if z.enabled and z.contains(target, 2):
                skip = max(skip, min(target[0] - z.lo[0], z.hi[0] - target[0],
                                     target[1] - z.lo[1], z.hi[1] - target[1]))
        first = max(1, int(math.ceil(skip / 0.5 - 1e-9)))
        for k in range(first, 800):
            r = 0.5 * k
            found = []
            for j in range(180):
                a = math.radians(2 * j)
                x, y = target[0] + r * math.cos(a), target[1] + r * math.sin(a)
                if ok(x, y):
                    found.append((math.hypot(x - mid[0], y - mid[1]), x, y))
            if found:
                _d, x, y = min(found)
                return (round(x, 2), round(y, 2))
        return None

    def home_point(self, zones):
        """Z homing: (probe spot, nozzle spot), or None. The probe spot is
        where Z gets measured, on the bed centre if it can be: what
        [beacon] home_xy_position and [bed_mesh] zero_reference_position
        mean. The nozzle spot is the probe spot less the probe offset: what
        [safe_z_home] home_xy_position means, and where Beacon puts the
        nozzle for proximity homing. With a Beacon the nozzle must also be
        safe over the probe spot itself, where contact homing puts it."""
        m = self.m
        xo, yo = m.offset
        bed_c = ((m.bed.x0 + m.bed.x1) / 2., (m.bed.y0 + m.bed.y1) / 2.)
        beacon = "beacon" in (getattr(m, "offset_src", "") or "")

        def over_spot(x, y):
            return self.nozzle_ok(zones, (x + xo, y + yo))
        n = self.safe_point(zones, (round(bed_c[0] - xo, 2),
                                    round(bed_c[1] - yo, 2)), True,
                            over_spot if beacon else None)
        if n is None:
            return None
        return (round(n[0] + xo, 2), round(n[1] + yo, 2)), n

    def centres(self, zones):
        """(Z home, resonance point): home_point() and the travel centre
        for resonance testing, each moved to the nearest safe spot if
        needed."""
        m = self.m
        trav_c = ((m.travel.x0 + m.travel.x1) / 2.,
                  (m.travel.y0 + m.travel.y1) / 2.)
        return (self.home_point(zones),
                self.safe_point(zones, trav_c, False))

    def mesh_obstacles(self, zones):
        """Red zones moved into probe coordinates and grown by overscan.

        A mesh rectangle is safe if it overlaps none of these: the scan path
        is the rectangle shifted by -offset and stretched by the overscan
        along the scan direction. Zones are treated as full height.
        """
        (xo, yo), ovs = self.m.offset, self.m.overscan
        ox = ovs if self.m.direction == "x" else 0.
        oy = ovs if self.m.direction == "y" else 0.
        p = EDGE_PAD
        return [Rect(z.lo[0] + xo - ox - p, z.lo[1] + yo - oy - p,
                     z.hi[0] + xo + ox + p, z.hi[1] + yo + oy + p)
                for z in zones if z.enabled]

    def plan_mesh(self, zones, area=None):
        reach = self.probe_reach()
        region = reach if area is None else reach.intersect(area)
        if not region.valid(1.0):
            return None, region
        return largest_clear_rect(region, self.mesh_obstacles(zones)), region

    def nozzle_ok(self, zones, n):
        t = self.m.travel
        if not (t.x0 <= n[0] <= t.x1 and t.y0 <= n[1] <= t.y1):
            return False
        return not any(z.enabled and z.contains(n, 2) for z in zones)

    def plan_qgl(self, zones):
        """Four nozzle points (FL, RL, RR, FR) as a rectangle, as wide as
        possible, with the probe on the bed, no point in a red zone and no
        straight move between them crossing one."""
        reach = self.probe_reach()
        xo, yo = self.m.offset
        nz = Rect(reach.x0 - xo, reach.y0 - yo, reach.x1 - xo, reach.y1 - yo)
        p = EDGE_PAD
        cx, cy = {nz.x0, nz.x1}, {nz.y0, nz.y1}
        for z in zones:
            if not z.enabled:
                continue
            for v in (z.lo[0] - p, z.hi[0] + p):
                if nz.x0 < v < nz.x1:
                    cx.add(v)
            for v in (z.lo[1] - p, z.hi[1] + p):
                if nz.y0 < v < nz.y1:
                    cy.add(v)
        cx, cy = sorted(cx), sorted(cy)
        best = None
        for i, x0 in enumerate(cx):
            for x1 in cx[i + 1:]:
                for j, y0 in enumerate(cy):
                    for y1 in cy[j + 1:]:
                        r = Rect(x0, y0, x1, y1)
                        if best is not None and r.area() <= best.area():
                            continue
                        pts = [(x0, y0), (x0, y1), (x1, y1), (x1, y0)]
                        if not all(self.nozzle_ok(zones, q) for q in pts):
                            continue
                        if any(find_hit(zones, pts[k], pts[(k + 1) % 4], 2)
                               for k in range(4)):
                            continue
                        best = r
        if best is None:
            return None
        return [(best.x0, best.y0), (best.x0, best.y1),
                (best.x1, best.y1), (best.x1, best.y0)]


class Grid:
    """Shared mesh grid: every scan's points land on these lines."""

    def __init__(self, rect, nx, ny):
        # Klipper's bed_mesh truncates point spacing to 0.01 mm; use the
        # same spacing so scans from Klipper and Beacon land on these points
        import math
        sx = math.floor((rect.x1 - rect.x0) / (nx - 1) * 100. + 1e-6) / 100.
        sy = math.floor((rect.y1 - rect.y0) / (ny - 1) * 100. + 1e-6) / 100.
        self.nx, self.ny, self.step = nx, ny, (sx, sy)
        self.xs = [rect.x0 + i * sx for i in range(nx)]
        self.ys = [rect.y0 + j * sy for j in range(ny)]
        self.rect = Rect(rect.x0, rect.y0, self.xs[-1], self.ys[-1])

    # far edge nudged up so Klipper's truncated spacing comes out exact
    PAD = 0.004

    def mesh_args(self, r):
        return "MESH_MIN=%.4f,%.4f MESH_MAX=%.4f,%.4f" % (
            r.x0, r.y0, r.x1 + self.PAD, r.y1 + self.PAD)

    def rect_of(self, ix):
        i0, i1, j0, j1 = ix
        return Rect(self.xs[i0], self.ys[j0], self.xs[i1], self.ys[j1])


def _edge_candidates(vals, lows, highs):
    """Grid indices a scan edge can sit on: the ends, and the last/first
    grid line before/after each obstacle face."""
    n = len(vals)
    out = {0, n - 1}
    for v in lows:
        k = [i for i in range(n) if vals[i] <= v]
        if k:
            out.add(k[-1])
    for v in highs:
        k = [i for i in range(n) if vals[i] >= v]
        if k:
            out.add(k[0])
    return sorted(out)


def plan_cover(grid, obstacles, max_scans=4, min_points=3):
    """Greedy set of grid-aligned scan rectangles (index ranges) whose scan
    paths are clear, covering as many grid points as possible. Later scans
    are grown by one line into earlier ones when clear, so the stitch has a
    shared row or column to level against."""
    nx, ny = grid.nx, grid.ny
    cx = _edge_candidates(grid.xs, [o.x0 for o in obstacles],
                          [o.x1 for o in obstacles])
    cy = _edge_candidates(grid.ys, [o.y0 for o in obstacles],
                          [o.y1 for o in obstacles])

    def clear(ix):
        r = grid.rect_of(ix)
        return not any(r.overlaps(o) for o in obstacles)

    covered = [[False] * nx for _ in range(ny)]
    scans = []
    for _ in range(max_scans):
        # prefix sums of still-uncovered points
        ps = [[0] * (nx + 1) for _ in range(ny + 1)]
        for j in range(ny):
            row = 0
            for i in range(nx):
                row += 0 if covered[j][i] else 1
                ps[j + 1][i + 1] = ps[j][i + 1] + row

        def gain(i0, i1, j0, j1):
            return (ps[j1 + 1][i1 + 1] - ps[j0][i1 + 1]
                    - ps[j1 + 1][i0] + ps[j0][i0])
        best = None
        for a, i0 in enumerate(cx):
            for i1 in cx[a + 1:]:
                if i1 - i0 + 1 < min_points:
                    continue
                for b, j0 in enumerate(cy):
                    for j1 in cy[b + 1:]:
                        if j1 - j0 + 1 < min_points:
                            continue
                        g = gain(i0, i1, j0, j1)
                        if best is not None and g <= best[0]:
                            continue
                        if clear((i0, i1, j0, j1)):
                            best = (g, [i0, i1, j0, j1])
        if best is None or best[0] < min_points * min_points:
            break
        ix = best[1]
        if scans:
            # one shared line with what's already covered, where clear
            for k, step in ((0, -1), (1, 1), (2, -1), (3, 1)):
                trial = list(ix)
                trial[k] += step
                lim = nx - 1 if k < 2 else ny - 1
                if not 0 <= trial[k] <= lim or not clear(tuple(trial)):
                    continue
                if k < 2:
                    line = [(trial[k], j) for j in range(ix[2], ix[3] + 1)]
                else:
                    line = [(i, trial[k]) for i in range(ix[0], ix[1] + 1)]
                if any(covered[j][i] for i, j in line):
                    ix = trial
        scans.append(tuple(ix))
        for j in range(ix[2], ix[3] + 1):
            for i in range(ix[0], ix[1] + 1):
                covered[j][i] = True
    return scans, covered


def write_file(path, body):
    """Write through a temporary file and rename it into place, so nothing
    ever reads half a file. body: text or bytes."""
    with open(path + ".tmp", "wb" if isinstance(body, bytes) else "w") as f:
        f.write(body)
    os.replace(path + ".tmp", path)


def clear_route(planner, zones, start, target, mid, extra=False):
    """The first clear XY route from start to target, as waypoints after
    start, or None: straight, an L either way, or via mid; with extra, also
    two dog-legs through mid's row and column. Each waypoint must be a
    safe nozzle spot and each leg clear of the zones."""
    routes = [[target], [(start[0], target[1]), target],
              [(target[0], start[1]), target], [mid, target]]
    if extra:
        routes += [[(start[0], mid[1]), (target[0], mid[1]), target],
                   [(mid[0], start[1]), (mid[0], target[1]), target]]
    for route in routes:
        pts = [start] + route
        if not all(planner.nozzle_ok(zones, p) for p in route):
            continue
        if any(find_hit(zones, pts[k], pts[k + 1], 2)
               for k in range(len(pts) - 1)):
            continue
        return route
    return None


def object_bounds(printer, reactor):
    """Bounding box of the print's objects (exclude_object polygons), or
    None when there are none. Objects without a polygon are skipped."""
    eo = printer.lookup_object("exclude_object", None)
    if eo is None:
        return None
    objs = eo.get_status(reactor.monotonic()).get("objects", [])
    pts = [pt for o in objs for pt in (o.get("polygon") or [])]
    if not pts:
        return None
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return Rect(min(xs), min(ys), max(xs), max(ys))


def path_length(pts):
    return sum(math.hypot(q[0] - p[0], q[1] - p[1])
               for p, q in zip(pts, pts[1:]))


def shortest_detour(a, b, lanes, clear):
    """Shortest route from a to b (the points after a, ending at b):
    straight, L-shaped, or out to one of the clear `lanes` (Y values), along
    it and back, around an obstacle. clear([a, ...]) says whether a route
    is zone-free. None when no candidate is."""
    cands = [[b], [(a[0], b[1]), b], [(b[0], a[1]), b]]
    cands += [[(a[0], ly), (b[0], ly), b] for ly in lanes]
    best = None
    for route in cands:
        pts = [a] + route
        if clear(pts):
            ln = path_length(pts)
            if best is None or ln < best[0]:
                best = (ln, route)
    return None if best is None else best[1]


def line_fit(xs, ys):
    """Least-squares straight line through (xs, ys): (slope, intercept), or
    None with fewer than two distinct xs."""
    n = float(len(xs))
    if n < 2:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx < 1e-12:
        return None
    k = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return k, my - k * mx


def _median(vals):
    """The middle value (the upper one of the two middles when even)."""
    s = sorted(vals)
    return s[len(s) // 2]


def slope_fill(matrix, measured):
    """Fill unmeasured points by continuing the slope of the nearest two
    measured points along each row and column, averaged, and kept within
    the measured range. Returns the number of points filled."""
    ny, nx = len(matrix), len(matrix[0])
    vals = [matrix[j][i] for j in range(ny) for i in range(nx)
            if measured[j][i]]
    lo, hi = min(vals), max(vals)
    filled = 0
    todo = [(i, j) for j in range(ny) for i in range(nx)
            if not measured[j][i]]
    for i, j in todo:
        ests, nearest = [], None
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ci, cj, d = i + di, j + dj, 1
            while 0 <= ci < nx and 0 <= cj < ny and not measured[cj][ci]:
                ci, cj, d = ci + di, cj + dj, d + 1
            if not (0 <= ci < nx and 0 <= cj < ny):
                continue
            a = matrix[cj][ci]
            if nearest is None or d < nearest[0]:
                nearest = (d, a)
            bi, bj = ci + di, cj + dj
            if 0 <= bi < nx and 0 <= bj < ny and measured[bj][bi]:
                b = matrix[bj][bi]
                ests.append(a + (a - b) * d)
            else:
                ests.append(a)
        if ests:
            v = sum(ests) / len(ests)
        elif nearest is not None:
            v = nearest[1]
        else:
            v = sum(vals) / len(vals)
        matrix[j][i] = min(hi, max(lo, v))
        filled += 1
    return filled


SEAM_MIN_SHARED = 3     # fewer shared points than this: a weak seam
SEAM_WARN_MM = 0.03    # shared points differing more than this: a weak seam
FILL_POINTS = 20       # measured neighbours each filled point is fitted to
FILL_CURVE_MM = 40.    # neighbours spread wider than this: fit a curve


def surface_fill(matrix, measured, xs, ys):
    """Fill unmeasured points from a surface fitted to their nearest
    measured neighbours: a plane through the nearest FILL_POINTS, or a
    quadratic when those are spread over more than FILL_CURVE_MM (a coarse
    mesh, where a plane misses the bed's curve). Kept within the measured
    range; a point whose neighbours can't fix a surface (all in one line)
    is slope-filled instead. xs, ys: grid positions in mm. Returns the
    number of points filled.

    Chosen by hiding corner-shaped patches of a dense 51 x 71 mesh, also
    thinned to 26 x 36 and 11 x 15, and filling them back: about half the
    typical error of slope_fill; its worst case was a third of
    slope_fill's on the dense mesh and about the same on the others."""
    ny, nx = len(matrix), len(matrix[0])
    good = [(i, j) for j in range(ny) for i in range(nx) if measured[j][i]]
    todo = [(i, j) for j in range(ny) for i in range(nx)
            if not measured[j][i]]
    if not todo:
        return 0
    if len(good) < 6:
        return slope_fill(matrix, measured)
    vals = [matrix[j][i] for i, j in good]
    lo, hi = min(vals), max(vals)
    orig = [row[:] for row in matrix]
    fallback = []
    for i, j in todo:
        x, y = xs[i], ys[j]
        near = sorted(((xs[a] - x) ** 2 + (ys[b] - y) ** 2, a, b)
                      for a, b in good)[:FILL_POINTS]
        curve = len(near) >= 12 and near[-1][0] > FILL_CURVE_MM ** 2

        def basis(a, b):
            u, v = (xs[a] - x) / 100., (ys[b] - y) / 100.
            return [1., u, v, u * u, v * v, u * v] if curve else [1., u, v]
        n = 6 if curve else 3
        AtA = [[0.] * n for _ in range(n)]
        Atb = [0.] * n
        for _d, a, b in near:
            r = basis(a, b)
            for p in range(n):
                Atb[p] += r[p] * orig[b][a]
                for q in range(n):
                    AtA[p][q] += r[p] * r[q]
        try:
            c = _solve(AtA, Atb, 1e-9)
        except Exception:
            c = None
        if c is None:
            fallback.append((i, j))
            continue
        # the basis is centred on this point: the fit's value here is c[0]
        matrix[j][i] = min(hi, max(lo, c[0]))
    if fallback:
        part = [[measured[j][i] or (i, j) not in fallback for i in range(nx)]
                for j in range(ny)]
        slope_fill(matrix, part)
    return len(todo)


# ---- QGL gantry corner learning -------------------------------------------
def qgl_weights(pts, c):
    """Bilinear share of each Z drive (FL, RL, RR, FR) at each probe point
    for pivot rectangle c = (x_left, x_right, y_front, y_back)."""
    xl, xr, yf, yb = c
    out = []
    for x, y in pts:
        u = (x - xl) / (xr - xl)
        v = (y - yf) / (yb - yf)
        out.append(((1 - u) * (1 - v), (1 - u) * v, u * v, u * (1 - v)))
    return out


def qgl_adjust(pts, z, c):
    """The Z adjustments QGL itself computes (same maths as
    quad_gantry_level.probe_finalize) for gantry-relative heights z."""
    xl, xr, yf, yb = c

    def lf(p1, p2):
        if p1[1] == p2[1]:
            return 0., p1[1]
        m = (p2[1] - p1[1]) / (p2[0] - p1[0])
        return m, p1[1] - m * p1[0]

    def pl(f, x):
        return f[0] * x + f[1]
    s03 = lf((pts[0][0], z[0]), (pts[3][0], z[3]))
    s12 = lf((pts[1][0], z[1]), (pts[2][0], z[2]))
    a = lf((pts[0][1], pl(s03, xl)), (pts[1][1], pl(s12, xl)))
    b = lf((pts[0][1], pl(s03, xr)), (pts[1][1], pl(s12, xr)))
    h = [pl(a, yf), pl(a, yb), pl(b, yb), pl(b, yf)]
    avg = sum(h) / 4.
    return [avg - v for v in h]


def _solve(A, b, eps=1e-18):
    """Gaussian elimination for a small dense system; ZeroDivisionError
    when a pivot is under eps (singular)."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < eps:
            raise ZeroDivisionError("singular")
        M[col], M[piv] = M[piv], M[col]
        for r in range(n):
            if r != col:
                f = M[r][col] / M[col][col]
                for k in range(col, n + 1):
                    M[r][k] -= f * M[col][k]
    return [M[i][n] / M[i][i] for i in range(n)]


def fit_gantry_corners(transitions, start, iters=60):
    """Fit the Z pivot rectangle from QGL passes. transitions: list of
    {"pts": [[x, y]*4], "d": [dz*4], "a": [adj*4]} where d is how much each
    probe point's gantry-relative height changed after adjustment a.
    A per-pass constant (horizontal_move_z changes) is removed. Returns
    (corners, sd, rms) or None."""
    def resid(c):
        out = []
        for t in transitions:
            W = qgl_weights(t["pts"], c)
            e = [sum(W[k][i] * t["a"][i] for i in range(4)) - t["d"][k]
                 for k in range(4)]
            m = sum(e) / 4.
            out.extend(v - m for v in e)
        return out

    def jac(c, r0):
        J = []
        for p in range(4):
            cc = list(c)
            cc[p] += 0.01
            r1 = resid(cc)
            J.append([(a - b) / 0.01 for a, b in zip(r1, r0)])
        return [list(row) for row in zip(*J)]   # rows: residuals
    c = list(start)
    lam = 1e-3
    r = resid(c)
    cost = sum(v * v for v in r)
    for _ in range(iters):
        J = jac(c, r)
        JTJ = [[sum(J[k][i] * J[k][j] for k in range(len(J)))
                for j in range(4)] for i in range(4)]
        g = [sum(J[k][i] * r[k] for k in range(len(J))) for i in range(4)]
        improved = False
        for _try in range(10):
            A = [[JTJ[i][j] * (1 + lam if i == j else 1) for j in range(4)]
                 for i in range(4)]
            try:
                step = _solve(A, [-v for v in g])
            except ZeroDivisionError:
                return None
            cn = [a + b for a, b in zip(c, step)]
            if cn[0] >= cn[1] or cn[2] >= cn[3]:
                lam *= 10
                continue
            rn = resid(cn)
            cn_cost = sum(v * v for v in rn)
            if cn_cost < cost:
                c, r, cost, lam = cn, rn, cn_cost, max(lam / 10, 1e-9)
                improved = True
                break
            lam *= 10
        if not improved or max(abs(v) for v in step) < 1e-4:
            break
    n = len(r)
    dof = n - 4 - len(transitions)
    if dof <= 0:
        return None
    s2 = cost / dof
    J = jac(c, r)
    JTJ = [[sum(J[k][i] * J[k][j] for k in range(n)) for j in range(4)]
           for i in range(4)]
    sd = []
    for i in range(4):
        e = [0.] * 4
        e[i] = 1.
        try:
            sd.append((_solve(JTJ, e)[i] * s2) ** .5)
        except (ZeroDivisionError, ValueError):
            sd.append(float("inf"))
    return c, sd, (cost / n) ** .5


def trusted_fit(transitions, start):
    """Fit only when there is enough tilt data and the result is tight."""
    big = [t for t in transitions if t.get("range", 0) >= 0.1]
    if len(transitions) < 3 or len(big) < 3:
        return None
    res = fit_gantry_corners(transitions, start)
    if res is None or max(res[1]) > 10.:
        return None
    return res


def qgl_miss(transitions, c):
    """How far the corners c mispredict each correction: per probe point,
    the height change the model expects from the motor moves less the one
    measured, with each pass's shared offset removed (mm)."""
    out = []
    for t in transitions:
        W = qgl_weights(t["pts"], c)
        e = [sum(W[k][i] * t["a"][i] for i in range(4)) - t["d"][k]
             for k in range(4)]
        m = sum(e) / 4.
        out.extend(v - m for v in e)
    return out


def qgl_holdout(transitions, current, max_runs=30, between=None):
    """Leave-one-run-out check of the corner fit: each run's corrections
    are predicted by corners fitted without that run, and by the current
    corners. Returns (runs checked, fitted miss RMS, current miss RMS,
    corner spread across the fits [x_left, x_right, y_front, y_back]) in
    mm, or None with too few runs. The newest max_runs runs are checked.
    between(): called before each fit (the command lets Klipper's timers
    run there: 30 fits in one go can starve the heaters on a slow host)."""
    runs = []
    for t in transitions:
        if t.get("run") not in runs:
            runs.append(t.get("run"))
    runs = runs[-max_runs:]
    fit_e, cur_e, fits = [], [], []
    for r in runs:
        test = [t for t in transitions if t.get("run") == r]
        train = [t for t in transitions if t.get("run") != r]
        if between is not None:
            between()
        f = trusted_fit(train, current)
        if f is None:
            continue
        fits.append(f[0])
        fit_e += qgl_miss(test, f[0])
        cur_e += qgl_miss(test, current)
    if len(fits) < 3:
        return None
    rms = lambda v: (sum(x * x for x in v) / len(v)) ** .5
    spread = [max(f[i] for f in fits) - min(f[i] for f in fits)
              for i in range(4)]
    return len(fits), rms(fit_e), rms(cur_e), spread


def direction_offsets(transitions, c, min_move=1e-5):
    """Per-motor extra travel on downward Z corrections, with the gantry
    corners held at c. A motor with slack in its drive moves a fixed bit
    more (or less) than commanded whenever it goes down. Returns
    (offsets, sd, counts) in mm, or None. counts = downward moves seen."""
    X, Y = [], []
    counts = [0] * 4
    for t in transitions:
        W = qgl_weights(t["pts"], c)
        a = t["a"]
        s = [-1.0 if v < -min_move else 0.0 for v in a]
        for i in range(4):
            counts[i] += s[i] != 0
        e = [sum(W[k][i] * a[i] for i in range(4)) - t["d"][k]
             for k in range(4)]
        x = [[W[k][i] * s[i] for i in range(4)] for k in range(4)]
        em = sum(e) / 4.
        xm = [sum(x[k][i] for k in range(4)) / 4. for i in range(4)]
        for k in range(4):
            X.append([x[k][i] - xm[i] for i in range(4)])
            Y.append(-(e[k] - em))
    n = len(Y)
    dof = n - 4 - len(transitions)
    if dof <= 0 or min(counts) == 0:
        return None
    XTX = [[sum(r[i] * r[j] for r in X) + (1e-12 if i == j else 0)
            for j in range(4)] for i in range(4)]
    XTY = [sum(r[i] * y for r, y in zip(X, Y)) for i in range(4)]
    try:
        b = _solve(XTX, XTY)
        inv = [_solve(XTX, [1.0 if r == i else 0.0 for r in range(4)])
               for i in range(4)]
    except ZeroDivisionError:
        return None
    res = [y - sum(r[i] * b[i] for i in range(4)) for r, y in zip(X, Y)]
    s2 = sum(v * v for v in res) / dof
    sd = [math.sqrt(max(inv[i][i] * s2, 0.0)) for i in range(4)]
    return b, sd, counts


def handler_owner(fn, depth=5):
    """The object behind a registered gcode handler. Klipper and Kalico
    register extended commands through a small wrapper function, so the
    handler's __self__ is not there directly; follow the wrapper's closure
    back to the bound method."""
    import types
    for _ in range(depth):
        owner = getattr(fn, "__self__", None)
        if owner is not None:
            return owner
        cells = getattr(fn, "__closure__", None) or ()
        nxt = None
        for cell in cells:
            try:
                v = cell.cell_contents
            except ValueError:
                continue
            if isinstance(v, (types.MethodType, types.FunctionType)):
                nxt = v
                break
        if nxt is None:
            return None
        fn = nxt
    return None


# ---- slicer / CAD export -------------------------------------------------
def export_boxes(zones, travel, z_travel):
    """Zones as finite boxes (name, (x0,y0,z0), (x1,y1,z1), enforce): the
    shape KRAP enforces (margin included), open sides cut at the travel
    limits. Zones entirely outside the travel area are left out."""
    lim_lo = (travel.x0, travel.y0, z_travel[0])
    lim_hi = (travel.x1, travel.y1, z_travel[1])
    out = []
    for z in zones:
        lo = tuple(max(z.lo[i], lim_lo[i]) for i in range(3))
        hi = tuple(min(z.hi[i], lim_hi[i]) for i in range(3))
        if all(hi[i] - lo[i] > 1e-6 for i in range(3)):
            out.append((z.name, lo, hi, getattr(z, "enforce", "always")))
    return out


def _deg(v):
    return "?" if v is None else "%.1fC" % v


def _r(v):
    return ("%.3f" % v).rstrip("0").rstrip(".")


def orca_volumes(boxes, z_travel):
    """OrcaSlicer "Toolhead collision volumes" (bed_exclude_volumes):
    'XxY,...' for full height, 'ZMIN..ZMAX;XxY,...' for a Z range, volumes
    separated by '|'."""
    parts = []
    for _name, lo, hi, _e in boxes:
        poly = ",".join("%sx%s" % (_r(x), _r(y)) for x, y in (
            (lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])))
        zlo = lo[2] > z_travel[0] + 1e-6
        zhi = hi[2] < z_travel[1] - 1e-6
        if zlo or zhi:
            poly = "%s..%s;%s" % (_r(lo[2]) if zlo else "",
                                  _r(hi[2]) if zhi else "", poly)
        parts.append(poly)
    return "|".join(parts)


def _box_faces(lo, hi):
    """Six outward-facing quads (corner index lists, counter-clockwise seen
    from outside) and the 8 corners of a box."""
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    faces = [((0, 3, 2, 1), (0, 0, -1)), ((4, 5, 6, 7), (0, 0, 1)),
             ((0, 1, 5, 4), (0, -1, 0)), ((2, 3, 7, 6), (0, 1, 0)),
             ((0, 4, 7, 3), (-1, 0, 0)), ((1, 2, 6, 5), (1, 0, 0))]
    return v, faces


def to_stl(boxes, title="KRAP red zones"):
    """Binary STL, one closed box per zone."""
    import struct
    tris = []
    for _name, lo, hi, _e in boxes:
        v, faces = _box_faces(lo, hi)
        for (a, b, c, d), n in faces:
            tris.append((n, v[a], v[b], v[c]))
            tris.append((n, v[a], v[c], v[d]))
    out = [title.encode()[:80].ljust(80, b" "), struct.pack("<I", len(tris))]
    for n, p1, p2, p3 in tris:
        out.append(struct.pack("<12fH", *(n + p1 + p2 + p3 + (0,))))
    return b"".join(out)


def to_bed_model(boxes, bed, height=10.0, plate=1.0):
    """Binary STL for a slicer's custom bed model (Printer settings > Bed
    shape > Model). Slicers put the model's origin at the centre of the
    bed, so it is written centred on the bed: a plate exactly the size of
    the bed (top at Z0) with a block on it for each zone, cut to the bed
    edge. Blocks are `height` tall, or the zone's z_max if lower. Because
    the plate covers the whole bed, slicers that centre the model by its
    bounding box line it up the same way."""
    cx, cy = (bed.x0 + bed.x1) / 2., (bed.y0 + bed.y1) / 2.
    hx, hy = (bed.x1 - bed.x0) / 2., (bed.y1 - bed.y0) / 2.
    solids = [("bed", (-hx, -hy, -plate), (hx, hy, 0.0), None)]
    for name, lo, hi, e in boxes:
        x0, x1 = max(lo[0], bed.x0) - cx, min(hi[0], bed.x1) - cx
        y0, y1 = max(lo[1], bed.y0) - cy, min(hi[1], bed.y1) - cy
        top = min(height, hi[2])
        if x1 - x0 > 1e-6 and y1 - y0 > 1e-6 and top > max(lo[2], 0.) + 1e-6:
            solids.append((name, (x0, y0, max(lo[2], 0.)), (x1, y1, top), e))
    return to_stl(solids, title="KRAP: slicer custom BED MODEL (centred on"
                                " the bed)")


def bed_outline(boxes, bed):
    """Bed outline with the zones cut out, for a slicer's custom bed shape:
    (polygon [(x, y)] counter-clockwise, names of zones that couldn't be
    cut, number of separate pieces the zones split the bed into; the
    largest is used). Slicers only use the outer outline, so only zones reaching the
    bed edge can be notches; a zone in the middle of the bed would be a
    hole, and is reported instead. None if nothing of the bed is left."""
    rects = []
    for name, lo, hi, _e in boxes:
        r = (max(lo[0], bed.x0), max(lo[1], bed.y0),
             min(hi[0], bed.x1), min(hi[1], bed.y1))
        if r[2] - r[0] > 1e-6 and r[3] - r[1] > 1e-6:
            rects.append((name, r))
    xs = sorted({bed.x0, bed.x1} | {v for _n, r in rects for v in (r[0], r[2])})
    ys = sorted({bed.y0, bed.y1} | {v for _n, r in rects for v in (r[1], r[3])})
    nx, ny = len(xs) - 1, len(ys) - 1

    def blocked(i, j):
        cx, cy = (xs[i] + xs[i + 1]) / 2., (ys[j] + ys[j + 1]) / 2.
        return any(r[0] < cx < r[2] and r[1] < cy < r[3] for _n, r in rects)
    free = [[not blocked(i, j) for i in range(nx)] for j in range(ny)]

    def is_free(i, j):
        return 0 <= i < nx and 0 <= j < ny and free[j][i]
    # boundary edges of the free cells, free side on the left (CCW). A
    # corner where two free pieces touch diagonally has two edges out: keep
    # both, and leave it by the sharpest left turn so each piece closes on
    # itself instead of crossing into the next through the zone between.
    out = {}
    for j in range(ny):
        for i in range(nx):
            if not free[j][i]:
                continue
            if not is_free(i, j - 1):
                out.setdefault((i, j), []).append((i + 1, j))
            if not is_free(i + 1, j):
                out.setdefault((i + 1, j), []).append((i + 1, j + 1))
            if not is_free(i, j + 1):
                out.setdefault((i + 1, j + 1), []).append((i, j + 1))
            if not is_free(i - 1, j):
                out.setdefault((i, j + 1), []).append((i, j))

    def turn(a, b, c):
        """Ranks the way on from b: left 0, straight 1, right 2."""
        cr = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        return 0 if cr > 0 else (1 if cr == 0 else 2)
    loops, used = [], set()
    for a0 in list(out):
        for b0 in out[a0]:
            if (a0, b0) in used:
                continue
            loop, prev, cur = [a0], a0, b0
            used.add((a0, b0))
            while cur != a0:
                loop.append(cur)
                ways = [n for n in out.get(cur, ()) if (cur, n) not in used]
                if not ways:
                    break
                nxt = min(ways, key=lambda n: turn(prev, cur, n))
                used.add((cur, nxt))
                prev, cur = cur, nxt
            if len(loop) >= 4:
                loops.append([(xs[i], ys[j]) for i, j in loop])

    def area(pg):
        return sum(pg[k][0] * pg[k - 1][1] - pg[k - 1][0] * pg[k][1]
                   for k in range(len(pg))) / -2.
    outer = [pg for pg in loops if area(pg) > 0]
    if not outer:
        return None
    poly = max(outer, key=area)
    # drop points in the middle of straight runs
    clean = []
    for k, pt in enumerate(poly):
        a, b = poly[k - 1], poly[(k + 1) % len(poly)]
        if (b[0] - a[0]) * (pt[1] - a[1]) != (b[1] - a[1]) * (pt[0] - a[0]):
            clean.append(pt)

    def inside(px, py, pg):
        c = False
        for k in range(len(pg)):
            (x1, y1), (x2, y2) = pg[k - 1], pg[k]
            if (y1 > py) != (y2 > py) and \
                    px < x1 + (py - y1) * (x2 - x1) / (y2 - y1):
                c = not c
        return c
    skipped = [n for n, r in rects
               if inside((r[0] + r[2]) / 2., (r[1] + r[3]) / 2., clean)]
    # check before anything is written: no blocked cell inside the outline
    # unless it belongs to a zone reported as a hole
    holes = [r for n, r in rects if n in skipped]
    for j in range(ny):
        for i in range(nx):
            cx, cy = (xs[i] + xs[i + 1]) / 2., (ys[j] + ys[j + 1]) / 2.
            if not free[j][i] and inside(cx, cy, clean) and not any(
                    r[0] < cx < r[2] and r[1] < cy < r[3] for r in holes):
                raise ValueError("bed outline crosses a red zone near"
                                 " %.1f, %.1f" % (cx, cy))
    return clean, skipped, len(outer)


def _ear_clip(poly):
    """Triangles (index triples) of a simple counter-clockwise polygon."""
    idx = list(range(len(poly)))
    tris = []

    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    while len(idx) > 3:
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if cross(a, b, c) <= 0:
                continue
            if any(cross(a, b, poly[j]) >= 0 and cross(b, c, poly[j]) >= 0
                   and cross(c, a, poly[j]) >= 0
                   for j in idx if j not in (i0, i1, i2)
                   and poly[j] not in (a, b, c)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            break
        else:
            raise ValueError("bed outline could not be triangulated")
    tris.append(tuple(idx))
    return tris


def to_bed_shape(poly, thickness=1.0):
    """Binary STL of the bed outline as a thin plate, in printer
    coordinates, for a slicer's custom bed shape."""
    import struct
    tri = []
    for a, b, c in _ear_clip(poly):
        A, B, C = poly[a], poly[b], poly[c]
        tri.append(((0, 0, 1), A + (thickness,), B + (thickness,),
                    C + (thickness,)))
        tri.append(((0, 0, -1), A + (0.,), C + (0.,), B + (0.,)))
    for k in range(len(poly)):
        p, q = poly[k], poly[(k + 1) % len(poly)]
        dx, dy = q[0] - p[0], q[1] - p[1]
        ln = math.hypot(dx, dy)
        nrm = (dy / ln, -dx / ln, 0.)
        tri.append((nrm, p + (0.,), q + (0.,), q + (thickness,)))
        tri.append((nrm, p + (0.,), q + (thickness,), p + (thickness,)))
    out = [b"KRAP: slicer custom BED SHAPE (printer coordinates)".ljust(80),
           struct.pack("<I", len(tri))]
    for n, a, b, c in tri:
        out.append(struct.pack("<12fH", *(n + a + b + c + (0,))))
    return b"".join(out)


def to_step(boxes, title="KRAP red zones"):
    """STEP AP214 file, one named solid per zone (a manifold B-rep box)."""
    import time
    title = title.replace("'", "''")      # STEP strings double apostrophes
    lines = []
    n = [0]

    def add(text):
        n[0] += 1
        lines.append("#%d=%s;" % (n[0], text))
        return "#%d" % n[0]

    def num(v):
        t = ("%.6f" % v).rstrip("0")       # STEP reals need the point: "5."
        return "0." if t in ("0.", "-0.") else t

    def pt(p):
        return add("CARTESIAN_POINT('',(%s))" % ",".join(num(c) for c in p))

    def dirn(d):
        return add("DIRECTION('',(%s))" % ",".join(num(c) for c in d))

    app = add("APPLICATION_CONTEXT('core data for automotive mechanical"
              " design processes')")
    add("APPLICATION_PROTOCOL_DEFINITION('international standard',"
        "'automotive_design',2000,%s)" % app)
    pctx = add("PRODUCT_CONTEXT('',%s,'mechanical')" % app)
    pdctx = add("PRODUCT_DEFINITION_CONTEXT('part definition',%s,'design')"
                % app)
    prod = add("PRODUCT('krap_red_zones','%s','',(%s))" % (title, pctx))
    add("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(%s))" % prod)
    form = add("PRODUCT_DEFINITION_FORMATION('','',%s)" % prod)
    pdef = add("PRODUCT_DEFINITION('design','',%s,%s)" % (form, pdctx))
    pds = add("PRODUCT_DEFINITION_SHAPE('','',%s)" % pdef)
    lu = add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))")
    au = add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))")
    su = add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())")
    unc = add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),%s,"
              "'distance_accuracy_value','confusion accuracy')" % lu)
    ctx = add("(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_"
              "ASSIGNED_CONTEXT((%s)) GLOBAL_UNIT_ASSIGNED_CONTEXT((%s,%s,%s))"
              " REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT"
              " and UNCERTAINTY'))" % (unc, lu, au, su))
    origin = add("AXIS2_PLACEMENT_3D('',%s,%s,%s)"
                 % (pt((0, 0, 0)), dirn((0, 0, 1)), dirn((1, 0, 0))))
    solids = []
    for name, lo, hi, _e in boxes:
        v, faces = _box_faces(lo, hi)
        vp = [add("VERTEX_POINT('',%s)" % pt(c)) for c in v]
        edges = {}

        def edge(a, b):
            key = (min(a, b), max(a, b))
            if key not in edges:
                i, j = key
                d = tuple(v[j][k] - v[i][k] for k in range(3))
                ln = max(abs(c) for c in d)
                vec = add("VECTOR('',%s,%s)" % (
                    dirn(tuple(c / ln for c in d)), num(ln)))
                line = add("LINE('',%s,%s)" % (pt(v[i]), vec))
                edges[key] = add("EDGE_CURVE('',%s,%s,%s,.T.)"
                                 % (vp[i], vp[j], line))
            return add("ORIENTED_EDGE('',*,*,%s,%s)" % (
                edges[key], ".T." if a < b and (a, b) == key else ".F."))
        fs = []
        for (a, b, c, d), nrm in faces:
            loop = add("EDGE_LOOP('',(%s))" % ",".join(
                edge(p, q) for p, q in ((a, b), (b, c), (c, d), (d, a))))
            bound = add("FACE_OUTER_BOUND('',%s,.T.)" % loop)
            ref = (1, 0, 0) if abs(nrm[0]) < 0.5 else (0, 1, 0)
            axis = add("AXIS2_PLACEMENT_3D('',%s,%s,%s)"
                       % (pt(v[a]), dirn(nrm), dirn(ref)))
            plane = add("PLANE('',%s)" % axis)
            fs.append(add("ADVANCED_FACE('',(%s),%s,.T.)" % (bound, plane)))
        shell = add("CLOSED_SHELL('',(%s))" % ",".join(fs))
        solids.append(add("MANIFOLD_SOLID_BREP('%s',%s)"
                          % (name.replace("'", ""), shell)))
    rep = add("ADVANCED_BREP_SHAPE_REPRESENTATION('%s',(%s),%s)"
              % (title, ",".join([origin] + solids), ctx))
    add("SHAPE_DEFINITION_REPRESENTATION(%s,%s)" % (pds, rep))
    stamp = time.strftime("%Y-%m-%dT%H:%M:%S")
    head = ("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('%s'),'2;1');\n"
            "FILE_NAME('krap_zones.step','%s',(''),(''),'KRAP','KRAP','');\n"
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\n"
            "ENDSEC;\nDATA;\n" % (title, stamp))
    return head + "\n".join(lines) + "\nENDSEC;\nEND-ISO-10303-21;\n"


def fmt_points(points):
    return "\n" + "\n".join("%.3f, %.3f" % p for p in points)


def fmt_xy(x, y):
    return "%.3f, %.3f" % (x, y)


# ---- main object ---------------------------------------------------------
class KRAP:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.enabled = config.getboolean("enabled", True)
        self.margin = config.getfloat("margin", 0.0, minval=0.0)
        self.require_homed = config.get("require_homed", "xy").lower().strip()
        for a in self.require_homed:
            if a not in AXES:
                raise config.error(
                    "KRAP: require_homed may only contain x, y and z")
        self.mesh_spacing = config.getfloatlist("mesh_spacing", None,
                                                count=2)
        self.adaptive_margin = config.getfloat("adaptive_margin", 5.0,
                                               minval=0.0)
        self.override_bed_mesh = config.getboolean("override_bed_mesh", True)
        self.full_mesh = config.getchoice(
            "full_mesh", {"continuous": "continuous", "multi": "multi",
                          "single": "single"}, "continuous")
        self.max_scans = config.getint("max_scans", 4, minval=1, maxval=8)
        # off by default: check a mesh's age and bed temperature when it's
        # loaded with BED_MESH_PROFILE LOAD (for people who reuse old meshes)
        self.mesh_max_age = config.getfloat("mesh_max_age", 0., minval=0.)
        self.mesh_max_temp_diff = config.getfloat("mesh_max_temp_diff", 0.,
                                                  minval=0.)
        self.mesh_stale_action = config.getchoice(
            "mesh_stale_action", {"warn": "warn", "error": "error",
                                  "rescan": "rescan"}, "warn")
        self.profile_cmd = "BED_MESH_PROFILE"   # the real one, once wrapped
        # acceleration for mesh scans only (0: leave it as it is)
        self.mesh_accel = config.getfloat("mesh_accel", 0., minval=0.)
        # off by default: nothing is recorded unless the owner opts in
        self.qgl_log = config.getboolean("qgl_log", False)
        self.resonance_z = config.getfloat("resonance_z", 20., minval=0.)
        # homing: refuse a home that would cross a red zone, or (move) first
        # move the other axis clear; the axis whose home does the moving
        self.homing_clearance = config.getchoice(
            "homing_clearance", {"refuse": "refuse", "move": "move"},
            "refuse")
        axes = config.get("homing_clearance_axes", None)
        axes = axes.strip().lower() if axes else None
        if axes is None:
            self.homing_axis = None
        elif axes in ("x", "y"):
            self.homing_axis = "xy".index(axes)
        elif axes == "xy":
            raise config.error(
                "KRAP: homing_clearance_axes must be x or y; both would"
                " refuse every cold G28, whose first axis always homes with"
                " the other unknown")
        else:
            raise config.error(
                "KRAP: homing_clearance_axes must be x or y, not '%s'" % axes)
        if self.homing_clearance == "move" and self.homing_axis is None:
            raise config.error(
                "KRAP: homing_clearance: move needs homing_clearance_axes"
                " (x or y): the axis whose home first moves the other axis"
                " clear")
        # [safe_z_home] and [beacon] are read, not registered: their values
        # only set defaults. Beacon homes (its own G28) only with
        # home_xy_position
        szh = (config.getsection("safe_z_home")
               if config.has_section("safe_z_home") else None)
        bcn = (config.getsection("beacon")
               if config.has_section("beacon") else None)
        if bcn is not None and bcn.get("home_xy_position", None,
                                       note_valid=False) is None:
            bcn = None
        lift = (szh.getfloat("z_hop", None, note_valid=False)
                if szh is not None else None)
        if lift is None and bcn is not None:
            lift = bcn.getfloat("home_z_hop", None, note_valid=False)
        self.homing_z_hop = config.getfloat(
            "homing_z_hop", 10.0 if lift is None else lift, minval=0.)
        self.home_y_first = any(
            s.getboolean("home_y_before_x", False, note_valid=False)
            for s in (szh, bcn) if s is not None)
        self.print_stats = None
        self._probing = 0               # >0 while KRAP runs a mesh or QGL
        self._probing_wrapped = set()
        # everything KRAP writes (QGL and mesh logs, speed test results,
        # slicer and CAD exports) goes in one folder, krap/ in the config
        # folder by default
        self.cfg_dir = None
        try:
            self.cfg_dir = os.path.dirname(os.path.abspath(
                self.printer.get_start_args()["config_file"]))
        except Exception:
            pass
        folder = config.get("data_folder", "krap")
        self.data_dir = None
        if self.cfg_dir or os.path.isabs(os.path.expanduser(folder)):
            self.data_dir = os.path.join(self.cfg_dir or "",
                                         os.path.expanduser(folder))
            try:
                os.makedirs(self.data_dir, exist_ok=True)
                self._move_loose_files()
            except OSError:
                logging.exception("KRAP: could not set up %s", self.data_dir)
        self.qgl_file = config.get("qgl_data_file", None)
        if self.qgl_file is None and self.data_dir:
            self.qgl_file = os.path.join(self.data_dir, "krap_qgl.json")
        self.qgl_data = self._qgl_load()
        self.mesh_file = (os.path.join(self.data_dir, "krap_mesh.json")
                          if self.data_dir else None)
        self.mesh_masks = self._json_load(self.mesh_file, {})
        self.qgl = None
        self._qgl_base = None           # QUAD_GANTRY_LEVEL as it was, once wrapped
        # run ids continue across restarts so runs stay distinguishable
        # (imported/seeded entries may carry text labels: skip those)
        self._qgl_run = max(
            [v for v in [t.get("run") for t in self.qgl_data["transitions"]] +
             [r.get("run") for r in self.qgl_data["runs"]]
             if isinstance(v, int) and not isinstance(v, bool)] + [0])
        self._qgl_cur = None
        self._qgl_prev = None
        self.mesh_base = "BED_MESH_CALIBRATE"
        self.machine = Machine(config, config)
        self.planner = Planner(self.machine)
        self.zones = {}
        self.toolhead = None
        self.kin = None
        # homing backstop: the axis (0 or 1) of the X/Y home under way, a
        # depth >0 while one of its passes runs (exempt from the move
        # check), and the main kinematics' X and Y rails
        self._xy_home_axis = None
        self._exempt_depth = 0
        self._homing_supported = False
        self._xy_rails = ()
        # the check at G28: the command wrapped and its original handler;
        # the z_hop of safe_z_home or Beacon's homing while a G28 that will
        # lift by it runs, else None (_krap_g28)
        self._g28_name = None
        self._g28_orig = None
        self._lift_z = None
        self.plan = {}
        # the same plan unrounded, for KRAP_CALC's printout
        self._plan_parts = None
        self.last_mesh = None
        self._rapid_decline_told = False
        self.speed_test = None      # last scan speed test, this session
        self.scan_tests = {}        # last mesh experiments, this session
        # bumped whenever the bigger status parts (mesh masks, test results)
        # change: the KRAP page only downloads those when it moves on
        self.data_rev = 0
        self.applied = {}
        self._apply_placeholders(config)
        self.mesh_cfg = self._read_mesh_config(config)
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("klippy:ready",
                                            self._handle_ready)
        self.gcode = self.printer.lookup_object("gcode")
        for name in ("KRAP_ZONES", "KRAP_SET", "KRAP_TEST", "KRAP_MESH",
                     "KRAP_CALC", "KRAP_QGL_CORNERS",
                     "KRAP_QGL_LOG", "KRAP_EXPORT", "KRAP_CENTER",
                     "KRAP_SCAN_SPEED_TEST", "KRAP_SCAN_TEST",
                     "KRAP_MESH_DENSITY", "KRAP_MESH_SHAPE",
                     "KRAP_ZONE_TOUR"):
            fn = getattr(self, "cmd_" + name)
            if name in self.REPORT_COMMANDS:
                fn = self._no_shutdown(fn)
            self.gcode.register_command(
                name, fn, desc=getattr(self, "cmd_" + name + "_help"))

    # tests and reports: a bug in KRAP's own number crunching shows as an
    # error instead of shutting Klipper down (moves keep Klipper's default)
    REPORT_COMMANDS = ("KRAP_CALC", "KRAP_QGL_CORNERS", "KRAP_QGL_LOG",
                       "KRAP_EXPORT", "KRAP_SCAN_SPEED_TEST",
                       "KRAP_SCAN_TEST", "KRAP_MESH_DENSITY",
                       "KRAP_MESH_SHAPE")

    def _no_shutdown(self, fn):
        def run(gcmd):
            try:
                return fn(gcmd)
            except self.printer.command_error:
                raise
            except Exception as e:
                logging.exception("KRAP: %s failed", gcmd.get_command())
                raise gcmd.error("KRAP: %s failed (%s: %s), see klippy.log"
                                 % (gcmd.get_command(), type(e).__name__, e))
        return run

    @staticmethod
    def _num_list(gcmd, name, default=None, conv=float, above=None,
                  minval=None, count=None):
        """A comma-separated list of numbers, checked: a typo is an error
        message, not a Klipper shutdown."""
        raw = gcmd.get(name, None)
        if raw is None or not raw.strip():
            return default
        kind = "whole numbers" if conv is int else "numbers"
        try:
            vals = [conv(v.strip()) for v in raw.split(",")]
        except ValueError:
            raise gcmd.error("KRAP: %s must be %s separated by commas"
                             " (got '%s')" % (name, kind, raw))
        if count is not None and len(vals) not in count:
            raise gcmd.error("KRAP: %s needs %s value%s (got '%s')" % (
                name, " or ".join(str(c) for c in count),
                "" if count == (1,) else "s", raw))
        for v in vals:
            if (above is not None and not v > above) or \
                    (minval is not None and v < minval):
                raise gcmd.error("KRAP: %s values must be %s %s (got '%s')"
                                 % (name, "above" if above is not None
                                    else "at least",
                                    above if above is not None else minval,
                                    raw))
        return vals

    # ---- config-time plan and placeholders -------------------------------
    def _config_zones(self, config):
        zones = []
        for sc in config.get_prefix_sections("krap_redzone"):
            name, lo, hi, enforce, probing = parse_zone(sc)
            z = Box(name, lo, hi,
                    sc.getboolean("enabled", True, note_valid=False),
                    enforce, probing)
            z.apply_margin(self.margin)
            zones.append(z)
        return zones

    def _apply_placeholders(self, config):
        """Put the planned values into the config before other sections
        read them. Any option whose value is just "krap" is replaced; the
        values are also published as [krap] qgl_points / mesh_min /
        mesh_max for Kalico's ${krap.option} substitution."""
        zones = self._config_zones(config)
        reach = self.planner.probe_reach()
        if not reach.valid(1.0):
            raise config.error("KRAP: the probe can't reach the bed;"
                               " check bed_min/bed_max and probe_offset")
        # as at runtime (_zone_list): QGL may pass over "probing: allow"
        # zones; the Z home spots still avoid them (homing isn't probing)
        qgl = self.planner.plan_qgl([z for z in zones
                                     if z.probing == "avoid"])
        learned = self.qgl_data.get("applied")
        self.qgl_source = "applied" if learned else None
        if not learned:
            tr = self.qgl_data.get("transitions", [])
            pts = [p for t in tr for p in t["pts"]]
            if pts:
                xs = [p[0] for p in pts]
                ys = [p[1] for p in pts]
                res = trusted_fit(tr, (min(xs) - 50, max(xs) + 50,
                                       min(ys) - 50, max(ys) + 50))
                if res is not None:
                    learned = [round(v, 2) for v in res[0]]
                    self.qgl_source = "fitted at startup"
        home, res = self.planner.centres(zones)
        probe_s = fmt_xy(*home[0]) if home else None
        home_s = fmt_xy(*home[1]) if home else None
        values = {
            ("safe_z_home", "home_xy_position"): home_s,
            ("beacon", "home_xy_position"): probe_s,
            ("bed_mesh", "zero_reference_position"): probe_s,
            ("resonance_tester", "probe_points"):
                ("%s, %s" % (fmt_xy(*res), _r(self.resonance_z))
                 if res else None),
            ("quad_gantry_level", "gantry_corners"):
                ("\n%.2f, %.2f\n%.2f, %.2f" % (learned[0], learned[2],
                                                 learned[1], learned[3])
                 if learned else None),
            ("bed_mesh", "mesh_min"): fmt_xy(reach.x0, reach.y0),
            ("bed_mesh", "mesh_max"): fmt_xy(reach.x1, reach.y1),
            ("quad_gantry_level", "points"):
                fmt_points(qgl) if qgl else None,
        }
        fc, me = config.fileconfig, config.get_name()
        for (sect, opt), val in values.items():
            if not (fc.has_section(sect) and fc.has_option(sect, opt)):
                continue
            raw = fc.get(sect, opt, raw=True)
            if raw.strip().lower() != PLACEHOLDER:
                continue
            if val is None and opt == "gantry_corners":
                raise config.error(
                    "KRAP: [quad_gantry_level] gantry_corners is 'krap' but"
                    " there isn't enough QGL data to work them out yet (needs"
                    " 3+ corrections from tilts of 0.1 mm or more). Put"
                    " numbers back for now, set qgl_log: True in [krap], run"
                    " a few QGLs from a tilted gantry, then switch back to"
                    " krap")
            if val is None:
                raise config.error(
                    "KRAP: [%s] %s is 'krap' but no set of points clears the"
                    " red zones" % (sect, opt))
            fc.set(sect, opt, val)
            self.applied["%s.%s" % (sect, opt)] = val.strip()
        # publish for ${krap.option}; read back so they count as used
        published = {"mesh_min": values[("bed_mesh", "mesh_min")],
                     "mesh_max": values[("bed_mesh", "mesh_max")]}
        if qgl:
            published["qgl_points"] = values[("quad_gantry_level", "points")]
        if home_s:
            published["home_xy"] = home_s
            published["home_probe_xy"] = probe_s
        if res:
            published["resonance_point"] = values[("resonance_tester",
                                                   "probe_points")]
        if not fc.has_section(me):
            fc.add_section(me)
        for opt, val in published.items():
            if not fc.has_option(me, opt):
                fc.set(me, opt, val)
            config.get(opt)
        if self.applied:
            logging.info("KRAP: filled placeholders %s",
                         ", ".join(sorted(self.applied)))

    # ---- BED_MESH_CALIBRATE override -------------------------------------
    def _handle_ready(self):
        if self.override_bed_mesh:
            self._wrap_bed_mesh()
        if self.profile_cmd == "BED_MESH_PROFILE" and (
                self.mesh_max_age or self.mesh_max_temp_diff):
            self.profile_cmd = self._wrap_command(
                "BED_MESH_PROFILE", "_KRAP_BED_MESH_PROFILE_BASE",
                self.cmd_BED_MESH_PROFILE,
                "BED_MESH_PROFILE, with KRAP's age check on LOAD")
        self._wrap_qgl_approach()
        if self.qgl_log:
            self._wrap_qgl()
        if any(z.probing == "allow" for z in self.zones.values()):
            self._wrap_probing("QUAD_GANTRY_LEVEL")
        if self.zones:
            self._wrap_g28()
        self.print_stats = self.printer.lookup_object("print_stats", None)
        if self.print_stats is None and any(
                z.enforce == "printing" for z in self.zones.values()):
            logging.warning("KRAP: no print_stats ([virtual_sdcard]):"
                            " 'enforce: printing' zones are never enforced")
        self._refresh_plan()

    def _wrap_probing(self, name):
        """While this command runs, "probing: allow" zones don't block."""
        if name in self._probing_wrapped:
            return
        orig = self.gcode.register_command(name, None)
        if orig is None:
            return
        self._probing_wrapped.add(name)

        def cmd(gcmd):
            self._probing += 1
            try:
                orig(gcmd)
            finally:
                self._probing -= 1
        self.gcode.register_command(
            name, cmd, desc=getattr(self.gcode, "gcode_help", {}).get(name))

    # ---- filled point masks (for the heightmap preview) -------------
    LOOSE_FILES = ("krap_qgl.json", "krap_mesh.json", "krap_scan_speed.json",
                   "krap_scan_speed.csv", "krap_bed_shape.stl",
                   "krap_bed_model.stl", "krap_cad_keepout.stl",
                   "krap_cad_keepout.step", "krap_slicer_orca_volumes.txt")

    def _move_loose_files(self):
        """Earlier versions wrote their files straight into the config
        folder: move them into the KRAP folder (once; never overwrites)."""
        if not self.cfg_dir or os.path.abspath(self.data_dir) == \
                os.path.abspath(self.cfg_dir):
            return
        moved = []
        for name in self.LOOSE_FILES:
            old = os.path.join(self.cfg_dir, name)
            new = os.path.join(self.data_dir, name)
            if os.path.isfile(old) and not os.path.exists(new):
                os.replace(old, new)
                moved.append(name)
        if moved:
            logging.info("KRAP: moved %s into %s", ", ".join(moved),
                         self.data_dir)

    def files_folder(self):
        """The KRAP folder relative to the config folder (for the page's
        download links), or None if it's outside it."""
        if not (self.cfg_dir and self.data_dir):
            return None
        rel = os.path.relpath(self.data_dir, self.cfg_dir)
        return None if rel.startswith("..") else rel.replace(os.sep, "/")

    def _where(self):
        rel = self.files_folder()
        return ("%s/ in the config folder" % rel) if rel else self.data_dir

    @staticmethod
    def _json_load(path, default):
        import json
        if not path:
            return default
        try:
            with open(path) as f:
                data = json.load(f)
            if isinstance(data, type(default)):
                return data
            raise ValueError("not a %s" % type(default).__name__)
        except (IOError, OSError):
            return default
        except ValueError:
            # set it aside: the next save would write over what's in it
            logging.exception("KRAP: %s can't be read; kept as %s.bad",
                              path, path)
            try:
                os.replace(path, path + ".bad")
            except OSError:
                pass
            return default

    def _remember_mask(self, bm, profile, measured):
        """Record which points of a saved mesh profile were filled in
        (measured None: none were), so the KRAP page can leave them out of
        its heightmap, and when and at what bed temperature it was made.
        The matrix sum identifies the mesh: if the profile is later
        replaced by one KRAP didn't make, the sum no longer matches and
        the record no longer applies."""
        import json
        try:
            zm = bm.get_mesh()
            pm = zm.get_probed_matrix()
            filled = [[i, j] for j, row in enumerate(measured or [])
                      for i, ok in enumerate(row) if not ok]
            # a new dict, not an edit: Klipper only sends status changes to
            # subscribers when the value is a different object
            masks = dict(self.mesh_masks)
            masks[profile] = {
                "nx": len(pm[0]), "ny": len(pm),
                "sum": round(sum(v for r in pm for v in r), 5),
                "filled": filled, "time": time.strftime("%Y-%m-%d %H:%M"),
                "made": round(time.time()), "bed": self._temps().get("bed")}
            # keep the newest few profiles
            for old in sorted(masks, key=lambda n: masks[n].get("time", "")
                              )[:-20]:
                del masks[old]
            self.mesh_masks = masks
            self.data_rev += 1
            if self.mesh_file:
                write_file(self.mesh_file, json.dumps(self.mesh_masks))
        except Exception:
            logging.exception("KRAP: could not record the filled points")

    # ---- QGL recording ------------------------------------------------------
    def _qgl_load(self):
        data = self._json_load(self.qgl_file, {})
        data.setdefault("transitions", [])
        data.setdefault("runs", [])
        return data

    def _qgl_save(self):
        import json
        if not self.qgl_file:
            return
        try:
            write_file(self.qgl_file, json.dumps(self.qgl_data, indent=1))
        except (IOError, OSError):
            logging.exception("KRAP: could not save %s", self.qgl_file)

    def _wrap_qgl_approach(self):
        """KRAP checks the legs between the QGL points, but QGL flies
        straight from wherever the toolhead is to its first point: get it
        there along a zone-safe route first."""
        qgl = self.printer.lookup_object("quad_gantry_level", None)
        if qgl is None or self._qgl_base:
            return
        base = self._wrap_command(
            "QUAD_GANTRY_LEVEL", "_KRAP_QGL_BASE", self.cmd_QUAD_GANTRY_LEVEL,
            "Quad gantry level, reached around the KRAP red zones")
        self._qgl_base = base if base != "QUAD_GANTRY_LEVEL" else None

    def cmd_QUAD_GANTRY_LEVEL(self, gcmd):
        if self.enabled and self.zones:
            self._qgl_approach()
        self._passthrough(gcmd, self._qgl_base)

    def _qgl_approach(self):
        qgl = self.printer.lookup_object("quad_gantry_level", None)
        ph = getattr(qgl, "probe_helper", None)
        pts = getattr(ph, "probe_points", None)
        th = self.printer.lookup_object("toolhead")
        homed = self.kin.get_status(self.reactor.monotonic()).get(
            "homed_axes", "") if self.kin is not None else ""
        if not pts or any(a not in homed for a in "xyz"):
            return                  # QGL reports these itself
        first = list(pts[0])
        if getattr(ph, "use_offsets", False):
            off = self.machine.offset
            first = [first[0] - off[0], first[1] - off[1]]
        z = getattr(ph, "horizontal_move_z", None)
        if z is not None and th.get_position()[2] < z:
            self._move_z(z)
        zones = [zn for zn in self.zones.values() if zn.enabled]
        try:
            self._goto_safe((first[0], first[1]),
                            min(getattr(th, "max_velocity", 200.) * 0.5, 300.),
                            zones)
        except self.printer.command_error:
            raise self.printer.command_error(
                "KRAP: no zone-safe way to the first QGL point %.1f,%.1f"
                % (first[0], first[1]))
        th.wait_moves()

    def _wrap_qgl(self):
        qgl = self.printer.lookup_object("quad_gantry_level", None)
        ph = getattr(qgl, "probe_helper", None)
        if qgl is None or ph is None or not hasattr(qgl, "gantry_corners") \
                or not callable(getattr(ph, "finalize_callback", None)):
            return
        if getattr(ph.finalize_callback, "_krap_wrapped", False):
            return
        self.qgl = qgl
        orig_fin = ph.finalize_callback

        def finalize(*args):
            rec = self._qgl_pass(args)
            if rec is not None:
                self._qgl_log_pass(rec)
            res = orig_fin(*args)       # raises on max_adjust: not recorded
            if rec is not None:
                self._qgl_record(rec)
            return res
        finalize._krap_wrapped = True
        ph.finalize_callback = finalize
        orig_cmd = self.gcode.register_command("QUAD_GANTRY_LEVEL", None)
        if orig_cmd is None:
            return

        def cmd(gcmd):
            self._qgl_run += 1
            self._qgl_prev = None
            self._qgl_start_run()
            result = "done"
            try:
                orig_cmd(gcmd)
            except Exception as e:
                result = "failed: %s" % (str(e).strip().splitlines() or
                                         ["error"])[0][:120]
                raise
            finally:
                self._qgl_prev = None
                self._qgl_end_run(result)
        self.gcode.register_command(
            "QUAD_GANTRY_LEVEL", cmd,
            desc="Quad gantry level (KRAP logs each run, see KRAP_QGL_LOG)")

    def _qgl_start_run(self):
        import time
        gc = getattr(self.qgl, "gantry_corners", None)
        # RETRY_TOLERANCE= is only read once QGL starts: this is the
        # configured value, replaced by the one in use at the end of the run
        tol = getattr(getattr(self.qgl, "retry_helper", None),
                      "default_retry_tolerance", None)
        self._qgl_cur = {
            "run": self._qgl_run,
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "corners": [[round(v, 2) for v in c] for c in gc] if gc else None,
            "tolerance": tol, "passes": [], "result": None}

    def _qgl_log_pass(self, rec):
        if self._qgl_cur is None:       # QGL run without the command wrapper
            self._qgl_run += 1
            self._qgl_start_run()
        pts, zs, adj = rec
        self._qgl_cur["passes"].append({
            "pts": [[round(x, 3), round(y, 3)] for x, y in pts],
            "z": [round(v, 6) for v in zs],
            "range": round(max(zs) - min(zs), 6),
            "adj": [round(v, 6) for v in adj]})

    def _qgl_end_run(self, result):
        run, self._qgl_cur = self._qgl_cur, None
        if not run or not run["passes"]:
            return
        run["result"] = result
        used = getattr(getattr(self.qgl, "retry_helper", None),
                       "retry_tolerance", None)
        if isinstance(used, (int, float)):
            run["tolerance"] = used
        runs = self.qgl_data.setdefault("runs", [])
        runs.append(run)
        del runs[:-100]
        self._qgl_save()

    def _qgl_pass(self, args):
        """(points, gantry-relative z, adjustment QGL will apply)"""
        try:
            if len(args) == 2:              # Kalico: (offsets, positions)
                off, positions = args
                pts = [(p[0] + off[0], p[1] + off[1]) for p in positions]
                zs = [-p[2] for p in positions]
            else:                           # Klipper: [ProbeResult]
                positions = args[0]
                pts = [(p.bed_x, p.bed_y) for p in positions]
                zs = [-p.bed_z for p in positions]
            if len(pts) != 4 or len(self.qgl.gantry_corners) != 2:
                return None
            gc = self.qgl.gantry_corners
            c = (gc[0][0], gc[1][0], gc[0][1], gc[1][1])
            return pts, zs, qgl_adjust(pts, zs, c)
        except Exception:
            logging.exception("KRAP: could not read QGL pass")
            return None

    def _qgl_record(self, rec):
        pts, zs, adj = rec
        prev = self._qgl_prev
        self._qgl_prev = rec
        if prev is None:
            return
        ppts, pzs, padj = prev
        if any(abs(a[0] - b[0]) > 0.5 or abs(a[1] - b[1]) > 0.5
               for a, b in zip(pts, ppts)):
            return
        t = {"pts": [[round(x, 3), round(y, 3)] for x, y in pts],
             "d": [round(a - b, 6) for a, b in zip(zs, pzs)],
             "a": [round(v, 6) for v in padj],
             "z": [round(v, 6) for v in pzs],
             "range": round(max(pzs) - min(pzs), 6),
             "run": self._qgl_run}
        tr = self.qgl_data["transitions"]
        tr.append(t)
        del tr[:-200]
        self._qgl_save()

    def _wrap_bed_mesh(self):
        """Take over BED_MESH_CALIBRATE so every caller (Mainsail,
        HelixScreen, macros) gets a mesh area that clears the red zones.

        Done at klippy:ready, after Beacon (config load) and any
        rename_existing macro (klippy:connect) have installed their
        versions, so KRAP always wraps the final one. The original stays
        callable as _KRAP_BED_MESH_BASE."""
        if self.mesh_base == "BED_MESH_CALIBRATE":
            self.mesh_base = self._wrap_command(
                "BED_MESH_CALIBRATE", "_KRAP_BED_MESH_BASE",
                self.cmd_BED_MESH_CALIBRATE,
                "Bed mesh limited to an area clear of the KRAP red zones")

    def _wrap_command(self, name, base, fn, desc):
        """Put fn in place of the G-code command `name`; the original stays
        callable as `base`, which is returned (or `name` when there was
        nothing to wrap)."""
        orig = self.gcode.register_command(name, None)
        if orig is None:
            logging.info("KRAP: no %s to wrap", name)
            return name
        self.gcode.register_command(base, orig,
                                    desc="%s as it was before KRAP" % name)
        self.gcode.register_command(name, fn, desc=desc)
        logging.info("KRAP: %s now goes through KRAP", name)
        return base

    def cmd_BED_MESH_CALIBRATE(self, gcmd):
        self._run_mesh(gcmd)

    @staticmethod
    def _read_mesh_config(config):
        """[bed_mesh] limits and probe_count, for scaling adaptive meshes
        the way Beacon and Klipper do. None if they can't be read."""
        if not config.has_section("bed_mesh"):
            return None
        bm = config.getsection("bed_mesh")
        try:
            mn = bm.getfloatlist("mesh_min", count=2, note_valid=False)
            mx = bm.getfloatlist("mesh_max", count=2, note_valid=False)
            cnt = bm.getintlist("probe_count", (3, 3), note_valid=False)
        except Exception:
            return None
        if len(cnt) == 1:
            cnt = (cnt[0], cnt[0])
        return {"rect": Rect(min(mn[0], mx[0]), min(mn[1], mx[1]),
                             max(mn[0], mx[0]), max(mn[1], mx[1])),
                "count": (cnt[0], cnt[1])}

    # ---- red zone registration / enforcement -----------------------------
    def add_zone(self, zone, config):
        if zone.name in self.zones:
            raise config.error("KRAP: duplicate red zone '%s'" % zone.name)
        zone.apply_margin(self.margin)
        self.zones[zone.name] = zone

    def _zone_list(self):
        """Zones the planner (mesh, QGL) avoids: every zone except those
        set to "probing: allow". Printing-only zones count too, because
        meshing and QGL usually run inside PRINT_START, while the print is
        already running."""
        return [z for z in self.zones.values() if z.probing == "avoid"]

    def _all_zones(self):
        return list(self.zones.values())

    def _printing_guard(self):
        """True when "enforce: printing" zones apply right now: only while
        a print is actively running (not standby, paused or finished)."""
        if self.print_stats is None:
            return False
        try:
            st = self.print_stats.get_status(self.reactor.monotonic())
            return st.get("state") == "printing"
        except Exception:
            logging.exception("KRAP: could not read print_stats")
            return True                     # fail safe: enforce

    def _homing_zones(self):
        """Enabled zones that apply to a home now. Ignores "probing":
        homing isn't a mesh."""
        guard = None
        out = []
        for z in self.zones.values():
            if not z.enabled:
                continue
            if z.enforce != "always":
                if guard is None:
                    guard = self._printing_guard()
                if not guard:
                    continue
            out.append(z)
        return out

    def _active_hit(self, start, end, accept=None):
        """(zone, None) for the zone a move would be blocked by now, or
        (None, zone) when only a printing-only zone that is off is hit.
        accept(zone): only zones it passes count."""
        guard = None
        idle_hit = None
        for z in self.zones.values():
            if not z.enabled or not z.blocks(start, end):
                continue
            if accept is not None and not accept(z):
                continue
            if z.probing == "allow" and self._probing > 0:
                continue
            if z.enforce == "always":
                return z, None
            if guard is None:
                guard = self._printing_guard()
            if guard:
                return z, None
            idle_hit = idle_hit or z
        return None, idle_hit

    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")
        kin = self.toolhead.get_kinematics()
        orig = getattr(kin, "check_move", None)
        if not callable(orig):
            raise self.printer.config_error(
                "KRAP: kinematics has no check_move(); this Klipper/Kalico"
                " version is not supported")
        self._setup_homing(kin)
        if getattr(orig, "_krap_wrapped", False):
            self.kin = kin
            return

        def krap_check_move(move):
            self._check_move(move)
            orig(move)

        krap_check_move._krap_wrapped = True
        # Instance attribute shadows the class method, so toolhead's
        # self.kin.check_move(move) now goes through KRAP first.
        kin.check_move = krap_check_move
        self.kin = kin
        logging.info("KRAP: red zone check installed on %s with %d zone(s)",
                     type(kin).__name__, len(self.zones))

    def _homed(self, zone=None):
        """Zones count once the require_homed axes are homed, or (for
        `zone`) once every axis that zone limits is: a zone limited only in
        Z is enforced as soon as Z is homed."""
        try:
            st = self.kin.get_status(self.reactor.monotonic())
            homed = st.get("homed_axes", "")
        except Exception:
            logging.exception("KRAP: could not read homed axes")
            return True  # fail safe: enforce
        if all(a in homed for a in self.require_homed):
            return True
        if zone is None:
            return False
        limited = [a for i, a in enumerate("xyz")
                   if zone.cfg_lo[i] != -INF or zone.cfg_hi[i] != INF]
        return bool(limited) and all(a in homed for a in limited)

    def _check_move(self, move):
        # a pass of an X/Y home starts from a forced position the toolhead
        # isn't at: skipped. The backstop at home_rails_begin judges only
        # the first pass, against the zones that count then (_home_sweep:
        # all once every require_homed axis but the one homing is homed,
        # else each zone whose limited axes other than the one homing
        # are); a later pass runs back
        # along the retract, which is checked. (The kinematics' own check
        # still runs after this one.)
        if self._exempt_depth > 0:
            return
        if not self.enabled or not self.zones:
            return
        # Positions are meaningless until the axes are homed; the homed
        # check only runs for zones a move actually hits.
        zone, _idle = self._active_hit(move.start_pos, move.end_pos,
                                       accept=self._homed)
        if zone is None:
            return
        raise move.move_error("KRAP: move enters red zone '%s'" % zone.name)

    # ---- homing: the backstop inside the home -----------------------------
    def _setup_homing(self, kin):
        """Hook the homing events; with zones configured, also wrap the
        toolhead's drip_move so the passes of an X/Y home skip the move
        check. With no zones nothing is wrapped and the handlers do
        nothing."""
        rails = getattr(kin, "rails", None)
        xy = None
        if isinstance(rails, (list, tuple)) and len(rails) >= 2:
            try:
                if (rails[0].get_name() == "stepper_x"
                        and rails[1].get_name() == "stepper_y"):
                    xy = (rails[0], rails[1])
            except Exception:
                logging.exception("KRAP: could not read the kinematics' rails")
        if xy is not None:
            self._xy_rails, self._homing_supported = xy, True
        else:
            logging.info("KRAP: homing checks off: the kinematics' first two"
                         " rails aren't stepper_x and stepper_y (%s)",
                         type(kin).__name__)
        reg = self.printer.register_event_handler
        reg("homing:home_rails_begin", self._on_home_rails_begin)
        reg("homing:home_rails_end", self._on_home_rails_end)
        reg("stepper_enable:motor_off", self._on_motor_off)
        if not self.zones or not self._homing_supported:
            return
        orig = getattr(self.toolhead, "drip_move", None)
        if not callable(orig):
            logging.info("KRAP: toolhead has no drip_move(); X/Y homing"
                         " passes keep the move check")
            return
        if getattr(orig, "_krap_wrapped", False):
            return

        def krap_drip_move(*args, **kwargs):
            newpos = args[0] if args else kwargs.get("newpos")
            if not self._homing_pass(newpos):
                return orig(*args, **kwargs)
            self._exempt_depth += 1
            try:
                return orig(*args, **kwargs)
            finally:
                self._exempt_depth -= 1

        krap_drip_move._krap_wrapped = True
        # Instance attribute, as for check_move: homing.py's
        # self.toolhead.drip_move(...) now comes here first.
        self.toolhead.drip_move = krap_drip_move

    def _homing_pass(self, newpos):
        """True for a drip move that is a pass of the X/Y home under way:
        it moves that axis and no other. A stale axis can only exempt a
        drip along that axis alone; _xy_home_axis is cleared by begin, end,
        motor_off and the G28 finally."""
        axis = self._xy_home_axis
        if axis is None or newpos is None:
            return False
        try:
            cur = self.toolhead.get_position()
            for i in range(3):
                moved = abs(newpos[i] - cur[i]) > 1e-6     # mm: float noise
                if moved != (i == axis):
                    return False
            return True
        except Exception:
            logging.exception("KRAP: could not read a drip move")
            return False                    # fail safe: keep the check

    def _home_sweep(self, axis, rail, pos, homed, lift_z=None):
        """(zone, a_start, a_end) for a home of X or Y (axis 0 or 1): the
        zone its sweep from its start to its endstop would cross, or None.
        The start is the real position if the axis is homed, else its
        travel limit away from the endstop. Every zone counts once every
        require_homed axis but this one is in homed (homed_axes); before
        that, as in the move check (_homed), only a zone whose limited axes
        other than this one are all homed (None if there is none). With Z
        homed it is judged at pos's Z; without, at lift_z (the G28's lift,
        _g28_lift_z; see sweep_hit) if given, else with every zone full
        height."""
        info = rail.get_homing_info()
        a_end = info.position_endstop
        far_limit = None
        if AXES[axis] in homed:
            a_start = pos[axis]
        else:
            lo, hi = rail.get_range()
            a_start = far_limit = lo if info.positive_dir else hi
        zones = self._homing_zones()
        if not (set(self.require_homed) - {AXES[axis]}) <= set(homed):
            # the axis homing counts as homed: the home marks it so at its
            # forced start, which is what the move check sees in the pass
            zones = [z for z in zones
                     if set(limited_axes(z)) - {AXES[axis]} <= set(homed)]
            if not zones:
                return None, a_start, a_end
        zone = sweep_hit(zones, axis, a_start, a_end, pos,
                         "z" in homed, far_limit,
                         None if "z" in homed else lift_z)
        return zone, a_start, a_end

    def _on_home_rails_begin(self, homing_state, rails):
        """The backstop: refuse a home of the main kinematics' X or Y rail
        (matched by identity) whose sweep would cross a zone. Raising here
        fails the home, and klippy then turns the motors off. Z rails and
        other modules' rails are ignored."""
        self._xy_home_axis = None           # first, whatever follows
        if not self.enabled or not self.zones or not self._homing_supported:
            return
        axis = None
        try:
            for rail in rails:
                a = None
                for i, xy in enumerate(self._xy_rails):
                    if rail is xy:
                        a = i
                if a is None:
                    continue
                pos = self.toolhead.get_position()
                homed = self.kin.get_status(
                    self.reactor.monotonic())["homed_axes"]
                # the G28's lift (safe_z_home's or Beacon's) only if it
                # happened and nothing has moved Z since (Beacon's
                # home_gcode_pre_* hooks run after it): Z still unhomed, at
                # the lift Z
                lift_z = self._lift_z
                if (lift_z is None or "z" in homed
                        or not abs(pos[2] - lift_z) <= 1e-6):  # NaN: dropped
                    lift_z = None
                zone, _start, _end = self._home_sweep(a, rail, pos, homed,
                                                      lift_z=lift_z)
                if zone is not None:
                    raise self.printer.command_error(
                        refuse_text(REFUSE_BACKSTOP, a, pos, zone))
                axis = a
        except self.printer.command_error:
            raise
        except Exception as e:
            # only a command_error may leave here: klippy shuts down on
            # anything else
            logging.exception("KRAP: the homing check failed")
            raise self.printer.command_error(
                FAULT % (str(e) or type(e).__name__,))
        self._xy_home_axis = axis

    def _on_home_rails_end(self, *args):
        self._xy_home_axis = None

    def _on_motor_off(self, *args):
        # any arguments: some forks send print_time, mainline and Kalico none
        self._xy_home_axis = None

    # ---- homing: the check at G28, before anything moves -----------------
    def _wrap_g28(self):
        """Wrap the command whose every call reaches the homing code, so a
        home is judged with the positions it starts from: G28 itself, or
        the command a [gcode_macro G28] renamed with rename_existing (the
        macro calls it). Under [homing_override] that is G28 too: the
        override's script sends its G28s back through it (_g28_check).
        Done at klippy:ready, after rename macros (klippy:connect) and
        safe_z_home and homing_override (config load) have taken G28."""
        if self._g28_name is not None:
            return
        name = "G28"
        for _n, obj in self.printer.lookup_objects("gcode_macro"):
            renamed = getattr(obj, "rename_existing", None)
            if getattr(obj, "alias", None) == "G28" and renamed is not None:
                name = renamed.upper()
        desc = getattr(self.gcode, "gcode_help", {}).get(name)
        orig = self.gcode.register_command(name, None)
        if orig is None:
            logging.info("KRAP: no %s to wrap; homes are checked inside the"
                         " home only", name)
            return
        self._g28_orig, self._g28_name = orig, name
        self.gcode.register_command(name, self._krap_g28, desc=desc)
        logging.info("KRAP: %s checks homes against the red zones", name)

    def _krap_g28(self, gcmd):
        # KRAP's handler for G28 (or the command a G28 macro renamed). A
        # comment, not a docstring: Kalico would take a docstring as the
        # command's help text.
        prev = self._lift_z
        try:
            # A': safe_z_home or Beacon's homing sets Z to 0 and lifts it by
            # z_hop before X/Y home, so low zones are judged at that lift; a
            # Z left over from before the motors went off is never trusted
            self._lift_z = self._g28_lift_z()
            self._g28_check(gcmd)
            self._g28_orig(gcmd)
        finally:
            self._lift_z = prev
            # no X/Y home outlives its G28, failed or not
            self._xy_home_axis = None

    def _g28_lift_z(self):
        """The lifter's z_hop if the command KRAP wraps is the G28 of a
        known lifter, safe_z_home or Beacon's homing helper ([beacon]
        home_xy_position), and it will lift Z (z_hop above 0, Z not homed
        now), else None: every zone then counts as full height while Z
        isn't homed."""
        try:
            # a plain function has no __self__; a rename macro's renamed
            # command is the lifter's handler itself
            owner = getattr(self._g28_orig, "__self__", None)
            beacon = self.printer.lookup_object("beacon", None)
            lifters = (self.printer.lookup_object("safe_z_home", None),
                       getattr(beacon, "homing_helper", None))
            if owner is None or not any(owner is o for o in lifters):
                return None
            z = getattr(owner, "z_hop", 0.)
            # any float is accepted there: below 0 lowers Z, 0 doesn't lift
            if not (isinstance(z, (int, float)) and math.isfinite(z)
                    and z > 0):
                return None
            homed = self.kin.get_status(self.reactor.monotonic())["homed_axes"]
            if "z" in homed:
                return None
            return float(z)
        except Exception:
            logging.exception("KRAP: could not read the G28's z_hop")
            return None                     # full height: the safe side

    def _g28_check(self, gcmd):
        """Refuse a G28 before anything moves when an axis it homes would
        sweep through a red zone at the other axis's known position. An
        axis whose cross axis homes earlier in this G28 is left to the
        backstop inside the home (_on_home_rails_begin). So is one whose
        cross axis isn't homed: the backstop judges it only against the
        zones whose limited axes are homed, which leaves out every zone
        that limits the cross axis (_home_sweep). In move mode the
        clearance axis goes to _g28_clearance instead."""
        if not self.enabled or not self._homing_supported:
            return
        try:
            override = self.printer.lookup_object("homing_override", None)
            # an outer G28 that [homing_override] runs its script for (no
            # axis named, or one of its axes): not judged here; the G28s
            # its script sends come back through here with in_script set.
            # Without in_script, every G28 is judged.
            if override is not None and not getattr(override, "in_script",
                                                    True):
                named = [a for a in "XYZ" if gcmd.get(a, None) is not None]
                ov_axes = str(getattr(override, "axes", "XYZ")).upper()
                if not named or any(a in ov_axes for a in named):
                    return
            pos = self.toolhead.get_position()
            homed = self.kin.get_status(self.reactor.monotonic())["homed_axes"]
            for a, b, kind in g28_plan(g28_axes(gcmd), homed,
                                       self.home_y_first):
                if (self.homing_clearance == "move"
                        and a == self.homing_axis):
                    self._g28_clearance(gcmd, a, b, kind, pos, homed)
                    # B may have moved
                    pos = self.toolhead.get_position()
                    continue
                if kind != "known":
                    # B homes earlier in this G28: the backstop judges A at
                    # B's real post-home position. B unknown: the backstop
                    # judges A only against the zones whose limited axes
                    # are homed, so none that limits B
                    continue
                # Z unhomed: at the lift if this G28 runs one (_lift_z set:
                # safe_z_home's or Beacon's), not at the Z reported now;
                # else every zone full height
                zone, _start, _end = self._home_sweep(
                    a, self._xy_rails[a], pos, homed, lift_z=self._lift_z)
                if zone is not None:
                    raise self.printer.command_error(
                        refuse_text(REFUSE_G28, a, pos, zone))
        except self.printer.command_error:
            raise
        except Exception as e:
            # only a command_error may leave here (fail closed)
            logging.exception("KRAP: the homing check failed")
            raise self.printer.command_error(
                FAULT % (str(e) or type(e).__name__,))

    def _predict_post_home(self, rail):
        """Where a home of this X/Y rail leaves it: on its endstop
        (mainline, and Kalico without use_sensorless_homing), or
        retract_dist off it toward the travel on Kalico with
        use_sensorless_homing, which retracts again after the home."""
        hi = rail.get_homing_info()
        pos = hi.position_endstop
        if (getattr(hi, "use_sensorless_homing", False)
                and hi.retract_dist > 0):
            pos += -hi.retract_dist if hi.positive_dir else hi.retract_dist
        return pos

    def _clearance_target(self, b_axis, rail_b, zone):
        """The zone's face on B's homing side (the end B's endstop is at):
        where move mode puts B before A homes."""
        if rail_b.get_homing_info().positive_dir:
            return zone.hi[b_axis]
        return zone.lo[b_axis]

    def _lift_top(self, zone, homed):
        """The zone's top when lifting Z can clear it (Z homed, the top
        finite and within Z's travel), else None: the advice then isn't
        'lift Z', which couldn't work."""
        top = zone.hi[2]
        if ("z" in homed and math.isfinite(top)
                and top <= self.machine.z_travel[1]):
            return top
        return None

    def _g28_clearance(self, gcmd, a, b, kind, pos, homed):
        """homing_clearance: move, for a G28 that homes the clearance axis
        a, with b the other of X/Y and kind from g28_plan. Refuses with a
        precise message, or moves b to the homing-side face of the zone
        a's sweep would cross and lets the home run. Moves only through
        toolhead.manual_move, so the move check sees every move; it counts
        a zone only once the axes the zone limits are homed, so with a not
        homed, b's move is first judged here over a's whole travel."""
        rail_a, rail_b = self._xy_rails[a], self._xy_rails[b]
        A, B = AXES[a].upper(), AXES[b].upper()
        err = self.printer.command_error
        if kind == "unknown":
            if self._homing_zones():
                raise err(B_UNKNOWN % (B, A, B))
            return
        if kind == "earlier":
            # b homes first in this G28: judge a at b's predicted end. A hit
            # means that end is inside the zone's b range (it can't be
            # crossed along a otherwise)
            at = list(pos)
            at[b] = self._predict_post_home(rail_b)
            zone, _s, _e = self._home_sweep(a, rail_a, at, homed + AXES[b],
                                            lift_z=self._lift_z)
            if zone is None:
                return
            if zone.lo[b] == -INF and zone.hi[b] == INF:
                # no bound on b: no move of b can clear it (the span text)
                raise err(refuse_text(REFUSE_G28, a, at, zone))
            # Z homed: the hit was at the current Z, below a top if the
            # zone has one, and lifting Z clears it
            top = self._lift_top(zone, homed)
            face = self._clearance_target(b, rail_b, zone)
            lo, hi = rail_b.get_range()
            if not lo <= face <= hi:        # beyond travel, or open (inf)
                if top is not None:
                    raise err(POST_HOME_INSIDE_LOW % (
                        B, B, at[b], zone.name, fmt_range(zone, b), top))
                raise err(POST_HOME_INSIDE % (B, B, at[b], zone.name,
                                              fmt_range(zone, b)))
            if top is not None:
                raise err(COLD_BLOCKED_LOW % (B, B, at[b], A, zone.name,
                                              fmt_range(zone, b), B, face, A,
                                              top))
            raise err(COLD_BLOCKED % (B, B, at[b], A, zone.name,
                                      fmt_range(zone, b), B, face, A))
        # "known": b was homed before this G28 and doesn't home before a.
        # Z unhomed: judged at the lift; on a hit Z_UNKNOWN still refuses
        # below, since b's move would run before the lift
        zone, _s, _e = self._home_sweep(a, rail_a, pos, homed,
                                        lift_z=self._lift_z)
        if zone is None:
            return
        if zone.lo[b] == -INF and zone.hi[b] == INF:
            # no bound on b: no move of b can clear it (the span text)
            raise err(refuse_text(REFUSE_G28, a, pos, zone))
        post = self._predict_post_home(rail_b)
        if zone.lo[b] < post < zone.hi[b]:
            top = self._lift_top(zone, homed)
            if top is not None:
                # the hit was at the current Z, below the zone's top
                raise err(POST_HOME_INSIDE_LOW % (
                    B, B, post, zone.name, fmt_range(zone, b), top))
            raise err(POST_HOME_INSIDE % (B, B, post, zone.name,
                                          fmt_range(zone, b)))
        target = self._clearance_target(b, rail_b, zone)
        lo, hi = rail_b.get_range()
        if not lo <= target <= hi:
            raise err(refuse_text(REFUSE_G28, a, pos, zone))
        if "z" not in homed:
            raise err(Z_UNKNOWN % (B, zone.name, A, B))
        # the Z the lift ends at, which the move and the home then run at
        hop = min(self.homing_z_hop, self.machine.z_travel[1])
        zm = max(pos[2], hop)
        zones = self._homing_zones()
        if AXES[a] in homed:
            # the lift (if any), then the straight move along b at the
            # lifted Z and at Z as it is now; no L-shaped route that would
            # also move a (chat 2026-11-15 D2)
            cur = list(pos[:3])
            up = [cur[0], cur[1], zm]
            segs = [(cur, up)] if zm > cur[2] else []
            for start in (up, cur):
                end = list(start)
                end[b] = target
                segs.append((start, end))
            for start, end in segs:
                hit = find_hit(zones, start, end)
                if hit is not None:
                    raise err(MOVE_BLOCKED % (B, target, A, pos[a], hit.name,
                                              A))
        else:
            # a unknown: b's move swept over a's whole travel
            a_lo, a_hi = rail_a.get_range()
            b_lo, b_hi = min(pos[b], target), max(pos[b], target)
            for z in zones:
                if (z.lo[b] < b_hi and z.hi[b] > b_lo
                        and z.lo[a] < a_hi and z.hi[a] > a_lo):
                    raise err(A_UNKNOWN % (A, B, z.name, B))
        # before anything moves: a's sweep with b at the target, at Z now
        # and at the lifted Z (chat P5)
        at = list(pos)
        at[b] = target
        for zv in (pos[2], zm):
            at[2] = zv
            hit, _s, _e = self._home_sweep(a, rail_a, at, homed)
            if hit is not None:
                raise err(refuse_text(REFUSE_G28, a, at, hit))
        if pos[2] < hop:
            self.toolhead.manual_move([None, None, hop], HOMING_Z_HOP_SPEED)
        coord = [None, None, None]
        coord[b] = target
        self.toolhead.manual_move(coord, HOMING_CLEARANCE_SPEED)
        self.toolhead.wait_moves()
        # the same sweep again, from where the toolhead really is now
        now = self.toolhead.get_position()
        hit, _s, _e = self._home_sweep(a, rail_a, now, homed)
        if hit is not None:
            raise err(refuse_text(REFUSE_G28, a, now, hit))
        gcmd.respond_info(MOVED % (B, pos[b], target, A, zone.name))

    # ---- cached plan for get_status (read by the KRAP page) --------------
    def _refresh_plan(self):
        self._plan_parts = None
        try:
            m, zones = self.machine, self._zone_list()
            reach = self.planner.probe_reach()
            mesh, _ = self.planner.plan_mesh(zones)
            qgl = self.planner.plan_qgl(zones)
            home, res = self.planner.centres(self._all_zones())
            self.plan = {
                "error": None,
                "travel": m.travel.as_list(),
                "home_xy": list(home[1]) if home else None,
                "home_probe_xy": list(home[0]) if home else None,
                "resonance_xy": [round(res[0], 2), round(res[1], 2)]
                if res else None,
                "orca_volumes": orca_volumes(
                    export_boxes([z for z in zones if z.enabled], m.travel,
                                 m.z_travel), m.z_travel),
                "bed": m.bed.as_list(),
                "bed_defined": m.bed_defined,
                "probe_offset": list(m.offset),
                "probe_offset_source": m.offset_src,
                "probe_inset": m.inset,
                "scan_direction": m.direction,
                "scan_overscan": m.overscan,
                "scan_source": m.scan_src,
                "probe_reach": reach.as_list(),
                "full_mesh": mesh.as_list() if mesh else None,
                "full_mesh_coverage": (round(mesh.area() / reach.area(), 4)
                                       if mesh and reach.valid() else None),
                "qgl_points": ([[round(x, 3), round(y, 3)] for x, y in qgl]
                               if qgl else None),
                "applied": dict(self.applied),
                "full_mesh_mode": "single",
                "full_mesh_scans": None,
                "full_mesh_path": None,
                "full_mesh_unreached": [],
                "bed_mesh_override": self.mesh_base != "BED_MESH_CALIBRATE",
                "qgl_corners": {
                    "current": ([round(v, 2) for v in (
                        self.qgl.gantry_corners[0][0],
                        self.qgl.gantry_corners[1][0],
                        self.qgl.gantry_corners[0][1],
                        self.qgl.gantry_corners[1][1])]
                        if self.qgl is not None else None),
                    "applied": self.qgl_data.get("applied"),
                    "corrections": len(self.qgl_data.get("transitions", [])),
                },
            }
            parts = {"reach": reach, "mesh": mesh, "qgl": qgl, "home": home,
                     "res": res, "continuous": None, "multi": None}
            cont = (self._plan_continuous(zones)
                    if self.full_mesh == "continuous" else None)
            if cont and any(not c for row in cont[3] for c in row):
                parts["continuous"] = cont
                grid, rows, path, reached = cont
                n = sum(1 for row in reached for c in row if c)
                xo, yo = m.offset
                self.plan.update({
                    "full_mesh_mode": "continuous",
                    "full_mesh_path": [[round(x + xo, 3), round(y + yo, 3)]
                                       for x, y in path],
                    "full_mesh_rect": grid.rect.as_list(),
                    "full_mesh_rows": [len({r[0] for r in rows}),
                                       sorted({i1 - i0 + 1
                                               for _j, i0, i1 in rows})],
                    "full_mesh_coverage": round(
                        n / float(grid.nx * grid.ny), 4),
                    "full_mesh_unreached": [
                        [round(grid.xs[i], 3), round(grid.ys[j], 3)]
                        for j in range(grid.ny) for i in range(grid.nx)
                        if not reached[j][i]],
                })
            elif self.full_mesh in ("continuous", "multi"):
                planned = self._plan_multi(zones)
                if planned and len(planned[1]) > 1:
                    parts["multi"] = planned
                    grid, scans, covered = planned
                    n = sum(1 for row in covered for c in row if c)
                    self.plan.update({
                        "full_mesh_mode": "multi",
                        "full_mesh_scans": [grid.rect_of(ix).as_list()
                                            for ix in scans],
                        "full_mesh_coverage": round(
                            n / float(grid.nx * grid.ny), 4),
                        "full_mesh_unreached": [
                            [round(grid.xs[i], 3), round(grid.ys[j], 3)]
                            for j in range(grid.ny) for i in range(grid.nx)
                            if not covered[j][i]],
                    })
            self._plan_parts = parts
        except Exception as e:
            logging.exception("KRAP: plan failed")
            self.plan = {"error": str(e)}

    # ---- status / commands -----------------------------------------------
    def get_status(self, eventtime):
        st = {
            "enabled": self.enabled,
            "margin": self.margin,
            "zones": {n: z.get_status() for n, z in self.zones.items()},
            "last_mesh": self.last_mesh,
            "mesh_masks": self.mesh_masks,
            "printing_guard": self._printing_guard(),
            "speed_test": self.speed_test,
            "scan_tests": self.scan_tests,
            "data_rev": self.data_rev,
            "files_folder": self.files_folder(),
        }
        st.update(self.plan)
        return st

    def _get_zone(self, gcmd):
        name = gcmd.get("ZONE")
        zone = self.zones.get(name)
        if zone is None:
            raise gcmd.error("KRAP: unknown red zone '%s'" % name)
        return zone

    cmd_KRAP_ZONES_help = "List KRAP red zones"

    def cmd_KRAP_ZONES(self, gcmd):
        lines = ["KRAP red zones: %s (margin %.2f mm)"
                 % ("ENABLED" if self.enabled else "DISABLED", self.margin)]
        if not self.zones:
            lines.append("  (none configured)")
        guard = self._printing_guard()
        for z in self.zones.values():
            mode = ""
            if z.enforce == "printing":
                mode = " (while printing: %s)" % ("enforced now" if guard
                                                  else "not now")
            if z.probing == "allow":
                mode += " (mesh/QGL may pass over it)"
            lines.append("  %s [%s] %s%s" % (z.name, "on" if z.enabled
                                              else "off", z.describe(), mode))

        gcmd.respond_info("\n".join(lines))

    cmd_KRAP_SET_help = ("Enable/disable KRAP globally or one zone (move and"
                         " homing checks): KRAP_SET ENABLE=0|1 [ZONE=name]")

    def cmd_KRAP_SET(self, gcmd):
        enable = bool(gcmd.get_int("ENABLE", minval=0, maxval=1))
        if gcmd.get("ZONE", None) is None:
            self.enabled = enable
            gcmd.respond_info("KRAP red zones %s"
                              % ("enabled" if enable else "DISABLED"))
        else:
            zone = self._get_zone(gcmd)
            zone.enabled = enable
            gcmd.respond_info("KRAP red zone '%s' %s"
                              % (zone.name, "enabled" if enable
                                 else "DISABLED"))
        self._refresh_plan()

    cmd_KRAP_TEST_help = ("Check a move from the current position (or"
                          " X0/Y0/Z0) to X/Y/Z against the red zones")

    def cmd_KRAP_TEST(self, gcmd):
        cur = self.printer.lookup_object("toolhead").get_position()
        start = [gcmd.get_float(a.upper() + "0", cur[i])
                 for i, a in enumerate(AXES)]
        end = [gcmd.get_float(a.upper(), start[i])
               for i, a in enumerate(AXES)]
        zone, idle = self._active_hit(start, end)
        path = "(%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f)" % (
            tuple(start) + tuple(end))
        if zone is None and idle is not None:
            gcmd.respond_info("KRAP: clear now %s, but '%s' blocks it while"
                              " printing" % (path, idle.name))
        elif zone is None:
            gcmd.respond_info("KRAP: clear %s" % path)
        else:
            gcmd.respond_info("KRAP: BLOCKED by '%s' %s" % (zone.name, path))

    def _object_area(self, margin):
        box = object_bounds(self.printer, self.reactor)
        if box is None:
            return None
        return Rect(box.x0 - margin, box.y0 - margin,
                    box.x1 + margin, box.y1 + margin)

    cmd_KRAP_MESH_help = ("BED_MESH_CALIBRATE over the largest area whose"
                          " scan stays out of the red zones. ADAPTIVE=1"
                          " limits it to the printed objects. Other"
                          " parameters are passed through.")

    def cmd_KRAP_MESH(self, gcmd):
        self._run_mesh(gcmd)

    @staticmethod
    def _xy(gcmd, name):
        raw = gcmd.get(name, None)
        if raw is None:
            return None
        try:
            x, y = [float(v) for v in raw.split(",")]
        except ValueError:
            raise gcmd.error("KRAP: %s must be X,Y" % name)
        return x, y

    def _beacon_scan(self, gcmd):
        """True when this call will reach Beacon's own scan, whose ADAPTIVE
        only ever shrinks the area it is given (safe to pass through)."""
        try:
            gc = self.gcode
            handlers = getattr(gc, "ready_gcode_handlers", None) or {}
            fn = handlers.get(self.mesh_base)
            helper = handler_owner(fn)
            if type(helper).__name__ != "BeaconMeshHelper":
                return False
            params = gcmd.get_command_parameters()
            if "PROBE" in params:
                return False
            if params.get("METHOD", "beacon").lower() != "beacon":
                return False
            default = helper.beacon.default_probe_method
            return params.get("PROBE_METHOD", default).lower() == "proximity"
        except Exception:
            return False

    def _stock_adaptive_area(self, objects_area):
        """Area Klipper's own mesher would use for ADAPTIVE: the objects
        plus margin, limited only by the [bed_mesh] config limits."""
        if self.mesh_cfg is None:
            return None
        return objects_area.intersect(self.mesh_cfg["rect"])

    def _area_clear(self, rect, zones):
        reach = self.planner.probe_reach()
        if not rect.valid(1.0):
            return False
        if (rect.x0 < reach.x0 or rect.y0 < reach.y0
                or rect.x1 > reach.x1 or rect.y1 > reach.y1):
            return False
        return not any(rect.overlaps(o)
                       for o in self.planner.mesh_obstacles(zones))

    def _scaled_count(self, rect):
        """Probe count that keeps the configured point spacing (same rule
        Beacon and Klipper use for adaptive meshes)."""
        import math
        if self.mesh_cfg is None:
            return None
        base, (cx, cy) = self.mesh_cfg["rect"], self.mesh_cfg["count"]
        sx, sy = base.x1 - base.x0, base.y1 - base.y0
        if sx <= 0 or sy <= 0:
            return None
        nx = int(math.ceil(cx * (rect.x1 - rect.x0) / sx))
        ny = int(math.ceil(cy * (rect.y1 - rect.y0) / sy))
        low = 4 if max(nx, ny) > 6 and min(nx, ny) < 4 else 3
        return max(nx, low), max(ny, low)

    # ---- multi-scan full mesh ---------------------------------------------
    def _goto_safe(self, target, speed, zones=None):
        """Move the nozzle (XY only) to target along a route that avoids
        the red zones (`zones`, default the ones the planner avoids):
        straight, or an L either way, or via the middle."""
        th = self.printer.lookup_object("toolhead")
        cur = th.get_position()
        if zones is None:
            zones = self._zone_list()
        start = (cur[0], cur[1])
        reach = self.planner.probe_reach()
        xo, yo = self.machine.offset
        mid = ((reach.x0 + reach.x1) / 2. - xo, (reach.y0 + reach.y1) / 2. - yo)
        route = clear_route(self.planner, zones, start, target, mid)
        if route is None:
            raise self.printer.command_error(
                "KRAP: no clear route to the next mesh area")
        for p in route:
            th.manual_move([p[0], p[1], None], speed)

    def _mesh_counts(self, gcmd):
        v = self._num_list(gcmd, "PROBE_COUNT", conv=int, minval=3,
                           count=(1, 2))
        return None if v is None else (v[0], v[-1])

    def _mesh_grid(self, counts=None):
        """The full-mesh grid over the reachable bed, or None. Points:
        counts (an explicit PROBE_COUNT) if given, else mesh_spacing if
        set, else [bed_mesh] probe_count."""
        if self.mesh_cfg is None:
            return None
        region = self.planner.probe_reach().intersect(self.mesh_cfg["rect"])
        if not region.valid(1.0):
            return None
        if self.mesh_spacing and not counts:
            counts = tuple(max(3, int(round(span / sp)) + 1) for span, sp in
                           ((region.x1 - region.x0, self.mesh_spacing[0]),
                            (region.y1 - region.y0, self.mesh_spacing[1])))
        counts = counts or self.mesh_cfg["count"]
        return Grid(region, counts[0], counts[1])

    def _plan_multi(self, zones, counts=None):
        """(grid, scans, covered) for a stitched full mesh, or None."""
        grid = self._mesh_grid(counts)
        if grid is None:
            return None
        scans, covered = plan_cover(grid, self.planner.mesh_obstacles(zones),
                                    self.max_scans)
        return grid, scans, covered

    def _plan_continuous(self, zones, counts=None):
        """One serpentine scan whose rows are each as wide as the red zones
        allow: narrow between the front motors, full width beyond them.
        Returns (grid, rows, path, reached) or None. rows: [(j, i0, i1)],
        path: nozzle XY points for Beacon to fly."""
        if self.machine.direction != "x":
            return None
        grid = self._mesh_grid(counts)
        if grid is None:
            return None
        obstacles = self.planner.mesh_obstacles(zones)

        def seg_clear(x0, x1, y):
            r = Rect(x0, y, x1, y)
            return not any(r.overlaps(o) for o in obstacles)

        # every clear stretch of every row (an island obstacle, e.g. a
        # wiper, splits a row in two)
        row_ints = []
        for j, y in enumerate(grid.ys):
            ints, start = [], None
            for i in range(grid.nx + 1):
                ok = (i < grid.nx and seg_clear(grid.xs[i], grid.xs[i], y)
                      and (start is None
                           or seg_clear(grid.xs[i - 1], grid.xs[i], y)))
                if ok and start is None:
                    start = i
                elif not ok and start is not None:
                    if i - 1 - start + 1 >= 2:
                        ints.append((start, i - 1))
                    start = None
                    if i < grid.nx and seg_clear(grid.xs[i], grid.xs[i], y):
                        start = i
            row_ints.append(ints)
        # blocks: stretches stacked in consecutive rows, one per gap layout
        # (boustrophedon cells); a block is scanned as one zigzag
        blocks, open_ = [], []
        for j, ints in enumerate(row_ints):
            same = (len(ints) == len(open_) and ints and all(
                a[0] <= b[1] and b[0] <= a[1]
                for a, b in zip(ints, [blk[-1][1:] for blk in open_])))
            if not same:
                blocks.extend(open_)
                open_ = [[] for _ in ints]
            for blk, (i0, i1) in zip(open_, ints):
                blk.append((j, i0, i1))
        blocks.extend(open_)
        blocks = [b for b in blocks if b]
        rows = [r for b in blocks for r in b]
        if len(rows) < 3:
            return None
        xo, yo = self.machine.offset
        ovs = self.machine.overscan
        zl = [z for z in zones if z.enabled]

        def clear_route(pts):
            return (all(self.planner.nozzle_ok(zl, p) for p in pts[1:])
                    and not any(find_hit(zl, pts[k], pts[k + 1], 2)
                                for k in range(len(pts) - 1)))
        # nozzle Ys of the clear rows: candidate lanes for detours
        lanes = sorted({grid.ys[j] - yo for j, ints in enumerate(row_ints)
                        if ints})

        def connect(a, b):
            return shortest_detour(a, b, lanes, clear_route)

        def legs(blk, rev_rows, first_ltr):
            seq = list(reversed(blk)) if rev_rows else list(blk)
            out = []
            for n, (j, i0, i1) in enumerate(seq):
                y = grid.ys[j] - yo
                a, b = grid.xs[i0] - xo - ovs, grid.xs[i1] - xo + ovs
                ltr = first_ltr if n % 2 == 0 else not first_ltr
                out.append(((a, y), (b, y)) if ltr else ((b, y), (a, y)))
            return out
        path, prev = [], None
        todo = list(blocks)
        while todo:
            # front-most blocks first; among those, the nearest corner to
            # enter by that a zone-free route reaches
            j0 = min(b[0][0] for b in todo)
            front = [b for b in todo if b[0][0] == j0]
            choice = None
            for pool in (front, todo):
                opts = []
                for cand in pool:
                    for rr in (False, True):
                        for ltr in (True, False):
                            lg = legs(cand, rr, ltr)
                            d = 0. if prev is None else math.hypot(
                                lg[0][0][0] - prev[0], lg[0][0][1] - prev[1])
                            opts.append((d, cand[0][1], rr, not ltr, cand, lg))
                opts.sort(key=lambda t: t[:4])
                for _d, _i, _rr, _l, cand, lg in opts:
                    if prev is None or connect(prev, lg[0][0]) is not None:
                        choice = (cand, lg)
                        break
                if choice:
                    break
            if choice is None:
                return None
            blk, legs_ = choice
            todo.remove(blk)
            for start, end in legs_:
                if prev is not None:
                    route = connect(prev, start)
                    if route is None:
                        return None
                    path.extend(route[:-1])
                path.extend([start, end])
                prev = end
        reached = [[False] * grid.nx for _ in range(grid.ny)]
        for j, i0, i1 in rows:
            for i in range(i0, i1 + 1):
                reached[j][i] = True
        return grid, rows, path, reached

    # ---- plumbing shared by the full-bed mesh modes ---------------------
    # what KRAP sets itself on the base command; everything else is passed on
    MESH_OWN_PARAMS = ("PROFILE", "MESH_MIN", "MESH_MAX", "PROBE_COUNT",
                       "ADAPTIVE", "ADAPTIVE_MARGIN")

    def _mesh_target(self):
        """bed_mesh, when it can take a mesh KRAP builds; else None."""
        bm = self.printer.lookup_object("bed_mesh", None)
        if bm is None or not all(hasattr(bm, n) for n in (
                "get_mesh", "set_mesh", "save_profile")):
            return None
        return bm

    def _pass_on(self, gcmd):
        """(profile, the user's other parameters for the base command)."""
        params = gcmd.get_command_parameters()
        extra = " ".join("%s=%s" % kv for kv in params.items()
                         if kv[0].upper() not in self.MESH_OWN_PARAMS)
        return params.get("PROFILE", "default"), extra

    def _base_mesh(self, area_args, counts, profile, extra):
        """One scan by the real BED_MESH_CALIBRATE."""
        cmd = "%s %s PROBE_COUNT=%d,%d PROFILE=%s" % (
            self.mesh_base, area_args, counts[0], counts[1], profile)
        if extra:
            cmd += " " + extra
        self.gcode.run_script_from_command(cmd)

    def _save_filled(self, bm, cls, mp, matrix, measured, profile, xs, ys,
                     gcmd, rect, **record):
        """Slope-fill the points not measured, make the mesh active, save
        it as `profile` and note it for the KRAP page. gcmd: say so in the
        console. Returns how many points were filled."""
        filled = surface_fill(matrix, measured, xs, ys)
        try:
            mesh = cls(mp, profile)
        except TypeError:
            mesh = cls(mp)
        mesh.build_mesh(matrix)
        bm.set_mesh(mesh)
        bm.save_profile(profile)
        self._remember_mask(bm, profile, measured)
        record.update({
            "rect": rect, "requested": rect, "adaptive": False,
            "adaptive_mode": None, "filled": filled,
            "filled_points": [[round(xs[i], 3), round(ys[j], 3)]
                              for j in range(len(ys)) for i in range(len(xs))
                              if not measured[j][i]]})
        self.last_mesh = record
        if gcmd is not None:
            gcmd.respond_info("KRAP: %d points filled from their measured"
                              " neighbours; saved as '%s'"
                              % (filled, profile))
        return filled

    def _continuous_mesh(self, gcmd, zones):
        """Full mesh in one Beacon scan along a custom path. Beacon's own
        sampling, zero reference and matrix code do the work; KRAP swaps in
        the path for this one call and fills in the points the path
        can't reach. Returns False when that isn't possible here."""
        bm = self._mesh_target()
        if bm is None or not self._beacon_scan(gcmd):
            return False
        helper = handler_owner(
            self.gcode.ready_gcode_handlers.get(self.mesh_base))
        if not all(callable(getattr(helper, n, None))
                   for n in ("_generate_path", "_generate_matrix")):
            return False
        planned = self._plan_continuous(zones, self._mesh_counts(gcmd))
        if planned is None:
            return False
        grid, rows, path, reached = planned
        n_reached = sum(1 for row in reached for c in row if c)
        if n_reached == grid.nx * grid.ny:
            return False             # nothing in the way: plain scan
        profile, extra = self._pass_on(gcmd)
        speed = gcmd.get_float("SPEED", 100., above=0.)
        widths = sorted({i1 - i0 + 1 for _j, i0, i1 in rows})
        gcmd.respond_info(
            "KRAP: continuous mesh, %d rows (%s points wide), %d of %d points"
            " on the path" % (len({r[0] for r in rows}),
                              "/".join(map(str, widths)),
                              n_reached, grid.nx * grid.ny))
        orig_matrix = helper._generate_matrix

        def gen_matrix(raw_clusters, mask):
            matrix, faulty = orig_matrix(raw_clusters, mask)
            # cells the path never visits are left uninitialised by Beacon;
            # give them a finite stand-in, KRAP replaces them below
            vals = [float(matrix[(y, x)]) for (x, y) in raw_clusters
                    if reached[y][x] and matrix[(y, x)] == matrix[(y, x)]]
            stand_in = _median(vals) if vals else 0.
            for y in range(grid.ny):
                for x in range(grid.nx):
                    if not reached[y][x] and (x, y) not in raw_clusters:
                        matrix[(y, x)] = stand_in
            return matrix, faulty
        helper._generate_path = lambda: list(path)
        helper._generate_matrix = gen_matrix
        try:
            self._goto_safe(path[0], speed)
            self._base_mesh(grid.mesh_args(grid.rect), (grid.nx, grid.ny),
                            profile, extra)
        finally:
            for n in ("_generate_path", "_generate_matrix"):
                helper.__dict__.pop(n, None)
        zm = bm.get_mesh()
        mp = zm.get_mesh_params() if zm is not None else None
        if (mp is None or mp["x_count"] != grid.nx or mp["y_count"] != grid.ny):
            raise self.printer.command_error(
                "KRAP: continuous mesh result not in the expected form")
        self._save_filled(
            bm, type(zm), dict(mp), [list(r) for r in zm.get_probed_matrix()],
            reached, profile, grid.xs, grid.ys, gcmd, rect=grid.rect.as_list(),
            path=[[round(x + self.machine.offset[0], 3),
                   round(y + self.machine.offset[1], 3)] for x, y in path])
        return True

    # ---- rapid_scan adapter (Klipper / Kalico native bed mesh) ----------
    def plan_rapid(self, points, zref, zones):
        """Serpentine rapid-scan path over an arbitrary bed_mesh point list
        (mesh coordinates), reading only points the probe can reach.
        Returns {"path": [((x, y), read)], "order": [index or "Z"],
        "reached": set(index)} or None."""
        xo, yo = self.machine.offset
        ovs = self.machine.overscan
        obstacles = self.planner.mesh_obstacles(zones)
        zl = [z for z in zones if z.enabled]

        def noz(p):
            return (p[0] - xo, p[1] - yo)

        def seg_clear(a, b):
            r = Rect(min(a[0], b[0]), min(a[1], b[1]),
                     max(a[0], b[0]), max(a[1], b[1]))
            return not any(r.overlaps(o) for o in obstacles)

        def move_clear(a, b):
            na, nb = noz(a), noz(b)
            return (self.planner.nozzle_ok(zl, nb)
                    and not find_hit(zl, na, nb, 2))
        rows = {}
        for idx, (x, y) in enumerate(points):
            rows.setdefault(round(y, 3), []).append((x, y, idx))
        # every clear stretch of every row (an island obstacle such as a
        # wiper splits a row), grouped into blocks of stacked stretches
        row_st = []
        for y in sorted(rows):
            row = sorted(rows[y])
            sts, cur = [], []
            for x, yy, idx in row:
                ok = seg_clear((x, yy), (x, yy))
                if ok and cur and not seg_clear((cur[-1][0], cur[-1][1]),
                                                (x, yy)):
                    sts.append(cur)
                    cur = []
                if ok:
                    cur.append((x, yy, idx))
                elif cur:
                    sts.append(cur)
                    cur = []
            if cur:
                sts.append(cur)
            row_st.append(sts)
        blocks, open_ = [], []
        for sts in row_st:
            same = (len(sts) == len(open_) and sts and all(
                a[0][0] <= b[-1][-1][0] and b[-1][0][0] <= a[-1][0]
                for a, b in zip(sts, open_)))
            if not same:
                blocks.extend(open_)
                open_ = [[] for _ in sts]
            for blk, st in zip(open_, sts):
                blk.append(st)
        blocks.extend(b for b in open_ if b)
        blocks = [b for b in blocks if b]
        if not blocks:
            return None
        lanes = sorted({sts[0][0][1] for sts in row_st if sts})
        path, order, reached, prev = [], [], set(), None

        def route(a, b):
            return shortest_detour(a, b, lanes, lambda pts: all(
                move_clear(pts[k], pts[k + 1]) for k in range(len(pts) - 1)))

        def seq(blk, rev_rows, first_ltr):
            out = []
            for n, st in enumerate(reversed(blk) if rev_rows else blk):
                ltr = first_ltr if n % 2 == 0 else not first_ltr
                out.append(st if ltr else list(reversed(st)))
            return out
        todo = list(blocks)
        stretches = []
        cursor = None
        while todo:
            front_y = min(b[0][0][1] for b in todo)
            front = [b for b in todo if b[0][0][1] == front_y]
            choice = None
            for pool in (front, todo):
                opts = []
                for cand in pool:
                    for rr in (False, True):
                        for ltr in (True, False):
                            sq = seq(cand, rr, ltr)
                            p0 = (sq[0][0][0], sq[0][0][1])
                            d = 0. if cursor is None else math.hypot(
                                p0[0] - cursor[0], p0[1] - cursor[1])
                            opts.append((d, sq[0][0][0], rr, not ltr,
                                         id(cand), cand, sq))
                opts.sort(key=lambda t: t[:5])
                for o in opts:
                    p0 = (o[6][0][0][0], o[6][0][0][1])
                    if cursor is None or route(cursor, p0) is not None:
                        choice = (o[5], o[6])
                        break
                if choice:
                    break
            if choice is None:
                return None
            todo.remove(choice[0])
            stretches.extend(choice[1])
            cursor = (choice[1][-1][-1][0], choice[1][-1][-1][1])
        for pts in stretches:
            first, last = (pts[0][0], pts[0][1]), (pts[-1][0], pts[-1][1])
            step = 1. if pts[-1][0] >= pts[0][0] else -1.
            lead = (first[0] - step * ovs, first[1]) if ovs else first
            if ovs and not (seg_clear(lead, first) and move_clear(lead, first)):
                lead = first
            if prev is None:
                path.append((lead, False))
            else:
                r = route(prev, lead)
                if r is None:
                    return None
                path.extend((p, False) for p in r)
            # read the first point (a zero-length move when there is no
            # lead-in, exactly like the stock path generators do)
            path.append((first, True))
            order.append(pts[0][2])
            reached.add(pts[0][2])
            for x, y, idx in pts[1:]:
                path.append(((x, y), True))
                order.append(idx)
                reached.add(idx)
            prev = last
            tail = (last[0] + step * ovs, last[1]) if ovs else last
            if ovs and seg_clear(last, tail) and move_clear(last, tail):
                path.append((tail, False))
                prev = tail
        if zref is not None:
            if not self.planner.nozzle_ok(zl, noz(zref)):
                return None
            r = route(prev, tuple(zref))
            if r is None:
                return None
            path.extend((p, False) for p in r[:-1])
            path.append((tuple(zref), True))
            order.append("Z")
        return {"path": path, "order": order, "reached": reached}

    def _rapid_backend(self, bm):
        bmc = getattr(bm, "bmc", None)
        h = getattr(bmc, "probe_helper", None)
        if h is not None and callable(getattr(h, "_generate_rapid_path",
                                               None)) \
                and hasattr(h, "finalize_callback") \
                and hasattr(h, "probe_points"):
            return "kalico", bmc, h
        pm = getattr(bmc, "probe_mgr", None)
        rsh = getattr(pm, "rapid_scan_helper", None)
        if pm is not None and rsh is not None and all(
                hasattr(pm, n) for n in ("iter_rapid_path", "get_base_points",
                                         "get_zero_ref_mode", "substitutes")) \
                and hasattr(rsh, "finalize_callback"):
            return "klipper", bmc, pm
        return None

    def _eddy_bed_mesh_patched(self, pm):
        """True if bed_mesh will rapid-scan with eddy-ng. Asks the code
        Klipper has loaded first: a bed_mesh.py patched (or reverted by an
        update) after Klipper started doesn't count until a restart. Falls
        back to eddy-ng's installer marker in the file."""
        code = getattr(getattr(type(pm), "start_probe", None), "__code__",
                       None)
        consts = getattr(code, "co_consts", ())
        if "probe_eddy_current" in consts:
            return False
        if "eddy" in consts:
            return True
        try:
            path = getattr(sys.modules.get(type(pm).__module__), "__file__",
                           None)
            if not path:
                return False
            with open(path, "r") as f:
                return "#eddy-ng" in f.read()
        except Exception:
            return False

    @staticmethod
    def _eddy_ng(name):
        """An eddy probe that isn't mainline's own (eddy-ng)."""
        return "eddy" in name and not name.startswith("probe_eddy_current")

    def _decline_rapid(self, gcmd, probe_name, eddy_tip):
        """Tell the user, once per klippy session, that the mesh falls back
        to stitched scans. Returns False for the caller to return."""
        if not self._rapid_decline_told:
            self._rapid_decline_told = True
            msg = DECLINE_NOTICE % probe_name
            if eddy_tip:
                msg += DECLINE_EDDY_TIP
            gcmd.respond_info(msg)
        return False

    def _kalico_scan_probe(self, gcmd):
        """The probe Kalico's bed_mesh would scan with, or None: PROBE= or
        the default through probe_list (ProbeList.get_command_probe), else
        the plain probe object."""
        plist = self.printer.lookup_object("probe_list", None)
        if plist is None:
            return self.printer.lookup_object("probe", None)
        try:
            return plist.get_command_probe(gcmd, None)
        except self.printer.command_error:
            return None

    def _rapid_mesh(self, gcmd, zones):
        """Full-bed METHOD=rapid_scan on Klipper/Kalico's own bed mesh: KRAP
        supplies the scan path (reachable points only, routed around the
        red zones) and fills the rest. Returns False to fall back."""
        bm = self._mesh_target()
        if bm is None:
            return False
        backend = self._rapid_backend(bm)
        if backend is None:
            return False
        kind, bmc, obj = backend
        # only take over if bed mesh will really run a rapid scan; otherwise
        # it would probe the full grid point by point (into the red zones)
        if kind == "klipper":
            pprobe = self.printer.lookup_object("probe", None)
            if pprobe is None:
                return False
            try:
                name = pprobe.get_status(None).get("name", "")
            except Exception:
                return False
            if not rapid_scan_probe_ok(name):
                return False
        grid = self._mesh_grid(self._mesh_counts(gcmd))
        if grid is None:
            return False
        # dry run on the grid bed_mesh will generate
        pts = [(x, y) for y in grid.ys for x in grid.xs]
        plan = self.plan_rapid(pts, None, zones)
        if plan is None or len(plan["reached"]) == len(pts):
            return False
        # Kalico's bed_mesh rapid-scans with whichever probe it resolves
        # (PROBE= or the default) if that probe has begin_collect_distance.
        # Copy that gate and decline before anything moves or is swapped;
        # there is no runtime catch, so the two can't disagree.
        if kind == "kalico":
            probe = self._kalico_scan_probe(gcmd)
            if not hasattr(getattr(probe, "mcu_probe", None),
                           "begin_collect_distance"):
                return self._decline_rapid(
                    gcmd, getattr(probe, "name", "this probe"), False)
        # mainline's bed_mesh only rapid-scans with probe_eddy_current;
        # eddy-ng's installer patches that gate. Decline before anything
        # moves, rather than let bed_mesh probe point by point.
        if kind == "klipper" and not name.startswith("probe_eddy_current") \
                and not self._eddy_bed_mesh_patched(obj):
            return self._decline_rapid(gcmd, name, self._eddy_ng(name))
        profile, extra = self._pass_on(gcmd)
        state = {"used": False, "plan": None, "points": None,
                 "fell_back": False}
        zones_now = zones

        def is_probe_mode(mode):
            return getattr(mode, "name", str(mode)).upper().endswith("PROBE")

        restore = []
        if kind == "kalico":
            # Kalico's retry and alternate-direction loop isn't reachable
            # from bed_mesh: probe_finalize returns nothing, so
            # _start_rapid_scan makes one pass, and these two swaps see
            # one path and one result set.
            helper = obj
            orig_gen = helper._generate_rapid_path
            orig_fin = helper.finalize_callback

            def gen():
                if getattr(bmc, "substituted_indices", None) or \
                        getattr(bmc, "radius", None) is not None:
                    return orig_gen()
                allpts = [tuple(p[:2]) for p in helper.probe_points]
                zref = allpts.pop() if is_probe_mode(
                    getattr(bmc, "zero_reference_mode", None)) else None
                p = self.plan_rapid(allpts, zref, zones_now)
                if p is None:
                    raise self.printer.command_error(
                        "KRAP: no clear rapid scan path for this mesh")
                state.update(used=True, plan=p, points=allpts, zref=zref)
                xo, yo = helper.probe_offsets[:2]
                return [((x - xo, y - yo), cap) for (x, y), cap in p["path"]]

            def fin(offsets, results):
                if not state["used"]:
                    return orig_fin(offsets, results)
                xo, yo = offsets[:2]
                # each result to the nearest planned point (within 0.05 mm);
                # every point on the path must have its reading
                cell = {}
                for r in results:
                    key = (int(round((r[0] + xo) * 10)),
                           int(round((r[1] + yo) * 10)))
                    cell.setdefault(key, []).append(r)

                def find(x, y):
                    kx, ky = int(round(x * 10)), int(round(y * 10))
                    best = None
                    for ix in (kx - 1, kx, kx + 1):
                        for iy in (ky - 1, ky, ky + 1):
                            for r in cell.get((ix, iy), ()):
                                d = math.hypot(r[0] + xo - x, r[1] + yo - y)
                                if d <= 0.05 and (best is None or
                                                  d < best[0]):
                                    best = (d, r)
                    return None if best is None else best[1]
                reached = state["plan"]["reached"]
                got, missing = {}, 0
                for i, (x, y) in enumerate(state["points"]):
                    r = find(x, y)
                    if r is not None:
                        got[i] = r
                    elif i in reached:
                        missing += 1
                if missing or not got:
                    raise self.printer.command_error(
                        "KRAP: rapid scan returned no reading for %d of the"
                        " %d points on its path: mesh not made"
                        % (missing or len(reached), len(reached)))
                med = _median(r[2] for r in got.values())
                full = []
                for i, (x, y) in enumerate(state["points"]):
                    r = got.get(i)
                    # unreachable points: a placeholder, filled in later
                    full.append(list(r) if r is not None
                                else [x - xo, y - yo, med])
                if state["zref"] is not None:
                    r = find(*state["zref"])
                    if r is None:
                        raise self.printer.command_error(
                            "KRAP: zero reference was not probed")
                    full.append(list(r))
                return orig_fin(offsets, full)
            helper._generate_rapid_path = gen
            helper.finalize_callback = fin
            restore = [lambda: helper.__dict__.pop("_generate_rapid_path",
                                                    None),
                       lambda: setattr(helper, "finalize_callback", orig_fin)]
        else:
            pm = obj
            # read before swapping anything, so a missing helper leaves
            # bed_mesh untouched
            ph = getattr(pm, "probe_helper", None)
            if ph is None:
                return False
            rsh = pm.rapid_scan_helper
            orig_iter = pm.iter_rapid_path
            orig_fin = rsh.finalize_callback

            def it():
                if pm.substitutes or getattr(pm, "is_round", False):
                    for v in orig_iter():
                        yield v
                    return
                base = [tuple(p[:2]) for p in pm.get_base_points()]
                zref = (tuple(pm.zero_ref_pos[:2])
                        if is_probe_mode(pm.get_zero_ref_mode()) else None)
                p = self.plan_rapid(base, zref, zones_now)
                if p is None:
                    raise self.printer.command_error(
                        "KRAP: no clear rapid scan path for this mesh")
                state.update(used=True, plan=p, points=base, zref=zref)
                for v in p["path"]:
                    yield v

            def fin(results):
                if not state["used"]:
                    return orig_fin(results)
                order = state["plan"]["order"]
                results = list(results)
                if len(results) != len(order):
                    raise self.printer.command_error(
                        "KRAP: rapid scan returned %d results for %d points"
                        % (len(results), len(order)))
                got, zres = {}, None
                for idx, r in zip(order, results):
                    if idx == "Z":
                        zres = r
                    else:
                        got[idx] = r
                med = _median(r.bed_z for r in got.values())
                r0 = results[0]
                full = []
                for i, (x, y) in enumerate(state["points"]):
                    r = got.get(i)
                    if r is None:
                        r = r0._replace(bed_x=x, bed_y=y, bed_z=med)
                    full.append(r)
                if zres is not None:
                    full.append(zres)
                return orig_fin(full)

            def no_point_probe(*args, **kwargs):
                # bed_mesh decided not to rapid-scan and is about to probe
                # point by point (into the red zones): do nothing, note it,
                # and let _rapid_mesh decline once the command returns
                state["fell_back"] = True
            pm.iter_rapid_path = it
            rsh.finalize_callback = fin
            ph.start_probe = no_point_probe
            restore = [lambda: pm.__dict__.pop("iter_rapid_path", None),
                       lambda: setattr(rsh, "finalize_callback", orig_fin),
                       lambda: ph.__dict__.pop("start_probe", None)]
        gcmd.respond_info(
            "KRAP: rapid scan around the red zones, %d of %d points on the"
            " path" % (len(plan["reached"]), len(pts)))
        try:
            # both rapid scans fly straight to their first point; get there
            # along a zone-safe route first
            sx, sy = plan["path"][0][0]
            xo, yo = self.machine.offset
            self._goto_safe((sx - xo, sy - yo),
                            gcmd.get_float("SPEED", 100., above=0.))
            self._base_mesh(grid.mesh_args(grid.rect), (grid.nx, grid.ny),
                            profile, extra)
        finally:
            for f in restore:
                f()
        if state["fell_back"]:
            return self._decline_rapid(gcmd, name, self._eddy_ng(name))
        if not state["used"]:
            gcmd.respond_info("KRAP: bed mesh did not use rapid scan; mesh"
                              " left as Klipper made it")
            return True
        return self._fill_after(bm, profile, state["points"],
                                state["plan"]["reached"], gcmd)

    def _fill_after(self, bm, profile, points, reached, gcmd):
        """Slope-fill the placeholder points of the mesh bed_mesh just
        built, then apply and save it."""
        zm = bm.get_mesh()
        mp = dict(zm.get_mesh_params())
        matrix = [list(r) for r in zm.get_probed_matrix()]
        xs = sorted({round(p[0], 3) for p in points})
        ys = sorted({round(p[1], 3) for p in points})
        if len(matrix) != len(ys) or len(matrix[0]) != len(xs):
            raise self.printer.command_error(
                "KRAP: mesh size doesn't match the scanned points")
        measured = [[False] * len(xs) for _ in ys]
        for i, (x, y) in enumerate(points):
            if i in reached:
                measured[ys.index(round(y, 3))][xs.index(round(x, 3))] = True
        self._save_filled(bm, type(zm), mp, matrix, measured, profile, xs, ys,
                          gcmd, rect=[xs[0], ys[0], xs[-1], ys[-1]])
        return True

    def _multi_mesh(self, gcmd, zones):
        """Full mesh from several Beacon/Klipper scans, stitched onto one
        grid. Returns False (and does nothing) when one scan is enough or
        the bed mesh interface isn't what KRAP expects."""
        bm = self._mesh_target()
        if bm is None or self.mesh_cfg is None:
            return False
        planned = self._plan_multi(zones, self._mesh_counts(gcmd))
        if planned is None:
            return False
        grid, scans, covered = planned
        region = grid.rect
        if len(scans) <= 1:
            return False
        profile, extra = self._pass_on(gcmd)
        speed = gcmd.get_float("SPEED", 100., above=0.)
        xo, yo = self.machine.offset
        npts = sum(1 for row in covered for c in row if c)
        gcmd.respond_info(
            "KRAP: full mesh in %d scans covering %d of %d points"
            % (len(scans), npts, grid.nx * grid.ny))
        parts, temp, template = [], [], None
        taken = set((bm.get_status(self.reactor.monotonic()).get("profiles")
                     or {}) if hasattr(bm, "get_status") else ())
        try:
            for k, ix in enumerate(scans):
                r = grid.rect_of(ix)
                cnt = (ix[1] - ix[0] + 1, ix[3] - ix[2] + 1)
                name = profile
                if k:
                    # a temporary profile: never one of the user's
                    n = k
                    while "krap_part_%d" % n in taken:
                        n += 1
                    name = "krap_part_%d" % n
                    taken.add(name)
                gcmd.respond_info(
                    "KRAP: scan %d/%d %s (%dx%d)"
                    % (k + 1, len(scans), r.fmt(), cnt[0], cnt[1]))
                self._goto_safe(((r.x0 + r.x1) / 2. - xo,
                                 (r.y0 + r.y1) / 2. - yo), speed)
                self._base_mesh(grid.mesh_args(r), cnt, name, extra)
                if k:
                    temp.append(name)       # saved now: ours to remove
                zm = bm.get_mesh()
                ok = zm is not None and all(
                    hasattr(zm, n) for n in ("get_probed_matrix",
                                             "get_mesh_params"))
                if ok:
                    mp = zm.get_mesh_params()
                    m = zm.get_probed_matrix()
                    ok = (mp["x_count"] == cnt[0] and mp["y_count"] == cnt[1]
                          and abs(mp["min_x"] - r.x0) < 0.05
                          and abs(mp["max_y"] - r.y1) < 0.05 + grid.PAD
                          and len(m) == cnt[1] and len(m[0]) == cnt[0])
                if not ok:
                    if k == 0:
                        gcmd.respond_info(
                            "KRAP: bed mesh result not in the expected form;"
                            " keeping the single largest scan")
                        return True
                    raise self.printer.command_error(
                        "KRAP: scan %d result not in the expected form"
                        % (k + 1))
                if template is None:
                    template = (type(zm), dict(mp))
                parts.append({(ix[0] + i, ix[2] + j): m[j][i]
                              for j in range(cnt[1]) for i in range(cnt[0])})
            # stitch: level each later scan to what's already there, and
            # note how well the shared points agree after levelling
            values, offsets, seams = dict(parts[0]), [], []
            for part in parts[1:]:
                shared = [p for p in part if p in values]
                off = 0.
                if shared:
                    off = _median(values[p] - part[p] for p in shared)
                offsets.append((off, len(shared)))
                res = [abs(values[p] - part[p] - off) for p in shared]
                seams.append({"shared": len(shared),
                              "median": round(_median(res), 4) if res else None,
                              "max": round(max(res), 4) if res else None})
                for p, v in part.items():
                    v += off
                    values[p] = (values[p] + v) / 2. if p in values else v
            matrix = [[values.get((i, j), 0.) for i in range(grid.nx)]
                      for j in range(grid.ny)]
            measured = [[(i, j) in values for i in range(grid.nx)]
                        for j in range(grid.ny)]
            cls, mp = template
            mp.update({"min_x": region.x0, "max_x": region.x1,
                       "min_y": region.y0, "max_y": region.y1,
                       "x_count": grid.nx, "y_count": grid.ny})
            filled = self._save_filled(
                bm, cls, mp, matrix, measured, profile, grid.xs, grid.ys,
                None, rect=region.as_list(),
                scans=[grid.rect_of(ix).as_list() for ix in scans],
                stitch_offsets=[round(o, 4) for o, _n in offsets],
                seams=seams)
        except Exception as e:
            if parts:
                # put back the first (largest) scan so a usable mesh is active
                try:
                    self.gcode.run_script_from_command(
                        "%s LOAD=%s" % (self.profile_cmd, profile))
                except Exception:
                    pass
            if isinstance(e, self.printer.command_error):
                raise
            raise self.printer.command_error(
                "KRAP: stitching the mesh failed (%s); the first scan is"
                " loaded as '%s'" % (e, profile))
        finally:
            for name in temp:
                try:
                    self.gcode.run_script_from_command(
                        "%s REMOVE=%s" % (self.profile_cmd, name))
                except Exception:
                    logging.exception("KRAP: could not remove %s", name)
        gcmd.respond_info(
            "KRAP: mesh stitched from %d scans, %d points filled from their"
            " neighbours; saved as '%s'" % (len(scans), filled, profile))
        for k, ((off, n), sm) in enumerate(zip(offsets, seams)):
            if not n:
                gcmd.respond_raw(
                    "!! KRAP: scan %d shares no points with the others, so it"
                    " couldn't be levelled to them: its height may be off by"
                    " a step" % (k + 2))
                continue
            msg = ("KRAP: scan %d levelled %+.4f mm over %d shared points;"
                   " they then differ by %.4f mm typically, %.4f at most"
                   % (k + 2, off, n, sm["median"], sm["max"]))
            if n < SEAM_MIN_SHARED or sm["max"] > SEAM_WARN_MM:
                gcmd.respond_raw("!! " + msg + " (weak seam: check this"
                                 " area of the mesh)")
            else:
                gcmd.respond_info(msg)
        return True

    def _passthrough(self, gcmd, base=None):
        """Run the wrapped original command with the same parameters."""
        params = gcmd.get_command_parameters()
        cmd = base or self.mesh_base
        if params:
            cmd += " " + " ".join("%s=%s" % kv for kv in params.items())
        self.gcode.run_script_from_command(cmd)

    def _run_mesh(self, gcmd):
        # zones set to "probing: allow" don't block the mesh's moves
        self._probing += 1
        before = self._mesh_accel_on()
        try:
            self._run_mesh_inner(gcmd)
        finally:
            self._probing -= 1
            if before is not None:
                self._set_accel(before)
        self._note_mesh_made()

    def _mesh_accel_on(self):
        """Switch to mesh_accel for a mesh; returns the acceleration to put
        back afterwards, or None when there's nothing to do."""
        if not self.mesh_accel:
            return None
        th = self.printer.lookup_object("toolhead")
        before = getattr(th, "max_accel", None)
        if before is None or abs(before - self.mesh_accel) < 1e-6:
            return None
        self._set_accel(self.mesh_accel)
        return before

    def _note_mesh_made(self):
        """Record when (and at what bed temperature) the mesh now loaded was
        made, if it's a saved profile that KRAP's own modes haven't already
        recorded."""
        bm = self.printer.lookup_object("bed_mesh", None)
        if bm is None or not (hasattr(bm, "get_mesh")
                              and hasattr(bm, "get_status")):
            return
        try:
            st = bm.get_status(self.reactor.monotonic())
            name = st.get("profile_name")
            zm = bm.get_mesh()
            if not name or name not in (st.get("profiles") or {}) or \
                    zm is None:
                return
            if self._mask_for(name, zm.get_probed_matrix()) is None:
                self._remember_mask(bm, name, None)
        except Exception:
            logging.exception("KRAP: could not note the new mesh")

    def _mask_for(self, name, pm):
        """KRAP's record of profile `name`, if it is of this very mesh."""
        mk = self.mesh_masks.get(name)
        if mk and mk.get("nx") == len(pm[0]) and mk.get("ny") == len(pm) \
                and abs(mk.get("sum", 0.)
                        - sum(v for r in pm for v in r)) < 1e-3:
            return mk
        return None

    cmd_BED_MESH_PROFILE_help = "BED_MESH_PROFILE, checked by KRAP on LOAD"

    def cmd_BED_MESH_PROFILE(self, gcmd):
        name = gcmd.get("LOAD", None)
        # judged before loading: a mesh refused or remade is never active
        problem = self._stale_mesh(name) if name is not None else None
        if problem is None:
            return self._passthrough(gcmd, self.profile_cmd)
        msg = "KRAP: mesh '%s' %s" % (name, problem)
        if self.mesh_stale_action == "error":
            raise gcmd.error(msg + " (mesh_stale_action: error; not loaded)")
        if self.mesh_stale_action == "rescan":
            gcmd.respond_info(msg + ": making it again")
            self.gcode.run_script_from_command(
                "BED_MESH_CALIBRATE PROFILE=%s" % name)
            return
        self._passthrough(gcmd, self.profile_cmd)
        gcmd.respond_raw("!! " + msg)

    def _stale_mesh(self, name):
        """Why the saved mesh `name` may no longer fit (too old, made at
        another bed temperature, or no record of it), or None (also when
        there's no such profile: bed_mesh says so itself)."""
        bm = self.printer.lookup_object("bed_mesh", None)
        if bm is None:
            return None
        st = bm.get_status(self.reactor.monotonic())
        pts = ((st.get("profiles") or {}).get(name) or {}).get("points")
        if not pts:
            return None
        rec = self._mask_for(name, pts)
        if rec is None or "made" not in rec:
            return "has no record of when it was made (made before KRAP"\
                " tracked it?)"
        why = []
        age = (time.time() - rec["made"]) / 3600.
        if self.mesh_max_age and age > self.mesh_max_age:
            why.append("is %.1f hours old (mesh_max_age %g)"
                       % (age, self.mesh_max_age))
        bed = self._temps().get("bed")
        if self.mesh_max_temp_diff and bed is not None and \
                rec.get("bed") is not None and \
                abs(bed - rec["bed"]) > self.mesh_max_temp_diff:
            why.append("was made at a bed of %.0f C, now %.0f C"
                       " (mesh_max_temp_diff %g)"
                       % (rec["bed"], bed, self.mesh_max_temp_diff))
        return " and ".join(why) or None

    def _run_mesh_inner(self, gcmd):
        params = gcmd.get_command_parameters()
        # round beds go through untouched. A disabled KRAP still keeps the
        # area clear of the zones (a mesh_min: krap placeholder spans them),
        # but doesn't stitch scans
        if "MESH_RADIUS" in params:
            return self._passthrough(gcmd)
        if not self.enabled:
            gcmd.respond_info("KRAP is off: the mesh area still avoids the"
                              " red zones")
        adaptive = gcmd.get_int("ADAPTIVE", 0)
        margin = gcmd.get_float("ADAPTIVE_MARGIN", self.adaptive_margin,
                                minval=0.)
        zones = self._zone_list()
        area = None
        mmin, mmax = self._xy(gcmd, "MESH_MIN"), self._xy(gcmd, "MESH_MAX")
        if mmin or mmax:
            reach = self.planner.probe_reach()
            mmin = mmin or (reach.x0, reach.y0)
            mmax = mmax or (reach.x1, reach.y1)
            area = Rect(min(mmin[0], mmax[0]), min(mmin[1], mmax[1]),
                        max(mmin[0], mmax[0]), max(mmin[1], mmax[1]))
        adaptive_used = False
        objects_area = None
        if adaptive:
            objects = self._object_area(margin)
            if objects is None:
                gcmd.respond_info("KRAP: no objects defined, meshing the"
                                  " full reachable bed")
            else:
                area = objects if area is None else area.intersect(objects)
                adaptive_used = True
                objects_area = objects
        if (area is None and not adaptive_used and self.enabled
                and self.full_mesh in ("continuous", "multi")
                and "PROBE_METHOD" not in params):
            if self.full_mesh == "continuous" and \
                    self._continuous_mesh(gcmd, zones):
                return
            if self.full_mesh == "continuous" and \
                    params.get("METHOD", "").lower() == "rapid_scan" and \
                    self._rapid_mesh(gcmd, zones):
                return
            if self._multi_mesh(gcmd, zones):
                return
        mesh, region = self.planner.plan_mesh(zones, area)
        if mesh is None and area is not None:
            gcmd.respond_info("KRAP: requested area is outside the reachable"
                              " bed, meshing the full reachable bed")
            area, adaptive_used = None, False
            mesh, region = self.planner.plan_mesh(zones)
        if mesh is None:
            raise gcmd.error("KRAP: no mesh area clears the red zones")
        skip = ("ADAPTIVE", "ADAPTIVE_MARGIN", "MESH_MIN", "MESH_MAX")
        extra = ["%s=%s" % (k, v) for k, v in params.items()
                 if k.upper() not in skip]
        # Adaptive: let the mesher do its own adaptive handling (keeps point
        # spacing, doesn't save over a profile) whenever that is safe.
        mode = None
        explicit_area = bool(self._xy(gcmd, "MESH_MIN")
                             or self._xy(gcmd, "MESH_MAX"))
        if adaptive_used:
            stock = self._stock_adaptive_area(objects_area)
            if self._beacon_scan(gcmd):
                mode = "beacon"      # Beacon only shrinks inside our area
            elif (not explicit_area and stock is not None
                  and self._area_clear(stock, zones)):
                mode = "stock"       # Klipper's own area is already safe
            else:
                mode = "krap"
        if mode in ("beacon", "stock"):
            extra += ["ADAPTIVE=1", "ADAPTIVE_MARGIN=%s" % (margin,)]
        if mode == "beacon" and "PROBE_COUNT" not in params and \
                not self.mesh_spacing:
            # Beacon scales its point count by how much ADAPTIVE shrinks the
            # area it's given, and we already hand it the print's area, so
            # it would scan the full count there: scale it ourselves
            cnt = self._scaled_count(mesh)
            if cnt:
                extra.append("PROBE_COUNT=%d,%d" % cnt)
        elif mode == "krap":
            if "PROBE_COUNT" not in params and not self.mesh_spacing:
                cnt = self._scaled_count(mesh)
                if cnt:
                    extra.append("PROBE_COUNT=%d,%d" % cnt)
            if "PROFILE" not in params:
                # Klipper only skips saving when it does ADAPTIVE itself;
                # keep this mesh away from the default profile.
                extra.append("PROFILE=krap_adaptive")
        if self.mesh_spacing and "PROBE_COUNT" not in params and \
                mode != "stock":
            cnt = [max(3, int(round(span / sp)) + 1) for span, sp in
                   ((mesh.x1 - mesh.x0, self.mesh_spacing[0]),
                    (mesh.y1 - mesh.y0, self.mesh_spacing[1]))]
            extra.append("PROBE_COUNT=%d,%d" % tuple(cnt))
        if region.area() - mesh.area() > 0.5:
            gcmd.respond_info(
                "KRAP: mesh %s (%.0f%% of the requested area; the rest"
                " would put the scan path in a red zone)"
                % (mesh.fmt(), 100. * mesh.area() / region.area()))
        else:
            gcmd.respond_info("KRAP: mesh %s" % mesh.fmt())
        self.last_mesh = {"rect": mesh.as_list(),
                          "requested": region.as_list(),
                          "adaptive": adaptive_used,
                          "adaptive_mode": mode}
        cmd = "%s MESH_MIN=%.2f,%.2f MESH_MAX=%.2f,%.2f" % (
            self.mesh_base, mesh.x0, mesh.y0, mesh.x1, mesh.y1)
        if extra:
            cmd += " " + " ".join(extra)
        self.gcode.run_script_from_command(cmd)

    cmd_KRAP_CENTER_help = ("Move the toolhead to the Z homing spot (bed"
                            " centre) or the centre of travel, around the red"
                            " zones. TARGET=bed|travel")

    def cmd_KRAP_CENTER(self, gcmd):
        target = gcmd.get("TARGET", "bed").lower()
        if target not in ("bed", "travel"):
            raise gcmd.error("KRAP: TARGET must be bed or travel")
        th = self.printer.lookup_object("toolhead")
        st = th.get_status(self.reactor.monotonic())
        if "x" not in st["homed_axes"] or "y" not in st["homed_axes"]:
            raise gcmd.error("KRAP: home X and Y first")
        home, res = self.planner.centres(self._all_zones())
        pt = (home[1] if home else None) if target == "bed" else res
        if pt is None:
            raise gcmd.error("KRAP: no safe spot for the %s centre" % target)
        speed = gcmd.get_float("SPEED", st["max_velocity"], above=0.)
        zones = [z for z in self.zones.values() if z.enabled]
        cur = th.get_position()
        start = (cur[0], cur[1])
        mid = ((self.machine.travel.x0 + self.machine.travel.x1) / 2.,
               (self.machine.travel.y0 + self.machine.travel.y1) / 2.)
        route = clear_route(self.planner, zones, start, pt, mid)
        if route is None:
            raise gcmd.error("KRAP: no clear route to the %s centre" % target)
        for q in route:
            th.manual_move([q[0], q[1], None], speed)
        gcmd.respond_info("KRAP: at the %s centre, X%.2f Y%.2f"
                          % (target, pt[0], pt[1]))

    cmd_KRAP_SCAN_SPEED_TEST_help = (
        "Find the fastest accurate mesh scan speed: slow reference scans,"
        " then scans at rising speeds compared against them. SPEEDS=50,100,..."
        " REF_SPEED=20 TOLERANCE=0.010 MAX_DEVIATION=0.025 ROWS=9"
        " LAYER_HEIGHT=0.2 (only to show the error as a share of a layer)")

    def _scan_backend(self):
        """'beacon', 'klipper' or 'kalico' (native rapid_scan), or None."""
        try:
            fn = self.gcode.ready_gcode_handlers.get(self.mesh_base)
            helper = handler_owner(fn)
            if type(helper).__name__ == "BeaconMeshHelper" and \
                    helper.beacon.default_probe_method == "proximity":
                return "beacon"
        except Exception:
            pass
        bm = self.printer.lookup_object("bed_mesh", None)
        rb = self._rapid_backend(bm) if bm is not None else None
        return rb[0] if rb else None

    def _zero_ref(self, bm):
        """[bed_mesh] zero_reference_position (as configured), or None."""
        for obj in (getattr(bm, "bmc", None), self._beacon_helper()):
            v = getattr(obj, "zero_ref_pos", None)
            if v is not None and len(v) >= 2:
                return (float(v[0]), float(v[1]))
        return None

    def _beacon_helper(self):
        try:
            h = handler_owner(self.gcode.ready_gcode_handlers.get(
                self.mesh_base))
            return h if type(h).__name__ == "BeaconMeshHelper" else None
        except Exception:
            return None

    def _temps(self):
        """Bed, nozzle, chamber and Beacon coil temperatures, for the test
        logs."""
        now = self.reactor.monotonic()
        out = {}
        heaters = self.printer.lookup_object("heaters", None)
        for name, key in (("heater_bed", "bed"), ("extruder", "nozzle")):
            try:
                t, target = heaters.lookup_heater(name).get_temp(now)
                out[key] = round(t, 2)
                out[key + "_target"] = round(target, 1)
            except Exception:
                pass
        names = ["temperature_sensor chamber", "heater_generic chamber",
                 "temperature_fan chamber", "temperature_sensor chamber_temp"]
        try:
            # any other temperature object with "chamber" in its name
            names += [n for n, _o in self.printer.lookup_objects()
                      if n.split()[0] in ("temperature_sensor",
                                          "temperature_fan", "heater_generic")
                      and "chamber" in n.lower() and n not in names]
        except Exception:
            pass
        for name in names:
            obj = self.printer.lookup_object(name, None)
            if obj is not None:
                try:
                    out["chamber"] = round(obj.get_status(now)["temperature"],
                                           2)
                    break
                except Exception:
                    pass
        helper = self._beacon_helper()
        coil = getattr(getattr(helper, "beacon", None), "last_temp", None)
        if coil is not None:
            out["coil"] = round(coil, 2)
        return out

    @staticmethod
    def _diff_stats(m, ref, dx, dy, along_y=False):
        """How scan m differs from ref: offset (uniform drift), tilt across
        X and Y (non-uniform drift), row alternation and the scan lag that
        best explains it (a reading delay along the scan direction shifts
        alternate rows opposite ways), and what's left once offset and tilt
        are removed (the part speed can cause): average, max and RMS, and
        RMS at the row ends (where the toolhead turns round) and in the
        middle. All in mm."""
        ny, nx = len(ref), len(ref[0])
        d = [[m[j][i] - ref[j][i] for i in range(nx)] for j in range(ny)]
        cx, cy = (nx - 1) * dx / 2., (ny - 1) * dy / 2.
        pts = [(i * dx - cx, j * dy - cy, d[j][i])
               for j in range(ny) for i in range(nx)]
        n = float(len(pts))
        off = sum(p[2] for p in pts) / n
        sxx = sum(p[0] * p[0] for p in pts)
        syy = sum(p[1] * p[1] for p in pts)
        sxy = sum(p[0] * p[1] for p in pts)
        sxz = sum(p[0] * p[2] for p in pts)
        syz = sum(p[1] * p[2] for p in pts)
        det = sxx * syy - sxy * sxy
        gx = (sxz * syy - syz * sxy) / det if det else 0.
        gy = (syz * sxx - sxz * sxy) / det if det else 0.
        rms = math.sqrt(sum((p[2] - off) ** 2 for p in pts) / n)
        worst = max(abs(p[2] - off) for p in pts)
        flat = [[d[j][i] - off - gx * (i * dx - cx) - gy * (j * dy - cy)
                 for i in range(nx)] for j in range(ny)]
        rms_flat = math.sqrt(sum(v * v for r in flat for v in r) / n)
        avg_flat = sum(abs(v) for r in flat for v in r) / n
        max_flat = max(abs(v) for r in flat for v in r)
        # the two points at each end of every scan row
        if along_y:
            ends = [flat[j][i] for i in range(nx) for j in range(ny)
                    if j < 2 or j >= ny - 2]
            mid = [flat[j][i] for i in range(nx) for j in range(2, ny - 2)]
        else:
            ends = [v for r in flat for i, v in enumerate(r)
                    if i < 2 or i >= nx - 2]
            mid = [v for r in flat for v in r[2:nx - 2]]
        q = lambda vs: math.sqrt(sum(v * v for v in vs) / len(vs)) \
            if vs else 0.
        # row alternation and lag work along the scan rows: with rows
        # along Y, turn the grids so each scan row is a list
        if along_y:
            fr = [list(c) for c in zip(*flat)]
            rr = [list(c) for c in zip(*ref)]
            step = dy
        else:
            fr, rr, step = flat, ref, dx
        rows = [sum(r) / len(r) for r in fr]
        ev = [v for k, v in enumerate(rows) if k % 2 == 0]
        od = [v for k, v in enumerate(rows) if k % 2 == 1]
        alt = (sum(ev) / len(ev) - sum(od) / len(od)) if ev and od else 0.
        # lag: flat ~= lag * sign(row) * dref/d(scan direction)
        num = den = 0.
        for j in range(len(fr)):
            sgn = 1. if j % 2 == 0 else -1.
            for i in range(1, len(fr[j]) - 1):
                g = (rr[j][i + 1] - rr[j][i - 1]) / (2. * step)
                num += fr[j][i] * sgn * g
                den += g * g
        lag = num / den if den > 1e-12 else None
        return {"rms": rms, "worst": worst, "offset": off,
                "tilt_x": gx * (nx - 1) * dx, "tilt_y": gy * (ny - 1) * dy,
                "row_alternation": alt, "lag_mm": lag, "rms_flat": rms_flat,
                "avg_flat": avg_flat, "max_flat": max_flat,
                "rms_ends": q(ends), "rms_middle": q(mid)}

    SPEED_CSV = (
        ("profile", "profile"), ("speed", "speed"), ("time", "time"),
        ("seconds", "seconds"), ("pass", "pass"),
        ("avg_mm", "avg_flat"), ("max_mm", "max_flat"),
        ("rms_mm", "rms_flat"), ("rms_row_ends_mm", "rms_ends"),
        ("rms_middle_mm", "rms_middle"), ("offset_mm", "offset"),
        ("tilt_x_mm", "tilt_x"), ("tilt_y_mm", "tilt_y"),
        ("scan_lag_mm", "lag_mm"), ("row_alternation_mm", "row_alternation"),
        ("rms_with_tilt_mm", "rms"), ("worst_with_tilt_mm", "worst"),
        ("samples", "samples"), ("invalid", "invalid"),
        ("clusters", "clusters"))

    def _write_speed_log(self, data):
        """krap_scan_speed.json (everything, matrices included) and
        krap_scan_speed.csv (one row per scan) in the KRAP folder.
        Returns the file names written."""
        rows = []
        for sc in data["scans"]:
            st = dict(sc.get("vs_ref") or sc.get("vs_ref_a") or {})
            st.update({k: sc.get(k) for k in ("profile", "speed", "time",
                       "seconds", "pass", "samples", "invalid", "clusters")})
            for when in ("start", "end"):
                for k, v in (sc.get("temps_" + when) or {}).items():
                    st["%s_%s" % (k, when)] = v
            rows.append(st)
        temp_cols = []
        for r in rows:
            for k in r:
                if (k.endswith("_start") or k.endswith("_end")) and \
                        k not in temp_cols:
                    temp_cols.append(k)
        return self._write_test_files("krap_scan_speed", data, rows,
                                      list(self.SPEED_CSV) + temp_cols,
                                      bools=("pass", "FAIL"))

    def _test_area(self, gcmd, bm, inset=0., size=(200., 120.), rows=9):
        """The scan test area: up to WIDTH x HEIGHT (`size`, or the whole
        zone-safe mesh area when None) in the middle of the zone-safe mesh
        area, kept `inset` mm inside it, and including the mesh's zero
        reference (Beacon and bed_mesh want to measure it). ROWS= (`rows`)
        scan rows. Returns (area, rows, cols, along_y)."""
        safe, _ = self.planner.plan_mesh(self._zone_list())
        if safe is None:
            raise gcmd.error("KRAP: no zone-safe area to scan")
        safe = Rect(safe.x0 + inset, safe.y0 + inset,
                    safe.x1 - inset, safe.y1 - inset)
        if safe.x1 - safe.x0 < 20. or safe.y1 - safe.y0 < 10.:
            raise gcmd.error("KRAP: the zone-safe area is too small to test")
        full = (safe.x1 - safe.x0, safe.y1 - safe.y0)
        size = size or full
        w = min(gcmd.get_float("WIDTH", size[0], above=20.), full[0])
        h = min(gcmd.get_float("HEIGHT", size[1], above=10.), full[1])
        cx, cy = (safe.x0 + safe.x1) / 2., (safe.y0 + safe.y1) / 2.
        zr = self._zero_ref(bm)
        if zr is not None:
            cx = min(max(cx, zr[0] - w / 2. + 2.), zr[0] + w / 2. - 2.)
            cy = min(max(cy, zr[1] - h / 2. + 2.), zr[1] + h / 2. - 2.)
            cx = min(max(cx, safe.x0 + w / 2.), safe.x1 - w / 2.)
            cy = min(max(cy, safe.y0 + h / 2.), safe.y1 - h / 2.)
        area = Rect(cx - w / 2., cy - h / 2., cx + w / 2., cy + h / 2.)
        rows = gcmd.get_int("ROWS", rows, minval=3)
        along_y = self.machine.direction == "y"
        cols = max(5, int(round((h if along_y else w) / 10.)) + 1)
        return area, rows, cols, along_y

    @contextlib.contextmanager
    def _quiet_probing(self, messages):
        """Probe inside this block: zones set to "probing: allow" let the
        probe pass, and the probe's own chatter goes to `messages` (and
        klippy.log) instead of the console. Anything else that turns up
        meanwhile (a macro, a warning) still shows."""
        orig_respond = self.gcode.respond_info

        def respond(msg, log=True):
            messages.append(msg)
            logging.info("KRAP test: %s", msg)
            lines = [ln for ln in str(msg).splitlines() if ln.strip()]
            if not all(SCAN_CHATTER.search(ln) for ln in lines):
                orig_respond(msg, log)
        self._probing += 1
        self.gcode.respond_info = respond
        try:
            yield
        finally:
            self.gcode.respond_info = orig_respond
            self._probing -= 1

    def _test_scan(self, base, backend, speed, name, log_scans, runs=1,
                   label=None):
        """One test scan into profile `name`, quietly (the probe's own
        messages go to the log entry, not the console). Returns the
        matrix and seconds taken."""
        if backend == "beacon":
            extra = "SPEED=%.1f RUNS=%d" % (speed, runs)
        else:
            extra = "METHOD=rapid_scan SCAN_SPEED=%.1f" % speed
        entry = {"profile": name, "speed": speed,
                 "time": time.strftime("%H:%M:%S"),
                 "temps_start": self._temps(), "messages": []}
        if runs != 1:
            entry["runs"] = runs
        if label:
            entry["label"] = label
        t0 = self.reactor.monotonic()
        with self._quiet_probing(entry["messages"]):
            self.gcode.run_script_from_command(
                "%s %s PROFILE=%s" % (base, extra, name))
        secs = self.reactor.monotonic() - t0
        bm = self.printer.lookup_object("bed_mesh")
        m = [list(r) for r in bm.get_mesh().get_probed_matrix()]
        entry.update({"seconds": round(secs, 2),
                      "temps_end": self._temps(), "matrix": m})
        text = "\n".join(entry["messages"])
        for key, pat in (("samples", r"Sampled (\d+) total points"),
                         ("invalid", r"Encountered (\d+) invalid"),
                         ("clusters", r"binned in (\d+) clusters")):
            hit = re.search(pat, text)
            if hit:
                entry[key] = int(hit.group(1))
        log_scans.append(entry)
        return m, secs

    def _test_profiles(self, bm, prefix):
        st = bm.get_status(self.reactor.monotonic())
        return sorted(n for n in (st.get("profiles") or {})
                      if n.startswith(prefix))

    def _clear_profiles(self, bm, prefix):
        """Remove the saved meshes named prefix*; returns how many."""
        names = self._test_profiles(bm, prefix)
        for n in names:
            self.gcode.run_script_from_command("%s REMOVE=%s"
                                               % (self.profile_cmd, n))
        return len(names)

    def _test_setup(self, gcmd, bm, inset=0., size=(200., 120.), rows=9):
        """What every scan test needs: a scanning probe, homed axes, the
        test area and the base scan command for it, a comparison against a
        reference, and the mesh loaded now (to put back afterwards)."""
        backend = self._scan_backend()
        if backend is None:
            raise gcmd.error("KRAP: no scanning probe found (needs Beacon in"
                             " proximity mode, or a probe with rapid_scan)")
        th = self.printer.lookup_object("toolhead")
        st = th.get_status(self.reactor.monotonic())
        if any(a not in st["homed_axes"] for a in "xyz"):
            raise gcmd.error("KRAP: home all axes first")
        area, rows, cols, along_y = self._test_area(gcmd, bm, inset, size,
                                                    rows)
        count = (rows, cols) if along_y else (cols, rows)
        gdx = (area.x1 - area.x0) / (count[0] - 1)
        gdy = (area.y1 - area.y0) / (count[1] - 1)

        def stats(m, ref, ay=along_y):
            if m is None or len(m) != len(ref) or \
                    any(len(a) != len(b) for a, b in zip(m, ref)):
                return None
            return self._diff_stats(m, ref, gdx, gdy, ay)
        return {
            "backend": backend, "vmax": st["max_velocity"],
            "zmax": (st.get("axis_maximum") or [0., 0., None])[2],
            "accel": st["max_accel"], "area": area, "rows": rows,
            "cols": cols, "along_y": along_y, "count": count,
            "gdx": gdx, "gdy": gdy, "stats": stats,
            "base": "%s MESH_MIN=%.3f,%.3f MESH_MAX=%.3f,%.3f"
                    " PROBE_COUNT=%d,%d" % (
                        self.mesh_base, area.x0, area.y0, area.x1, area.y1,
                        count[0], count[1]),
            "prev": bm.get_status(self.reactor.monotonic()).get(
                "profile_name")}

    @staticmethod
    def _row_length(T):
        a = T["area"]
        return (a.y1 - a.y0) if T["along_y"] else (a.x1 - a.x0)

    def _test_values(self, gcmd, name, defaults, top, what, add_top=True):
        """The values a test steps through: NAMES=a,b,c; or STEPS=n (5)
        evenly from NAME_MIN to NAME_MAX (default: the first default to
        `top`); or the defaults up to `top` (and `top` itself, with
        add_top)."""
        listed = self._num_list(gcmd, name + "S", above=0.)
        if listed:
            return sorted(set(listed))
        lo = gcmd.get_float(name + "_MIN", None, above=0.)
        hi = gcmd.get_float(name + "_MAX", None, above=0.)
        n = gcmd.get_int("STEPS", None, minval=2, maxval=30)
        if lo is None and hi is None and n is None:
            if add_top:
                return [v for v in defaults if v < top] + [top]
            return [v for v in defaults if v <= top]
        lo = defaults[0] if lo is None else lo
        hi = top if hi is None else hi
        if hi <= lo:
            raise gcmd.error("KRAP: %s_MAX must be above %s_MIN (%s %g..%g)"
                             % (name, name, what, lo, hi))
        n = n or 5
        return sorted({round(lo + (hi - lo) * k / (n - 1.)) for k in range(n)})

    @staticmethod
    def _ramp(speed, accel, row_len):
        """How a row of row_len mm runs at `speed` and `accel`: the distance
        to reach full speed (and the same again to stop), the top speed
        actually reached, and the share of the row at full speed."""
        reach = speed * speed / (2. * accel)
        if 2. * reach >= row_len:
            return {"reach": reach, "peak": math.sqrt(accel * row_len),
                    "full_share": 0.}
        return {"reach": reach, "peak": speed,
                "full_share": 1. - 2. * reach / row_len}

    @classmethod
    def _ramp_note(cls, speed, accel, row_len):
        """A note when the toolhead spends most of each row speeding up and
        slowing down, so it barely scans at `speed`."""
        r = cls._ramp(speed, accel, row_len)
        if r["full_share"] >= 0.5:
            return ""
        return " (full speed for only %d%% of each row)" % int(
            100 * r["full_share"])

    def _set_accel(self, accel):
        """Set the toolhead's acceleration limit (quietly when possible)."""
        th = self.printer.lookup_object("toolhead")
        try:
            th.set_max_velocities(None, accel, None, None)
        except (AttributeError, TypeError):
            self.gcode.run_script_from_command("SET_VELOCITY_LIMIT ACCEL=%.3f"
                                               % accel)

    def _restore_mesh(self, prev, prefix):
        """Load the mesh that was active before a test, unless it was one of
        the test's own (then leave none loaded)."""
        try:
            if prev and not prev.startswith(prefix):
                self.gcode.run_script_from_command(
                    "%s LOAD=%s" % (self.profile_cmd, prev))
            else:
                self.gcode.run_script_from_command("BED_MESH_CLEAR")
        except Exception:
            logging.exception("KRAP: could not restore the mesh")

    def cmd_KRAP_SCAN_SPEED_TEST(self, gcmd):
        bm = self.printer.lookup_object("bed_mesh")
        if gcmd.get_int("CLEAR", 0):
            gcmd.respond_info("KRAP: removed %d speed test meshes"
                              % self._clear_profiles(bm, "krap_speed_"))
            return
        T = self._test_setup(gcmd, bm)
        backend, vmax, accel = T["backend"], T["vmax"], T["accel"]
        area, rows, cols = T["area"], T["rows"], T["cols"]
        count, stats, prev = T["count"], T["stats"], T["prev"]
        ref_speed = gcmd.get_float("REF_SPEED", 20., above=0.)
        tol = gcmd.get_float("TOLERANCE", 0.010, above=0.)
        max_dev = gcmd.get_float("MAX_DEVIATION", 0.025, above=0.)
        # to put the error in scale: as a share of a typical layer
        layer = gcmd.get_float("LAYER_HEIGHT", 0.2, above=0.)
        speeds = self._test_values(
            gcmd, "SPEED", (50, 75, 100, 150, 200, 250, 300, 400, 500, 600,
                            800, 1000, 1200), vmax, "speeds", add_top=False)
        speeds = [v for v in speeds if v <= vmax]
        if not speeds:
            raise gcmd.error("KRAP: no test speeds at or below max_velocity"
                             " %.0f" % vmax)
        row_len = self._row_length(T)
        # each scan is kept as its own mesh profile to compare heightmaps;
        # meshes from an earlier test are replaced
        self._clear_profiles(bm, "krap_speed_")

        log_scans = []

        def scan(speed, name):
            return self._test_scan(T["base"], backend, speed, name, log_scans)

        gcmd.respond_info(
            "KRAP scan speed test (%s): %s, %d x %d points, %d speeds after"
            " two reference scans at %.0f mm/s" % (
                backend, area.fmt(), cols, rows, len(speeds), ref_speed))
        results = []
        drift = None
        limit = tol
        noise_rms = 0.
        try:
            r1, _t = scan(ref_speed, "krap_speed_ref_a")
            r2, _t = scan(ref_speed, "krap_speed_ref_b")
            ref = self._avg_matrix([r1, r2])
            dg = stats(r2, r1)
            if dg:
                log_scans[1]["vs_ref_a"] = dg
                # probe noise: the two slow scans, drift (offset, tilt) removed
                noise_rms = dg["rms_flat"] / math.sqrt(2.)
                limit = max(tol, 2 * noise_rms)
            for v in speeds:
                try:
                    m, secs = scan(v, "krap_speed_%04d" % int(round(v)))
                    dg = stats(m, ref)
                except Exception as e:
                    results.append((v, None, None, False, ""))
                    gcmd.respond_info("  %5.0f mm/s  scan failed: %s"
                                      % (v, str(e)[:80]))
                    continue
                note = self._ramp_note(v, accel, row_len)
                # judged with drift (offset and tilt) removed: the error
                # speed adds, overall and at the row ends
                ok = dg is not None and dg["rms_flat"] <= limit and \
                    dg["rms_ends"] <= limit and dg["max_flat"] <= max_dev
                results.append((v, dg, secs, ok, note))
                if dg:
                    log_scans[-1]["vs_ref"] = dg
                log_scans[-1]["pass"] = ok
                gcmd.respond_info(self._result_line(
                    "%5.0f mm/s  %s " % (v, "pass" if ok else "FAIL"), dg,
                    layer, width=0) + note)
            if gcmd.get_int("DRIFT_CHECK", 1):
                # the same slow scan again: any difference is drift over the
                # test, not speed
                r3, _t = scan(ref_speed, "krap_speed_ref_end")
                drift = stats(r3, r1)
                if drift:
                    log_scans[-1]["vs_ref_a"] = drift
        finally:
            self._restore_mesh(prev, "krap_speed_")
        best = None
        for v, dg, secs, ok, note in results:
            if not ok:
                break
            best = (v, secs, note)
        files = self._write_speed_log({
            "time": time.strftime("%Y-%m-%d %H:%M:%S"), "backend": backend,
            "area": area.as_list(), "probe_count": list(count),
            "direction": self.machine.direction, "ref_speed": ref_speed,
            "tolerance": tol, "max_deviation": max_dev, "limit": limit,
            "layer_height": layer,
            "probe_noise": noise_rms, "max_velocity": vmax,
            "max_accel": accel, "recommended": best[0] if best else None,
            "scans": log_scans})
        # summary for the KRAP page chart (until the next restart)
        self.data_rev += 1
        self.speed_test = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"), "backend": backend,
            "layer_height": layer,
            "limit": limit, "max_deviation": max_dev,
            "probe_noise": noise_rms,
            "recommended": best[0] if best else None,
            "drift": None if drift is None else {
                k: drift[k] for k in ("offset", "tilt_x", "tilt_y", "rms")},
            "scans": [{"speed": v, "pass": ok, "seconds": secs,
                       "avg": dg["avg_flat"] if dg else None,
                       "max": dg["max_flat"] if dg else None,
                       "rms": dg["rms_flat"] if dg else None,
                       "ends": dg["rms_ends"] if dg else None,
                       "middle": dg["rms_middle"] if dg else None}
                      for v, dg, secs, ok, note in results]}
        lines = []
        if best is None:
            lines.append("KRAP: no tested speed matched the slow scan. Try"
                         " lower SPEEDS=, or check the probe's calibration")
        else:
            lines.append("KRAP: fastest accurate scan speed %.0f mm/s (every"
                         " speed up to it passed). Set it as speed: %.0f in"
                         " [bed_mesh]" % (best[0], best[0]))
            bd = next((dg for v, dg, _s, _o, _n in results
                       if v == best[0]), None)
            if bd:
                lines.append("  at that speed the worst point is off by %.4f mm:"
                             " %.1f%% of a %g mm layer" % (
                                 bd["max_flat"],
                                 100. * bd["max_flat"] / layer, layer))
            if best[2]:
                lines.append("  note: at that speed the toolhead never reaches"
                             " full speed for much of each row; a longer"
                             " WIDTH tests it properly")
            if best[0] == speeds[-1]:
                lines.append("  every speed passed, up to the highest tested"
                             " (%.0f mm/s)" % best[0])
        if drift and max(abs(drift["tilt_x"]), abs(drift["tilt_y"]),
                         abs(drift["offset"])) > limit:
            lines.append("  the surface drifted %.3f mm during the test"
                         " (temperatures changing?); drift is removed before"
                         " judging" % max(abs(drift["tilt_x"]),
                                          abs(drift["tilt_y"]),
                                          abs(drift["offset"])))
        lines.append("  avg/max: height difference from the slow scans, in"
                     " mm, drift removed. Pass: under %.4f RMS (row ends too)"
                     " and %.3f max" % (limit, max_dev))
        if files:
            lines.append("  details: %s in %s; chart on the KRAP page" % (
                " and ".join(files), self._where()))
        lines.append("  each scan is kept as a krap_speed_* mesh; remove them"
                     " with KRAP_SCAN_SPEED_TEST CLEAR=1 before SAVE_CONFIG")
        gcmd.respond_info("\n".join(lines))

    # ---- mesh experiments: direction, overlap, height, density ----------
    cmd_KRAP_SCAN_TEST_help = (
        "Mesh scan experiments: TEST=direction (X vs Y passes, crossed),"
        " TEST=overlap (more runs at higher speed vs one run),"
        " TEST=height (scan height changes Beacon's readings?). CLEAR=1"
        " removes the krap_test_* meshes")

    def _mesh_speed(self, bm):
        """The configured mesh scan speed ([bed_mesh] speed)."""
        h = self._beacon_helper()
        for obj, attr in ((h, "speed"), (getattr(bm, "bmc", None), "speed")):
            v = getattr(obj, attr, None)
            if isinstance(v, (int, float)) and v > 0:
                return float(v)
        return 100.

    @staticmethod
    def _avg_matrix(ms):
        return [[sum(vals) / len(vals) for vals in zip(*rows)]
                for rows in zip(*ms)]

    @staticmethod
    def _gain_fit(m, ref, dx, dy):
        """Fit m - ref = g * (ref's own shape) + plane: g > 0 means the
        bed's features read larger in m. Returns (g, rms_left, max_left,
        shape_range) in mm (g as a fraction)."""
        ny, nx = len(ref), len(ref[0])
        cx, cy = (nx - 1) * dx / 2., (ny - 1) * dy / 2.
        mean = sum(v for r in ref for v in r) / float(nx * ny)
        rows = []
        for j in range(ny):
            for i in range(nx):
                rows.append(((ref[j][i] - mean), 1., i * dx - cx,
                             j * dy - cy, m[j][i] - ref[j][i]))
        # least squares through the normal equations; 4 unknowns: g, c, bx, by
        n = 4
        A = [[sum(r[p] * r[q] for r in rows) for q in range(n)]
             for p in range(n)]
        b = [sum(r[p] * r[4] for r in rows) for p in range(n)]
        try:
            x = _solve(A, b, eps=1e-15)
        except ZeroDivisionError:
            return None                  # no shape to fit (flat, or a plane)
        left = [r[4] - sum(x[p] * r[p] for p in range(n)) for r in rows]
        shape = [r[0] for r in rows]
        return (x[0], math.sqrt(sum(v * v for v in left) / len(left)),
                max(abs(v) for v in left), max(shape) - min(shape))

    def _write_test_files(self, stem, data, rows, cols, bools=("yes", "no")):
        """<stem>.json (everything) and <stem>.csv (rows x cols) in the KRAP
        folder; returns the names written. A column is a key, or a
        (heading, key) pair; bools: how true and false read in the CSV."""
        import json
        if not self.data_dir:
            return []
        cols = [c if isinstance(c, tuple) else (c, c) for c in cols]

        def cell(v):
            if v is None:
                return ""
            if isinstance(v, bool):
                return bools[0] if v else bools[1]
            if isinstance(v, float):
                return "%.6g" % v
            return str(v).replace(",", ";")
        csv = ",".join(h for h, _k in cols) + "\n" + "".join(
            ",".join(cell(r.get(k)) for _h, k in cols) + "\n" for r in rows)
        written = []
        for name, body in ((stem + ".json", json.dumps(data)),
                           (stem + ".csv", csv)):
            try:
                write_file(os.path.join(self.data_dir, name), body)
                written.append(name)
            except (IOError, OSError):
                logging.exception("KRAP: could not write %s", name)
        return written

    def _result_line(self, label, dg, layer, secs=None, width=22):
        if dg is None:
            return "  %-*s incomplete mesh" % (width, label)
        return "  %-*s avg %.4f  max %.4f mm (%.1f%% of a %g mm layer)%s" % (
            width, label, dg["avg_flat"], dg["max_flat"],
            100. * dg["max_flat"] / layer, layer,
            "  %.0f s" % secs if secs is not None else "")

    @staticmethod
    def _row(label, dg, secs=None, **extra):
        r = {"label": label, "seconds": None if secs is None
             else round(secs, 2)}
        if dg:
            r.update({"avg": dg["avg_flat"], "max": dg["max_flat"],
                      "rms": dg["rms_flat"], "ends": dg["rms_ends"],
                      "middle": dg["rms_middle"], "offset": dg["offset"],
                      "tilt_x": dg["tilt_x"], "tilt_y": dg["tilt_y"]})
        r.update(extra)
        return r

    # each test: profile tag, extra room kept inside the safe area, area
    # size (None: the whole safe area) and rows, whether it needs Beacon
    # (and why), and whether it scans a mesh at all
    SCAN_TESTS = {
        "direction": {"tag": "dir", "inset": 10.,
                      "beacon": "other probes only scan along X"},
        "overlap": {"tag": "ovl"},
        "height": {"tag": "hgt"},
        "accel": {"tag": "acc"},
        "warp": {"tag": "wrp", "size": None, "rows": 5},
        "probe": {"tag": "prb", "scans": False,
                  "beacon": "it checks Beacon's reading against its contact"
                            " mode"},
    }

    def cmd_KRAP_SCAN_TEST(self, gcmd):
        bm = self.printer.lookup_object("bed_mesh")
        if gcmd.get_int("CLEAR", 0):
            gcmd.respond_info("KRAP: removed %d scan test meshes"
                              % self._clear_profiles(bm, "krap_test_"))
            return
        test = gcmd.get("TEST", "").lower()
        spec = self.SCAN_TESTS.get(test)
        if spec is None:
            names = list(self.SCAN_TESTS)
            raise gcmd.error("KRAP: TEST=%s or %s (KRAP_MESH_DENSITY works out"
                             " how many points a mesh needs)"
                             % (", ".join(names[:-1]), names[-1]))
        # (the direction test scans the other way too, which swings past
        # the area's ends in the other axis: it keeps some room)
        T = self._test_setup(gcmd, bm, inset=spec.get("inset", 0.),
                             size=spec.get("size", (200., 120.)),
                             rows=spec.get("rows", 9))
        c = _Ctx(gcmd=gcmd, bm=bm, T=T, test=test, tag=spec["tag"],
                 backend=T["backend"], stats=T["stats"], rows=[], notes=[],
                 log_scans=[], summary={})
        c.helper = self._beacon_helper() if c.backend == "beacon" else None
        if spec.get("beacon") and c.helper is None:
            raise gcmd.error("KRAP: the %s test needs Beacon (%s)"
                             % (test, spec["beacon"]))
        c.layer = gcmd.get_float("LAYER_HEIGHT", 0.2, above=0.)
        c.ref_speed = gcmd.get_float("REF_SPEED", 20., above=0.)
        c.speed = min(gcmd.get_float("SPEED", self._mesh_speed(bm), above=0.),
                      T["vmax"])
        self._clear_profiles(bm, "krap_test_%s_" % c.tag)

        def scan(v, name, runs=1, base=None):
            return self._test_scan(base or T["base"], c.backend, v,
                                   "krap_test_%s_%s" % (c.tag, name),
                                   c.log_scans, runs=runs)

        def refs():
            r1, _t = scan(c.ref_speed, "ref_a")
            r2, _t = scan(c.ref_speed, "ref_b")
            dg = c.stats(r2, r1)
            noise = dg["rms_flat"] / math.sqrt(2.) if dg else 0.
            return self._avg_matrix([r1, r2]), noise

        def report(label, dg, secs=None, **extra):
            c.rows.append(self._row(label, dg, secs, **extra))
            gcmd.respond_info(self._result_line(label, dg, c.layer, secs))
        c.scan, c.refs, c.report = scan, refs, report
        gcmd.respond_info("KRAP scan test: %s (%s)%s" % (
            test, c.backend, ", %s, %d x %d points" % (
                T["area"].fmt(), T["cols"], T["rows"])
            if spec.get("scans", True) else ""))
        stopped = None
        try:
            getattr(self, "_scan_test_" + test)(c)
        except self.printer.command_error as e:
            # keep (and write) whatever was measured before it stopped
            stopped = e
        finally:
            self._restore_mesh(T["prev"], "krap_")
        if stopped is not None and not c.rows:
            raise stopped                   # nothing to keep
        for n in c.notes:
            gcmd.respond_info("  " + n)
        if stopped is not None:
            c.notes.append("stopped early: %s" % stopped)
        cols_csv = ["label", "seconds", "avg", "max", "rms", "ends", "middle",
                    "offset", "tilt_x", "tilt_y", "runs", "speed", "height",
                    "gain", "rms_after_gain", "max_after_gain"]
        # the newer tests' own columns, only where they have values
        cols_csv += [k for k in ("accel", "reach_mm", "peak_speed",
                                 "full_share", "minutes", "bed", "chamber", "coil",
                                 "step_offset", "step_shape", "step_flat",
                                 "vs_final", "hover_reading", "contact_z",
                                 "probe_error", "tap_spread", "tap_retries")
                     if any(r.get(k) is not None for r in c.rows)]
        files = self._write_test_files(
            "krap_scan_test_" + test,
            {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "test": test,
             "backend": c.backend, "area": T["area"].as_list(),
             "probe_count": list(T["count"]), "layer_height": c.layer,
             "results": c.rows, "notes": c.notes, "scans": c.log_scans},
            c.rows, cols_csv)
        self.data_rev += 1
        self.scan_tests = dict(self.scan_tests)
        self.scan_tests[test] = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"), "backend": c.backend,
            "layer_height": c.layer, "rows": c.rows, "notes": c.notes}
        self.scan_tests[test].update(c.summary)
        details = (" Details: %s in %s." % (" and ".join(files),
                                             self._where()) if files else "")
        if spec.get("scans", True):
            gcmd.respond_info(
                "  avg/max: difference from the reference in mm, drift"
                " removed.%s Meshes kept as krap_test_%s_* (KRAP_SCAN_TEST"
                " CLEAR=1 removes them before SAVE_CONFIG)" % (details, c.tag))
        elif details:
            gcmd.respond_info(" " + details)
        if stopped is not None:
            gcmd.respond_info("  the results so far are kept above and in the"
                              " files")
            raise stopped

    def _scan_test_direction(self, c):
        helper, scan, stats = c.helper, c.scan, c.stats
        main = helper.dir
        other = "x" if main == "y" else "y"
        ref, noise = c.refs()
        old = helper.dir
        m, secs = {}, {}
        try:
            # alternate so drift doesn't favour one direction
            for key, d in (("%s1" % main, main), ("%s1" % other, other),
                           ("%s2" % main, main), ("%s2" % other, other)):
                helper.dir = d
                m[key], secs[key] = scan(c.speed, key)
        finally:
            helper.dir = old
        a1, b1 = "%s1" % main, "%s1" % other
        a2, b2 = "%s2" % main, "%s2" % other
        ay_other = other == "y"
        avg = self._avg_matrix
        for label, dg, sc in (
                ("%s pass" % main.upper(), stats(m[a1], ref), secs[a1]),
                ("%s pass" % other.upper(), stats(m[b1], ref, ay_other),
                 secs[b1]),
                ("%s twice (averaged)" % main.upper(),
                 stats(avg([m[a1], m[a2]]), ref), secs[a1] + secs[a2]),
                ("%s + %s crossed" % (main.upper(), other.upper()),
                 stats(avg([m[a1], m[b1]]), ref), secs[a1] + secs[b1]),
                ("all four averaged",
                 stats(avg([m[a1], m[b1], m[a2], m[b2]]), ref),
                 sum(secs.values()))):
            c.report(label, dg, sc)
        dd = stats(avg([m[b1], m[b2]]), avg([m[a1], m[a2]]), ay_other)
        if dd:
            c.notes.append("%s vs %s passes differ by %.4f mm RMS (drift"
                           " removed): the part of the error that depends on"
                           " direction" % (other.upper(), main.upper(),
                                           dd["rms_flat"]))
        c.notes.append("speed %.0f mm/s; reference: two slow scans at %.0f"
                       " mm/s (probe noise %.4f mm)"
                       % (c.speed, c.ref_speed, noise))

    def _scan_test_overlap(self, c):
        runs_list = sorted(set(self._num_list(
            c.gcmd, "RUNS", [1, 2, 3], conv=int, minval=1)))
        ref, noise = c.refs()
        vmax = c.T["vmax"]
        for n in runs_list:
            v = min(c.speed * n, vmax)
            if c.backend == "beacon":
                mm, sc = c.scan(v, "%dx%04d" % (n, round(v)), runs=n)
                how = "%d run%s at %.0f" % (n, "s" if n > 1 else "", v)
            else:
                # no RUNS on rapid_scan: average our own scans
                ms, sc = [], 0.
                for k in range(n):
                    mk, s1 = c.scan(v, "%dx%04d_%d" % (n, round(v), k))
                    ms.append(mk)
                    sc += s1
                mm = self._avg_matrix(ms)
                how = "%d scan%s at %.0f" % (n, "s" if n > 1 else "", v)
            c.report(how, c.stats(mm, ref), sc, runs=n, speed=v)
            if n > 1:
                # the same speed once, to see what the extra runs buy
                m1, s1 = c.scan(v, "1x%04d" % round(v))
                c.report("1 run at %.0f" % v, c.stats(m1, ref), s1, runs=1,
                         speed=v)
        c.notes.append("each line is compared with two slow scans at %.0f"
                       " mm/s (probe noise %.4f mm); N runs at N x speed take"
                       " about as long as 1 run" % (c.ref_speed, noise))
        if c.backend == "beacon":
            c.notes.append("Beacon reverses the path on every other run and"
                           " takes the median of all readings at each point")

    def _scan_test_accel(self, c):
        """The same fast scan at several acceleration limits: the error at
        the row ends, where the toolhead turns round, is what acceleration
        changes."""
        now = c.T["accel"]
        accels = self._test_values(c.gcmd, "ACCEL", (2000, 5000, 10000, 20000),
                                   now, "accelerations")
        skipped = sorted({a for a in accels if a > now})
        accels = sorted({a for a in accels if a <= now})
        if skipped:
            c.notes.append("skipped %s: above the current acceleration limit"
                           " %.0f (raise it with SET_VELOCITY_LIMIT first)"
                           % (", ".join("%.0f" % a for a in skipped), now))
        if not accels:
            raise c.gcmd.error("KRAP: no ACCELS at or below the current"
                               " acceleration limit %.0f" % now)
        ref, noise = c.refs()
        row_len = self._row_length(c.T)
        try:
            for a in accels:
                self._set_accel(a)
                m, sc = c.scan(c.speed, "%06d" % round(a))
                dg = c.stats(m, ref)
                r = self._ramp(c.speed, a, row_len)
                c.report("accel %.0f" % a, dg, sc, accel=a, speed=c.speed,
                         reach_mm=round(r["reach"], 1),
                         peak_speed=round(r["peak"]),
                         full_share=round(r["full_share"], 3))
                c.gcmd.respond_info(
                    "      %s%s" % (
                        "full speed after %.0f mm (the same again to stop):"
                        " %.0f%% of each %.0f mm row at full speed" % (
                            r["reach"], 100. * r["full_share"], row_len)
                        if r["full_share"] > 0 else
                        "never reaches %.0f mm/s: tops out at %.0f mm/s"
                        " mid-row (needs %.0f mm to reach it, the row is"
                        " %.0f)" % (c.speed, r["peak"], r["reach"], row_len),
                        "" if not dg else "; row ends %.4f mm RMS, middle"
                        " %.4f" % (dg["rms_ends"], dg["rms_middle"])))
        finally:
            self._set_accel(now)
        c.notes.append("all at %.0f mm/s; compared with two slow scans at %.0f"
                       " mm/s (probe noise %.4f mm). Row ends: the two points at"
                       " each end of every row, where the toolhead turns."
                       " The time is each whole scan, for accuracy against"
                       " time" % (c.speed, c.ref_speed, noise))

    # ---- waiting and parking, for the tests that take their time --------
    def _wait(self, secs):
        """Let `secs` pass (heaters keep running; Klipper stays busy)."""
        if secs > 0.05:
            self.gcode.run_script_from_command("G4 P%d" % int(secs * 1000))

    def _move_z(self, z):
        th = self.printer.lookup_object("toolhead")
        pos = th.get_position()
        th.manual_move([pos[0], pos[1], z], 50.)    # kinematics cap Z speed
        th.wait_moves()

    def _park_far(self, c, park_z):
        """Up to park_z, then over to the corner of travel furthest from the
        bed's middle (a zone-safe spot): the probe away from the bed's
        heat."""
        m = self.machine
        self._move_z(park_z)
        bx, by = (m.bed.x0 + m.bed.x1) / 2., (m.bed.y0 + m.bed.y1) / 2.
        t = m.travel
        corner = max(((x, y) for x in (t.x0, t.x1) for y in (t.y0, t.y1)),
                     key=lambda q: math.hypot(q[0] - bx, q[1] - by))
        spot = self.planner.safe_point(self._zone_list(), corner,
                                       probe_on_bed=False)
        if spot is None:
            return
        try:
            self._goto_safe(spot, min(c.T["vmax"] * 0.5, 300.))
        except self.printer.command_error:
            pass        # no clear way to the corner: stay up over the bed

    def _back_to_bed(self, c, z=5.):
        """Over the test area, then down to z, ready for the next scan."""
        a, (xo, yo) = c.T["area"], self.machine.offset
        self._goto_safe(((a.x0 + a.x1) / 2. - xo, (a.y0 + a.y1) / 2. - yo),
                        min(c.T["vmax"] * 0.5, 300.))
        self._move_z(z)

    def _scan_test_warp(self, c):
        """Bed and frame warping as things heat: a quick coarse scan every
        INTERVAL minutes with the probe parked far from the bed in between
        (so the probe itself warms as little as possible), until the bed's
        shape stops changing or MAX_TIME."""
        gcmd = c.gcmd
        interval = gcmd.get_float("INTERVAL", 3., minval=0.5) * 60.
        max_time = gcmd.get_float("MAX_TIME", 45., minval=1.) * 60.
        tol = gcmd.get_float("TOLERANCE", 0.010, above=0.)
        zmax = c.T["zmax"]
        park_z = gcmd.get_float("PARK_Z", min(50., zmax - 5.) if zmax
                                else 50., minval=5.)
        if zmax and park_z > zmax:
            raise gcmd.error("KRAP: PARK_Z %.0f is above Z max %.0f"
                             % (park_z, zmax))
        bed = gcmd.get_float("BED_TEMP", None, minval=0.)
        if bed is not None:
            self.gcode.run_script_from_command(
                "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=%.1f" % bed)
        t0 = self.reactor.monotonic()
        scans, state = [], {"calm": False}
        try:
            self._warp_run(c, scans, state, t0, interval, max_time, tol,
                           park_z)
        finally:
            if scans:
                self._keep_partial(self._warp_results, c, scans, tol,
                                   interval, park_z, state["calm"])

    def _warp_run(self, c, scans, state, t0, interval, max_time, tol,
                  park_z):
        """Scan every interval until settled (state["calm"]) or
        max_time."""
        gcmd = c.gcmd
        while True:
            minutes = (self.reactor.monotonic() - t0) / 60.
            temps = self._temps()
            m, sc = c.scan(c.speed, "%03dmin" % int(round(minutes)))
            scans.append((minutes, m, sc, temps))
            step = c.stats(m, scans[-2][1]) if len(scans) > 1 else None
            # settled: no more than TOLERANCE since the last scan, nor since
            # the one before it (so a slow steady creep doesn't pass)
            two = c.stats(m, scans[-3][1]) if len(scans) > 2 else None
            calm = state["calm"] = (two is not None and step["rms"] <= tol
                                    and two["rms"] <= tol)
            gcmd.respond_info(
                "  %5.1f min  bed %s  coil %s  %s" % (
                    minutes, _deg(temps.get("bed")), _deg(temps.get("coil")),
                    "first scan" if step is None else
                    "shape changed %.4f mm RMS since the last scan (offset"
                    " %+.4f)" % (step["rms"], step["offset"])))
            if calm:
                break
            next_at = t0 + len(scans) * interval
            if next_at - t0 > max_time:
                c.notes.append("stopped at MAX_TIME (%.0f min) before the"
                               " shape settled" % (max_time / 60.))
                break
            self._park_far(c, park_z)
            self._wait(next_at - self.reactor.monotonic())
            self._back_to_bed(c)

    def _warp_results(self, c, scans, tol, interval, park_z, calm):
        # how far off a mesh made at each time is by the end of the test
        final = scans[-1][1]
        soak = None
        for k, (minutes, m, sc, temps) in enumerate(scans):
            step = c.stats(m, scans[k - 1][1]) if k else None
            vs = c.stats(m, final)
            if calm and soak is None and vs and vs["rms"] <= tol and all(
                    (c.stats(m2, final) or {}).get("rms", 1.) <= tol
                    for _mi, m2, _s, _t in scans[k:]):
                soak = minutes
            c.rows.append(self._row(
                "%.1f min" % minutes, None, sc, minutes=round(minutes, 2),
                bed=temps.get("bed"), chamber=temps.get("chamber"),
                coil=temps.get("coil"),
                step_offset=step and step["offset"],
                step_shape=step and step["rms"],
                step_flat=step and step["rms_flat"],
                vs_final=vs and vs["rms"]))
        c.summary.update(tolerance=tol, soak=soak)
        coils = [t.get("coil") for _m, _x, _s, t in scans
                 if t.get("coil") is not None]
        if not calm:
            c.notes.append("the shape had not settled within %.4f mm by the"
                           " end" % tol)
        else:
            c.notes.append("settled after about %.0f min: a mesh made from"
                           " then on is within %.4f mm (RMS, offset removed)"
                           " of the last scan" % (soak, tol))
        if len(coils) > 1 and coils[-1] - coils[0] > 5.:
            c.notes.append("the probe still warmed %.0f C during the test;"
                           " TEST=probe shows how much of the change that"
                           " explains" % (coils[-1] - coils[0]))
        c.notes.append("scans every %.0f min at %.0f mm/s, parked at Z %.0f"
                       " in between. Offset (the whole bed moving) is left"
                       " out: Z homing takes care of it" % (
                           interval / 60., c.speed, park_z))

    def _scan_test_probe(self, c):
        """Beacon's reading as its coil warms: the nozzle hovers at a fixed
        height with the coil over one spot, reading continuously, and every
        STEP degrees of coil temperature a contact tap on the same spot
        measures the true distance. Reading minus true distance is the
        probe's own drift, free of the bed and frame moving."""
        gcmd, beacon = c.gcmd, c.helper.beacon
        if not all(callable(getattr(beacon, n, None)) for n in (
                "run_probe", "_sample", "_start_streaming", "_stop_streaming")) \
                or getattr(beacon, "mcu_contact_probe", None) is None:
            raise gcmd.error("KRAP: this Beacon setup has no contact mode")
        hot = getattr(beacon.mcu_contact_probe, "max_hotend_temp", 180.)
        nozzle = self._temps().get("nozzle")
        if nozzle is not None and nozzle > hot - 10.:
            raise gcmd.error("KRAP: the nozzle is %.0f C; contact taps need it"
                             " below %.0f C (Beacon's limit is %.0f)"
                             % (nozzle, hot - 10., hot))
        hover = gcmd.get_float("HOVER", float(beacon.trigger_distance),
                               above=0.)
        step = gcmd.get_float("STEP", 5., above=0.)
        every = gcmd.get_float("INTERVAL", 10., minval=2.)
        max_time = gcmd.get_float("MAX_TIME", 60., minval=1.) * 60.
        stable = gcmd.get_float("STABLE_TIME", 5., minval=1.) * 60.
        xo, yo = self.machine.offset
        reach = self.planner.probe_reach()
        zr = self._zero_ref(c.bm) or ((reach.x0 + reach.x1) / 2.,
                                      (reach.y0 + reach.y1) / 2.)
        spot = (gcmd.get_float("X", zr[0]), gcmd.get_float("Y", zr[1]))
        tap_at = spot                           # nozzle on the spot
        read_at = (spot[0] - xo, spot[1] - yo)  # coil over the spot
        zones = self._zone_list()
        if not (self.planner.nozzle_ok(zones, tap_at)
                and self.planner.nozzle_ok(zones, read_at)):
            raise gcmd.error("KRAP: the spot %.1f,%.1f can't be reached with"
                             " both the nozzle and the probe; pick another"
                             " with X= Y=" % spot)
        self.gcode.run_script_from_command("BED_MESH_CLEAR")
        speed = min(c.T["vmax"] * 0.5, 200.)
        messages = []
        # each tap is Beacon's own contact probe: it taps SAMPLES times and
        # retries when they spread more than SAMPLES_TOLERANCE (both from
        # the Beacon config unless given here)
        tap_args = {"PROBE_METHOD": "contact", "SAMPLES_RESULT": "median"}
        for opt in ("SAMPLES", "SAMPLES_TOLERANCE",
                    "SAMPLES_TOLERANCE_RETRIES"):
            if gcmd.get(opt, None) is not None:
                tap_args[opt] = gcmd.get(opt)

        def tap():
            """(contact z, spread of the accepted samples, retries)"""
            self._goto_safe(tap_at, speed)
            self._move_z(hover)
            g = self.gcode.create_gcode_command("PROBE", "PROBE",
                                                dict(tap_args))
            was = getattr(beacon, "_current_probe", None)
            said = []
            try:
                with self._quiet_probing(said):
                    z = beacon.run_probe(g)[2]
            finally:
                messages.extend(said)
                if was is not None:
                    beacon._current_probe = was
            # Beacon prints every sample ("probe at x,y is z=...") and a
            # line each time it starts again: the accepted ones are the
            # samples after the last retry
            retries, zs = 0, []
            for msg in said:
                if "Retrying" in msg:
                    retries, zs = retries + 1, []
                for hit in re.finditer(r"is z=(-?[\d.]+)", msg):
                    zs.append(float(hit.group(1)))
            spread = max(zs) - min(zs) if len(zs) > 1 else None
            self._goto_safe(read_at, speed)
            self._move_z(hover)
            return z, spread, retries

        def read():
            beacon._start_streaming()
            try:
                dist, samples = beacon._sample(5, 20)
            finally:
                beacon._stop_streaming()
            if dist is None or math.isinf(dist) or math.isnan(dist):
                raise gcmd.error("KRAP: Beacon has no reading at HOVER %.2f"
                                 " (outside its calibrated range?)" % hover)
            return dist, _median(s["temp"] for s in samples)
        t0 = self.reactor.monotonic()
        # taps: (minutes, coil, reading, contact z, spread, retries)
        taps, curve = [], []          # curve: (minutes, coil, reading)

        def reference():
            z, spread, retries = tap()
            d, temp = read()
            taps.append(((self.reactor.monotonic() - t0) / 60., temp, d, z,
                         spread, retries))
            gcmd.respond_info(
                "  %5.1f min  coil %5.1fC  reads %.4f, true %.4f: off by"
                " %+.4f mm%s" % (
                    taps[-1][0], temp, d, hover - z, d - (hover - z),
                    "" if spread is None else "  (taps within %.1f um%s)" % (
                        spread * 1000., ", %d retr%s" % (
                            retries, "y" if retries == 1 else "ies")
                        if retries else "")))
            return d, temp
        try:
            self._probe_drift_run(c, reference, read, curve, taps, t0, step,
                                  every, stable, max_time)
        finally:
            # whatever was measured is kept, even when a tap fails
            if taps:
                self._keep_partial(self._probe_drift_results, c, hover, spot,
                                   step, taps, curve, messages)

    @staticmethod
    def _keep_partial(fn, *args):
        """Summarise what a test measured, from a finally block: a failure
        here is logged rather than hiding the error that stopped the test."""
        try:
            fn(*args)
        except Exception:
            logging.exception("KRAP: could not summarise the partial results")

    def _probe_drift_run(self, c, reference, read, curve, taps, t0, step,
                         every, stable, max_time):
        """Read while hovering, with a contact reference every `step`
        degrees, until the coil levels off or max_time."""
        while True:
            if not taps or curve[-1][1] - taps[-1][1] >= step:
                d, temp = reference()
            else:
                self._wait(every)
                d, temp = read()
            now = self.reactor.monotonic() - t0
            curve.append((now / 60., temp, d))
            past = [p for p in curve if p[0] * 60. <= now - stable]
            if past and temp - past[-1][1] < 1.:
                c.notes.append("coil temperature levelled off at %.1f C"
                               % temp)
                break
            if now >= max_time:
                c.notes.append("stopped at MAX_TIME (%.0f min)"
                               % (max_time / 60.))
                break
        if curve[-1][1] - taps[-1][1] > 0.5 or len(taps) < 2:
            reference()                     # a last reference at the end

    def _probe_drift_results(self, c, hover, spot, step, taps, curve,
                             messages):
        def true_z(minutes):
            # the contact height between taps, straight-line in time (the
            # frame moves slowly)
            for a, b in zip(taps, taps[1:]):
                if a[0] <= minutes <= b[0]:
                    f = (minutes - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.
                    return a[3] + f * (b[3] - a[3])
            return taps[0][3] if minutes < taps[0][0] else taps[-1][3]
        for minutes, temp, d, z, spread, retries in taps:
            c.rows.append(self._row(
                "%.1f C" % temp, None, None, minutes=round(minutes, 2),
                coil=round(temp, 2), hover_reading=d, contact_z=z,
                probe_error=d - (hover - z), tap_spread=spread,
                tap_retries=retries))
        c.summary["curve"] = [[round(m, 2), round(t, 2),
                               round(d - (hover - true_z(m)), 5)]
                              for m, t, d in curve]
        errs = [r["probe_error"] for r in c.rows]
        fit = line_fit([r["coil"] for r in c.rows], errs)
        swing = max(errs) - min(errs)
        spreads = [r["tap_spread"] for r in c.rows
                   if r["tap_spread"] is not None]
        retried = sum(r["tap_retries"] for r in c.rows)
        c.notes.append(
            "from %.0f C to %.0f C the reading moved %.4f mm against the"
            " contact reference (%.1f%% of a %g mm layer)%s" % (
                c.rows[0]["coil"], c.rows[-1]["coil"], swing,
                100. * swing / c.layer, c.layer,
                "; about %+.2f um per C" % (fit[0] * 1000.) if fit else ""))
        if spreads:
            c.notes.append(
                "contact taps agreed within %.1f um at worst (%.1f typical)"
                "%s: the reference is that good" % (
                    max(spreads) * 1000., _median(spreads) * 1000.,
                    "; Beacon retried %d time%s" % (
                        retried, "" if retried == 1 else "s")
                    if retried else ""))
        c.notes.append("nozzle hovering at Z %.2f with the probe over %.1f,"
                       " %.1f; contact taps every %g C (Beacon's own"
                       " temperature compensation is included)"
                       % (hover, spot[0], spot[1], step))
        c.log_scans.append({"curve": c.summary["curve"],
                            "messages": messages})

    def _scan_test_height(self, c):
        gcmd, notes = c.gcmd, c.notes
        hspeed = min(gcmd.get_float("SPEED", 50., above=0.), c.T["vmax"])
        raw = self._num_list(gcmd, "HEIGHTS", above=0.)
        if c.helper is not None:
            beacon = c.helper.beacon
            now = float(beacon.trigger_distance)
            model = getattr(beacon, "model", None)
            lo = getattr(model, "min_z", None)
            hi = getattr(model, "max_z", None)
        else:
            beacon, now, lo, hi = None, None, None, None
        if raw:
            heights = list(raw)
        elif now is not None:
            heights = [now - 0.5, now + 1.0]
        else:
            raise gcmd.error("KRAP: give HEIGHTS=2,1.5,3 (scan heights in mm)")
        if now is None:
            now = heights[0]
            heights = heights[1:]
        ok = []
        for z in heights:
            if lo is not None and hi is not None and \
                    not (lo + 0.1 <= z <= hi - 0.1):
                notes.append("skipped %.2f mm: outside the probe's calibrated"
                             " range %.2f-%.2f" % (z, lo, hi))
                continue
            if z < 0.5:
                notes.append("skipped %.2f mm: too close to the bed" % z)
                continue
            if abs(z - now) > 1e-6:
                ok.append(z)
        if not ok:
            raise gcmd.error("KRAP: no usable scan heights (%s)"
                             % "; ".join(notes))

        def at(z, name):
            if beacon is not None:
                old = beacon.trigger_distance
                beacon.trigger_distance = z
                try:
                    return c.scan(hspeed, name)
                finally:
                    beacon.trigger_distance = old
            return c.scan(hspeed, name, base=c.T["base"]
                          + " HORIZONTAL_MOVE_Z=%.3f" % z)
        h1, _s = at(now, "%03d_a" % round(now * 100))
        others = {}
        for z in ok:
            others[z] = at(z, "%03d" % round(z * 100))[0]
        h2, _s = at(now, "%03d_b" % round(now * 100))
        ref = self._avg_matrix([h1, h2])
        rep = c.stats(h2, h1)
        noise = rep["rms_flat"] / math.sqrt(2.) if rep else 0.
        gdx, gdy = c.T["gdx"], c.T["gdy"]
        for z in ok:
            fit = self._gain_fit(others[z], ref, gdx, gdy)
            extra = {}
            if fit:
                extra = {"height": z, "gain": fit[0],
                         "rms_after_gain": fit[1], "max_after_gain": fit[2]}
            c.report("%.2f mm vs %.2f" % (z, now), c.stats(others[z], ref),
                     **extra)
            if fit:
                gcmd.respond_info(
                    "      bed features read %+.1f%% %s; with that taken out,"
                    " max %.4f mm left" % (
                        100. * fit[0], "larger" if fit[0] >= 0 else "smaller",
                        fit[2]))
        shape = self._gain_fit(ref, ref, gdx, gdy)
        notes.append(
            "scans at %.0f mm/s; %.2f mm scanned twice (start and end), repeat"
            " noise %.4f mm; the bed's shape here spans %.3f mm, so 1%% gain is"
            " %.4f mm" % (hspeed, now, noise, shape[3] if shape else 0.,
                          (shape[3] if shape else 0.) / 100.))

    cmd_KRAP_ZONE_TOUR_help = (
        "Trace round one red zone, CLEARANCE mm (5) outside it, slowly and"
        " raised, pausing at each corner: to check a zone against the real"
        " obstacle by eye. ZONE= CLEARANCE= Z= SPEED= PAUSE=")

    def cmd_KRAP_ZONE_TOUR(self, gcmd):
        names = sorted(self.zones)
        name = gcmd.get("ZONE", None)
        if name is None and len(names) == 1:
            name = names[0]
        if name not in self.zones:
            raise gcmd.error("KRAP: KRAP_ZONE_TOUR ZONE=%s (one zone per run;"
                             " the next run is your go-ahead for the next)"
                             % "|".join(names))
        th = self.printer.lookup_object("toolhead")
        st = th.get_status(self.reactor.monotonic())
        if any(a not in st["homed_axes"] for a in "xyz"):
            raise gcmd.error("KRAP: home all axes first")
        clear = gcmd.get_float("CLEARANCE", 5., minval=2.)
        z_tour = gcmd.get_float("Z", 10., minval=2.)
        speed = gcmd.get_float("SPEED", 20., above=0., maxval=100.)
        pause = gcmd.get_float("PAUSE", 2., minval=0.)
        zone, t = self.zones[name], self.machine.travel
        lo, hi = zone.lo, zone.hi
        x0, y0 = max(lo[0] - clear, t.x0), max(lo[1] - clear, t.y0)
        x1, y1 = min(hi[0] + clear, t.x1), min(hi[1] + clear, t.y1)
        corners = [("front-left", (x0, y0)), ("back-left", (x0, y1)),
                   ("back-right", (x1, y1)), ("front-right", (x1, y0))]
        # every zone that blocks a move now counts, "probing: allow" ones too
        zones = [z for z in self.zones.values() if z.enabled]
        ok = [(n, q) for n, q in corners if self.planner.nozzle_ok(zones, q)]
        if not ok:
            raise gcmd.error("KRAP: no corner of '%s' plus %.0f mm is inside"
                             " the travel limits" % (name, clear))
        out = ["KRAP zone tour '%s': zone X %s..%s Y %s..%s (margin"
               " included), tracing %.0f mm outside it at Z %.0f" % (
                   name, _r(lo[0]), _r(hi[0]), _r(lo[1]), _r(hi[1]), clear,
                   z_tour)]
        cur = th.get_position()
        if cur[2] < z_tour:
            self._move_z(z_tour)
        self._goto_safe(ok[0][1], min(st["max_velocity"] * 0.5, 200.), zones)
        self._move_z(z_tour)
        here = ok[0][1]
        for n, q in ok + ok[:1]:
            if q != here:
                if find_hit(zones, here, q, 2):
                    out.append("  skipped the side to %s: it would cross a"
                               " zone (or runs along the edge of travel)" % n)
                    continue
                th.manual_move([q[0], q[1], None], speed)
                th.wait_moves()
                here = q
            out.append("  %-11s X %.1f Y %.1f" % (n, q[0], q[1]))
            self._wait(pause)
        lz = (zone.lo[2], zone.hi[2])
        if not (lz[0] < z_tour < lz[1]):
            out.append("  note: the zone covers Z %s..%s, and the tour ran at"
                       " Z %.0f" % (_r(lz[0]), _r(lz[1]), z_tour))
        later = [n for n in names if n > name]
        if later:
            out.append("  next: KRAP_ZONE_TOUR ZONE=%s" % later[0])
        gcmd.respond_info("\n".join(out))

    cmd_KRAP_MESH_SHAPE_help = (
        "Split a saved mesh into tilt, bow, twist and what's left, and add a"
        " line to krap_mesh_shape.csv to compare over time. PROFILE=")

    SHAPE_CSV = ("time", "profile", "x_count", "y_count", "measured",
                 "range", "tilt_x", "tilt_y", "bow_x", "bow_y", "twist",
                 "rest_rms", "rest_max", "note")

    @staticmethod
    def _mesh_shape(pts, filled):
        """Fit z = c + tilt + bow (x2, y2) + twist (xy) over the measured
        points, with x and y scaled to -1..1 across the mesh. Returns the
        shape in mm: tilt_x/tilt_y (edge to edge), bow_x/bow_y (edges minus
        middle), twist (each corner's share, + at front-left/back-right),
        and the rest (RMS and max), or None when there's too little."""
        ny, nx = len(pts), len(pts[0])
        rows = []
        for j in range(ny):
            for i in range(nx):
                if (i, j) in filled:
                    continue
                u = 2. * i / (nx - 1) - 1.
                v = 2. * j / (ny - 1) - 1.
                rows.append(((1., u, v, u * u, v * v, u * v), pts[j][i]))
        if len(rows) < 12:
            return None
        n = 6
        A = [[sum(b[p] * b[q] for b, _z in rows) for q in range(n)]
             for p in range(n)]
        rhs = [sum(b[p] * z for b, z in rows) for p in range(n)]
        try:
            c = _solve(A, rhs, eps=1e-12)
        except ZeroDivisionError:
            return None
        left = [z - sum(c[p] * b[p] for p in range(n)) for b, z in rows]
        zs = [z for _b, z in rows]
        return {"range": max(zs) - min(zs), "tilt_x": 2. * c[1],
                "tilt_y": 2. * c[2], "bow_x": c[3], "bow_y": c[4],
                "twist": c[5], "measured": len(rows),
                "rest_rms": math.sqrt(sum(e * e for e in left) / len(left)),
                "rest_max": max(abs(e) for e in left)}

    def cmd_KRAP_MESH_SHAPE(self, gcmd):
        bm = self.printer.lookup_object("bed_mesh")
        name, pts, _mp, filled = self._saved_mesh(gcmd, bm)
        sh = self._mesh_shape(pts, filled)
        if sh is None:
            raise gcmd.error("KRAP: '%s' has too few measured points to fit"
                             % name)

        def bow(v):
            return "%+.4f (%s)" % (v, "edges higher than the middle" if v > 0
                                   else "middle higher than the edges")
        gcmd.respond_info("\n".join([
            "KRAP mesh shape '%s' (%d x %d, %d points measured)"
            % (name, len(pts[0]), len(pts), sh["measured"]),
            "  range %.4f mm" % sh["range"],
            "  tilt  %+.4f mm left to right, %+.4f front to back"
            % (sh["tilt_x"], sh["tilt_y"]),
            "  bow   X %s" % bow(sh["bow_x"]),
            "        Y %s" % bow(sh["bow_y"]),
            "  twist %.4f mm at the corners (%s up)" % (
                abs(sh["twist"]), "front-left and back-right"
                if sh["twist"] >= 0 else "front-right and back-left"),
            "  left after these: %.4f RMS, %.4f max"
            % (sh["rest_rms"], sh["rest_max"]),
            "  Tilt is usually the gantry or bed levelling, bow the bed"
            " itself (heat, mounting), twist the frame or gantry racking."]))
        row = dict(sh, time=time.strftime("%Y-%m-%d %H:%M:%S"), profile=name,
                   x_count=len(pts[0]), y_count=len(pts),
                   note=gcmd.get("NOTE", ""))
        # one line per run, kept: the history is the point
        history = (self.scan_tests.get("shape") or {}).get("rows") or \
            self._read_shape_history()
        history = (history + [row])[-200:]
        files = self._write_test_files("krap_mesh_shape", {"runs": history},
                                       history, list(self.SHAPE_CSV))
        self.data_rev += 1
        self.scan_tests = dict(self.scan_tests)
        self.scan_tests["shape"] = {"time": row["time"], "profile": name,
                                    "rows": history}
        if files:
            gcmd.respond_info("  added to krap_mesh_shape.csv in %s (NOTE= to"
                              " label a run)" % self._where())

    def _read_shape_history(self):
        import json
        try:
            with open(os.path.join(self.data_dir or "",
                                   "krap_mesh_shape.json")) as f:
                return list(json.load(f).get("runs") or [])
        except (IOError, OSError, ValueError, AttributeError):
            return []

    cmd_KRAP_MESH_DENSITY_help = (
        "How many mesh points are really needed: thins out a dense saved"
        " mesh and measures how far Klipper's interpolation of the thinner"
        " mesh lands from the measured points. PROFILE= TOLERANCE=0.010"
        " SPACINGS=5,7.5,10,...")

    def _zmesh_class(self, bm):
        zm = bm.get_mesh()
        if zm is not None:
            return type(zm)
        import sys
        mod = sys.modules.get(type(bm).__module__)
        return getattr(mod, "ZMesh", None)

    def _saved_mesh(self, gcmd, bm, hint=""):
        """The saved profile PROFILE= (default: the loaded one): its name,
        points, mesh params, and the points that were filled in rather
        than measured (from KRAP's record, else the ones the probe can't
        reach)."""
        st = bm.get_status(self.reactor.monotonic())
        name = gcmd.get("PROFILE", st.get("profile_name") or "default")
        prof = (st.get("profiles") or {}).get(name)
        if not prof or not prof.get("points"):
            raise gcmd.error("KRAP: no saved mesh profile '%s'%s"
                             % (name, hint))
        pts = [list(r) for r in prof["points"]]
        mp = dict(prof["mesh_params"])
        ny, nx = len(pts), len(pts[0])
        x0, x1 = float(mp["min_x"]), float(mp["max_x"])
        y0, y1 = float(mp["min_y"]), float(mp["max_y"])
        dx, dy = (x1 - x0) / (nx - 1), (y1 - y0) / (ny - 1)
        mk = self._mask_for(name, pts)
        if mk:
            filled = {(i, j) for i, j in mk.get("filled", [])}
        else:
            # no record: leave out points the probe can't reach (inside a
            # red zone, at the probe's offset), which were filled in
            ox, oy = self.machine.offset
            zones = self._zone_list()
            filled = {(i, j) for j in range(ny) for i in range(nx)
                      if any(z.contains((x0 + i * dx - ox, y0 + j * dy - oy),
                                        2) for z in zones)}
        return name, pts, mp, filled

    def cmd_KRAP_MESH_DENSITY(self, gcmd):
        bm = self.printer.lookup_object("bed_mesh")
        name, pts, mp, filled = self._saved_mesh(
            gcmd, bm, ". Make a dense one first, e.g. BED_MESH_CALIBRATE"
                      " PROBE_COUNT=51,71 PROFILE=dense")
        ZMesh = self._zmesh_class(bm)
        if ZMesh is None:
            raise gcmd.error("KRAP: can't find Klipper's mesh code")

        def make(params, matrix):
            try:
                z = ZMesh(params, None)
            except TypeError:
                z = ZMesh(params)
            z.build_mesh(matrix)
            return z
        ny, nx = len(pts), len(pts[0])
        x0, x1 = float(mp["min_x"]), float(mp["max_x"])
        y0, y1 = float(mp["min_y"]), float(mp["max_y"])
        dx, dy = (x1 - x0) / (nx - 1), (y1 - y0) / (ny - 1)
        dense = make(mp, pts)
        # (filled-in points weren't measured: they're not judged)
        tol = gcmd.get_float("TOLERANCE", 0.010, above=0.)
        layer = gcmd.get_float("LAYER_HEIGHT", 0.2, above=0.)
        spacings = sorted(self._num_list(
            gcmd, "SPACINGS", [5, 7.5, 10, 12.5, 15, 20, 25, 30, 40, 50],
            above=0.))
        along_y = self.machine.direction == "y"
        speed = gcmd.get_float("SPEED", self._mesh_speed(bm), above=0.)
        row_len = (y1 - y0) if along_y else (x1 - x0)

        def counts(sx, sy):
            return (max(3, int(round((x1 - x0) / sx)) + 1),
                    max(3, int(round((y1 - y0) / sy)) + 1))

        def judge(cx, cy):
            p = dict(mp)
            p.update({"x_count": cx, "y_count": cy})
            if min(cx, cy) < 4:
                p["algo"] = "lagrange"
            sx, sy = (x1 - x0) / (cx - 1), (y1 - y0) / (cy - 1)
            coarse = [[dense.calc_z(x0 + i * sx, y0 + j * sy)
                       for i in range(cx)] for j in range(cy)]
            zc = make(p, coarse)
            errs = [zc.calc_z(x0 + i * dx, y0 + j * dy) - pts[j][i]
                    for j in range(ny) for i in range(nx)
                    if (i, j) not in filled]
            rms = math.sqrt(sum(e * e for e in errs) / len(errs))
            a = sorted(abs(e) for e in errs)
            return rms, a[-1], a[min(len(a) - 1, int(0.99 * len(a)))]

        dense_step = dy if not along_y else dx
        gcmd.respond_info(
            "KRAP mesh density from '%s' (%d x %d points, %.1f x %.1f mm"
            " apart%s). Gap between a thinner mesh and the measured points:"
            " 99%% of points are within the first figure" % (
                name, nx, ny, dx, dy, ", %d unmeasured points left out"
                % len(filled) if filled else ""))
        rows_out = []
        best_rows = best_both = None
        broken = set()
        # scanning probes: points along a row are nearly free, rows cost
        # time. So: thin out the rows only, then both directions
        for sweep in ("rows", "both"):
            gcmd.respond_info("  %s:" % ("rows only (scanning probes: points"
                                         " along each row are free)"
                                         if sweep == "rows" else
                                         "both directions (point-by-point"
                                         " probes)"))
            for s in spacings:
                if s < min(dx, dy) - 1e-6 if sweep == "both" else \
                        s < dense_step - 1e-6:
                    continue
                if sweep == "rows":
                    cx, cy = (counts(s, 1.)[0], ny) if along_y else \
                        (nx, counts(1., s)[1])
                else:
                    cx, cy = counts(s, s)
                if cx > nx or cy > ny:
                    continue
                rms, mx, p99 = judge(cx, cy)
                nrows = cx if along_y else cy
                secs = nrows * (row_len + 40.) / speed + 2.
                # judged on the 99th percentile (single noisy points
                # shouldn't decide it), and only while every finer spacing
                # passed too
                ok = p99 <= tol and sweep not in broken
                if not ok:
                    broken.add(sweep)
                r = {"sweep": sweep, "spacing": s, "x_count": cx,
                     "y_count": cy, "points": cx * cy, "rows": nrows,
                     "scan_seconds": round(secs, 1), "rms": rms, "p99": p99,
                     "max": mx, "pct_layer": 100. * p99 / layer,
                     "within": ok}
                rows_out.append(r)
                if ok:
                    if sweep == "rows":
                        best_rows = r
                    else:
                        best_both = r
                gcmd.respond_info(
                    "    %5.1f mm  %3d x %-3d %s  99%% within %.4f (%.1f%% of"
                    " a %g mm layer)  max %.4f mm%s" % (
                        s, cx, cy, "%3d rows ~%3.0f s" % (nrows, secs)
                        if sweep == "rows" else "%5d points" % (cx * cy),
                        p99, 100. * p99 / layer, layer, mx,
                        "" if ok else "  over"))
        lines = []
        if best_rows:
            lines.append("KRAP: a scanning probe needs rows about %.1f mm"
                         " apart: PROBE_COUNT=%d,%d keeps 99%% of points"
                         " within %.3f mm (about %.0f s at %.0f mm/s, vs %.0f"
                         " s now)" % (best_rows["spacing"], best_rows["x_count"],
                                    best_rows["y_count"], tol,
                                    best_rows["scan_seconds"], speed,
                                    (nx if along_y else ny) * (row_len + 40.)
                                    / speed + 2.))
        else:
            lines.append("KRAP: no thinner row spacing stays within %.3f mm"
                         % tol)
        if best_both:
            lines.append("  point-by-point probes: about %.1f mm apart"
                         " (PROBE_COUNT=%d,%d, %d points)" % (
                             best_both["spacing"], best_both["x_count"],
                             best_both["y_count"], best_both["points"]))
        lines.append("  measured against the dense mesh itself, so the"
                     " probe's own noise (about 0.001 mm on Beacon) is part"
                     " of every number; scan times are rough estimates")
        files = self._write_test_files(
            "krap_mesh_density",
            {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "profile": name,
             "dense": [nx, ny], "tolerance": tol, "layer_height": layer,
             "results": rows_out}, rows_out,
            ["sweep", "spacing", "x_count", "y_count", "points", "rows",
             "scan_seconds", "rms", "p99", "max", "pct_layer", "within"])
        if files:
            lines.append("  details: %s in %s" % (" and ".join(files),
                                                 self._where()))
        self.data_rev += 1
        self.scan_tests = dict(self.scan_tests)
        self.scan_tests["density"] = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"), "profile": name,
            "layer_height": layer, "tolerance": tol, "rows": rows_out,
            "best_rows": best_rows, "best_both": best_both}
        gcmd.respond_info("\n".join(lines))

    cmd_KRAP_EXPORT_help = ("Write the red zones as slicer collision volumes"
                            " (OrcaSlicer text), STL and STEP files into the"
                            " KRAP folder")

    def cmd_KRAP_EXPORT(self, gcmd):
        m = self.machine
        boxes = export_boxes([z for z in self.zones.values() if z.enabled],
                             m.travel, m.z_travel)
        if not boxes:
            raise gcmd.error("KRAP: no enabled red zones to export")
        folder = self.data_dir
        if not folder:
            raise gcmd.error("KRAP: can't find the config folder")
        orca = orca_volumes(boxes, m.z_travel)
        files = {
            "krap_slicer_orca_volumes.txt": (orca + "\n").encode(),
            "krap_bed_model.stl": to_bed_model(boxes, m.bed),
            "krap_cad_keepout.stl": to_stl(
                boxes, title="KRAP: CAD keep-out reference (printer"
                             " coordinates)"),
            "krap_cad_keepout.step": to_step(
                boxes, title="KRAP: CAD keep-out reference").encode()}
        skipped, pieces, shape_err = [], 1, None
        try:
            outline = bed_outline(boxes, m.bed)
            if outline is not None:
                poly, skipped, pieces = outline
                files["krap_bed_shape.stl"] = to_bed_shape(poly)
        except ValueError as e:
            outline, shape_err = None, str(e)
        # earlier exports under other names
        for old in ("krap_zones.stl", "krap_zones.step", "krap_zones_orca.txt",
                    "krap_bed_shape.stl"):
            path = os.path.join(folder, old)
            if old not in files and os.path.exists(path):
                os.remove(path)
        for name, data in files.items():
            write_file(os.path.join(folder, name), data)
        bed = "%.0f x %.0f, origin %.0f,%.0f" % (
            m.bed.x1 - m.bed.x0, m.bed.y1 - m.bed.y0,
            0.0 - m.bed.x0 + 0.0, 0.0 - m.bed.y0 + 0.0)
        lines = [
            "KRAP: exported %d zone(s), margin included, to %s"
            % (len(boxes), self._where()),
            "  OrcaSlicer 2.5+ collision volumes (Printer settings > Basic"
            " information > Printable space > Toolhead collision volumes):",
            "    " + orca,
            "  krap_slicer_orca_volumes.txt: the same text",
            "  krap_bed_shape.stl: slicer custom bed SHAPE (Bed shape >"
            " Custom): the slicer won't place or print in the zones"
            if outline is not None else
            ("  no bed shape: %s (please report this)" % shape_err
             if shape_err else
             "  no bed shape: the zones cover the whole bed"),
            "  krap_bed_model.stl: slicer custom bed MODEL (Bed shape >"
            " Model): shows the zones, visual only",
            "  krap_cad_keepout.stl / .step: CAD keep-out reference, printer"
            " coordinates, Z 0-%.0f" % m.z_travel[1],
            "  set the slicer's bed to %s for these to line up" % bed]
        if pieces > 1:
            lines.append("  the zones split the bed into %d pieces: the bed"
                         " shape is the largest one" % pieces)
        if skipped:
            lines.append("  not in the bed shape (they don't reach the bed"
                         " edge, so they'd be holes): %s" % ", ".join(skipped))
        gcmd.respond_info("\n".join(lines))

    cmd_KRAP_QGL_LOG_help = ("Show recent QGL runs logged by KRAP (needs"
                             " qgl_log: True) and check each Z motor for"
                             " direction-dependent error. COUNT=n")

    def cmd_KRAP_QGL_LOG(self, gcmd):
        count = gcmd.get_int("COUNT", 10, minval=1, maxval=100)
        runs = self.qgl_data.get("runs", [])
        out = ["KRAP QGL log (%s)" % ("logging on" if self.qgl_log else
               "logging off: set qgl_log: True in [krap] to record runs")]
        if not runs:
            out.append("  no runs logged yet")
        names = ("z", "z1", "z2", "z3")
        for r in runs[-count:]:
            ps = r["passes"]
            line = "  %s  %d pass%s  %s" % (
                r.get("time", "?"), len(ps), "" if len(ps) == 1 else "es",
                " > ".join("%.4f" % p["range"] for p in ps))
            if len(ps) > 1:
                # where the leftover sits after the first correction
                z = ps[1]["z"]
                m = sum(z) / 4.
                k = max(range(4), key=lambda i: abs(z[i] - m))
                line += "  (after 1st: worst at %s)" % self._corner_name(
                    ps[1]["pts"], k)
            if r.get("result") not in (None, "done"):
                line += "  " + r["result"]
            out.append(line)
        if runs:
            n = [len(r["passes"]) for r in runs]
            out.append("  %d runs logged, average %.1f passes"
                       % (len(runs), sum(n) / float(len(n))))
        tr = self.qgl_data.get("transitions", [])
        cur = self._qgl_fit()[1]
        fit = trusted_fit(tr, cur)
        c = fit[0] if fit else cur
        d = direction_offsets(tr, c)
        if d is None:
            out.append("  motor check: not enough data yet (each motor needs"
                       " downward corrections on record)")
        else:
            b, sd, cnt = d
            out.append("  extra travel on downward moves (mm, from %d"
                       " corrections):" % len(tr))
            flagged = []
            for i in range(4):
                sig = abs(b[i]) / sd[i] if sd[i] > 0 else 0.0
                mark = ""
                if sig >= 3 and abs(b[i]) >= 0.005:
                    mark = "  <-- consistent"
                    flagged.append(names[i])
                out.append("    stepper_%s  %+.4f +/- %.4f  (%d down moves)%s"
                           % (names[i], b[i], sd[i], cnt[i], mark))
            if flagged:
                out.append("  %s moves a fixed amount more/less than asked"
                           " when going down: check that Z drive for slack"
                           " (belt tension, pulley set screw)"
                           % ", ".join("stepper_" + f for f in flagged))
        gcmd.respond_info("\n".join(out))

    @staticmethod
    def _corner_name(pts, k):
        xs = sorted(p[0] for p in pts)
        ys = sorted(p[1] for p in pts)
        x, y = pts[k]
        return "%s-%s" % ("back" if y > (ys[0] + ys[-1]) / 2. else "front",
                          "right" if x > (xs[0] + xs[-1]) / 2. else "left")

    cmd_KRAP_QGL_CORNERS_help = ("Fit the QGL gantry corners (Z pivot points)"
                                 " from recorded QGL passes. APPLY=1 uses"
                                 " them, RESET=1 clears the data")

    def _qgl_fit(self):
        tr = self.qgl_data.get("transitions", [])
        if self.qgl is not None:
            gc = self.qgl.gantry_corners
            start = (gc[0][0], gc[1][0], gc[0][1], gc[1][1])
        else:
            pts = [p for t in tr for p in t["pts"]] or [[0, 0], [300, 300]]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            start = (min(xs) - 50, max(xs) + 50, min(ys) - 50, max(ys) + 50)
        if len(tr) < 3:
            return None, start
        return fit_gantry_corners(tr, start), start

    def cmd_KRAP_QGL_CORNERS(self, gcmd):
        if gcmd.get_int("RESET", 0):
            self.qgl_data = {"transitions": [], "runs": [],
                             "applied": self.qgl_data.get("applied")}
            self._qgl_save()
            gcmd.respond_info("KRAP: QGL data cleared")
            return
        tr = self.qgl_data.get("transitions", [])
        big = [t for t in tr if t.get("range", 0) >= 0.1]
        res, cur = self._qgl_fit()
        out = ["KRAP QGL gantry corners",
               "  data: %d corrections (%d from tilts of 0.1 mm or more),"
               " %d QGL runs" % (len(tr), len(big),
                                 len({t.get("run") for t in tr}))]
        out.append("  current: %.1f,%.1f  %.1f,%.1f"
                   % (cur[0], cur[2], cur[1], cur[3]))
        if res is None:
            out.append("  not enough data yet: run QGL a few times, ideally"
                       " starting from a tilted gantry" +
                       ("" if self.qgl_log else
                        " (QGL logging is off: set qgl_log: True in [krap]"
                        " first)"))
            gcmd.respond_info("\n".join(out))
            return
        c, sd, rms = res
        out.append("  fitted:  %.1f,%.1f  %.1f,%.1f   (+/- %.1f %.1f %.1f %.1f"
                   " mm, misfit %.4f mm)" % (c[0], c[2], c[1], c[3],
                                              sd[0], sd[2], sd[1], sd[3], rms))
        # how much the first correction would leave, judged by the fit
        # each run's first pass, corrected once with the current and the
        # fitted corners, with the fitted geometry standing in for the gantry
        firsts = {}
        for t in tr:
            if "z" in t and (t.get("run") not in firsts or
                             t["range"] > firsts[t.get("run")]["range"]):
                firsts[t.get("run")] = t
        cur_left, fit_left = [], []
        for t in firsts.values():
            pts, z0 = t["pts"], t["z"]
            W = qgl_weights(pts, c)
            for corners, sink in ((cur, cur_left), (c, fit_left)):
                a = qgl_adjust(pts, z0, corners)
                z1 = [z0[k] + sum(W[k][i] * a[i] for i in range(4))
                      for k in range(4)]
                sink.append(max(z1) - min(z1))
        if cur_left:
            out.append("  leftover after the first correction, judged by the"
                       " fit itself (avg over %d runs): current %.4f mm ->"
                       " fitted %.4f mm"
                       % (len(cur_left), sum(cur_left) / len(cur_left),
                          sum(fit_left) / len(fit_left)))
        ho = qgl_holdout(tr, cur, between=lambda: self.reactor.pause(
            self.reactor.monotonic() + 0.001))
        if ho is not None:
            n, fit_m, cur_m, spread = ho
            out.append("  checked on runs left out of the fit (%d): a fit"
                       " without the run predicts its corrections to %.4f mm,"
                       " the current corners to %.4f mm; the corners moved"
                       " up to %.1f mm between those fits"
                       % (n, fit_m, cur_m, max(spread)))
        good = trusted_fit(tr, cur) is not None
        if not good:
            out.append("  fit not trusted yet (needs 3+ corrections from"
                       " tilts of 0.1 mm or more, and +/- under 10 mm)")
        if gcmd.get_int("APPLY", 0):
            if not good:
                raise gcmd.error("\n".join(out + ["KRAP: not applied"]))
            if self.qgl is not None:
                self.qgl.gantry_corners = [[c[0], c[2]], [c[1], c[3]]]
            self.qgl_data["applied"] = [round(v, 2) for v in c]
            self._qgl_save()
            out.append("  APPLIED for this session and saved. To keep it after"
                       " a restart set [quad_gantry_level] gantry_corners:"
                       " krap (or paste the numbers above).")
            if "quad_gantry_level.gantry_corners" in self.applied or \
                    getattr(self, "qgl_source", None):
                out[-1] = ("  APPLIED and saved; gantry_corners: krap will"
                           " use it after every restart")
        gcmd.respond_info("\n".join(out))

    cmd_KRAP_CALC_help = ("Show the KRAP plan: probe reach, mesh, QGL points"
                          " and which placeholders were filled")

    def cmd_KRAP_CALC(self, gcmd):
        self._refresh_plan()
        p = self._plan_parts
        if p is None:
            raise gcmd.error("KRAP: planning failed: %s (see klippy.log)"
                             % self.plan.get("error"))
        m, zones = self.machine, self._zone_list()
        reach, mesh, qgl = p["reach"], p["mesh"], p["qgl"]
        out = [
            "KRAP plan",
            "  travel %s | bed %s" % (m.travel.fmt(), m.bed.fmt()),
            "  probe offset %.2f,%.2f (%s), inset %.1f"
            % (m.offset[0], m.offset[1], m.offset_src, m.inset),
            "  scan along %s, overscan %.1f (%s)"
            % (m.direction.upper(), m.overscan, m.scan_src),
            "  probe can reach %s" % reach.fmt(),
        ]
        if mesh is None:
            out.append("  full mesh: NONE clears the red zones")
        else:
            out.append("  full mesh (KRAP_MESH): %s, %.0f%% of reachable"
                       % (mesh.fmt(), 100. * mesh.area() / reach.area()))
        if p["continuous"]:
            grid, rows, path, reached = p["continuous"]
            n = sum(1 for row in reached for c in row if c)
            out.append("  full BED_MESH_CALIBRATE: one continuous scan, %d rows"
                       " (%s points wide), %d of %d points measured, %d filled"
                       " (Beacon scan or METHOD=rapid_scan;"
                       " otherwise stitched scans)"
                       % (len({r[0] for r in rows}), "/".join(str(w) for w in sorted(
                           {i1 - i0 + 1 for _j, i0, i1 in rows})), n,
                          grid.nx * grid.ny, grid.nx * grid.ny - n))
        elif p["multi"]:
            grid, scans, covered = p["multi"]
            n = sum(1 for row in covered for c in row if c)
            out.append("  full BED_MESH_CALIBRATE: %d scans, %d of %d"
                       " points measured, %d filled"
                       % (len(scans), n, grid.nx * grid.ny,
                          grid.nx * grid.ny - n))
            for ix in scans:
                out.append("    scan %s" % grid.rect_of(ix).fmt())
        home, res = p["home"], p["res"]
        bed_c = ((m.bed.x0 + m.bed.x1) / 2., (m.bed.y0 + m.bed.y1) / 2.)
        if home:
            (px, py), (nx, ny) = home
            out.append("  Z home: probe over %.2f, %.2f ([beacon]"
                       " home_xy_position, zero_reference_position), nozzle"
                       " at %.2f, %.2f ([safe_z_home] home_xy_position)%s"
                       % (px, py, nx, ny, "" if math.hypot(px - bed_c[0], py - bed_c[1]) < 0.01 else
                          " (moved off the bed centre to a safe spot)"))
        else:
            out.append("  Z home: NO safe spot with the probe on the bed")
        if res:
            out.append("  resonance tester (probe_points): %.2f, %.2f, %s"
                       " (centre of travel)" % (res[0], res[1],
                                                _r(self.resonance_z)))
        if qgl:
            out.append("  QGL points (nozzle):")
            for (x, y), c in zip(qgl, QGL_NAMES):
                out.append("    %8.2f, %8.2f  %s (probe at %.2f, %.2f)"
                           % (x, y, c, x + m.offset[0], y + m.offset[1]))
        else:
            out.append("  QGL points: NONE clear the red zones")
        if self.applied:
            out.append("  filled at startup: "
                       + ", ".join(sorted(self.applied)))
        else:
            out.append("  no 'krap' placeholders in use")
        out.append("  BED_MESH_CALIBRATE: %s" % (
            "goes through KRAP" if self.mesh_base != "BED_MESH_CALIBRATE"
            else "not overridden (use KRAP_MESH)"))
        if any(not z.enabled for z in zones) or not self.enabled:
            out.append("  note: some zones are off; startup values assumed"
                       " every configured zone")
        gcmd.respond_info("\n".join(out))


def load_config(config):
    return KRAP(config)
