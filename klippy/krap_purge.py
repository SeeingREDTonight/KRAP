# KRAP - Klipper Red-zone Aware Purge: adaptive park and purge
#
# [krap_purge] plans a purge next to the print that stays out of the red
# zones and on the bed, and draws it in a choice of shapes. PURGE_KRAP and
# KRAP_PARKING are the commands; SMART_PARK and LINE_PURGE are registered
# as KAMP-compatible aliases when KAMP doesn't already define them.
#
# Copyright (C) 2026 SeeingREDTonight (Red)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math
import os
import re

from . import krap

SHAPES = ("line", "squiggle", "dick", "krap", "krap_3d", "svg")
DIRECTIONS = {"+x": 0., "-x": 180., "+y": 90., "-y": -90.}
SIDES = ("front", "back", "left", "right", "any")


# ---- shapes ----------------------------------------------------------------
# Each builder returns (strokes, meta). A stroke is a list of points (x, y)
# or (x, y, z) in mm, drawn in order; the shape's main axis runs along +X.
# meta may hold "epm" (filament mm per mm of path, overriding the bead),
# "top" (highest nozzle Z above the purge height) and "slow" (speed factor).

def _arc(cx, cy, r, a0, a1, n=None):
    n = n or max(8, int(abs(a1 - a0) / (2 * math.pi) * 36))
    return [(cx + r * math.cos(a0 + (a1 - a0) * k / n),
             cy + r * math.sin(a0 + (a1 - a0) * k / n)) for k in range(n + 1)]


def _lerp(a, b, t):
    return a + (b - a) * t


def shape_line(p, ts, tt):
    """KAMP's line, 1 mm of filament per mm. Print size sets the length
    (min_length for the smallest print, amount for the biggest), print
    time makes it thinner or fatter."""
    length = _lerp(p.min_length, p.amount, ts) if p.scale_size else p.amount
    fat = _lerp(p.scale_range[0], p.scale_range[1], tt) \
        if p.scale_time else 1.0
    return [[(0., 0.), (length, 0.)]], {"epm": p.line_epm * fat}


def shape_squiggle(p, ts, tt):
    """Zigzag: size sets the length like the line, time makes the zigzags
    taller."""
    length = _lerp(p.min_length, p.amount, ts) if p.scale_size else p.amount
    amp = p.squiggle_height * (
        _lerp(p.scale_range[0], p.scale_range[1], tt) if p.scale_time
        else 1.0)
    step = p.squiggle_pitch / 2.
    n = max(2, int(round(length / step)))
    pts = [(k * length / n, (amp / 2.) * (1 if k % 2 else -1))
           for k in range(n + 1)]
    pts[0] = (0., 0.)
    pts[-1] = (length, 0.)
    return [pts], {}


def shape_dick(p, ts, tt):
    """Side on, one open stroke, symmetrical about the shaft: one lobe,
    shaft, a round head with a small ridge, shaft back, the other lobe.
    Size stretches the shaft, time grows the lobes."""
    shaft = 12.0 * _lerp(p.scale_range[0], p.scale_range[1], ts) \
        if p.scale_size else 12.0
    l = _lerp(p.scale_range[0], p.scale_range[1], tt) \
        if p.scale_time else 1.0
    hw, hh = 1.4, 2.0                      # shaft and head half widths
    d = math.radians
    # the two lobes are mirror images about the shaft
    upper = _arc(-2.2 * l, hw + 1.0 * l, 2.4 * l, d(-25), d(200), 18)
    lower = [(x, -y) for x, y in reversed(upper)]
    pts = lower + [(0., -hw), (shaft, -hw), (shaft + 0.25, -hh)]
    # the head: half an ellipse through the tip
    pts += [(shaft + 0.25 + 3.0 * math.cos(a), hh * math.sin(a))
            for a in [d(-90 + 15 * k) for k in range(1, 12)]]
    pts += [(shaft + 0.25, hh), (shaft, hw), (0., hw)]
    pts += upper
    return [pts], {}


def _pile_outline(f):
    """The emoji pile's outline: three tiers, each with rounded ends and
    narrower than the one below, and a tip leaning over on top. One closed
    stroke, starting at the bottom left. About 20 mm wide at f=1."""
    tiers = [(20.0, 4.0), (14.0, 3.6), (8.5, 3.2)]   # (width, height)
    left, right, y = [], [], 0.
    for w, h in tiers:
        r = h / 2.
        cy = y + r
        # left end bulges left: bottom to top
        left += [(-w / 2. + r - r * math.sin(a), cy - r * math.cos(a))
                 for a in [math.pi * k / 8. for k in range(9)]]
        # right end bulges right: (stored bottom to top, reversed later)
        right += [(w / 2. - r + r * math.sin(a), cy - r * math.cos(a))
                  for a in [math.pi * k / 8. for k in range(9)]]
        y += h
    w3 = tiers[-1][0]
    # the tip: up from the top tier's left, curl over to the right
    tip = [(-w3 / 4., y + 0.7), (-w3 / 8., y + 1.8), (0.1, y + 2.8),
           (0.6, y + 3.4), (1.1, y + 2.6), (w3 / 5., y + 1.4),
           (w3 / 3., y + 0.4)]
    outline = left + tip + list(reversed(right))
    outline.append(left[0])                          # along the base
    return [(x * f, yy * f) for x, yy in outline]


def _krap_factor(p, ts, tt):
    t = []
    if p.scale_size:
        t.append(ts)
    if p.scale_time:
        t.append(tt)
    if not t:
        return 1.0
    return _lerp(p.scale_range[0], p.scale_range[1], sum(t) / len(t))


def shape_krap(p, ts, tt):
    """The poop emoji's outline, flat on the bed, about 20 mm wide; grows
    in X and Y."""
    return [_pile_outline(_krap_factor(p, ts, tt))], {}


def shape_krap_3d(p, ts, tt):
    """A pile made without moving in X or Y: three dabs at the same spot,
    each extruded while the nozzle rises through its tier, so the plastic
    builds up under the nozzle (biggest at the bottom). pile_amount mm of
    filament in all. Scaling grows the amount (X, Y) and the tiers (Z)."""
    f = _krap_factor(p, ts, tt)
    total = p.pile_amount * f * f
    share = (0.5, 0.33, 0.17)
    tiers = (0.3, 0.75 * f, 0.75 * f, 0.6 * f)   # start, then tier heights
    dabs, z = [], tiers[0]
    for k, part in enumerate(share):
        z1 = z + tiers[k + 1]
        dabs.append((z, z1, total * part))
        z = z1
    # rough footprint: the first dab spreads into a disc about this wide
    vol = dabs[0][2] * p.fil_area
    radius = math.sqrt(vol / (math.pi * max(dabs[0][1], 0.5)))
    return [[(0., 0.)]], {"blob": dabs, "radius": radius, "top": z}


def shape_svg(p, ts, tt):
    """Your own drawing from an SVG file, scaled so its largest side is
    svg_size; it grows with the measures chosen by svg_scale."""
    strokes = p.svg_strokes()
    t = {"size": ts, "time": tt}.get(p.svg_scale, (ts + tt) / 2.)
    f = _lerp(p.scale_range[0], p.scale_range[1], t) \
        if (p.scale_size or p.scale_time) else 1.0
    xs = [q[0] for s in strokes for q in s]
    ys = [q[1] for s in strokes for q in s]
    w, h = max(xs) - min(xs), max(ys) - min(ys)
    k = p.svg_size * f / max(w, h, 1e-6)
    cx, cy = (max(xs) + min(xs)) / 2., (max(ys) + min(ys)) / 2.
    return [[((x - cx) * k, (y - cy) * k) for x, y in s] for s in strokes], {}


BUILDERS = {"line": shape_line, "squiggle": shape_squiggle,
            "dick": shape_dick, "krap": shape_krap,
            "krap_3d": shape_krap_3d, "svg": shape_svg}


# ---- SVG -------------------------------------------------------------------
def _mat_mul(a, b):
    return (a[0] * b[0] + a[2] * b[1], a[1] * b[0] + a[3] * b[1],
            a[0] * b[2] + a[2] * b[3], a[1] * b[2] + a[3] * b[3],
            a[0] * b[4] + a[2] * b[5] + a[4], a[1] * b[4] + a[3] * b[5] + a[5])


def _parse_transform(txt):
    m = (1., 0., 0., 1., 0., 0.)
    for name, args in re.findall(r"(\w+)\s*\(([^)]*)\)", txt or ""):
        v = [float(a) for a in re.findall(
            r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", args)]
        if name == "matrix" and len(v) == 6:
            t = tuple(v)
        elif name == "translate":
            t = (1., 0., 0., 1., v[0], v[1] if len(v) > 1 else 0.)
        elif name == "scale":
            t = (v[0], 0., 0., v[1] if len(v) > 1 else v[0], 0., 0.)
        elif name == "rotate":
            a = math.radians(v[0])
            r = (math.cos(a), math.sin(a), -math.sin(a), math.cos(a), 0., 0.)
            if len(v) == 3:
                t = _mat_mul(_mat_mul((1., 0., 0., 1., v[1], v[2]), r),
                             (1., 0., 0., 1., -v[1], -v[2]))
            else:
                t = r
        elif name == "skewX":
            t = (1., 0., math.tan(math.radians(v[0])), 1., 0., 0.)
        elif name == "skewY":
            t = (1., math.tan(math.radians(v[0])), 0., 1., 0., 0.)
        else:
            continue
        m = _mat_mul(m, t)
    return m


def _bez(p0, p1, p2, p3=None, n=12):
    out = []
    for k in range(1, n + 1):
        t = k / float(n)
        if p3 is None:
            a, b, c = (1 - t) ** 2, 2 * (1 - t) * t, t * t
            out.append((a * p0[0] + b * p1[0] + c * p2[0],
                        a * p0[1] + b * p1[1] + c * p2[1]))
        else:
            a, b = (1 - t) ** 3, 3 * (1 - t) ** 2 * t
            c, d = 3 * (1 - t) * t * t, t ** 3
            out.append((a * p0[0] + b * p1[0] + c * p2[0] + d * p3[0],
                        a * p0[1] + b * p1[1] + c * p2[1] + d * p3[1]))
    return out


def _arc_to(p0, rx, ry, phi, large, sweep, p1):
    """SVG elliptical arc as points (endpoint parameterisation)."""
    if rx == 0 or ry == 0:
        return [p1]
    phi = math.radians(phi)
    cp, sp = math.cos(phi), math.sin(phi)
    dx, dy = (p0[0] - p1[0]) / 2., (p0[1] - p1[1]) / 2.
    x1, y1 = cp * dx + sp * dy, -sp * dx + cp * dy
    rx, ry = abs(rx), abs(ry)
    lam = (x1 / rx) ** 2 + (y1 / ry) ** 2
    if lam > 1:
        rx, ry = rx * math.sqrt(lam), ry * math.sqrt(lam)
    num = rx * rx * ry * ry - rx * rx * y1 * y1 - ry * ry * x1 * x1
    den = rx * rx * y1 * y1 + ry * ry * x1 * x1
    co = math.sqrt(max(num / den, 0.)) if den else 0.
    if large == sweep:
        co = -co
    cx1, cy1 = co * rx * y1 / ry, -co * ry * x1 / rx
    cx = cp * cx1 - sp * cy1 + (p0[0] + p1[0]) / 2.
    cy = sp * cx1 + cp * cy1 + (p0[1] + p1[1]) / 2.
    a0 = math.atan2((y1 - cy1) / ry, (x1 - cx1) / rx)
    a1 = math.atan2((-y1 - cy1) / ry, (-x1 - cx1) / rx)
    da = a1 - a0
    if sweep and da < 0:
        da += 2 * math.pi
    elif not sweep and da > 0:
        da -= 2 * math.pi
    n = max(4, int(abs(da) / (2 * math.pi) * 48))
    out = []
    for k in range(1, n + 1):
        a = a0 + da * k / n
        x, y = rx * math.cos(a), ry * math.sin(a)
        out.append((cp * x - sp * y + cx, sp * x + cp * y + cy))
    return out


def _path_strokes(d):
    toks = re.findall(r"[MmLlHhVvCcSsQqTtAaZz]|[-+]?(?:\d+\.?\d*|\.\d+)"
                      r"(?:[eE][-+]?\d+)?", d)
    strokes, cur, start = [], None, (0., 0.)
    pos = (0., 0.)
    cmd, i, last_ctrl, prev_cmd = None, 0, None, None

    def nums(k):
        nonlocal i
        v = [float(t) for t in toks[i:i + k]]
        if len(v) < k:
            raise ValueError("SVG path ends early")
        i += k
        return v
    while i < len(toks):
        if re.match(r"[A-Za-z]", toks[i]):
            cmd = toks[i]
            i += 1
            if cmd in "Zz":
                if cur:
                    cur.append(start)
                pos = start
                prev_cmd, last_ctrl = cmd, None
                continue
        elif cmd is None:
            raise ValueError("SVG path doesn't start with a command")
        rel = cmd.islower()
        c = cmd.upper()
        ox, oy = pos if rel else (0., 0.)
        if c == "M":
            x, y = nums(2)
            pos = (ox + x, oy + y)
            cur = [pos]
            strokes.append(cur)
            start = pos
            cmd = "l" if rel else "L"         # further pairs are lines
            last_ctrl = None
        elif c == "L":
            x, y = nums(2)
            pos = (ox + x, oy + y)
            cur.append(pos)
            last_ctrl = None
        elif c == "H":
            (x,) = nums(1)
            pos = (ox + x if rel else x, pos[1])
            cur.append(pos)
            last_ctrl = None
        elif c == "V":
            (y,) = nums(1)
            pos = (pos[0], oy + y if rel else y)
            cur.append(pos)
            last_ctrl = None
        elif c in "CS":
            if c == "C":
                v = nums(6)
                c1 = (ox + v[0], oy + v[1])
                c2, e = (ox + v[2], oy + v[3]), (ox + v[4], oy + v[5])
            else:
                v = nums(4)
                c1 = ((2 * pos[0] - last_ctrl[0], 2 * pos[1] - last_ctrl[1])
                      if last_ctrl and prev_cmd and prev_cmd.upper() in "CS"
                      else pos)
                c2, e = (ox + v[0], oy + v[1]), (ox + v[2], oy + v[3])
            cur.extend(_bez(pos, c1, c2, e))
            last_ctrl, pos = c2, e
        elif c in "QT":
            if c == "Q":
                v = nums(4)
                q1, e = (ox + v[0], oy + v[1]), (ox + v[2], oy + v[3])
            else:
                v = nums(2)
                q1 = ((2 * pos[0] - last_ctrl[0], 2 * pos[1] - last_ctrl[1])
                      if last_ctrl and prev_cmd and prev_cmd.upper() in "QT"
                      else pos)
                e = (ox + v[0], oy + v[1])
            cur.extend(_bez(pos, q1, e))
            last_ctrl, pos = q1, e
        elif c == "A":
            v = nums(7)
            e = (ox + v[5], oy + v[6])
            cur.extend(_arc_to(pos, v[0], v[1], v[2], int(v[3]), int(v[4]),
                               e))
            pos, last_ctrl = e, None
        prev_cmd = cmd
    return [s for s in strokes if len(s) > 1]


def svg_strokes(path):
    """All drawable outlines of an SVG file as strokes in SVG units with Y
    pointing up. Handles path, polyline, polygon, line, rect, circle and
    ellipse elements, and transform attributes on them and their groups."""
    import xml.etree.ElementTree as ET
    root = ET.parse(path).getroot()
    out = []

    def tag(el):
        return el.tag.rsplit("}", 1)[-1]

    def apply(m, pts):
        return [(m[0] * x + m[2] * y + m[4], m[1] * x + m[3] * y + m[5])
                for x, y in pts]

    def fl(el, k, d=0.):
        v = el.get(k)
        return float(re.match(r"[-+]?[\d.]+(?:[eE][-+]?\d+)?", v).group())\
            if v else d

    def walk(el, m):
        m = _mat_mul(m, _parse_transform(el.get("transform")))
        t = tag(el)
        if t in ("defs", "clipPath", "mask", "symbol", "metadata", "title"):
            return
        strokes = []
        if t == "path" and el.get("d"):
            strokes = _path_strokes(el.get("d"))
        elif t in ("polyline", "polygon"):
            v = [float(a) for a in re.findall(
                r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?",
                el.get("points", ""))]
            pts = list(zip(v[0::2], v[1::2]))
            if t == "polygon" and pts:
                pts.append(pts[0])
            strokes = [pts]
        elif t == "line":
            strokes = [[(fl(el, "x1"), fl(el, "y1")),
                        (fl(el, "x2"), fl(el, "y2"))]]
        elif t == "rect":
            x, y, w, h = fl(el, "x"), fl(el, "y"), fl(el, "width"), \
                fl(el, "height")
            strokes = [[(x, y), (x + w, y), (x + w, y + h), (x, y + h),
                        (x, y)]]
        elif t in ("circle", "ellipse"):
            cx, cy = fl(el, "cx"), fl(el, "cy")
            rx = fl(el, "r") if t == "circle" else fl(el, "rx")
            ry = fl(el, "r") if t == "circle" else fl(el, "ry")
            strokes = [[(cx + rx * math.cos(a * math.pi / 24.),
                         cy + ry * math.sin(a * math.pi / 24.))
                        for a in range(49)]]
        for s in strokes:
            if len(s) > 1:
                out.append(apply(m, s))
        for child in el:
            walk(child, m)
    walk(root, (1., 0., 0., 1., 0., 0.))
    if not out:
        raise ValueError("no drawable shapes found")
    return [[(x, -y) for x, y in s] for s in out]    # SVG Y points down


# ---- geometry helpers --------------------------------------------------------
def _rot(pt, ang):
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    x, y = pt[0], pt[1]
    return (x * c - y * s, x * s + y * c) + tuple(pt[2:])


def _bbox(strokes, pad=0.):
    xs = [q[0] for s in strokes for q in s]
    ys = [q[1] for s in strokes for q in s]
    return krap.Rect(min(xs) - pad, min(ys) - pad, max(xs) + pad,
                     max(ys) + pad)


def _path_len(stroke):
    return sum(math.hypot(stroke[k + 1][0] - stroke[k][0],
                          stroke[k + 1][1] - stroke[k][1])
               for k in range(len(stroke) - 1))


def parse_time(text):
    """Seconds from a slicer's time estimate: '1d 2h 3m 4s', '1h 5m', or a
    bare number of seconds."""
    text = text.strip()
    if re.match(r"^\d+(\.\d+)?$", text):
        return float(text)
    total, found = 0., False
    for v, u in re.findall(r"(\d+(?:\.\d+)?)\s*(d|h|m|s)", text):
        total += float(v) * {"d": 86400, "h": 3600, "m": 60, "s": 1}[u]
        found = True
    return total if found else None


TIME_PATTERNS = [
    r";\s*estimated printing time \(normal mode\)\s*=\s*([^\n]+)",
    r";\s*total estimated time:\s*([^;\n]+)",
    r";\s*model printing time:\s*([^;\n]+)",
    r";TIME:(\d+(?:\.\d+)?)",
    r";\s*Build time:\s*(\d+) hours? (\d+) minutes?",
]


def file_print_time(path):
    """The slicer's estimated print time (seconds) from a G-code file's
    header or footer comments, or None."""
    try:
        size = os.path.getsize(path)
        with open(path, "rb") as f:
            head = f.read(65536)
            f.seek(max(size - 262144, 0))
            tail = f.read()
    except (IOError, OSError):
        return None
    text = (head + b"\n" + tail).decode("utf-8", "replace")
    for pat in TIME_PATTERNS:
        m = re.search(pat, text, re.IGNORECASE)
        if not m:
            continue
        if m.lastindex == 2:               # Simplify3D hours/minutes
            return int(m.group(1)) * 3600 + int(m.group(2)) * 60.
        t = parse_time(m.group(1))
        if t is not None:
            return t
    return None


def scale_position(value, rng):
    """Where value sits in rng, 0 (smallest) to 1 (biggest); 0.5 when it
    isn't known."""
    if value is None:
        return 0.5
    lo, hi = rng
    return min(max((value - lo) / float(hi - lo), 0.), 1.) if hi > lo else 0.5


# ---- the plugin --------------------------------------------------------------
class KrapPurge:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.core = self.printer.load_object(config, "krap")
        self.gcode = self.printer.lookup_object("gcode")
        self.config = config
        # options left unset can come from KAMP's _KAMP_Settings (at ready)
        self.raw = {}
        for opt, default, kamp in (
                ("height", 0.8, "purge_height"),
                ("tip_distance", 0.0, "tip_distance"),
                ("margin", 10.0, "purge_margin"),
                ("amount", 30.0, "purge_amount"),
                ("flow_rate", 12.0, "flow_rate"),
                ("park_height", 10.0, "smart_park_height")):
            v = config.getfloat(opt, None)
            self.raw[opt] = (v, default, kamp)
        self.shape = config.getchoice("shape", {s: s for s in SHAPES}, "line")
        loc = config.get("location", "auto").strip().lower()
        self.location = None if loc == "auto" else self._xy(loc, "location")
        self.side = config.getchoice("side", {s: s for s in SIDES}, "front")
        self.align = config.getchoice(
            "align", {"bed": "bed", "print": "print"}, "bed")
        dirs = dict({d: d for d in DIRECTIONS}, auto="auto")
        self.direction = config.getchoice("direction", dirs, "auto")
        self.edge_margin = config.getfloat("edge_margin", 3.0, minval=0.)
        self.line_width = config.getfloat("line_width", None, above=0.)
        self.line_epm = config.getfloat("line_extrusion", 1.0, above=0.)
        self.min_length = config.getfloat("min_length", 15.0, above=0.)
        self.squiggle_height = config.getfloat("squiggle_height", 4.0,
                                               above=0.)
        self.squiggle_pitch = config.getfloat("squiggle_pitch", 4.0, above=0.)
        self.pile_amount = config.getfloat("pile_amount", 12.0, above=0.)
        self.svg_file = config.get("svg_file", None)
        self.svg_size = config.getfloat("svg_size", 30.0, above=0.)
        self.svg_scale = config.getchoice(
            "svg_scale", {"both": "both", "size": "size", "time": "time"},
            "both")
        self._svg_cache = None
        self.wipe = config.getfloat("wipe", 5.0, minval=0.)
        self.retract = config.getfloat("retract", 0.5, minval=0.)
        self.scale_size = config.getboolean("scale_size", False)
        self.scale_time = config.getboolean("scale_time", False)
        self.size_range = self._pair(config.get("size_range", "30, 250"),
                                     "size_range")
        self.time_range = self._pair(config.get("time_range", "15, 480"),
                                     "time_range")
        self.scale_range = self._pair(config.get("scale_range", "0.7, 1.3"),
                                      "scale_range")
        self.kamp_aliases = config.getchoice(
            "kamp_aliases", {"auto": "auto", "force": "force", "off": "off"},
            "auto")
        ex = config.getsection("extruder")
        self.nozzle = ex.getfloat("nozzle_diameter", 0.4, note_valid=False)
        fil = ex.getfloat("filament_diameter", 1.75, note_valid=False)
        self.fil_area = math.pi * (fil / 2.) ** 2
        self.max_xsec = ex.getfloat("max_extrude_cross_section",
                                    4. * self.nozzle ** 2, note_valid=False)
        self.fw_retract = config.has_section("firmware_retraction")
        self.last_plan = None
        self.status_plan = None
        self.printer.register_event_handler("klippy:ready", self._ready)
        for cmd, fn, desc in (
                ("PURGE_KRAP", self.cmd_PURGE_KRAP,
                 "Adaptive purge next to the print, clear of the red zones"
                 " (SHAPE= LOCATION=x,y SIDE= DIRECTION= PREVIEW=1)"),
                ("KRAP_PARKING", self.cmd_KRAP_PARKING,
                 "Park at the start of the planned purge, at park_height")):
            self.gcode.register_command(cmd, fn, desc=desc)

    # -- config helpers
    @staticmethod
    def _pair(txt, name):
        v = [float(a) for a in txt.split(",")]
        if len(v) != 2:
            raise ValueError("KRAP: %s needs two numbers" % name)
        return tuple(v)

    def _xy(self, txt, name):
        try:
            v = [float(a) for a in txt.split(",")]
        except ValueError:
            v = []
        if len(v) != 2:
            raise self.config.error("KRAP: %s needs 'auto' or X,Y" % name)
        return tuple(v)

    def _ready(self):
        kamp = self.printer.lookup_object("gcode_macro _KAMP_Settings", None)
        kv = getattr(kamp, "variables", {}) or {}
        self.from_kamp = []
        for opt, (v, default, key) in self.raw.items():
            if v is None and key in kv:
                try:
                    v = float(kv[key])
                    self.from_kamp.append(opt)
                except (TypeError, ValueError):
                    v = None
            setattr(self, opt, default if v is None else v)
        if self.line_width is None:
            self.line_width = self.nozzle * 1.5
        # KAMP-compatible names
        if self.kamp_aliases == "off":
            return
        for alias, fn, desc in (
                ("SMART_PARK", self.cmd_KRAP_PARKING,
                 "KRAP_PARKING (KAMP-compatible name)"),
                ("LINE_PURGE", self.cmd_PURGE_KRAP,
                 "PURGE_KRAP (KAMP-compatible name)")):
            taken = alias in getattr(self.gcode, "ready_gcode_handlers", {})
            if taken and self.kamp_aliases == "auto":
                logging.warning("KRAP: %s already exists (KAMP?), leaving it;"
                                " set kamp_aliases: force to replace it",
                                alias)
                continue
            if taken:
                self.gcode.register_command(alias, None)
            self.gcode.register_command(alias, fn, desc=desc)

    def svg_strokes(self):
        if not self.svg_file:
            raise self.printer.command_error(
                "KRAP: shape svg needs svg_file in [krap_purge]")
        path = os.path.expanduser(self.svg_file)
        if not os.path.isabs(path):
            # relative to the KRAP folder, or else the config folder
            cfg = os.path.dirname(
                self.printer.get_start_args().get("config_file", ""))
            krap = self.printer.lookup_object("krap", None)
            here = [getattr(krap, "data_dir", None), cfg]
            path = next((os.path.join(d, path) for d in here
                         if d and os.path.exists(os.path.join(d, path))),
                        os.path.join(cfg, path))
        mtime = os.path.getmtime(path) if os.path.exists(path) else None
        if self._svg_cache is None or self._svg_cache[0] != (path, mtime):
            try:
                self._svg_cache = ((path, mtime), svg_strokes(path))
            except Exception as e:
                raise self.printer.command_error(
                    "KRAP: can't read %s: %s" % (path, e))
        return self._svg_cache[1]

    # -- print information
    def print_box(self):
        """Bounding box of the print's objects (exclude_object), or None."""
        eo = self.printer.lookup_object("exclude_object", None)
        if eo is None:
            return None
        st = eo.get_status(self.core.reactor.monotonic())
        pts = [p for o in st.get("objects", []) for p in o.get("polygon", [])]
        if not pts:
            return None
        return krap.Rect(min(p[0] for p in pts), min(p[1] for p in pts),
                         max(p[0] for p in pts), max(p[1] for p in pts))

    def print_time(self):
        sd = self.printer.lookup_object("virtual_sdcard", None)
        path = None
        if sd is not None:
            fp = getattr(sd, "file_path", None)
            path = fp() if callable(fp) else None
        return file_print_time(path) if path else None

    # -- planning
    def plan(self, gcmd=None):
        g = (lambda k, d: gcmd.get(k, d)) if gcmd else (lambda k, d: d)
        shape = g("SHAPE", self.shape).lower()
        if shape not in BUILDERS:
            raise self.printer.command_error(
                "KRAP: unknown purge shape '%s' (%s)" % (shape,
                                                       ", ".join(SHAPES)))
        side = g("SIDE", self.side).lower()
        if side not in SIDES:
            raise self.printer.command_error("KRAP: SIDE must be one of %s"
                                             % ", ".join(SIDES))
        direction = g("DIRECTION", self.direction).lower()
        if direction != "auto" and direction not in DIRECTIONS:
            raise self.printer.command_error(
                "KRAP: DIRECTION must be auto, +x, -x, +y or -y")
        loc = g("LOCATION", None)
        location = self.location if loc is None else (
            None if loc.lower() == "auto" else self._xy(loc, "LOCATION"))
        box = self.print_box()
        size = (max(box.x1 - box.x0, box.y1 - box.y0) if box else None)
        ptime = g("PRINT_TIME", None)
        ptime = parse_time(ptime) if ptime else self.print_time()
        fs = scale_position(size, self.size_range)
        ft = scale_position(None if ptime is None else ptime / 60.,
                            self.time_range)
        strokes, meta = BUILDERS[shape](self, fs, ft)
        epm = meta.get("epm", self.line_width * self.height / self.fil_area)
        xsec = epm * self.fil_area            # mm^2 the printer will see
        note = None
        if xsec > self.max_xsec * 0.98:
            note = ("extrusion trimmed to fit max_extrude_cross_section (%.2f"
                    " mm^2): raise it to %.1f for the full amount"
                    % (self.max_xsec, xsec + 0.5))
            epm = self.max_xsec * 0.98 / self.fil_area
            xsec = epm * self.fil_area
        speed = min(self.flow_rate / xsec, 200.) * meta.get("slow", 1.0)
        bead = max(xsec / self.height, self.line_width)
        dirs = [direction] if direction != "auto" else None
        if meta.get("blob"):
            dirs = ["+x"]                     # a dab has no direction
        placed = self._place(strokes, bead + 2 * meta.get("radius", 0.),
                             box, side, location, dirs)
        if placed is None:
            raise self.printer.command_error(
                "KRAP: no room on the bed for the %s purge: try another"
                " SHAPE, SIDE or a smaller one" % shape)
        strokes_w, wipe_pt, where, dname = placed
        return {"shape": shape, "strokes": strokes_w, "wipe": wipe_pt,
                "epm": epm, "speed": speed, "top": meta.get("top", 0.),
                "where": where, "direction": dname, "box": box,
                "size": size, "time": ptime, "fs": fs, "ft": ft,
                "note": note, "blob": meta.get("blob"),
                "radius": meta.get("radius", 0.),
                "filament": (sum(d[2] for d in meta["blob"]) if meta.get(
                    "blob") else sum(_path_len(s) for s in strokes_w) * epm)
                + self.tip_distance}

    def _zone_rects(self):
        out = []
        for z in self.core.zones.values():
            if not z.enabled:
                continue
            out.append(krap.Rect(z.lo[0] - self.edge_margin,
                                 z.lo[1] - self.edge_margin,
                                 z.hi[0] + self.edge_margin,
                                 z.hi[1] + self.edge_margin))
        return out

    def _orient(self, strokes, dname, bead):
        """Rotate the shape, and work out its footprint (with the wipe)."""
        ang = DIRECTIONS[dname]
        rs = [[_rot(q, ang) for q in s] for s in strokes]
        last = rs[-1]
        a, b = (last[-2], last[-1]) if len(last) > 1 else (last[-1], last[-1])
        d = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.
        wipe = (b[0] + (b[0] - a[0]) / d * self.wipe,
                b[1] + (b[1] - a[1]) / d * self.wipe)
        fp = _bbox(rs + [[wipe]], bead / 2. + 0.5)
        return rs, wipe, fp

    def _place(self, strokes, bead, box, side, location, dirs):
        m = self.core.machine
        bed = krap.Rect(m.bed.x0 + self.edge_margin,
                        m.bed.y0 + self.edge_margin,
                        m.bed.x1 - self.edge_margin,
                        m.bed.y1 - self.edge_margin)
        zones = self._zone_rects()
        keep = None if box is None else krap.Rect(
            box.x0 - self.margin, box.y0 - self.margin,
            box.x1 + self.margin, box.y1 + self.margin)

        def fits(fp):
            if not (bed.x0 <= fp.x0 and fp.x1 <= bed.x1 and
                    bed.y0 <= fp.y0 and fp.y1 <= bed.y1):
                return False
            if keep is not None and fp.overlaps(keep):
                return False
            return not any(fp.overlaps(z) for z in zones)
        bcx, bcy = (m.bed.x0 + m.bed.x1) / 2., (m.bed.y0 + m.bed.y1) / 2.
        best = None
        for rank_d, dname in enumerate(dirs or ["+x", "-x", "+y", "-y"]):
            rs, wipe, fp = self._orient(strokes, dname, bead)
            w, h = fp.x1 - fp.x0, fp.y1 - fp.y0
            # the drawn shape's centre, relative to the footprint's centre
            sb = _bbox(rs)
            ox = (sb.x0 + sb.x1) / 2. - (fp.x0 + fp.x1) / 2.
            oy = (sb.y0 + sb.y1) / 2. - (fp.y0 + fp.y1) / 2.
            if location is not None:
                cands = [(location[0] - ox, location[1] - oy, "fixed")]
            else:
                cands = self._candidates(bed, box, w, h, ox, oy)
            for cx, cy, where in cands:
                dx = cx - (fp.x0 + fp.x1) / 2.
                dy = cy - (fp.y0 + fp.y1) / 2.
                f2 = krap.Rect(fp.x0 + dx, fp.y0 + dy, fp.x1 + dx, fp.y1 + dy)
                if not fits(f2):
                    continue
                score = self._score(where, side, cx + ox, cy + oy, box, bcx,
                                    bcy, w, h)
                # prefer drawing along the side it sits on
                along_x = dname in ("+x", "-x")
                if where in ("front", "back", "bed") and not along_x:
                    score += 40
                if where in ("left", "right") and along_x:
                    score += 40
                score += rank_d * 5
                if best is None or score < best[0]:
                    best = (score, [[(q[0] + dx, q[1] + dy) + tuple(q[2:])
                                     for q in s] for s in rs],
                            (wipe[0] + dx, wipe[1] + dy), where, dname)
            if location is not None and best is not None:
                break
        return None if best is None else best[1:]

    def _candidates(self, bed, box, w, h, ox=0., oy=0.):
        out = []
        step = 2.0
        m = self.core.machine
        # the preferred centre lines, tried exactly
        tx = [(m.bed.x0 + m.bed.x1) / 2. - ox]
        ty = [(m.bed.y0 + m.bed.y1) / 2. - oy]
        if box is not None:
            tx.append((box.x0 + box.x1) / 2. - ox)
            ty.append((box.y0 + box.y1) / 2. - oy)
        if box is not None:
            for gap in [self.margin + k * 5. for k in range(0, 60)]:
                y_f = box.y0 - gap - h / 2.
                y_b = box.y1 + gap + h / 2.
                x_l = box.x0 - gap - w / 2.
                x_r = box.x1 + gap + w / 2.
                if y_f - h / 2. < bed.y0 and y_b + h / 2. > bed.y1 and \
                        x_l - w / 2. < bed.x0 and x_r + w / 2. > bed.x1:
                    break
                fy = y_f - h / 2. >= bed.y0
                by = y_b + h / 2. <= bed.y1
                if fy or by:
                    xs, x = list(tx), bed.x0 + w / 2.
                    while x <= bed.x1 - w / 2. + 1e-6:
                        xs.append(x)
                        x += step
                    for x in xs:
                        if fy:
                            out.append((x, y_f, "front"))
                        if by:
                            out.append((x, y_b, "back"))
                lx = x_l - w / 2. >= bed.x0
                rx = x_r + w / 2. <= bed.x1
                if lx or rx:
                    ys, y = list(ty), bed.y0 + h / 2.
                    while y <= bed.y1 - h / 2. + 1e-6:
                        ys.append(y)
                        y += step
                    for y in ys:
                        if lx:
                            out.append((x_l, y, "left"))
                        if rx:
                            out.append((x_r, y, "right"))
        # anywhere on the bed, as a last resort (or with no print at all)
        y = bed.y0 + h / 2.
        while y <= bed.y1 - h / 2. + 1e-6:
            x = bed.x0 + w / 2.
            for xc in tx:
                out.append((xc, y, "bed"))
            while x <= bed.x1 - w / 2. + 1e-6:
                out.append((x, y, "bed"))
                x += 5.
            y += 2. if box is None else 5.
        return out

    def _score(self, where, side, cx, cy, box, bcx, bcy, w, h):
        order = {"front": 0, "left": 1, "right": 1, "back": 2, "bed": 3}
        if where == "fixed":
            return 0.
        if side != "any":
            rank = 0 if where == side else 1 + order[where]
        else:
            rank = 0 if where != "bed" else 1
        if box is None:
            # no print: front of the bed, centred
            return rank * 10000 + abs(cx - bcx) + (cy - h / 2.) * 2
        if where in ("front", "back", "bed"):
            target = bcx if self.align == "bed" else (box.x0 + box.x1) / 2.
            along = abs(cx - target)
        else:
            target = bcy if self.align == "bed" else (box.y0 + box.y1) / 2.
            along = abs(cy - target)
        gx = max(box.x0 - (cx + w / 2.), (cx - w / 2.) - box.x1, 0.)
        gy = max(box.y0 - (cy + h / 2.), (cy - h / 2.) - box.y1, 0.)
        return rank * 10000 + along + 0.5 * math.hypot(gx, gy)

    # -- moving
    def _travel(self, target, speed):
        """XY travel to target around the red zones (all enabled zones)."""
        th = self.printer.lookup_object("toolhead")
        cur = th.get_position()
        zones = [z for z in self.core.zones.values() if z.enabled]
        start = (cur[0], cur[1])
        m = self.core.machine
        mid = ((m.bed.x0 + m.bed.x1) / 2., (m.bed.y0 + m.bed.y1) / 2.)
        routes = [[target], [(start[0], target[1]), target],
                  [(target[0], start[1]), target], [mid, target],
                  [(start[0], mid[1]), (target[0], mid[1]), target],
                  [(mid[0], start[1]), (mid[0], target[1]), target]]
        for route in routes:
            pts = [start] + route
            if not all(self.core.planner.nozzle_ok(zones, p) for p in route):
                continue
            if any(krap.find_hit(zones, pts[k], pts[k + 1], 2)
                   for k in range(len(pts) - 1)):
                continue
            return route
        raise self.printer.command_error(
            "KRAP: no clear route to the purge")

    def _lift_and_go(self, xy, z_travel, z_end):
        th = self.printer.lookup_object("toolhead")
        vel = th.get_status(self.core.reactor.monotonic())["max_velocity"]
        cur = th.get_position()
        lines = ["G90"]
        if cur[2] < z_travel:
            lines.append("G0 Z%.3f F600" % z_travel)
        for p in self._travel(xy, vel * 60):
            lines.append("G0 X%.3f Y%.3f F%.0f" % (p[0], p[1], vel * 60))
        lines.append("G0 Z%.3f F600" % z_end)
        return lines

    def _remember(self, plan):
        self.last_plan = plan
        strokes = plan["strokes"]
        if plan.get("blob"):
            c = strokes[0][0]
            strokes = [_arc(c[0], c[1], plan["radius"], 0., 2 * math.pi, 24)]
        self.status_plan = {
            "shape": plan["shape"], "where": plan["where"],
            "direction": "-" if plan.get("blob") else plan["direction"],
            "strokes": [[[round(q[0], 2), round(q[1], 2)] for q in s[::2] +
                         [s[-1]]] for s in strokes],
            "filament": round(plan["filament"], 1),
            "scale": [round(plan["fs"], 2), round(plan["ft"], 2)]}

    def _describe(self, plan):
        s0 = plan["strokes"][0][0]
        msg = ("KRAP purge: %s at X%.1f Y%.1f (%s of the print, drawn %s),"
               " %.1f mm of filament" % (
                   plan["shape"], s0[0], s0[1],
                   "anywhere on the bed" if plan["where"] == "bed" else
                   plan["where"], plan["direction"], plan["filament"]))
        if self.scale_size or self.scale_time:
            msg += "\n  print size %.0f%% of size_range (%s), print time" \
                   " %.0f%% of time_range (%s)" % (
                       plan["fs"] * 100, "%.0f mm" % plan["size"]
                       if plan["size"] else "no objects", plan["ft"] * 100,
                       "%.0f min" % (plan["time"] / 60.)
                       if plan["time"] else "unknown")
        if plan["box"] is None:
            msg += "\n  no objects defined (exclude_object): placed on the" \
                   " bed alone"
        if plan["note"]:
            msg += "\n  " + plan["note"]
        return msg

    def cmd_KRAP_PARKING(self, gcmd):
        plan = self.plan(gcmd)
        self._remember(plan)
        start = plan["strokes"][0][0]
        lines = ["SAVE_GCODE_STATE NAME=_KRAP_PARK"]
        lines += self._lift_and_go(start[:2], self.park_height,
                                   self.park_height)
        lines.append("RESTORE_GCODE_STATE NAME=_KRAP_PARK")
        self.gcode.run_script_from_command("\n".join(lines))
        gcmd.respond_info("KRAP: parked at the purge start X%.1f Y%.1f Z%.1f"
                          % (start[0], start[1], self.park_height))

    def cmd_PURGE_KRAP(self, gcmd):
        plan = self.plan(gcmd)
        self._remember(plan)
        if gcmd.get_int("PREVIEW", 0):
            gcmd.respond_info(self._describe(plan) + "\n  (preview: nothing"
                              " moved, see the KRAP page map)")
            return
        h = self.height
        top = h + plan["top"]
        th = self.printer.lookup_object("toolhead")
        vel = th.get_status(self.core.reactor.monotonic())["max_velocity"]
        travel = vel * 60
        f = plan["speed"] * 60
        first = plan["strokes"][0][0]
        if plan.get("blob"):
            self._purge_blob(plan, first, travel)
            gcmd.respond_info(self._describe(plan))
            return
        lines = ["SAVE_GCODE_STATE NAME=_KRAP_PURGE"]
        lines += self._lift_and_go(first[:2], max(h * 2, 2.0),
                                   h + (first[2] if len(first) > 2 else 0.))
        lines += ["M83", "G92 E0"]
        if self.tip_distance > 0:
            lines.append("G1 E%.4f F%.0f" % (self.tip_distance, f))
        retract = (["G10"] if self.fw_retract else
                   ["G1 E-%.3f F2100" % self.retract]) if self.retract else []
        unretract = (["G11"] if self.fw_retract else
                     ["G1 E%.3f F2100" % self.retract]) if self.retract else []
        for n, s in enumerate(plan["strokes"]):
            z0 = h + (s[0][2] if len(s[0]) > 2 else 0.)
            if n:                              # hop to the next stroke
                lines += retract
                lines.append("G0 Z%.3f F600" % (top + 1.))
                lines.append("G0 X%.3f Y%.3f F%.0f" % (s[0][0], s[0][1],
                                                       travel))
                lines.append("G0 Z%.3f F600" % z0)
                lines += unretract
            for a, b in zip(s, s[1:]):
                d = math.hypot(b[0] - a[0], b[1] - a[1])
                if d < 1e-4:
                    continue
                zpart = (" Z%.3f" % (h + b[2])) if len(b) > 2 else ""
                lines.append("G1 X%.3f Y%.3f%s E%.5f F%.0f" % (
                    b[0], b[1], zpart, d * plan["epm"], f))
        lines += retract
        wz = top + (0.2 if plan["top"] else 0.)
        if plan["top"]:
            lines.append("G0 Z%.3f F600" % (top + 1.))
        lines.append("G0 X%.3f Y%.3f Z%.3f F%.0f" % (
            plan["wipe"][0], plan["wipe"][1], wz if plan["top"] else h,
            travel))
        lines.append("G0 Z%.3f F600" % max(h * 2, top + 2.))
        lines += ["G92 E0", "RESTORE_GCODE_STATE NAME=_KRAP_PURGE"]
        self.gcode.run_script_from_command("\n".join(lines))
        gcmd.respond_info(self._describe(plan))

    def _purge_blob(self, plan, at, travel):
        """Dabs at one spot: each a Z+E move timed so the filament flows at
        flow_rate, then a quick straight lift to snap it off the nozzle."""
        dabs = plan["blob"]
        e_rate = self.flow_rate / self.fil_area          # mm of filament/s
        lines = ["SAVE_GCODE_STATE NAME=_KRAP_PURGE"]
        lines += self._lift_and_go(at[:2], 2.0, dabs[0][0])
        lines += ["M83", "G92 E0"]
        if self.tip_distance > 0:
            lines.append("G1 E%.4f F%.0f" % (self.tip_distance, e_rate * 60))
        for z0, z1, amount in dabs:
            secs = amount / e_rate
            zspeed = max((z1 - z0) / secs, 0.05)
            lines.append("G1 Z%.3f E%.4f F%.1f" % (z1, amount, zspeed * 60))
        if self.retract:
            lines.append("G10" if self.fw_retract else
                         "G1 E-%.3f F2100" % self.retract)
        lines.append("G0 Z%.3f F1200" % (plan["top"] + 2.))
        lines += ["G92 E0", "RESTORE_GCODE_STATE NAME=_KRAP_PURGE"]
        self.gcode.run_script_from_command("\n".join(lines))

    def get_status(self, eventtime=None):
        return {"purge": self.status_plan, "shape": self.shape}


def load_config(config):
    return KrapPurge(config)
