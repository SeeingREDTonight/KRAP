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

SHAPES = ("line", "squiggle", "dick", "krap", "krap_3d", "svg", "excit3d")
DIRECTIONS = {"+x": 0., "-x": 180., "+y": 90., "-y": -90.}
SIDES = ("front", "back", "left", "right", "any")
# KRAP_FIRST_LAYER's print covers the bed: the purge skips itself for it
# and parking goes to the front of the bed (there is no room for a purge)
FIRST_LAYER_FILE = "krap_first_layer.gcode"


def first_layer_printing(printer):
    ps = printer.lookup_object("print_stats", None)
    return ps is not None and os.path.basename(
        getattr(ps, "filename", "") or "") == FIRST_LAYER_FILE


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
    return _fit_drawing(p, p.svg_strokes(), ts, tt), {}


def _closed(s):
    return len(s) > 2 and math.hypot(s[0][0] - s[-1][0],
                                     s[0][1] - s[-1][1]) < 1e-6


def _start_near(s, pt):
    """A closed outline started at its point nearest pt (open strokes are
    just turned round if their far end is nearer)."""
    if _closed(s):
        ring = s[:-1]
        i = min(range(len(ring)), key=lambda k: math.hypot(
            ring[k][0] - pt[0], ring[k][1] - pt[1]))
        ring = ring[i:] + ring[:i]
        return ring + [ring[0]]
    if math.hypot(s[-1][0] - pt[0], s[-1][1] - pt[1]) < \
            math.hypot(s[0][0] - pt[0], s[0][1] - pt[1]):
        return list(reversed(s))
    return list(s)


def _nearest_order(strokes, start):
    out, pos, left = [], start, list(strokes)
    while left:
        def d(s):
            pts = s[:-1] if _closed(s) else [s[0], s[-1]]
            return min(math.hypot(q[0] - pos[0], q[1] - pos[1]) for q in pts)
        s = min(left, key=d)
        left.remove(s)
        s = _start_near(s, pos)
        out.append(s)
        pos = s[-1]
    return out


_EXCIT3D = []


def shape_excit3d(p, ts, tt):
    """The Excit3D logo. The swoosh is drawn first, from its right end to
    the left (priming happens there, not on the detail), then the nozzle,
    then the lettering in reading order."""
    if not _EXCIT3D:
        def svg(d):
            return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="%s">'
                    '<path d="%s"/></svg>' % (EXCIT3D_VIEW, d))
        nozzle = svg_strokes(text=svg(EXCIT3D_NOZZLE))
        text = svg_strokes(text=svg(EXCIT3D_TEXT))
        # the swoosh's outline (the widest one) is replaced by one thick
        # line down its middle, drawn from its right end
        swoosh = max(text, key=lambda s: max(q[0] for q in s) -
                     min(q[0] for q in s))
        rest = [s for s in text if s is not swoosh]
        sw = svg_strokes(text=svg(EXCIT3D_SWOOSH))[0]
        if sw[0][0] < sw[-1][0]:
            sw = list(reversed(sw))
        order = [sw] + _nearest_order(nozzle, sw[-1])
        # then the letters in reading order, E x c i t 3 D (each outline,
        # the i's dot and the D's inside included, by its leftmost point)
        for s in sorted(rest, key=lambda s: min(q[0] for q in s)):
            order.append(_start_near(s, order[-1][-1]))
        _EXCIT3D.append(order)
    strokes, k = _fit_drawing(p, _EXCIT3D[0], ts, tt, with_scale=True)
    # the swoosh line is as wide as the band plus a line, so it covers what
    # its two outlines did and still meets the letters
    return strokes, {"upright": True,
                     "widths": {0: EXCIT3D_SWOOSH_WIDTH * k + p.line_width}}


def _fit_drawing(p, strokes, ts, tt, with_scale=False):
    """Scale a drawing so its largest side is svg_size (growing with the
    measures svg_scale picks) and centre it on 0,0."""
    t = {"size": ts, "time": tt}.get(p.svg_scale, (ts + tt) / 2.)
    f = _lerp(p.scale_range[0], p.scale_range[1], t) \
        if (p.scale_size or p.scale_time) else 1.0
    xs = [q[0] for s in strokes for q in s]
    ys = [q[1] for s in strokes for q in s]
    w, h = max(xs) - min(xs), max(ys) - min(ys)
    k = p.svg_size * f / max(w, h, 1e-6)
    cx, cy = (max(xs) + min(xs)) / 2., (max(ys) + min(ys)) / 2.
    out = [[((x - cx) * k, (y - cy) * k) for x, y in s] for s in strokes]
    return (out, k) if with_scale else out


BUILDERS = {"line": shape_line, "squiggle": shape_squiggle,
            "dick": shape_dick, "krap": shape_krap,
            "krap_3d": shape_krap_3d, "svg": shape_svg,
            "excit3d": shape_excit3d}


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
        else:
            # numbers after Z: nothing would read them, and the loop would
            # never move on
            raise ValueError("SVG path has numbers after '%s'" % cmd)
        prev_cmd = cmd
    return [s for s in strokes if len(s) > 1]


def svg_strokes(path=None, text=None):
    """All drawable outlines of an SVG file as strokes in SVG units with Y
    pointing up. Handles path, polyline, polygon, line, rect, circle and
    ellipse elements, and transform attributes on them and their groups."""
    import xml.etree.ElementTree as ET
    root = (ET.fromstring(text) if text is not None
            else ET.parse(path).getroot())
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


_path_len = krap.path_length          # length of a stroke, X/Y only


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


_XY_WORD = re.compile(r"(?<=\s)([XY])(-?[\d.]+)")


def _shift_xy(line, dx, dy):
    """A G0/G1 line with its X and Y moved by -dx, -dy (machine to G-code
    coordinates)."""
    if not line.startswith(("G0 ", "G1 ")):
        return line
    return _XY_WORD.sub(lambda m: "%s%.3f" % (
        m.group(1), float(m.group(2)) - (dx if m.group(1) == "X" else dy)),
        line)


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
        self.size_range = config.getfloatlist(
            "size_range", (30., 250.), count=2)
        self.time_range = config.getfloatlist(
            "time_range", (15., 480.), count=2)
        self.scale_range = config.getfloatlist(
            "scale_range", (0.7, 1.3), count=2)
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
    def _xy(self, txt, name, runtime=False):
        try:
            v = [float(a) for a in txt.split(",")]
        except ValueError:
            v = []
        if len(v) != 2:
            # in a command a config error would shut Klipper down
            err = self.printer.command_error if runtime else self.config.error
            raise err("KRAP: %s needs 'auto' or X,Y" % name)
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
        return krap.object_bounds(self.printer, self.core.reactor)

    def print_time(self):
        sd = self.printer.lookup_object("virtual_sdcard", None)
        path = None
        if sd is not None:
            fp = getattr(sd, "file_path", None)
            path = fp() if callable(fp) else None
        return file_print_time(path) if path else None

    # -- planning
    def plan(self, gcmd=None, need_room=True):
        """The purge plan; with need_room=False, None when nothing fits."""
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
            None if loc.lower() == "auto" else self._xy(loc, "LOCATION",
                                                         runtime=True))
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
        # strokes drawn wider than the rest (a shape's thick line): their own
        # filament per mm, and slower so the flow stays at flow_rate
        epms = [epm] * len(strokes)
        speeds = [speed] * len(strokes)
        for i, w in (meta.get("widths") or {}).items():
            xs_i = w * self.height
            if xs_i > self.max_xsec * 0.98:
                note = ("a wide stroke was trimmed to fit"
                        " max_extrude_cross_section (%.2f mm^2): raise it to"
                        " %.1f for the full width" % (self.max_xsec,
                                                      xs_i + 0.5))
                xs_i = self.max_xsec * 0.98
            epms[i] = xs_i / self.fil_area
            speeds[i] = min(self.flow_rate / xs_i, 200.)
            bead = max(bead, xs_i / self.height)
        dirs = [direction] if direction != "auto" else None
        if meta.get("blob"):
            dirs = ["+x"]                     # a dab has no direction
        elif meta.get("upright") and direction == "auto":
            dirs = ["+x"]                     # a logo stays the right way up
        placed = self._place(strokes, bead + 2 * meta.get("radius", 0.),
                             box, side, location, dirs)
        if placed is None:
            if not need_room:
                return None
            raise self.printer.command_error(
                "KRAP: no room on the bed for the %s purge: try another"
                " SHAPE, SIDE or a smaller one" % shape)
        strokes_w, wipe_pt, where, dname = placed
        return {"shape": shape, "strokes": strokes_w, "wipe": wipe_pt,
                "epm": epm, "speed": speed, "epms": epms, "speeds": speeds,
                "top": meta.get("top", 0.),
                "where": where, "direction": dname, "box": box,
                "size": size, "time": ptime, "fs": fs, "ft": ft,
                "note": note, "blob": meta.get("blob"),
                "radius": meta.get("radius", 0.),
                "filament": (sum(d[2] for d in meta["blob"]) if meta.get(
                    "blob") else sum(_path_len(s) * e for s, e in
                                     zip(strokes_w, epms)))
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
    def _travel(self, target):
        """XY travel to target around the red zones (all enabled zones)."""
        cur = self.printer.lookup_object("toolhead").get_position()
        zones = [z for z in self.core.zones.values() if z.enabled]
        m = self.core.machine
        mid = ((m.bed.x0 + m.bed.x1) / 2., (m.bed.y0 + m.bed.y1) / 2.)
        route = krap.clear_route(self.core.planner, zones, (cur[0], cur[1]),
                                 target, mid, extra=True)
        if route is None:
            raise self.printer.command_error(
                "KRAP: no clear route to the purge")
        return route

    def _gcode_offset(self):
        """How far G-code coordinates sit from the machine's (G-code offsets
        and G92 shifts): (dx, dy, dz), or zeros."""
        gm = self.printer.lookup_object("gcode_move", None)
        try:
            st = gm.get_status(self.core.reactor.monotonic())
            pos, gpos = st["position"], st["gcode_position"]
            return tuple(pos[i] - gpos[i] for i in range(3))
        except Exception:
            return (0., 0., 0.)

    def _run_restoring(self, lines, name):
        """Run planned moves in a saved G-code state. KRAP plans X/Y in
        machine coordinates, so any X/Y G-code offset is taken out (a Z
        offset stays: the purge is printed like the first layer); speed and
        flow are at 100% (M220/M221), so the purge extrudes what was planned
        at the planned rate; and the caller's state is put back afterwards,
        even when a move is refused."""
        dx, dy, _dz = self._gcode_offset()
        if abs(dx) > 1e-9 or abs(dy) > 1e-9:
            lines = [_shift_xy(ln, dx, dy) for ln in lines]
        try:
            self.gcode.run_script_from_command("\n".join(
                ["SAVE_GCODE_STATE NAME=%s" % name, "M220 S100", "M221 S100"]
                + lines + ["RESTORE_GCODE_STATE NAME=%s" % name]))
        except Exception:
            # the script stopped part way: its own restore never ran
            try:
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=%s" % name)
            except Exception:
                logging.exception("KRAP: could not restore the G-code state")
            raise

    def _lift_and_go(self, xy, z_travel, z_end):
        th = self.printer.lookup_object("toolhead")
        vel = th.get_status(self.core.reactor.monotonic())["max_velocity"]
        # in G-code Z (what the lines below use), not the machine's
        gz = th.get_position()[2] - self._gcode_offset()[2]
        gm = self.printer.lookup_object("gcode_move", None)
        if gm is not None:
            try:
                gz = gm.get_status(self.core.reactor.monotonic())[
                    "gcode_position"][2]
            except Exception:
                pass
        lines = ["G90"]
        if gz < z_travel:
            lines.append("G0 Z%.3f F600" % z_travel)
        for p in self._travel(xy):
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

    def _park_front(self, gcmd, why):
        """Park over the front edge of the bed (middle, or the nearest
        clear spot), for when there is no purge to park next to."""
        m = self.core.machine
        zones = [z for z in self.core.zones.values() if z.enabled]
        xy = self.core.planner.safe_point(
            zones, ((m.bed.x0 + m.bed.x1) / 2., m.bed.y0), False)
        if xy is None:
            raise self.printer.command_error(
                "KRAP: nowhere clear to park at the front (%s)" % why)
        self._run_restoring(self._lift_and_go(xy, self.park_height,
                                              self.park_height), "_KRAP_PARK")
        gcmd.respond_info("KRAP: parked at the front X%.1f Y%.1f Z%.1f (%s)"
                          % (xy[0], xy[1], self.park_height, why))

    def cmd_KRAP_PARKING(self, gcmd):
        if first_layer_printing(self.printer):
            return self._park_front(gcmd, "first-layer test, no purge")
        plan = self.plan(gcmd, need_room=False)
        if plan is None:
            return self._park_front(gcmd, "no room for the purge")
        self._remember(plan)
        start = plan["strokes"][0][0]
        self._run_restoring(self._lift_and_go(start[:2], self.park_height,
                                              self.park_height),
                            "_KRAP_PARK")
        gcmd.respond_info("KRAP: parked at the purge start X%.1f Y%.1f Z%.1f"
                          % (start[0], start[1], self.park_height))

    def cmd_PURGE_KRAP(self, gcmd):
        if first_layer_printing(self.printer):
            gcmd.respond_info("KRAP: purge skipped, the first-layer test"
                              " covers the bed")
            return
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
        lines = self._lift_and_go(first[:2], max(h * 2, 2.0),
                                   h + (first[2] if len(first) > 2 else 0.))
        lines += ["M83", "G92 E0"]
        if self.tip_distance > 0:
            lines.append("G1 E%.4f F%.0f" % (self.tip_distance, f))
        retract = (["G10"] if self.fw_retract else
                   ["G1 E-%.3f F2100" % self.retract]) if self.retract else []
        unretract = (["G11"] if self.fw_retract else
                     ["G1 E%.3f F2100" % self.retract]) if self.retract else []
        epms = plan.get("epms") or [plan["epm"]] * len(plan["strokes"])
        fs = [v * 60 for v in (plan.get("speeds") or
                               [plan["speed"]] * len(plan["strokes"]))]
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
                    b[0], b[1], zpart, d * epms[n], fs[n]))
        lines += retract
        wz = top + (0.2 if plan["top"] else 0.)
        if plan["top"]:
            lines.append("G0 Z%.3f F600" % (top + 1.))
        lines.append("G0 X%.3f Y%.3f Z%.3f F%.0f" % (
            plan["wipe"][0], plan["wipe"][1], wz if plan["top"] else h,
            travel))
        lines.append("G0 Z%.3f F600" % max(h * 2, top + 2.))
        lines.append("G92 E0")
        self._run_restoring(lines, "_KRAP_PURGE")
        gcmd.respond_info(self._describe(plan))

    def _purge_blob(self, plan, at, travel):
        """Dabs at one spot: each a Z+E move timed so the filament flows at
        flow_rate, then a quick straight lift to snap it off the nozzle."""
        dabs = plan["blob"]
        e_rate = self.flow_rate / self.fil_area          # mm of filament/s
        lines = self._lift_and_go(at[:2], 2.0, dabs[0][0])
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
        lines.append("G92 E0")
        self._run_restoring(lines, "_KRAP_PURGE")

    def get_status(self, eventtime=None):
        return {"purge": self.status_plan, "shape": self.shape}


def load_config(config):
    return KrapPurge(config)


# ---- built-in logos ---------------------------------------------------------
# Excit3D logo outlines (nozzle, and lettering with the swoosh), in SVG units.
# Drawn swoosh first, right to left, so the hotend is properly priming before
# the detailed parts; then the nozzle; then the lettering, E x c i t 3 D.
EXCIT3D_VIEW = "73 605 1671 752"
# the swoosh as one line down its middle (right end first), and its width
EXCIT3D_SWOOSH = (
    "M1704.5,1248.0 L1688.4,1248.6 L319.5,1335.7 L306.0,1335.9 L293.9,133"
    "5.4 L281.9,1334.0 L272.8,1331.9 L266.5,1329.5 L260.9,1326.3 L243.0,1"
    "312.1"
)
EXCIT3D_SWOOSH_WIDTH = 18.0
EXCIT3D_NOZZLE = (
    "M244.7,1273.6C242.6,1272.1 240.2,1271.0 239.3,1271.0C238.4,1271.0 218."
    "5,1252.0 195.1,1228.8C125.9,1160.2 108.5,1142.5 104.8,1136.9C100.1,112"
    "9.7 95.7,1120.7 93.6,1114.0C92.6,1111.0 91.6,1107.8 91.3,1107.0C90.3,1"
    "104.6 90.3,1103.1 87.6,1035.5C86.2,999.3 85.4,969.5 85.9,966.8C87.2,95"
    "9.1 89.0,957.3 102.7,950.9C119.4,943.0 127.3,939.6 141.0,934.5L152.5,9"
    "30.2L152.8,914.4C153.0,899.1 153.0,898.4 150.9,897.2C149.8,896.5 145.0"
    ",892.9 140.4,889.3C134.6,884.7 132.0,882.0 132.0,880.6C132.0,879.0 134"
    ".5,876.8 141.4,872.1C150.6,865.9 150.8,865.8 151.3,861.2C151.8,857.4 1"
    "51.5,856.2 150.1,855.0C149.1,854.2 143.9,850.2 138.6,846.1C131.8,840.9"
    " 129.0,838.1 129.0,836.6C129.0,835.0 131.6,832.7 139.0,827.7C147.9,821"
    ".7 149.0,820.6 149.0,818.0C149.0,816.3 149.4,815.0 150.0,815.0C152.1,8"
    "15.0 150.9,810.9 148.2,809.2C146.7,808.3 141.7,804.6 137.2,801.1C131.5"
    ",796.7 129.0,794.1 129.0,792.6C129.0,791.0 131.6,788.7 139.0,783.7C146"
    ".6,778.6 149.0,776.4 149.0,774.7C149.0,773.5 149.3,770.9 149.6,768.9C1"
    "50.1,765.9 149.9,765.2 148.4,764.8C147.3,764.5 142.3,761.0 137.2,757.0"
    "C130.8,751.9 128.0,749.1 128.0,747.6C128.0,746.0 130.6,743.7 138.0,738"
    ".7C147.8,732.0 148.0,731.9 148.0,728.0C148.0,725.8 148.4,724.0 149.0,7"
    "24.0C151.4,724.0 149.7,720.4 146.5,718.8C144.6,717.9 139.3,714.1 134.6"
    ",710.4C128.5,705.7 126.0,703.1 126.0,701.5C126.0,699.9 128.4,697.8 135"
    ".9,692.9C146.2,686.3 148.0,683.8 146.5,678.9C145.9,677.1 146.1,676.8 1"
    "47.4,677.3C150.2,678.4 149.3,674.4 146.3,672.4C137.4,666.6 127.0,657.5"
    " 127.0,655.6C127.0,654.0 129.4,651.9 136.0,647.5C140.9,644.2 145.0,640"
    ".9 145.0,640.2C145.0,639.6 145.7,639.0 146.5,639.0C147.6,639.0 147.9,6"
    "38.3 147.4,636.6C146.2,631.7 157.2,626.2 176.5,622.1C194.5,618.2 223.3"
    ",616.3 238.0,618.0C244.9,618.8 250.6,618.8 258.5,618.0C272.1,616.7 298"
    ".7,618.1 315.3,621.1C326.4,623.1 340.6,627.3 342.4,629.1C343.0,629.6 3"
    "44.2,630.0 345.2,630.0C346.2,630.0 347.9,630.9 349.0,632.0C351.0,634.0"
    " 351.0,634.8 350.4,652.4L349.7,670.7L356.8,675.6C366.2,682.0 366.2,683"
    ".1 356.5,690.5C350.4,695.2 349.0,696.8 349.0,699.0C349.0,700.5 348.7,7"
    "05.0 348.4,709.1L347.9,716.5L355.4,721.5C365.4,728.0 365.3,728.9 355.0"
    ",736.9L347.0,743.1L347.0,752.4L347.0,761.7L353.5,766.1C362.1,771.9 362"
    ".0,773.2 353.0,780.1C346.7,785.0 346.0,785.8 346.0,789.0C346.0,790.9 3"
    "45.7,794.8 345.4,797.6L344.8,802.7L353.4,808.6C359.7,812.9 362.0,815.1"
    " 362.0,816.6C362.0,818.1 359.3,820.8 353.0,825.6L344.1,832.5L344.0,839"
    ".7L344.0,846.9L352.5,852.7C358.7,856.9 361.0,859.1 361.0,860.6C361.0,8"
    "62.2 358.5,864.7 352.2,869.5L343.5,876.2L342.9,882.3C342.5,885.7 342.5"
    ",898.6 342.8,911.0L343.3,933.6L361.4,937.9C399.2,947.1 406.9,951.0 411"
    ".4,963.3C413.0,967.5 413.1,969.1 412.1,975.8C411.5,980.0 410.1,1009.4 "
    "409.0,1041.0C407.9,1072.6 406.8,1100.6 406.5,1103.2C405.8,1109.1 400.1"
    ",1123.4 394.9,1132.2C392.7,1135.9 387.2,1142.9 382.7,1147.7C371.3,1159"
    ".9 282.8,1247.7 279.3,1250.3C275.6,1253.2 262.0,1267.1 262.0,1268.1C26"
    "2.0,1269.3 253.7,1274.8 250.9,1275.5C249.2,1275.9 247.3,1275.3 244.7,1"
    "273.6Z"
)
EXCIT3D_TEXT = (
    "M291.5,1344.9C271.9,1342.4 269.3,1341.9 262.2,1338.5C252.2,1333.8 244."
    "0,1325.8 239.2,1316.2C235.9,1309.3 235.5,1307.8 235.2,1298.6C234.8,128"
    "9.6 235.1,1287.6 237.4,1281.0C238.9,1276.9 240.1,1272.9 240.2,1272.2C2"
    "40.4,1270.6 240.3,1270.6 244.6,1273.5C249.0,1276.5 249.5,1276.5 254.3,"
    "1274.0C256.3,1272.9 258.2,1272.0 258.5,1272.0C259.7,1272.0 258.8,1276."
    "2 256.4,1281.5C248.4,1299.0 255.0,1316.4 272.2,1323.3C277.9,1325.6 281"
    ".3,1326.1 295.3,1326.9C304.3,1327.5 312.5,1327.7 313.6,1327.5C314.6,13"
    "27.2 326.5,1326.3 340.0,1325.5C374.2,1323.4 517.7,1314.3 545.5,1312.5C"
    "558.1,1311.7 586.3,1309.9 608.0,1308.5C679.9,1304.0 805.1,1296.0 828.5"
    ",1294.5C856.7,1292.7 897.2,1290.1 970.0,1285.5C1000.5,1283.6 1039.7,12"
    "81.1 1057.0,1280.0C1074.3,1278.9 1102.7,1277.1 1120.0,1276.0C1137.3,12"
    "74.9 1165.2,1273.1 1182.0,1272.0C1198.8,1270.9 1226.9,1269.1 1244.5,12"
    "68.0C1262.1,1266.9 1287.1,1265.3 1300.0,1264.5C1312.9,1263.7 1337.7,12"
    "62.1 1355.0,1261.0C1372.3,1259.9 1397.1,1258.3 1410.0,1257.5C1422.9,12"
    "56.7 1447.7,1255.1 1465.0,1254.0C1482.3,1252.9 1506.8,1251.3 1519.5,12"
    "50.5C1532.2,1249.7 1557.1,1248.1 1575.0,1247.0C1592.9,1245.9 1621.0,12"
    "44.1 1637.5,1243.0C1711.9,1238.2 1706.7,1238.4 1709.8,1240.7C1715.2,12"
    "44.7 1714.8,1252.9 1709.0,1255.7C1707.6,1256.3 1694.8,1257.6 1680.5,12"
    "58.5C1666.2,1259.4 1637.4,1261.2 1616.5,1262.5C1569.7,1265.5 1482.1,12"
    "71.1 1419.5,1275.0C1393.7,1276.7 1362.2,1278.7 1349.5,1279.5C1336.8,12"
    "80.3 1312.2,1281.9 1294.8,1283.0C1255.7,1285.5 1211.6,1288.3 1161.0,12"
    "91.5C1139.8,1292.9 1100.9,1295.3 1074.5,1297.0C1048.1,1298.7 1012.3,13"
    "00.9 995.0,1302.0C939.8,1305.6 843.2,1311.7 807.5,1314.0C781.2,1315.6 "
    "730.1,1318.9 705.5,1320.5C692.9,1321.3 668.3,1322.9 651.0,1324.0C633.7"
    ",1325.1 605.2,1326.9 587.8,1328.0C570.3,1329.1 541.7,1330.9 524.2,1332"
    ".0C506.8,1333.1 478.3,1334.9 461.0,1336.0C443.7,1337.1 419.1,1338.7 40"
    "6.5,1339.5C298.0,1346.5 303.0,1346.3 291.5,1344.9ZM364.0,1297.9C362.7,"
    "1297.4 360.9,1296.3 360.0,1295.6C359.2,1294.8 356.7,1293.9 354.5,1293."
    "5C348.8,1292.5 343.5,1286.7 342.1,1279.8C338.8,1264.8 348.6,1244.7 362"
    ".3,1238.1C366.6,1236.0 366.8,1235.7 371.0,1224.2C373.4,1217.8 375.9,12"
    "11.2 376.5,1209.5C377.8,1206.5 395.3,1160.8 399.5,1149.5C400.8,1146.2 "
    "405.2,1134.7 409.3,1124.0C413.4,1113.3 418.2,1100.9 419.8,1096.5C421.5"
    ",1092.1 425.8,1080.6 429.5,1071.0C433.2,1061.4 438.7,1047.0 441.7,1039"
    ".0C444.7,1031.0 449.6,1018.1 452.6,1010.3C455.6,1002.5 458.0,995.3 458"
    ".0,994.3C458.0,993.3 457.3,991.5 456.5,990.3C455.7,989.1 454.5,985.8 4"
    "54.0,982.9C451.2,968.2 460.5,949.7 474.3,942.5C479.2,939.9 479.9,939.1"
    " 481.8,934.1C484.7,926.0 505.9,869.9 506.9,867.5C508.6,863.7 516.0,844"
    ".4 521.5,829.5C524.6,821.2 530.4,806.0 534.5,795.5C538.5,785.0 543.2,7"
    "72.7 545.0,768.0C546.7,763.3 552.9,747.1 558.6,732.0C571.1,699.4 571.2"
    ",699.2 574.1,691.5C575.4,688.3 576.3,684.5 576.2,683.1C575.8,678.7 578"
    ".1,668.7 580.8,663.0C585.2,653.6 594.7,645.2 602.5,643.6C606.7,642.8 6"
    "36.7,639.4 666.5,636.4C680.2,635.1 701.4,632.9 713.5,631.5C725.6,630.2"
    " 749.0,627.7 765.5,626.0C782.0,624.3 801.1,622.3 808.0,621.5C831.2,618"
    ".8 839.9,618.0 847.0,618.0C853.6,618.0 854.2,618.2 858.0,621.6C866.3,6"
    "29.1 866.9,641.2 859.8,655.8C855.8,664.0 850.1,670.3 843.9,673.5C840.4"
    ",675.3 817.6,678.2 768.5,683.0C757.0,684.1 735.6,686.4 721.0,688.0C706"
    ".4,689.6 687.1,691.7 678.0,692.5C668.9,693.4 651.8,695.2 640.0,696.6C6"
    "28.2,697.9 618.3,699.0 617.9,699.0C617.2,699.0 606.7,726.0 578.3,801.0"
    "C572.6,816.1 567.3,830.1 566.6,832.0C565.8,833.9 561.6,845.2 557.1,857"
    ".0C548.3,880.1 548.5,879.8 541.7,897.0C539.1,903.3 535.1,913.9 532.6,9"
    "20.5C530.2,927.1 527.9,933.3 527.5,934.2C526.9,935.8 527.4,936.0 531.3"
    ",936.0C533.7,936.0 542.4,935.3 550.6,934.5C558.8,933.7 578.3,932.1 594"
    ".0,931.0C609.7,929.9 624.3,928.7 626.5,928.5C628.7,928.2 638.4,927.3 6"
    "48.0,926.5C657.6,925.7 671.6,924.5 679.0,923.9C691.9,922.8 692.5,922.8"
    " 696.5,924.9C710.5,932.4 709.4,956.8 694.3,972.4C687.7,979.2 683.6,980"
    ".8 668.9,982.0C662.1,982.6 652.2,983.5 647.0,984.0C641.8,984.6 622.2,9"
    "86.1 603.5,987.5C584.8,988.9 562.3,990.7 553.5,991.5C544.7,992.4 530.2"
    ",993.7 521.2,994.4C512.3,995.1 504.7,995.9 504.5,996.2C503.9,996.8 491"
    ".6,1028.4 481.6,1055.0C475.5,1071.1 461.2,1108.5 455.6,1123.0C450.2,11"
    "36.8 436.8,1171.9 430.5,1189.0C426.3,1200.3 422.5,1210.4 422.0,1211.5C"
    "421.5,1212.6 419.7,1217.1 418.0,1221.5C416.2,1225.9 414.5,1230.1 414.2"
    ",1230.9C413.8,1232.1 415.4,1232.2 424.6,1231.6C430.6,1231.2 439.3,1230"
    ".5 444.0,1230.0C448.7,1229.5 468.3,1227.9 487.5,1226.5C506.8,1225.1 53"
    "2.8,1223.1 545.5,1222.0C558.1,1220.9 570.7,1220.0 573.5,1220.0C584.4,1"
    "220.0 591.0,1228.0 591.0,1241.0L591.0,1245.2L596.5,1238.3C599.6,1234.6"
    " 604.9,1228.2 608.3,1224.1C611.7,1220.0 618.8,1211.4 624.0,1205.0C636."
    "5,1189.6 639.6,1185.8 651.5,1171.5C660.4,1160.9 679.9,1137.1 690.0,112"
    "4.6C691.9,1122.3 698.8,1113.9 705.3,1106.1C712.7,1097.1 716.9,1091.2 7"
    "16.6,1090.1C716.4,1089.2 715.9,1085.3 715.5,1081.5C714.9,1074.8 710.7,"
    "1036.1 709.4,1025.5C706.2,999.4 704.3,979.8 704.6,976.6C706.2,959.8 71"
    "8.6,944.1 732.2,941.5C740.8,939.9 748.8,946.4 750.8,956.6C751.5,959.8 "
    "753.6,976.9 755.5,994.5C757.4,1012.1 759.2,1029.1 759.6,1032.3C759.9,1"
    "035.5 760.6,1038.0 761.0,1037.8C761.5,1037.6 764.1,1034.7 766.8,1031.2"
    "C773.8,1022.5 778.9,1016.3 782.6,1012.1C784.3,1010.1 790.0,1003.3 795."
    "1,996.9C830.3,953.4 832.7,950.8 839.5,947.3C857.6,938.0 871.4,955.0 86"
    "3.9,977.2C861.2,985.4 859.4,987.9 836.5,1015.6C831.0,1022.3 820.6,1034"
    ".8 813.5,1043.6C806.4,1052.3 798.2,1062.1 795.4,1065.5C792.7,1068.8 78"
    "5.4,1077.7 779.2,1085.2C766.2,1101.2 767.0,1097.9 770.0,1123.4C771.1,1"
    "132.8 774.0,1159.2 776.4,1182.0C778.9,1204.8 781.5,1227.9 782.1,1233.3"
    "C784.4,1253.3 779.4,1267.3 766.5,1277.1C762.2,1280.3 760.0,1281.2 755."
    "7,1281.7C752.6,1282.0 749.0,1282.0 747.5,1281.6C741.3,1280.0 736.9,127"
    "1.9 735.6,1259.5C735.3,1256.8 733.5,1241.2 731.6,1225.0C729.7,1208.8 7"
    "27.8,1192.8 727.5,1189.5C727.2,1186.2 726.1,1176.8 725.2,1168.6L723.5,"
    "1153.7L718.0,1160.1C715.0,1163.6 711.8,1167.2 711.0,1168.1C710.2,1169."
    "0 708.8,1170.6 708.0,1171.6C706.4,1173.6 675.4,1211.6 655.0,1236.4C648"
    ".1,1244.8 640.8,1253.6 638.8,1256.1C636.7,1258.5 632.7,1263.4 629.9,12"
    "67.0C621.6,1277.5 615.0,1283.7 609.6,1286.1C596.5,1291.7 585.2,1283.6 "
    "584.9,1268.4L584.7,1262.7L580.1,1267.8C572.7,1276.0 568.4,1277.6 548.5"
    ",1279.4C539.1,1280.2 520.9,1281.6 508.0,1282.5C495.1,1283.4 469.4,1285"
    ".4 451.0,1287.0C432.6,1288.6 410.4,1290.4 401.7,1291.0C386.6,1292.1 38"
    "5.7,1292.3 381.6,1295.1C376.9,1298.4 368.4,1299.8 364.0,1297.9ZM872.8,"
    "1276.6C857.8,1271.3 847.3,1261.7 839.6,1246.4C823.5,1214.2 822.2,1166."
    "7 836.0,1112.5C843.3,1084.1 849.4,1067.3 861.5,1042.5C887.8,988.8 922."
    "9,950.5 958.1,937.3C988.9,925.7 1014.9,935.8 1030.8,965.5C1034.3,972.2"
    " 1034.5,972.9 1034.5,982.0C1034.5,990.6 1034.2,992.1 1031.3,998.2C1027"
    ".3,1006.7 1020.9,1013.6 1014.3,1016.6C1003.2,1021.7 995.3,1018.6 989.1"
    ",1006.9C985.0,999.1 983.7,997.5 978.5,994.2C975.3,992.1 973.3,991.6 96"
    "8.0,991.5C962.5,991.5 960.3,992.1 953.8,995.3C942.8,1000.6 926.2,1017."
    "1 915.8,1033.0C889.4,1073.2 874.0,1122.2 874.0,1165.3C874.0,1180.5 875"
    ".1,1188.5 878.5,1198.2C883.8,1213.4 891.1,1220.1 902.1,1220.2C913.6,12"
    "20.3 927.0,1211.7 942.2,1194.6C948.0,1188.0 953.2,1183.1 956.1,1181.5C"
    "977.3,1170.0 991.1,1191.2 979.1,1216.6C974.5,1226.3 955.8,1246.9 942.2"
    ",1257.3C932.4,1264.7 917.9,1272.7 909.0,1275.6C896.7,1279.5 882.2,1279"
    ".9 872.8,1276.6ZM1017.4,1262.6C1010.7,1259.6 1006.6,1249.2 1008.0,1239"
    ".2C1008.8,1233.1 1010.2,1227.9 1023.7,1181.0C1033.7,1146.2 1040.1,1123"
    ".6 1047.6,1097.0C1050.7,1086.3 1054.7,1072.5 1056.5,1066.5C1058.3,1060"
    ".5 1062.2,1047.2 1065.0,1037.0C1074.1,1004.2 1075.2,1000.6 1077.7,995."
    "5C1088.6,973.4 1111.0,968.4 1118.5,986.4C1121.4,993.3 1120.6,1000.8 11"
    "14.5,1022.0C1111.4,1032.7 1104.9,1055.5 1100.0,1072.5C1095.2,1089.5 10"
    "90.1,1107.3 1088.7,1112.0C1086.3,1120.5 1081.7,1136.3 1066.9,1188.0C10"
    "53.3,1235.6 1051.5,1241.5 1048.1,1247.3C1044.9,1253.0 1038.9,1258.9 10"
    "33.6,1261.7C1029.5,1263.8 1021.1,1264.3 1017.4,1262.6ZM1152.8,1254.5C1"
    "143.9,1251.6 1137.4,1242.8 1133.9,1229.0C1131.8,1220.7 1132.3,1194.6 1"
    "134.8,1177.9C1136.7,1165.6 1140.5,1147.3 1144.6,1130.0C1146.2,1123.7 1"
    "151.3,1105.6 1154.5,1095.6C1155.3,1092.9 1156.0,1090.2 1156.0,1089.6C1"
    "156.0,1088.8 1151.5,1088.6 1141.0,1088.9C1126.3,1089.2 1126.0,1089.2 1"
    "121.5,1086.5C1115.5,1083.0 1113.0,1077.6 1113.0,1068.0C1113.0,1061.1 1"
    "115.3,1052.7 1118.8,1047.0C1121.8,1042.2 1128.6,1035.8 1133.5,1033.2C1"
    "138.2,1030.8 1139.5,1030.6 1157.6,1030.2L1176.8,1029.7L1178.5,1025.6C1"
    "179.4,1023.4 1182.1,1016.5 1184.5,1010.4C1191.2,992.9 1203.5,964.9 121"
    "2.1,947.4C1220.9,929.2 1224.8,924.7 1234.6,921.0C1241.1,918.6 1242.9,9"
    "18.5 1247.6,920.5C1256.0,924.0 1260.3,934.4 1258.0,945.7C1257.0,950.3 "
    "1245.2,978.4 1231.5,1008.5C1229.2,1013.6 1224.0,1027.0 1224.0,1027.9C1"
    "224.0,1028.3 1230.2,1028.7 1237.8,1028.6C1253.9,1028.5 1256.0,1029.2 1"
    "260.4,1036.3C1267.8,1048.3 1262.1,1068.9 1248.2,1080.5C1241.9,1085.7 1"
    "239.8,1086.2 1221.0,1086.7C1204.1,1087.2 1201.0,1087.8 1201.0,1090.5C1"
    "201.0,1091.2 1199.6,1096.2 1197.9,1101.6C1193.1,1117.3 1186.3,1144.2 1"
    "183.2,1160.5C1179.8,1177.5 1178.3,1190.0 1179.8,1188.5C1183.1,1185.0 1"
    "191.8,1172.4 1199.5,1160.0C1208.8,1145.1 1213.9,1139.1 1220.0,1136.0C1"
    "228.4,1131.8 1235.2,1132.4 1241.0,1137.9C1248.3,1144.9 1248.8,1158.4 1"
    "242.2,1172.1C1239.1,1178.5 1222.2,1204.6 1214.4,1215.0C1191.4,1245.7 1"
    "169.5,1259.7 1152.8,1254.5ZM1311.0,1246.4C1291.7,1243.8 1274.0,1234.6 "
    "1263.5,1221.7C1251.5,1207.1 1249.8,1195.2 1257.3,1179.7C1261.5,1171.1 "
    "1266.2,1165.9 1273.0,1162.5C1282.3,1157.8 1292.7,1160.0 1296.3,1167.5C"
    "1301.3,1177.8 1312.4,1184.8 1328.5,1187.7C1337.4,1189.3 1338.5,1189.3 "
    "1348.0,1187.6C1374.1,1183.0 1398.7,1170.6 1418.4,1151.9C1429.1,1141.8 "
    "1435.7,1133.5 1440.9,1123.9C1453.2,1100.8 1452.0,1082.7 1437.2,1071.4C"
    "1424.0,1061.3 1399.2,1060.2 1374.0,1068.7C1367.7,1070.8 1353.4,1077.6 "
    "1348.0,1081.0C1342.3,1084.6 1337.2,1085.6 1332.3,1084.0C1320.0,1080.0 "
    "1316.0,1064.0 1322.7,1046.1C1324.4,1041.7 1336.9,1025.9 1359.2,999.9C1"
    "371.1,986.0 1399.9,952.1 1422.5,925.5C1430.8,915.7 1439.7,905.2 1442.3"
    ",902.1L1447.2,896.5L1390.3,896.0C1326.4,895.4 1330.7,896.0 1325.2,887."
    "8C1322.7,884.0 1322.5,882.9 1322.5,874.1C1322.6,865.3 1322.9,864.0 132"
    "5.9,858.2C1329.8,850.5 1335.6,844.1 1341.8,840.3L1346.5,837.5L1425.7,8"
    "37.5C1503.9,837.5 1504.9,837.5 1507.7,839.6C1511.7,842.4 1514.7,849.2 "
    "1516.3,858.6C1518.8,873.2 1515.2,885.1 1504.9,896.5C1501.9,899.8 1498."
    "8,903.5 1498.0,904.7C1497.2,905.8 1490.6,913.7 1483.3,922.2C1476.0,930"
    ".6 1457.5,952.4 1442.1,970.5L1414.1,1003.5L1425.3,1004.2C1447.4,1005.4"
    " 1465.1,1012.8 1477.1,1025.7C1490.6,1040.2 1496.3,1055.8 1496.4,1078.5"
    "C1496.4,1111.8 1483.7,1143.5 1457.4,1175.5C1428.7,1210.4 1386.0,1237.2"
    " 1347.4,1244.6C1339.5,1246.1 1317.1,1247.2 1311.0,1246.4ZM1505.5,1222."
    "5C1505.0,1222.3 1501.4,1221.8 1497.5,1221.5C1491.3,1220.9 1490.2,1220."
    "4 1486.9,1217.1C1481.4,1211.6 1479.6,1202.2 1481.9,1191.7C1482.5,1189."
    "4 1483.6,1183.7 1484.4,1179.0C1487.4,1162.1 1495.0,1122.2 1498.0,1107."
    "5C1499.7,1099.2 1501.7,1088.9 1502.5,1084.5C1504.6,1072.6 1512.7,1028."
    "7 1516.0,1011.0C1517.6,1002.5 1520.1,989.9 1521.5,983.0C1523.6,972.8 1"
    "526.9,955.4 1530.5,935.5C1543.3,865.1 1542.4,868.9 1548.3,858.5C1553.4"
    ",849.2 1557.6,843.8 1561.9,840.9C1570.0,835.6 1585.1,832.1 1604.5,831."
    "3C1623.7,830.5 1642.1,832.9 1652.4,837.4C1654.1,838.2 1658.2,840.0 166"
    "1.4,841.4C1681.0,850.1 1702.4,870.7 1713.5,891.6C1724.5,912.3 1733.0,9"
    "47.9 1733.0,973.3C1733.0,995.3 1725.7,1032.9 1716.3,1059.4C1713.9,1066"
    ".4 1708.6,1079.1 1707.0,1082.0C1706.5,1082.8 1703.6,1088.5 1700.4,1094"
    ".5C1697.3,1100.5 1693.9,1106.7 1692.9,1108.2C1691.8,1109.6 1691.0,1111"
    ".1 1691.0,1111.5C1691.0,1112.3 1685.7,1119.8 1674.6,1134.6C1656.7,1158"
    ".5 1633.2,1180.2 1607.5,1196.7C1590.7,1207.5 1561.6,1218.8 1543.9,1221"
    ".4C1534.7,1222.8 1508.4,1223.5 1505.5,1222.5ZM1562.1,1163.6C1572.6,116"
    "0.9 1588.5,1153.8 1599.2,1147.2C1617.4,1136.0 1639.4,1114.7 1652.1,109"
    "6.0C1668.3,1072.2 1678.1,1049.6 1683.8,1023.0C1686.1,1011.8 1686.4,100"
    "8.3 1686.5,990.0C1686.5,969.1 1686.0,965.1 1681.8,950.5C1674.9,926.6 1"
    "657.9,905.3 1637.9,895.4C1624.1,888.6 1604.0,884.9 1591.1,886.8C1587.0"
    ",887.4 1583.3,888.3 1582.9,888.7C1581.9,889.7 1577.7,911.5 1564.9,982."
    "0C1563.3,991.1 1560.1,1007.2 1557.9,1017.9C1555.8,1028.6 1553.1,1042.1"
    " 1552.0,1047.9C1551.0,1053.7 1548.0,1069.8 1545.5,1083.5C1543.0,1097.2"
    " 1539.6,1115.9 1537.9,1125.0C1536.3,1134.1 1533.8,1146.5 1532.5,1152.6"
    "C1528.9,1168.7 1528.0,1167.3 1541.2,1166.7C1548.8,1166.4 1555.7,1165.4"
    " 1562.1,1163.6ZM1111.7,928.5C1093.2,922.1 1097.8,887.6 1118.7,874.9C11"
    "23.3,872.2 1125.3,871.6 1130.1,871.5C1135.0,871.5 1136.3,871.9 1139.7,"
    "874.6C1142.1,876.6 1144.2,879.5 1145.4,882.6C1149.1,892.5 1145.3,908.9"
    " 1137.1,918.3C1133.2,922.7 1125.9,927.8 1122.5,928.5C1121.1,928.8 1119"
    ".0,929.2 1117.8,929.4C1116.5,929.7 1113.8,929.3 1111.7,928.5Z"
)
