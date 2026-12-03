# KRAP - Klipper Red-zone Aware Purge: scan tests
#
# KRAP_SCAN_SPEED_TEST, KRAP_SCAN_TEST and KRAP_MESH_DENSITY: experiments
# on how fast, how dense and how accurately a scanning probe can mesh.
# Not part of KRAP itself: krap.py loads this file only when it is
# installed next to it, and then adds these commands to the KRAP object
# (attach). The methods below run as KRAP methods: self is the KRAP object.
#
# Copyright (C) 2026 SeeingREDTonight (Red)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import contextlib
import logging
import math
import re
import time
import types

try:
    from .krap import Rect, _median, _solve, handler_owner
except ImportError:                     # loaded as a top-level module
    from krap import Rect, _median, _solve, handler_owner

COMMANDS = ("KRAP_SCAN_SPEED_TEST", "KRAP_SCAN_TEST", "KRAP_MESH_DENSITY")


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


def _deg(v):
    return "?" if v is None else "%.1fC" % v


class Lab:
    """The scan-test methods, attached to KRAP by attach()."""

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


def attach(core):
    """Give the KRAP object core the scan-test methods and commands."""
    for name, val in vars(Lab).items():
        if name.startswith("__"):
            continue
        if isinstance(val, staticmethod):
            val = val.__func__
        elif isinstance(val, classmethod):
            val = types.MethodType(val.__func__, core)
        elif isinstance(val, types.FunctionType):
            val = types.MethodType(val, core)
        setattr(core, name, val)
    for name in COMMANDS:
        core.gcode.register_command(
            name, core._no_shutdown(getattr(core, "cmd_" + name)),
            desc=getattr(core, "cmd_" + name + "_help"))
