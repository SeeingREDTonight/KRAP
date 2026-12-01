import fakes, krap

EDDY_INI = fakes.BASE_INI + "\n[probe_eddy_ng btt]\nx_offset: 0\ny_offset: 22.5\n"

def test_probe_eddy_ng_offset_is_read():
    cfg = fakes.make_config(EDDY_INI)
    sec = cfg.getsection("krap")
    m = krap.Machine(sec, sec)
    assert m.offset == (0.0, 22.5)
    assert m.offset_src == "[probe_eddy_ng btt]"


# ---- mainline bed_mesh stand-ins ------------------------------------------
import collections

Res = collections.namedtuple("Res", "bed_x bed_y bed_z")
ZRef = collections.namedtuple("ZRef", "name")

MESH_INI = (EDDY_INI + "\n[bed_mesh]\nmesh_min: 10,10\nmesh_max: 240,240\n"
            "probe_count: 5,5\n")


class FakeZMesh:
    def __init__(self, params, name=None):
        self.params, self.name, self.matrix = dict(params), name, None

    def get_mesh_params(self):
        return self.params

    def get_probed_matrix(self):
        return self.matrix

    def build_mesh(self, matrix):
        self.matrix = [list(r) for r in matrix]


class MainlineProbeManager:
    def __init__(self):
        self.substitutes = []
        self.zero_ref_pos = (None, None)
        self.point_probe_calls = 0
        self.points = []
        self.rapid_scan_helper = type("RSH", (), {})()
        self.rapid_scan_helper.finalize_callback = None
        pm = self

        class Helper:
            def start_probe(self, gcmd):
                pm.point_probe_calls += 1
        self.probe_helper = Helper()

    def get_base_points(self):
        return list(self.points)

    def get_zero_ref_mode(self):
        return ZRef("IN_MESH")

    def iter_rapid_path(self):
        for p in self.points:
            yield p, True


class MainlineBedMesh:
    def __init__(self, patched):
        self.patched = patched
        self.pm = MainlineProbeManager()
        self.bmc = self
        self.probe_mgr = self.pm
        self.mesh = None
        self.profiles = []
        self.rapid_calls = 0
        self.orig_finalize = self.finalize
        self.pm.rapid_scan_helper.finalize_callback = self.orig_finalize
        self.xs = self.ys = None

    def get_mesh(self):
        return self.mesh

    def set_mesh(self, mesh):
        self.mesh = mesh

    def save_profile(self, name):
        self.profiles.append(name)

    def finalize(self, results):
        zm = FakeZMesh({"x_count": len(self.xs), "y_count": len(self.ys)})
        zm.build_mesh([[results[j * len(self.xs) + i].bed_z
                        for i in range(len(self.xs))]
                       for j in range(len(self.ys))])
        self.set_mesh(zm)

    def calibrate(self, gcmd):
        params = gcmd.get_command_parameters()
        self.set_mesh(None)
        x0, y0 = [float(v) for v in params["MESH_MIN"].split(",")]
        x1, y1 = [float(v) for v in params["MESH_MAX"].split(",")]
        nx, ny = [int(v) for v in params["PROBE_COUNT"].split(",")]
        self.xs = [x0 + (x1 - x0) * i / (nx - 1.) for i in range(nx)]
        self.ys = [y0 + (y1 - y0) * j / (ny - 1.) for j in range(ny)]
        self.pm.points = [(x, y) for y in self.ys for x in self.xs]
        name = gcmd.printer.lookup_object("probe").get_status(None)["name"]
        ok = ("eddy" in name if self.patched
              else name.startswith("probe_eddy_current"))
        if params.get("METHOD") == "rapid_scan" and ok:
            self.rapid_calls += 1
            path = list(self.pm.iter_rapid_path())
            res = [Res(p[0], p[1], 0.1) for p, cap in path if cap]
            self.pm.rapid_scan_helper.finalize_callback(res)
            return
        self.pm.probe_helper.start_probe(gcmd)


class FakeProbe:
    def get_status(self, eventtime=None):
        return {"name": "probe_eddy_ng btt"}


def install_mainline(printer, patched):
    bm = MainlineBedMesh(patched)
    printer.add_object("bed_mesh", bm)
    printer.add_object("probe", FakeProbe())
    printer.lookup_object("gcode").register_command(
        "BED_MESH_CALIBRATE", bm.calibrate)
    return bm


def setup_mainline(patched):
    holder = []
    k, p = fakes.make_krap(
        MESH_INI, zones=[fakes.box("island", x=(100, 140), y=(100, 140))],
        before_ready=lambda pr: holder.append(install_mainline(pr, patched)))
    return k, p, holder[0]


def test_rapid_scan_probe_ok_accepts_eddy_names():
    assert krap.rapid_scan_probe_ok("probe_eddy_current btt")
    assert krap.rapid_scan_probe_ok("probe_eddy_ng btt")
    assert not krap.rapid_scan_probe_ok("probe")
    assert not krap.rapid_scan_probe_ok("beacon")


def test_unpatched_bed_mesh_declines_before_moving(monkeypatch):
    k, p, bm = setup_mainline(patched=False)
    monkeypatch.setattr(k, "_eddy_bed_mesh_patched", lambda pm: False)
    assert k._rapid_mesh(fakes.FakeGCmd(p, {"METHOD": "rapid_scan"}), k._zone_list()) is False
    assert p.lookup_object("toolhead").moves == []
    assert bm.pm.point_probe_calls == 0
    assert sum("meshes around the zones without it" in m for m in p.lookup_object("gcode").info) == 1
    assert any("eddy-ng's install.sh" in m for m in p.lookup_object("gcode").info)


def test_runtime_fallback_is_caught_and_declined(monkeypatch):
    k, p, bm = setup_mainline(patched=False)           # bed_mesh's own gate rejects eddy
    monkeypatch.setattr(k, "_eddy_bed_mesh_patched", lambda pm: True)   # pre-check fooled
    assert k._rapid_mesh(fakes.FakeGCmd(p, {"METHOD": "rapid_scan"}), k._zone_list()) is False
    assert bm.pm.point_probe_calls == 0
    assert "iter_rapid_path" not in vars(bm.pm)
    assert "start_probe" not in vars(bm.pm.probe_helper)
    assert bm.pm.rapid_scan_helper.finalize_callback == bm.orig_finalize


def test_decline_notice_once_per_session(monkeypatch):
    k, p, bm = setup_mainline(patched=False)
    monkeypatch.setattr(k, "_eddy_bed_mesh_patched", lambda pm: False)
    for _ in range(2):
        k._rapid_mesh(fakes.FakeGCmd(p, {"METHOD": "rapid_scan"}), k._zone_list())
    assert sum("meshes around the zones without it" in m for m in p.lookup_object("gcode").info) == 1


def test_patched_bed_mesh_takes_over(monkeypatch):
    k, p, bm = setup_mainline(patched=True)
    monkeypatch.setattr(k, "_eddy_bed_mesh_patched", lambda pm: True)
    assert k._rapid_mesh(fakes.FakeGCmd(p, {"METHOD": "rapid_scan"}), k._zone_list()) is True
    assert bm.rapid_calls == 1 and bm.pm.point_probe_calls == 0


def test_eddy_bed_mesh_patched_reads_marker(tmp_path, monkeypatch):
    k, p, bm = setup_mainline(patched=True)
    src = tmp_path / "bm_mod.py"
    src.write_text("can_scan = \"eddy\" in probe_name #eddy-ng\n")
    monkeypatch.setattr(krap.sys.modules[type(bm.pm).__module__], "__file__", str(src))
    assert k._eddy_bed_mesh_patched(bm.pm) is True
    src.write_text("can_scan = probe_name.startswith('probe_eddy_current')\n")
    assert k._eddy_bed_mesh_patched(bm.pm) is False
