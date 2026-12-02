import krap


class Unpatched:
    """Mainline ProbeManager.start_probe as shipped."""
    def start_probe(self, gcmd):
        probe_name = gcmd.name
        can_scan = probe_name.startswith("probe_eddy_current")
        return can_scan


class Patched:
    """The same after eddy-ng's install.sh."""
    def start_probe(self, gcmd):
        probe_name = gcmd.name
        can_scan = "eddy" in probe_name #eddy-ng
        return can_scan


def _krap():
    return krap.KRAP.__new__(krap.KRAP)


def _point_file(tmp_path, monkeypatch, cls, text):
    src = tmp_path / "bm_file.py"
    src.write_text(text)
    monkeypatch.setattr(krap.sys.modules[cls.__module__], "__file__",
                        str(src))


def test_loaded_unpatched_wins_over_patched_file(tmp_path, monkeypatch):
    # install.sh ran, Klipper not restarted yet
    _point_file(tmp_path, monkeypatch, Unpatched,
                "can_scan = \"eddy\" in probe_name #eddy-ng\n")
    assert _krap()._eddy_bed_mesh_patched(Unpatched()) is False


def test_loaded_patched_wins_over_reverted_file(tmp_path, monkeypatch):
    # a Klipper update undid the patch on disk, old code still running
    _point_file(tmp_path, monkeypatch, Patched,
                "can_scan = probe_name.startswith('probe_eddy_current')\n")
    assert _krap()._eddy_bed_mesh_patched(Patched()) is True


def test_install_hint_only_for_eddy_ng():
    assert krap.KRAP._eddy_ng("probe_eddy_ng btt")
    assert krap.KRAP._eddy_ng("eddy btt")
    assert not krap.KRAP._eddy_ng("probe_eddy_current btt")
    assert not krap.KRAP._eddy_ng("cartographer")
