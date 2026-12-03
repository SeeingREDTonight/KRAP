"""The OrcaSlicer helper plugin (orca/krap_orca.py), against a stand-in for
Orca's embedded `orca` module."""
import importlib.util
import json
import os
import sys
import threading
import types
import urllib.error

import pytest

PLUGIN = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(
    __file__))), "orca", "krap_orca.py")


class Result:
    def __init__(self, kind, message):
        self.kind, self.message = kind, message


class Preset:
    def __init__(self, values, name="SV08"):
        self.values, self.name = values, name

    def config_value(self, key):
        return self.values.get(key)


class Bundle:
    def __init__(self, values):
        self.printer = Preset(values)

    def current_printer_preset(self):
        return self.printer

    def full_config_value(self, key):
        return self.printer.values.get(key)


def fake_orca(values, updates, notes):
    orca = types.ModuleType("orca")
    orca.ExecutionResult = types.SimpleNamespace(
        success=lambda m="", d="": Result("success", m),
        skipped=lambda m="": Result("skipped", m),
        failure=lambda s, m, d="": Result("failure", m))
    orca.PluginResult = types.SimpleNamespace(RecoverableError=2)
    orca.LifecycleEvent = types.SimpleNamespace(
        PresetSelected="PresetSelected", SliceStarted="SliceStarted",
        PlateSelected="PlateSelected", NewProject="NewProject",
        ProjectOpened="ProjectOpened")
    orca.script = types.SimpleNamespace(ScriptPluginCapabilityBase=object)
    orca.base = object
    orca.plugin = lambda cls: cls
    orca.register_capability = lambda cls: None
    orca.request_permissions = lambda **kw: None
    bundle = Bundle(values)
    orca.host = types.SimpleNamespace(
        plater=lambda: object(),
        preset_bundle=lambda: bundle,
        preset=types.SimpleNamespace(printer=types.SimpleNamespace(
            update=lambda k, v: updates.append((k, v)))),
        ui=types.SimpleNamespace(
            NotificationLevel=types.SimpleNamespace(
                WarningNotificationLevel="warn",
                RegularNotificationLevel="info"),
            push_notification=lambda level, text: notes.append((level, text))))
    return orca


class Plugin:
    """The loaded module with fakes, and what it did."""

    def __init__(self, monkeypatch, values, replies, config=None):
        self.updates, self.asked, self.notes = [], [], []
        monkeypatch.setitem(sys.modules, "orca",
                            fake_orca(values, self.updates, self.notes))
        spec = importlib.util.spec_from_file_location("krap_orca", PLUGIN)
        self.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mod)
        self.replies = list(replies)

        def fetch(url, api_key):
            self.asked.append((url, api_key))
            r = self.replies.pop(0) if len(self.replies) > 1 else self.replies[0]
            if isinstance(r, BaseException):
                raise r
            return r
        monkeypatch.setattr(self.mod, "fetch", fetch)
        monkeypatch.setattr(self.mod.time, "sleep", lambda s: None)
        self.cap = self.mod.PullZones()
        self.cap.get_config = lambda: json.dumps(config or {})


def run(monkeypatch, values, reply=None, error=None, config=None):
    p = Plugin(monkeypatch, values, [error or reply], config)
    return p.cap.execute(), p.updates, p.asked


def reply(vols):
    return {"result": {"status": {"krap": {"orca_volumes": vols}}}}


VOLS = "0x0,19x0,19x27,0x27|..4;150x0,170x0,170x8,150x8"


def test_sets_volumes_from_print_host(monkeypatch):
    res, updates, asked = run(monkeypatch, {"print_host": "192.168.1.5/",
                                            "printhost_apikey": "k"},
                              reply(VOLS))
    assert res.kind == "success" and "2 red zones" in res.message
    assert updates == [("bed_exclude_volumes", VOLS)]
    assert asked == [("http://192.168.1.5", "k")]


def test_config_url_beats_print_host(monkeypatch):
    _, _, asked = run(monkeypatch, {"print_host": "a"}, reply(VOLS),
                      config={"printer_url": "https://b:7125"})
    assert asked[0][0] == "https://b:7125"


def test_unchanged_is_skipped(monkeypatch):
    res, updates, _ = run(monkeypatch, {
        "print_host": "a",
        "bed_exclude_volumes": VOLS.replace(",", ", ")}, reply(VOLS))
    assert res.kind == "skipped" and updates == []


def test_no_zones_leaves_orca_alone(monkeypatch):
    res, updates, _ = run(monkeypatch, {"print_host": "a",
                                        "bed_exclude_volumes": "1x1"},
                          reply(""))
    assert res.kind == "skipped" and updates == []


@pytest.mark.parametrize("values, rep, error, text", [
    ({}, None, None, "No printer address"),
    ({"print_host": "a", "bed_exclude_volume_mode": "per_extruder"},
     reply(VOLS), None, "per extruder"),
    ({"print_host": "a"}, {"result": {"status": {}}}, None,
     "isn't loaded"),
    ({"print_host": "a"}, {"result": {"status": {"krap": {"error": "x"}}}},
     None, "planner failed"),
    ({"print_host": "a"}, None, PermissionError("denied"), "Allow it"),
    ({"print_host": "a"}, None,
     urllib.error.URLError(PermissionError("denied")), "Allow it"),
    ({"print_host": "a"}, None,
     urllib.error.HTTPError("u", 403, "no", {}, None), "trusted_clients"),
    ({"print_host": "a"}, None, urllib.error.URLError("refused"),
     "Couldn't reach"),
])
def test_failures_change_nothing(monkeypatch, values, rep, error, text):
    res, updates, _ = run(monkeypatch, values, rep, error)
    assert res.kind == "failure" and text in res.message
    assert updates == []


# ---- automatic sync --------------------------------------------------------

@pytest.mark.parametrize("values, rep", [
    ({}, None),                                         # no address
    ({"print_host": "a"}, {"result": {"status": {}}}),  # no KRAP there
    ({"print_host": "a"}, urllib.error.URLError("refused")),
    ({"print_host": "a"}, urllib.error.HTTPError("u", 404, "no", {}, None)),
])
def test_auto_is_quiet_without_krap(monkeypatch, values, rep):
    p = Plugin(monkeypatch, values, [rep])
    assert p.mod.sync({}, auto=True)[0] == "skip"


def test_auto_waits_for_the_network_prompt(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"},
               [PermissionError("asked"), PermissionError("asked"),
                reply(VOLS)])
    assert p.mod.sync({}, auto=True)[0] == "set"
    assert len(p.asked) == 3


def test_auto_skips_when_printer_changed(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"}, [reply(VOLS)])
    bundle = p.mod.orca.host.preset_bundle()
    real = p.replies[0]

    def fetch(url, key):
        bundle.printer = Preset({"print_host": "a"}, name="Other")
        return real
    p.mod.fetch = fetch
    assert p.mod.sync({}, auto=True)[0] == "skip"
    assert p.updates == []


def wait_idle(syncer):
    for t in threading.enumerate():
        if t.name == "krap-sync":
            t.join(5)
    assert not syncer.busy


def test_events_trigger_a_background_sync(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"}, [reply(VOLS)])
    ev = p.mod.orca.LifecycleEvent
    p.cap.on_load()
    wait_idle(p.cap.syncer)
    assert p.updates == [("bed_exclude_volumes", VOLS)]
    assert p.notes and p.notes[0][0] == "info"
    p.cap.on_lifecycle_event(ev.PresetSelected, types.SimpleNamespace(
        msg="filament"))
    p.cap.on_lifecycle_event(ev.PlateSelected, types.SimpleNamespace(msg=""))
    assert len(p.asked) == 1                    # neither one syncs
    p.cap.on_lifecycle_event(ev.PresetSelected, types.SimpleNamespace(
        msg="printer"))
    wait_idle(p.cap.syncer)
    p.cap.on_lifecycle_event(ev.SliceStarted, types.SimpleNamespace(msg=""))
    wait_idle(p.cap.syncer)
    assert len(p.asked) == 3


def test_auto_sync_off(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"}, [reply(VOLS)],
               config={"auto_sync": False})
    p.cap.on_load()
    p.cap.on_lifecycle_event(p.mod.orca.LifecycleEvent.SliceStarted, None)
    assert p.asked == []


def test_triggers_while_busy_coalesce(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"}, [reply(VOLS)])
    gate = threading.Event()
    real = p.mod.fetch

    def slow(url, key):
        gate.wait(5)
        return real(url, key)
    p.mod.fetch = slow
    syncer = p.mod.AutoSync(p.cap.get_config)
    for _ in range(5):
        syncer.trigger()
    gate.set()
    wait_idle(syncer)
    assert len(p.asked) == 2                    # the first, plus one more


def test_a_failure_is_shown_once(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"},
               [{"result": {"status": {"krap": {"error": "x"}}}}])
    syncer = p.mod.AutoSync(p.cap.get_config)
    for _ in range(3):
        syncer.trigger()
        wait_idle(syncer)
    assert len(p.asked) == 3 and len(p.notes) == 1
    assert p.notes[0][0] == "warn"


def test_startup_sync_waits_for_orca_to_be_ready(monkeypatch):
    # Orca loads plugins before its main window: the first edits raise
    p = Plugin(monkeypatch, {"print_host": "a"}, [reply(VOLS)])
    printer = p.mod.orca.host.preset.printer
    tries = []

    def update(k, v):
        tries.append(1)
        if len(tries) < 3:
            raise RuntimeError("OrcaSlicer main window is not available")
        p.updates.append((k, v))
    printer.update = update
    p.cap.on_load()
    wait_idle(p.cap.syncer)
    assert len(tries) == 3 and p.updates == [("bed_exclude_volumes", VOLS)]


def test_profile_key_only_goes_to_the_profile_host(monkeypatch):
    values = {"print_host": "a", "printhost_apikey": "secret"}
    _, _, asked = run(monkeypatch, values, reply(VOLS),
                      config={"printer_url": "http://b"})
    assert asked == [("http://b", "")]
    _, _, asked = run(monkeypatch, values, reply(VOLS),
                      config={"printer_url": "http://b", "api_key": "k"})
    assert asked == [("http://b", "k")]


def test_a_match_is_silent(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a", "bed_exclude_volumes": VOLS},
               [reply(VOLS)])
    p.cap.on_load()
    wait_idle(p.cap.syncer)
    assert p.notes == [] and p.updates == []


def test_startup_notice_is_repeated_once_only(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"}, [reply(VOLS)])
    repeats = []
    monkeypatch.setattr(p.mod, "repeat_notice", lambda m: repeats.append(m))
    p.cap.on_load()
    wait_idle(p.cap.syncer)
    for th in threading.enumerate():
        if th.name == "krap-note":
            th.join(5)
    assert len(p.notes) == 1 and repeats == [p.notes[0][1][len("KRAP: "):]]
    p.mod.fetch = lambda url, key: reply(VOLS + "|1x1,2x1,2x2,1x2")
    p.cap.on_lifecycle_event(p.mod.orca.LifecycleEvent.SliceStarted, None)
    wait_idle(p.cap.syncer)
    assert len(p.notes) == 2 and len(repeats) == 1   # later sets: no repeats


def test_repeat_notice(monkeypatch):
    p = Plugin(monkeypatch, {}, [None])
    p.mod.repeat_notice("hi", pauses=(0, 0))
    assert p.notes == [("info", "KRAP: hi")] * 2


def test_notification_waits_for_orca_window(monkeypatch):
    p = Plugin(monkeypatch, {"print_host": "a"}, [reply(VOLS)])
    calls = []

    def plater():
        calls.append(1)
        if len(calls) < 3:
            raise RuntimeError("Plater is not available")
    p.mod.orca.host.plater = plater
    p.mod.notify("hi")
    assert len(calls) == 3 and p.notes == [("info", "KRAP: hi")]
