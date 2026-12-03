# /// script
# requires-python = ">=3.12"
# dependencies = []
#
# [tool.orcaslicer.plugin]
# name = "KRAP red zones"
# description = "Keeps the printer profile's toolhead collision volumes in step with the red zones of KRAP on your Klipper printer."
# author = "SeeingREDTonight (Red)"
# version = "1.1.0"
# ///
"""OrcaSlicer 2.5.1+ plugin: copy KRAP's red zones into the edited printer
preset's "Toolhead collision volumes" (bed_exclude_volumes).

It syncs by itself when OrcaSlicer starts, when you pick a printer and
whenever slicing starts, if the printer's address answers with KRAP. It
stays quiet for printers without KRAP. It can also be run by hand from the
Plugins window, which says what it did or why it couldn't.

The zones are set the way typing them into the printer settings would:
the preset is left with an unsaved edit for you to save. The printer
address comes from the plugin's config (Plugins window, Config tab) or
else the printer preset's print host.

Copyright (C) SeeingREDTonight (Red). GPLv3, like the rest of KRAP."""
import json
import logging
import threading
import time
import urllib.error
import urllib.request

import orca

KEY = "bed_exclude_volumes"
QUERY = "/printer/objects/query?krap=orca_volumes,error"
TIMEOUT = 10
ASK_WAIT = 120          # s to wait for the user to answer Orca's network prompt
ASK_POLL = 3

# one line per sync, in Orca's log folder (python_*.log: Orca tees stderr)
log = logging.getLogger("krap_orca")
if not log.handlers:
    _h = logging.StreamHandler()
    _h.setFormatter(logging.Formatter("%(asctime)s %(name)s: %(message)s"))
    log.addHandler(_h)
    log.setLevel(logging.INFO)
    log.propagate = False
STARTUP_REPEATS = (5, 10, 15)   # s between repeats of a startup notice


def normalize_url(url):
    """'192.168.1.5' -> 'http://192.168.1.5'; trailing slashes dropped."""
    url = (url or "").strip()
    if not url:
        return None
    if "://" not in url:
        url = "http://" + url
    return url.rstrip("/")


class NotKrap(ValueError):
    """The printer answered, but has no KRAP: quiet when syncing by itself."""


def volumes_from_reply(reply):
    """KRAP's collision-volume text from a Moonraker object query reply.
    Raises ValueError with a message for the user when it isn't there."""
    status = reply.get("result", {}).get("status", {})
    if "krap" not in status:
        raise NotKrap("KRAP isn't loaded on that printer (no krap object"
                      " in Klipper).")
    krap = status["krap"]
    if krap.get("error"):
        raise ValueError("KRAP's planner failed on the printer: %s"
                         % krap["error"])
    vols = krap.get("orca_volumes")
    if vols is None:
        raise ValueError("KRAP on the printer doesn't report collision"
                         " volumes; update KRAP.")
    return vols


def same(a, b):
    """Equal apart from spacing, which Orca ignores."""
    return "".join((a or "").split()) == "".join((b or "").split())


def fetch(url, api_key):
    req = urllib.request.Request(url + QUERY)
    if api_key:
        req.add_header("X-Api-Key", api_key)
    with urllib.request.urlopen(req, timeout=TIMEOUT) as r:
        return json.load(r)


def denied(e):
    """Orca's audit hook refused the connection (it asks the user)."""
    return (isinstance(e, PermissionError)
            or isinstance(getattr(e, "reason", None), PermissionError))


def sync(cfg, auto):
    """One sync of the edited printer preset. Returns (kind, message) with
    kind 'set', 'same', 'skip' (nothing to do) or 'fail'. With auto, a
    printer without KRAP is 'skip', and a pending network prompt is waited
    for instead of reported."""
    bundle = orca.host.preset_bundle()
    printer = bundle.current_printer_preset()
    name = printer.name
    url = normalize_url(cfg.get("printer_url")
                        or printer.config_value("print_host")
                        or bundle.full_config_value("print_host"))
    if url is None:
        return ("skip" if auto else "fail",
                "No printer address: set printer_url in this plugin's Config"
                " tab (for example http://192.168.1.5), or a print host on"
                " the printer profile.")
    # the profile's key belongs to its print host: never send it elsewhere
    api_key = cfg.get("api_key") or ("" if cfg.get("printer_url") else
                                     printer.config_value("printhost_apikey")
                                     or "")
    deadline = time.monotonic() + ASK_WAIT
    while True:
        try:
            vols = volumes_from_reply(fetch(url, api_key))
            break
        except NotKrap as e:
            return ("skip" if auto else "fail", str(e))
        except ValueError as e:
            return "fail", str(e)
        except urllib.error.HTTPError as e:
            if e.code in (401, 403):
                return "fail", ("Moonraker at %s refused the request (%d). Add"
                                " this computer to trusted_clients in"
                                " moonraker.conf, or set api_key in this"
                                " plugin's Config tab." % (url, e.code))
            # not Moonraker, or no Klipper behind it: not a KRAP printer
            return ("skip" if auto else "fail",
                    "%s answered %d: no KRAP there." % (url, e.code))
        except (urllib.error.URLError, OSError) as e:
            if denied(e):
                # off the UI thread Orca denies the first attempt and asks
                if auto and time.monotonic() < deadline:
                    time.sleep(ASK_POLL)
                    continue
                return "fail", ("OrcaSlicer asked whether this plugin may"
                                " reach %s. Allow it, then run this again."
                                % url)
            return ("skip" if auto else "fail",
                    "Couldn't reach %s: %s" % (url, getattr(e, "reason", e)))
    if not vols:
        # shortcut: an empty list would wipe volumes typed in by hand, so
        # leave them; revisit if people want "no zones" to clear Orca too.
        return "skip", ("KRAP has no enabled red zones; Orca's collision"
                        " volumes are left as they are.")
    if bundle.full_config_value("bed_exclude_volume_mode") == "per_extruder":
        return "fail", ("This printer profile sets collision volumes per"
                        " extruder; KRAP fills the shared list only. Set"
                        " 'Collision volume behavior' to shared to use it.")
    now = orca.host.preset_bundle().current_printer_preset()
    if now.name != name:
        return "skip", "The printer changed while fetching; not applied."
    if same(vols, now.config_value(KEY)):
        return "same", "Orca's collision volumes already match KRAP."
    orca.host.preset.printer.update(KEY, vols)
    n = vols.count("|") + 1
    return "set", ("Set %d red zone%s from KRAP on %s as toolhead collision"
                   " volumes. Save the printer profile to keep them."
                   % (n, "" if n == 1 else "s", name))


class AutoSync:
    """Runs syncs on a background thread, one at a time: the preset edit
    blocks its caller until Orca's UI thread has applied it, so it must never
    run on the UI thread or the slicing thread the events come from."""

    def __init__(self, get_config):
        self.get_config = get_config
        self.lock = threading.Lock()
        self.busy = self.again = False
        self.last_fail = None   # each failure is shown once, not every slice
        # Orca clears its notices while it starts up (a new project does),
        # so a notice from the first sync is repeated a few times; the same
        # text merges into one notice rather than stacking
        self.first = True

    def trigger(self):
        with self.lock:
            if self.busy:
                self.again = True   # coalesce: one more run after this one
                return
            self.busy = True
        threading.Thread(target=self._run, name="krap-sync",
                         daemon=True).start()

    def _run(self):
        while True:
            # Orca loads plugins before its main window and presets exist, so
            # the sync at startup raises until they do: try again a while
            deadline = time.monotonic() + ASK_WAIT
            while True:
                try:
                    kind, msg = sync(json.loads(self.get_config() or "{}"),
                                     auto=True)
                except Exception:
                    if time.monotonic() < deadline:
                        time.sleep(ASK_POLL)
                        continue
                    log.exception("KRAP sync failed")
                    break
                # set and fail only: "same" runs at every slice
                (log.info if kind in ("set", "fail") else log.debug)(
                    "KRAP sync: %s: %s", kind, msg)
                if kind == "set" or (kind == "fail" and msg != self.last_fail):
                    notify(msg, warn=kind == "fail")
                if kind == "set" and self.first:
                    threading.Thread(target=repeat_notice, args=(msg,),
                                     name="krap-note", daemon=True).start()
                self.first = False
                self.last_fail = msg if kind == "fail" else None
                break
            with self.lock:
                if not self.again:
                    self.busy = False
                    return
                self.again = False


def notify(text, warn=False):
    # Orca 2.5.1 shows a toast on its plater without checking it exists, and
    # the plater comes after the plugins load: wait for it (host.plater()
    # raises until then)
    deadline = time.monotonic() + ASK_WAIT
    while True:
        try:
            orca.host.plater()
            break
        except Exception:
            if time.monotonic() >= deadline:
                log.warning("KRAP: no Orca window for the notification")
                return
            time.sleep(ASK_POLL)
    log.info("notice: %s", text)
    try:
        levels = orca.host.ui.NotificationLevel
        orca.host.ui.push_notification(
            levels.WarningNotificationLevel if warn
            else levels.RegularNotificationLevel, "KRAP: " + text)
    except Exception:
        log.exception("KRAP: notification failed")


def repeat_notice(text, pauses=STARTUP_REPEATS):
    for s in pauses:
        time.sleep(s)
        notify(text)


def fail(message):
    return orca.ExecutionResult.failure(orca.PluginResult.RecoverableError,
                                        message)


class PullZones(orca.script.ScriptPluginCapabilityBase):
    def get_name(self):
        return "Pull red zones from KRAP"

    def get_default_config(self):
        return {"printer_url": "", "api_key": "", "auto_sync": True}

    def _auto(self):
        return json.loads(self.get_config() or "{}").get("auto_sync", True)

    def on_load(self):
        self.syncer = AutoSync(self.get_config)
        if self._auto():
            self.syncer.trigger()

    def on_lifecycle_event(self, event, ctx):
        # runs on the UI or slicing thread: only hand off, never block here
        if not self._auto():
            return
        if ((event == orca.LifecycleEvent.PresetSelected
                and ctx.msg == "printer")
                or event == orca.LifecycleEvent.SliceStarted):
            self.syncer.trigger()

    def execute(self):
        kind, msg = sync(json.loads(self.get_config() or "{}"), auto=False)
        if kind == "set":
            return orca.ExecutionResult.success(msg)
        if kind in ("same", "skip"):
            return orca.ExecutionResult.skipped(msg)
        return fail(msg)


@orca.plugin
class KrapPlugin(orca.base):
    def register_capabilities(self):
        # the sync thread; the printer's address is only known later, so
        # Orca asks about network access on first use
        orca.request_permissions(threading=True)
        orca.register_capability(PullZones)
