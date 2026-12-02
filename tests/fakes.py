# Small stand-ins for the parts of klippy that KRAP touches, so the tests
# run without klippy installed. Written once; later tests add their own
# extra fakes in their own files.
import atexit
import collections
import configparser
import shutil
import tempfile
import os

import krap

REQUIRED = object()
AXES = "xyz"

BASE_INI = """\
[stepper_x]
position_endstop: 0
position_min: 0
position_max: 250

[stepper_y]
position_endstop: 250
position_min: 0
position_max: 250

[stepper_z]
position_endstop: 0
position_min: 0
position_max: 200

[krap]
"""


class ConfigError(Exception):
    pass


class CommandError(Exception):
    pass


# ---- config -------------------------------------------------------------
class FakeConfig:
    error = ConfigError

    def __init__(self, printer, fileconfig, section=""):
        self.printer = printer
        self.fileconfig = fileconfig
        self.section = section

    def get_printer(self):
        return self.printer

    def get_name(self):
        return self.section

    def _raw(self, opt, default):
        fc = self.fileconfig
        if not (fc.has_section(self.section)
                and fc.has_option(self.section, opt)):
            if default is REQUIRED:
                raise self.error("Option '%s' in section '%s' must be"
                                 " specified" % (opt, self.section))
            return default, False
        return fc.get(self.section, opt, raw=True), True

    def get(self, opt, default=REQUIRED, note_valid=True):
        val, found = self._raw(opt, default)
        return val.strip() if found else val

    def _conv(self, opt, default, conv, what):
        val, found = self._raw(opt, default)
        if not found:
            return val
        try:
            return conv(val.strip())
        except ValueError:
            raise self.error("Unable to parse option '%s' in section '%s'"
                             " as %s" % (opt, self.section, what))

    def getfloat(self, opt, default=REQUIRED, minval=None, maxval=None,
                 above=None, below=None, note_valid=True):
        return self._conv(opt, default, float, "float")

    def getint(self, opt, default=REQUIRED, minval=None, maxval=None,
               note_valid=True):
        return self._conv(opt, default, int, "int")

    def getboolean(self, opt, default=REQUIRED, note_valid=True):
        val, found = self._raw(opt, default)
        if not found:
            return val
        try:
            return self.fileconfig.getboolean(self.section, opt)
        except ValueError:
            raise self.error("Unable to parse option '%s' in section '%s'"
                             " as boolean" % (opt, self.section))

    def getchoice(self, opt, choices, default=REQUIRED, note_valid=True):
        c = self.get(opt, default)
        if c not in choices:
            raise self.error("Choice '%s' for option '%s' in section '%s'"
                             " is not a valid choice" % (c, opt,
                                                         self.section))
        return choices[c] if isinstance(choices, dict) else c

    def _list(self, opt, default, conv, sep, count, what):
        val, found = self._raw(opt, default)
        if not found:
            return val
        try:
            res = tuple(conv(p.strip()) for p in val.split(sep))
        except ValueError:
            raise self.error("Unable to parse option '%s' in section '%s'"
                             " as %s list" % (opt, self.section, what))
        if count is not None and len(res) != count:
            raise self.error("Option '%s' in section '%s' must have %d"
                             " elements" % (opt, self.section, count))
        return res

    def getfloatlist(self, opt, default=REQUIRED, sep=",", count=None,
                     note_valid=True):
        return self._list(opt, default, float, sep, count, "float")

    def getintlist(self, opt, default=REQUIRED, sep=",", count=None,
                   note_valid=True):
        return self._list(opt, default, int, sep, count, "int")

    def has_section(self, section):
        return self.fileconfig.has_section(section)

    def getsection(self, section):
        return FakeConfig(self.printer, self.fileconfig, section)

    def get_prefix_sections(self, prefix):
        return [self.getsection(s) for s in self.fileconfig.sections()
                if s.startswith(prefix)]


def make_config(ini, printer=None):
    fc = configparser.RawConfigParser(
        strict=False, inline_comment_prefixes=("#", ";"))
    fc.read_string(ini)
    return FakeConfig(printer if printer is not None else FakePrinter(), fc)


# ---- g-code -------------------------------------------------------------
class FakeGCmd:
    def __init__(self, printer, params, command=""):
        self.printer = printer
        self._params = dict(params)
        self._command = command
        self.error = printer.command_error

    def get_command(self):
        return self._command

    def get_command_parameters(self):
        return self._params

    def get(self, name, default=REQUIRED, parser=str, minval=None,
            maxval=None, above=None, below=None):
        if name not in self._params:
            if default is REQUIRED:
                raise self.error("Error on '%s': missing %s"
                                 % (self._command, name))
            return default
        try:
            return parser(self._params[name])
        except ValueError:
            raise self.error("Error on '%s': unable to parse %s"
                             % (self._command, name))

    def get_float(self, name, default=REQUIRED, **kw):
        return self.get(name, default, parser=float, **kw)

    def get_int(self, name, default=REQUIRED, **kw):
        return self.get(name, default, parser=int, **kw)

    def respond_info(self, msg, log=True):
        self.printer.lookup_object("gcode").respond_info(msg)


class FakeGCode:
    def __init__(self, printer):
        self.printer = printer
        self.ready_gcode_handlers = {}
        self.gcode_help = {}
        self.info = []

    def register_command(self, name, func, desc=None):
        if func is None:
            old = self.ready_gcode_handlers.pop(name, None)
            return old
        if name in self.ready_gcode_handlers:
            raise self.printer.config_error("gcode command %s already registered" % name)
        self.ready_gcode_handlers[name] = func
        if desc is not None:
            self.gcode_help[name] = desc

    def run_script_from_command(self, script):
        for line in script.splitlines():
            line = line.split(";", 1)[0].strip()
            if not line:
                continue
            toks = line.split()
            cmd, params = toks[0].upper(), {}
            for t in toks[1:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    params[k.upper()] = v
                else:
                    params[t[0].upper()] = t[1:]
            handler = self.ready_gcode_handlers.get(cmd)
            if handler is None:
                self.respond_info('Unknown command:"%s"' % cmd)
                continue
            handler(FakeGCmd(self.printer, params, cmd))

    def respond_info(self, msg, log=True):
        self.info.append(msg)


# ---- motion -------------------------------------------------------------
HomingInfo = collections.namedtuple(
    "HomingInfo", "position_endstop retract_dist positive_dir")
HomingInfoKalico = collections.namedtuple(
    "HomingInfoKalico",
    "position_endstop retract_dist positive_dir min_home_dist")


class FakeRail:
    def __init__(self, axis, endstop, lo, hi, retract, positive_dir,
                 kalico=False):
        self.axis, self.endstop = axis, endstop
        self.lo, self.hi = lo, hi
        self.retract, self.positive_dir = retract, positive_dir
        self.kalico = kalico

    def get_name(self):
        return "stepper_" + self.axis

    def get_range(self):
        return self.lo, self.hi

    def get_homing_info(self):
        if self.kalico:
            return HomingInfoKalico(self.endstop, self.retract,
                                    self.positive_dir, self.retract)
        return HomingInfo(self.endstop, self.retract, self.positive_dir)


class FakeMove:
    def __init__(self, printer, start, end):
        self.printer = printer
        self.start_pos, self.end_pos = list(start), list(end)

    def move_error(self, msg="Move out of range"):
        return self.printer.command_error(msg)


class FakeKin:
    def __init__(self, rails):
        self.rails = rails
        self.homed = set()
        self.checked = []

    def homed_str(self):
        return "".join(a for a in AXES if a in self.homed)

    def get_status(self, eventtime=None):
        return {"homed_axes": self.homed_str()}

    def check_move(self, move):
        self.checked.append(move)


class FakeToolhead:
    def __init__(self, printer, kin):
        self.printer, self.kin = printer, kin
        self.position = [0., 0., 0., 0.]
        self.moves = []

    def get_kinematics(self):
        return self.kin

    def get_position(self):
        return list(self.position)

    def _go(self, tag, coord):
        newpos = list(self.position)
        for i, v in enumerate(coord):
            if v is not None:
                newpos[i] = float(v)
        self.kin.check_move(FakeMove(self.printer, self.position, newpos))
        self.position = newpos
        self.moves.append((tag, tuple(newpos[:3])))

    def manual_move(self, coord, speed):
        self._go("move", coord)

    def drip_move(self, newpos, speed, drip_completion):
        self._go("drip", newpos)

    def set_position(self, newpos, homing_axes=""):
        for i, v in enumerate(newpos):
            self.position[i] = float(v)
        for a in homing_axes:
            self.kin.homed.add(AXES[a] if isinstance(a, int) else a)

    def wait_moves(self):
        pass

    def get_status(self, eventtime=None):
        return {"homed_axes": self.kin.homed_str(), "max_velocity": 300.}


class FakePrintStats:
    def __init__(self, state):
        self.state = state

    def get_status(self, eventtime=None):
        return {"state": self.state}


class FakeReactor:
    def __init__(self):
        self.now = 1000.

    def monotonic(self):
        return self.now


def default_rails(kalico=False):
    return [FakeRail("x", 0., 0., 250., 60., False, kalico),
            FakeRail("y", 250., 0., 250., 10., True, kalico),
            FakeRail("z", 0., 0., 200., 0., False, kalico)]


class FakePrinter:
    command_error = CommandError
    config_error = ConfigError

    def __init__(self, rails=None):
        self.objects = {}
        self.handlers = {}
        self.reactor = FakeReactor()
        self.tmpdir = tempfile.mkdtemp(prefix="krap-test-")
        atexit.register(shutil.rmtree, self.tmpdir, True)
        self.add_object("gcode", FakeGCode(self))
        self.add_object("toolhead", FakeToolhead(
            self, FakeKin(rails if rails is not None else default_rails())))

    def add_object(self, name, obj):
        self.objects[name] = obj

    def lookup_object(self, name, *default):
        if name in self.objects:
            return self.objects[name]
        if default:
            return default[0]
        raise KeyError(name)

    def lookup_objects(self, module=None):
        return [(n, o) for n, o in self.objects.items()
                if module is None or n == module or n.startswith(module + " ")]

    def register_event_handler(self, event, callback):
        self.handlers.setdefault(event, []).append(callback)

    def send_event(self, event, *args):
        return [cb(*args) for cb in list(self.handlers.get(event, []))]

    def get_reactor(self):
        return self.reactor

    def get_start_args(self):
        return {"config_file": os.path.join(self.tmpdir, "printer.cfg")}


# ---- helpers ------------------------------------------------------------
def box(name, x=(None, None), y=(None, None), z=(None, None),
        enforce="always", probing="avoid", enabled=True):
    lo, hi = [], []
    for a, b in (x, y, z):
        lo.append(-krap.INF if a is None else float(a))
        hi.append(krap.INF if b is None else float(b))
    return krap.Box(name, lo, hi, enabled, enforce, probing)


def make_krap(ini, zones=(), print_state=None, before_ready=None,
              rails=None):
    printer = FakePrinter(rails)
    cfg = make_config(ini, printer)
    k = krap.KRAP(cfg.getsection("krap"))
    for z in zones:
        k.add_zone(z, cfg)
    if print_state is not None:
        printer.add_object("print_stats", FakePrintStats(print_state))
    printer.send_event("klippy:connect")
    if before_ready is not None:
        before_ready(printer)
    printer.send_event("klippy:ready")
    return k, printer


def simulate_home(printer, rail, kalico=None):
    """The order mainline's Homing._do_home_rails drives a rail.
    kalico defaults to the rail's own setting."""
    if kalico is None:
        kalico = rail.kalico
    th = printer.lookup_object("toolhead")
    axis = rail.axis
    idx = AXES.index(axis)
    info = rail.get_homing_info()
    endstop = info.position_endstop
    travel = rail.hi - rail.lo
    # away from the endstop: down for a positive-direction rail, else up
    away = -1. if info.positive_dir else 1.

    def at(v):
        pos = th.get_position()
        pos[idx] = v
        return pos

    printer.send_event("homing:home_rails_begin", None, [rail])
    th.set_position(at(endstop + away * 1.5 * travel), homing_axes=axis)
    th.drip_move(at(endstop), 25., None)
    if info.retract_dist:
        rpt = endstop + away * info.retract_dist
        th.manual_move(at(rpt), 25.)
        th.set_position(at(rpt + away * info.retract_dist))
        th.drip_move(at(endstop), 25., None)
        if kalico:
            th.manual_move(at(rpt), 25.)
    printer.send_event("homing:home_rails_end", None, [rail])
