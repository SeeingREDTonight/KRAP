# KRAP batch-mode tests: G-code commands that drive and inspect KRAP from a
# batch-mode G-code script. Loaded by [krap_test_sender]. It is never
# shipped: test_batch.py links it into the batch tree's plugin folder.
#
#   KRAP_TEST_ASSERT_POS [X=] [Y=] [Z=]  fail unless the toolhead is at each
#                                         given coordinate (within 0.01 mm)
#   KRAP_TEST_FOREIGN_HOME               send homing:home_rails_begin and
#                                         homing:home_rails_end for a rail
#                                         that isn't one of the kinematics'
#   KRAP_TEST_BREAK                      make KRAP's _home_sweep raise
#                                         ValueError("test fault"); an error
#                                         if KRAP has no _home_sweep
#
# It also logs every G-code error (a "!! ..." response) as one line,
# "KRAP_TEST_GCODE_ERROR: <message>", so test_batch.py can find the first
# error of a run: in batch mode an error only sets the exit code, and klippy
# runs the rest of the script.
#
# Like krap.py it imports nothing from klippy, so it loads on mainline
# Klipper and on Kalico alike.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

TOLERANCE = 0.01
ERROR_TAG = "KRAP_TEST_GCODE_ERROR: "


class ForeignRail:
    """A rail no kinematics owns, as another module's homing would send
    (a filament changer's selector, say). It has no steppers or endstops."""

    def get_name(self, short=False):
        return "krap_test_foreign"

    def get_steppers(self):
        return []

    def get_endstops(self):
        return []

    def get_range(self):
        return 0., 100.


class ForeignHoming:
    """The homing state such a sender passes: it homes no toolhead axis.
    Kalico's gcode_move reads get_axes() and homing_successful at
    homing:home_rails_end."""

    def __init__(self, printer):
        self.printer = printer
        self.toolhead = printer.lookup_object("toolhead")
        self.homing_successful = False

    def get_axes(self):
        return []

    def set_axes(self, axes):
        pass

    def set_homed_position(self, pos):
        pass

    def set_stepper_adjustment(self, stepper_name, adjustment):
        pass


class KrapTestSender:
    def __init__(self, config):
        self.printer = config.get_printer()
        gcode = self.printer.lookup_object("gcode")
        for name in ("KRAP_TEST_ASSERT_POS", "KRAP_TEST_FOREIGN_HOME",
                     "KRAP_TEST_BREAK"):
            gcode.register_command(name, getattr(self, "cmd_" + name))
        gcode.register_output_handler(self._log_error)

    def _log_error(self, msg):
        # every G-code error reaches the output handlers as "!! <first line>"
        if msg.startswith("!!"):
            logging.info("%s%s", ERROR_TAG, msg[2:].strip())

    def cmd_KRAP_TEST_ASSERT_POS(self, gcmd):
        pos = self.printer.lookup_object("toolhead").get_position()
        off = []
        for i, a in enumerate("XYZ"):
            want = gcmd.get_float(a, None)
            if want is not None and abs(pos[i] - want) > TOLERANCE:
                off.append("%s is %.3f, expected %.3f" % (a, pos[i], want))
        if off:
            raise gcmd.error("KRAP_TEST_ASSERT_POS: %s" % "; ".join(off))
        gcmd.respond_info("KRAP_TEST_ASSERT_POS: ok at X%.3f Y%.3f Z%.3f"
                          % tuple(pos[:3]))

    def cmd_KRAP_TEST_FOREIGN_HOME(self, gcmd):
        state = ForeignHoming(self.printer)
        rails = [ForeignRail()]
        self.printer.send_event("homing:home_rails_begin", state, rails)
        state.homing_successful = True
        self.printer.send_event("homing:home_rails_end", state, rails)
        gcmd.respond_info("KRAP_TEST_FOREIGN_HOME: sent home_rails_begin"
                          " and home_rails_end for a foreign rail")

    def cmd_KRAP_TEST_BREAK(self, gcmd):
        krap = self.printer.lookup_object("krap")
        # a renamed _home_sweep must not let the fault case pass unbroken
        if not callable(getattr(krap, "_home_sweep", None)):
            raise gcmd.error("KRAP_TEST_BREAK: KRAP has no _home_sweep to"
                             " break")

        def broken(*args, **kwargs):
            raise ValueError("test fault")
        krap._home_sweep = broken
        gcmd.respond_info("KRAP_TEST_BREAK: KRAP's _home_sweep now raises"
                          " ValueError")


def load_config(config):
    return KrapTestSender(config)
