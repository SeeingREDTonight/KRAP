# KRAP - Klipper Red-zone Aware Purge
#
# [krap_redzone <name>] sections: one axis-aligned keep-out box each, in
# toolhead (nozzle) coordinates. Any bound left out is unbounded on that
# side, so a front-left tower can be just "x_max: 19 / y_max: 27".
# The box is open: its faces are the last allowed positions, so the nozzle
# may sit on or slide along a face but not cross into the box.
# enforce: printing makes a zone apply only while a print is actively
# running (not standby or paused), e.g. for a nozzle wiper.
# probing: allow lets bed mesh and QGL pass over the zone (a low wiper):
# they don't plan around it, and it doesn't block their moves.
#
# Copyright (C) 2026 SeeingREDTonight (Red)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import krap


class RedZone(krap.Box):
    def __init__(self, config):
        name, lo, hi = krap.parse_zone(config)
        enforce = config.getchoice(
            "enforce", {"always": "always", "printing": "printing"}, "always")
        probing = config.getchoice(
            "probing", {"avoid": "avoid", "allow": "allow"}, "avoid")
        krap.Box.__init__(self, name, lo, hi,
                          config.getboolean("enabled", True), enforce,
                          probing)
        core = config.get_printer().load_object(config, "krap")
        core.add_zone(self, config)


def load_config_prefix(config):
    return RedZone(config)
