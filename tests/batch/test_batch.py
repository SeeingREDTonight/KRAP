# KRAP batch-mode tests: real klippy (mainline Klipper and Kalico trees)
# loads KRAP and runs a G-code script, with no printer attached.
#
# Opt-in: set KRAP_BATCH_TREES to the trees.json that setup_trees.sh writes.
# Without it every test here is skipped. See README.md in this folder.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import glob
import json
import os
import re
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
TREES_FILE = os.environ.get("KRAP_BATCH_TREES")
BASE_CFG = "base_corexy.cfg"
INSTALLED = "KRAP: red zone check installed"
INTERNAL = "Internal error"
UNKNOWN = "Unknown command"
# krap_test_sender logs every G-code error ("!! ..." response) with this
# tag (its ERROR_TAG), one line each, in the order klippy reports them
ERRORS = re.compile(r"^KRAP_TEST_GCODE_ERROR: (.*)$", re.M)
TIMEOUT = 120

# A case is (name, cfg, gcode_lines, expect); cfg is relative to this
# folder. expect is one of
#   "pass"                 klippy exits 0 and reports no G-code error
#   ("pass", substring)    the same, and the log has substring
#   ("fail", substring)    klippy exits non-zero and the first G-code error
#                          it reports contains substring
#   ("fail", substring, forbidden)
#                          the same, and that error doesn't contain forbidden
# or a dict from a tree-name prefix ("mainline", "kalico") to one of those
# or to "skip" (that tree doesn't run the case: klippy isn't started, e.g.
# for an option mainline doesn't know); the longest prefix matching the
# tree's name wins. substring and forbidden must be non-empty strings.
#
# A G-code error doesn't end a batch run: klippy sets the exit code and runs
# the rest of the script, so only the first error says why a case failed.
# Every pass also needs the log to show KRAP's move check installed. No run
# may log an "Internal error" or an "Unknown command" (a command that never
# ran).
# The backstop's whole refusal of Y's home at X0 across 'bed_clip' (one
# line): the axis, the zone and the backstop's suffix in one substring
BED_CLIP_BACKSTOP = (
    "KRAP: homing Y at X0.00 would cross red zone 'bed_clip' (X-..20.00);"
    " move X out of that range first, or set homing_clearance: move with"
    " homing_clearance_axes: y (the home was stopped, so the motors are off;"
    " home again)")
CASES = [
    ("smoke", "cases/smoke.cfg",
     ["G28", "G1 X30 Y100 F6000", "KRAP_TEST_ASSERT_POS X=30 Y=100"],
     "pass"),
    # The backstop inside the home, the homing-pass exemption, faults. With
    # base_corexy.cfg X ends its home at 0 on every tree.
    ("mirror_backstop", "cases/post_column.cfg", ["G28"],
     ("fail", "(the home was stopped, so the motors are off; home again)")),
    # F1's mirror on a homed printer: X's home is clear, then Y's home at
    # X's post-home column is refused inside the home
    ("mirror_rehome", "cases/post_column.cfg",
     ["KRAP_SET ENABLE=0 ZONE=post", "G28", "G1 X100 Y100 F6000",
      "KRAP_SET ENABLE=1 ZONE=post", "G28"],
     ("fail", "(the home was stopped, so the motors are off; home again)")),
    # the second pass starts at X120 (forced) and is exempt; judged from
    # there without the exemption it would be refused
    ("second_pass", "cases/second_pass.cfg",
     ["G28", "G1 X30 Y100 F6000", "G1 Y230 F6000", "G28 X"], "pass"),
    # Kalico's min_home_dist re-home isn't reached here: mainline rejects
    # the option, and in batch mode every homing move runs its full length
    ("far_bound", "cases/far_bound.cfg", ["G28"], "pass"),
    # the Z home's own drip move is refused, not a setup move: homing.py's
    # homing_move puts this prefix on an error from its drip move
    ("z_low_zone", "cases/z_low_zone.cfg",
     ["G28", "G1 Z20 F600", "G1 X120 Y120 F6000", "G28 Z"],
     ("fail", "Error during homing move: KRAP: move enters red zone"
      " 'clip'")),
    ("foreign_sender", "cases/post.cfg", ["G28", "KRAP_TEST_FOREIGN_HOME"],
     "pass"),
    # the fault at G28 (Y's cross axis X is known)
    ("fault", "cases/post.cfg",
     ["G28", "G1 X30 Y100 F6000", "KRAP_TEST_BREAK", "G28 Y"],
     ("fail", "the homing check failed (test fault)")),
    # the fault inside the home: refuse mode never sweeps a cold G28 at G28
    # (X's cross axis is unknown, Y's homes earlier), so the first sweep is
    # the backstop's, at X's home_rails_begin
    ("fault_backstop", "cases/post.cfg", ["KRAP_TEST_BREAK", "G28"],
     ("fail", "the homing check failed (test fault)")),
    # The check at G28: Y's home at X's known position, refused before
    # anything moves; a bare G28 homes X first, so Y is left to the backstop.
    # The backstop's text starts with the same words, so the refusals at G28
    # also say the error must not be the backstop's.
    ("refuse_known", "cases/post.cfg",
     ["G28", "G1 Y100 F6000", "G1 X100 F6000", "G28 Y"],
     ("fail", "homing Y at X100.00 would cross red zone 'post'",
      "(the home was stopped")),
    ("rehome_bare_passes", "cases/post.cfg",
     ["G28", "G1 Y100 F6000", "G1 X100 F6000", "G28"], "pass"),
    ("g28_y0", "cases/post.cfg",
     ["G28", "G1 Y100 F6000", "G1 X100 F6000", "G28 Y0"],
     ("fail", "homing Y at X100.00 would cross red zone 'post'",
      "(the home was stopped")),
    # [safe_z_home] lifts Z to z_hop before Y homes: the check at G28 judges
    # Y at Z2, inside the low zone, and refuses; the backstop, at Z10 after
    # the lift, would let the home run
    ("z_hop_stricter", "cases/z_hop_stricter.cfg",
     ["G28", "G1 Z2 F600", "G1 X100 Y100 F6000", "G28 Y"],
     ("fail", "homing Y at X100.00 would cross red zone 'clip'",
      "(the home was stopped")),
    # [homing_override]: its script's G28s are judged, not the outer one;
    # an outer G28 it won't run its script for is judged itself
    ("override_inner", "cases/override_inner.cfg",
     ["G28", "G1 X10 Y100 F6000", "G28 Y"], "pass"),
    ("override_axes_bypass", "cases/override_axes_z.cfg",
     ["G28 X Y", "G1 Y100 F6000", "G1 X100 F6000", "G28 Y"],
     ("fail", "homing Y at X100.00", "(the home was stopped")),
    # a [gcode_macro G28] with rename_existing: the renamed command is judged
    ("rename_macro", "cases/rename_macro.cfg",
     ["G28", "G1 X10 Y100 F6000", "G28 Y"], "pass"),
    ("disabled_zone", "cases/post.cfg",
     ["G28", "G1 Y100 F6000", "G1 X100 F6000",
      "KRAP_SET ENABLE=0 ZONE=post", "G28 Y"], "pass"),
    # Move mode (homing_clearance: move, homing_clearance_axes: y). With
    # base_corexy.cfg X ends its home at 0 on every tree; with
    # use_sensorless_homing (Kalico only) it ends at 60.
    ("move_rehome", "cases/move_post.cfg",
     ["G28", "G1 Y100 F6000", "G1 X100 F6000", "G28 Y",
      "KRAP_TEST_ASSERT_POS X=60"],
     ("pass", "KRAP: X 100.00 -> 60.00 before homing Y")),
    ("move_blocked_straight", "cases/move_island.cfg",
     ["G28", "G1 Y100 F6000", "G1 X100 F6000", "G1 Y190 F6000", "G28 Y"],
     ("fail", "KRAP: moving X to 60.00 at Y190.00 would cross red zone"
      " 'island'")),
    # a plain G28 Z homes Z where X and Y are, so Y stays unknown
    ("move_a_unknown", "cases/move_post.cfg",
     ["G28 X", "G28 Z", "G1 X100 F6000", "G28 Y"],
     ("fail", "Y is not homed, so moving X could cross red zone 'post'")),
    ("move_z_unknown", "cases/move_post.cfg",
     ["G28 X Y", "G1 Y100 F6000", "G1 X100 F6000", "G28 Y"],
     ("fail", "Z is not homed, so X can't be moved clear of red zone"
      " 'post'")),
    ("move_cold_blocked", "cases/move_low.cfg", ["G28"],
     ("fail", "X ends its home at X0.00, inside red zone 'low' (X-..20.00)")),
    ("move_margin_post_home", "cases/move_margin.cfg",
     ["G28", "G1 Y100 F6000", "G1 X100 F6000", "G28 Y"],
     ("pass", "KRAP: X 100.00 -> 59.00 before homing Y")),
    ("move_margin_sensorless", "cases/move_margin_sensorless.cfg", ["G28"],
     {"mainline": "skip",
      "kalico": ("fail", "X ends its home at X60.00, and homing Y from"
                 " there would cross red zone 'post'")}),
    ("move_sensorless_cold_on_face", "cases/move_sensorless.cfg",
     ["G28", "KRAP_TEST_ASSERT_POS X=60"],
     {"mainline": "skip", "kalico": "pass"}),
    # While Z isn't homed, a G28 that runs [safe_z_home]'s lift (z_hop
    # above 0) is judged at z_hop with each zone reaching down: only a zone
    # whose top is above z_hop blocks. Any other G28 with Z unhomed counts
    # every zone as full height.
    ("lift_cold_refuse", "cases/lift_cold_refuse.cfg", ["G28"], "pass"),
    ("lift_cold_move", "cases/lift_cold_move.cfg", ["G28"], "pass"),
    # the same zone with Z homed below its top: move mode judges a bare G28
    # at the Z now (Z2), and its advice is to lift Z, not to check the
    # zone's bounds (refuse mode runs this G28: the backstop judges Y after
    # [safe_z_home]'s lift)
    ("move_low_rehome", "cases/lift_cold_move.cfg",
     ["G28", "G1 X100 Y50 Z2 F6000", "G28"],
     ("fail", "KRAP: X ends its home at X0.00, inside red zone 'bed_clip'"
      " (X-..20.00); lift Z to Z5.00 or higher first")),
    # (Red's main refuses this too: it judges Y's pass in 3D at Z0, inside
    # the clip)
    ("lift_no_szh", "cases/lift_no_szh.cfg", ["G28"],
     ("fail", BED_CLIP_BACKSTOP)),
    ("lift_top_above", "cases/lift_top_above.cfg", ["G28"],
     ("fail", BED_CLIP_BACKSTOP)),
    # the Z left over after motors off isn't trusted: judged at Z50, the
    # clip would let Y's home run
    ("leftover_no_szh", "cases/lift_no_szh.cfg",
     ["KRAP_SET ENABLE=0 ZONE=bed_clip", "G28", "G1 Z50 F600", "M84",
      "KRAP_SET ENABLE=1 ZONE=bed_clip", "G28"],
     ("fail", BED_CLIP_BACKSTOP)),
    # Z unhomed at a left-over Z50: the check at G28 judges at the lift
    # (Z10). Top 20 is refused at G28 (judged at Z50 it would pass there);
    # top 5 passes (with every zone full height it was refused)
    ("leftover_at_g28", "cases/leftover_at_g28.cfg",
     ["KRAP_SET ENABLE=0 ZONE=tall", "G28", "G1 Z50 F600",
      "G1 X100 Y100 F6000", "KRAP_SET ENABLE=1 ZONE=tall",
      "SET_KINEMATIC_POSITION CLEAR_HOMED=Z", "G28 Y"],
     ("fail", "homing Y at X100.00 would cross red zone 'tall'",
      "(the home was stopped")),
    ("leftover_at_g28_low", "cases/leftover_at_g28_low.cfg",
     ["KRAP_SET ENABLE=0 ZONE=tall", "G28", "G1 Z50 F600",
      "G1 X100 Y100 F6000", "KRAP_SET ENABLE=1 ZONE=tall",
      "SET_KINEMATIC_POSITION CLEAR_HOMED=Z", "G28 Y"], "pass"),
    ("lift_rename_macro", "cases/lift_rename_macro.cfg", ["G28"], "pass"),
    ("lift_y_first", "cases/lift_y_first.cfg", ["G28"],
     {"mainline": "skip", "kalico": "pass"}),
    # Per zone, as the move check: a zone counts once the axes it limits are
    # homed. [homing_override] marks Z homed and lifts Z, then homes X with Y
    # unknown; the full-depth bar doesn't limit Y, so X's home is judged
    # against it from its travel limit (X250). The bar spans all of Y, so
    # the refusal gives no "move Y" advice
    ("perzone_override_low", "cases/override_low_bar.cfg", ["G28"],
     ("fail", "KRAP: homing X would cross red zone 'bar' (X100.00..140.00"
      " Z-..8.00), which spans all of Y (the home was stopped, so the motors"
      " are off; home again)")),
    ("perzone_override_high", "cases/override_high_bar.cfg", ["G28"],
     "pass"),
]


def load_trees():
    if not TREES_FILE:
        return []
    path = os.path.expanduser(TREES_FILE)
    with open(path) as f:
        trees = json.load(f)
    if not trees:
        raise RuntimeError("KRAP_BATCH_TREES: %s lists no trees" % path)
    return trees


TREES = load_trees()
pytestmark = pytest.mark.skipif(
    not TREES_FILE,
    reason="batch mode is opt-in: set KRAP_BATCH_TREES to the trees.json"
           " that tests/batch/setup_trees.sh writes")


def params():
    if not TREES:
        return [pytest.param(None, case, id=case[0]) for case in CASES]
    return [pytest.param(tree, case, id="%s-%s" % (case[0], tree["name"]))
            for tree in TREES for case in CASES]


_linked = set()


def link_modules(tree):
    """Link KRAP's modules and the test sender into the tree's plugin
    folder (klippy/extras on mainline, klippy/plugins on Kalico)."""
    if tree["tree"] in _linked:
        return
    dest = os.path.join(tree["tree"], tree["plugin_dir"])
    if not os.path.isdir(dest):
        pytest.fail("%s: no plugin folder %s" % (tree["name"], dest))
    sources = sorted(glob.glob(os.path.join(REPO, "klippy", "krap*.py")))
    sources.append(os.path.join(HERE, "krap_test_sender.py"))
    for src in sources:
        link = os.path.join(dest, os.path.basename(src))
        if os.path.islink(link):
            if os.readlink(link) == src:
                continue
            os.unlink(link)
        elif os.path.exists(link):
            pytest.fail("%s exists and isn't a link; not replacing it" % link)
        os.symlink(src, link)
    _linked.add(tree["tree"])


def klippy_command(tree):
    # Kalico's klippy is a package run with -m; mainline's is a script
    if os.path.exists(os.path.join(tree["tree"], "klippy", "__main__.py")):
        return [tree["python"], "-m", "klippy"]
    return [tree["python"], os.path.join("klippy", "klippy.py")]


def expectation(expect, tree_name):
    """(kind, substring or None, forbidden or None) for this tree."""
    if isinstance(expect, dict):
        keys = [k for k in expect if tree_name.startswith(k)]
        if not keys:
            pytest.fail("the case has no expectation for tree %s" % tree_name)
        expect = expect[max(keys, key=len)]
        if expect == "skip":
            return "skip", None, None
    if expect == "pass":
        return "pass", None, None
    if (isinstance(expect, tuple) and len(expect) == 2
            and expect[0] in ("pass", "fail")
            and isinstance(expect[1], str) and expect[1]):
        return expect[0], expect[1], None
    if (isinstance(expect, tuple) and len(expect) == 3
            and expect[0] == "fail"
            and all(isinstance(s, str) and s for s in expect[1:])):
        return expect
    pytest.fail("bad expectation %r" % (expect,))


def run_klippy(tree, name, cfg, lines, work):
    """Run klippy on copies of the configs in work; (returncode, log,
    console output)."""
    for rel in (BASE_CFG, cfg):
        dst = os.path.join(work, rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copyfile(os.path.join(HERE, rel), dst)
    gcode = os.path.join(work, name + ".gcode")
    with open(gcode, "w") as f:
        f.write("\n".join(lines) + "\n")
    out = os.path.join(work, name + ".out")
    log = os.path.join(work, name + ".log")
    cmd = klippy_command(tree) + [os.path.join(work, cfg), "-i", gcode,
                                  "-o", out, "-v", "-d", tree["dict"],
                                  "-l", log]
    proc = subprocess.run(cmd, cwd=tree["tree"], stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, universal_newlines=True,
                          timeout=TIMEOUT)
    text = ""
    if os.path.exists(log):
        with open(log, errors="replace") as f:
            text = f.read()
    return proc.returncode, text, proc.stdout


@pytest.mark.parametrize("tree, case", params())
def test_batch(tree, case, tmp_path):
    name, cfg, lines, expect = case
    kind, sub, forbidden = expectation(expect, tree["name"])
    if kind == "skip":
        pytest.skip("%s: not run on %s (the case skips this tree)"
                    % (name, tree["name"]))
    link_modules(tree)
    rc, log, console = run_klippy(tree, name, cfg, lines, str(tmp_path))
    report = ("%s on %s (%s): exit %s; log %s\n--- console\n%s\n"
              "--- log tail\n%s" % (
                  name, tree["name"], tree.get("commit", "?")[:9], rc,
                  os.path.join(str(tmp_path), name + ".log"), console[-2000:],
                  "\n".join(log.splitlines()[-40:])))
    errors = ERRORS.findall(log)
    assert INTERNAL not in log, report
    assert UNKNOWN not in log, ("a command never ran: %s\n" % "; ".join(
        l for l in log.splitlines() if UNKNOWN in l)) + report
    if kind == "pass":
        assert rc == 0, report
        assert INSTALLED in log, report
        assert not errors, ("G-code errors %r\n" % (errors,)) + report
        if sub is not None:
            assert sub in log, ("%r not in the log\n" % sub) + report
    else:
        assert rc != 0, report
        assert errors, "no G-code error reported\n" + report
        assert sub in errors[0], (
            "the first G-code error is %r; expected one with %r\n"
            % (errors[0], sub)) + report
        if forbidden is not None:
            assert forbidden not in errors[0], (
                "the first G-code error is %r; expected one without %r\n"
                % (errors[0], forbidden)) + report
