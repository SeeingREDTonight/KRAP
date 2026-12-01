# Batch-mode tests

The unit tests in `tests/` use small fakes and never import klippy. The tests here run real
klippy instead: mainline Klipper and Kalico, each with KRAP loaded, in klippy's batch mode,
which reads a G-code file and writes the MCU commands to a file. No printer is attached. They
exist for what fakes can't show: KRAP's hooks inside real homing, and the order of real event
handlers and G-code wrappers.

They are opt-in. Without `KRAP_BATCH_TREES` set, `pytest tests` skips them.

## Setting up the trees

On Linux or WSL, with `git`, `make`, `gcc`, `arm-none-eabi-gcc`, `python3` and
[uv](https://docs.astral.sh/uv/):

```bash
bash tests/batch/setup_trees.sh
```

This clones three trees into `~/krap-batch/trees/`, each at a pinned commit:

| Name | Repository | Commit | KRAP is linked into |
|---|---|---|---|
| `mainline` | Klipper3d/klipper | `e6c3e65fd` | `klippy/extras` |
| `kalico-bleeding-edge-v2` | KalicoCrew/kalico | `fb4e09bc7` | `klippy/plugins` |
| `kalico-main` | KalicoCrew/kalico | `122c70c8c` | `klippy/plugins` |

For each one it builds `test/configs/stm32f407.config` for the MCU dictionary batch mode needs
(`~/krap-batch/dict/<name>-stm32f407.dict`) and makes a Python 3.12 venv with uv from the tree's
`scripts/klippy-requirements.txt` (`~/krap-batch/venvs/<name>`). It then writes
`~/krap-batch/trees.json`, which lists each tree's folder, Python, dictionary and plugin folder.
A tree that fails is left out of `trees.json`, and the script says why. Its full output is in
`~/krap-batch/logs/<name>.log`. Re-running the script reuses what is already there.

- `KRAP_BATCH_DIR`: use another folder than `~/krap-batch`.
- `KRAP_BATCH_MIRROR`: clone from a local git repository that already has the three commits,
  instead of from GitHub. The script only reads it, with a plain `git clone`.

## Running them

```bash
KRAP_BATCH_TREES=~/krap-batch/trees.json python -m pytest tests/batch -q
```

Every case runs on every tree in `trees.json`. For each run the harness:

- links `klippy/krap*.py` and `tests/batch/krap_test_sender.py` into the tree's plugin folder
  (only in the `~/krap-batch` tree);
- copies the case config and `base_corexy.cfg` into pytest's temporary folder and runs klippy
  on the copy, so KRAP's `krap/` data folder and klippy's log and output land there and
  nothing is written here;
- runs klippy from the tree: `python klippy/klippy.py` on mainline, `python -m klippy` on
  Kalico, with `-i <case>.gcode -o <case>.out -v -d <dict> -l <case>.log`.

## Cases

A case in `CASES` (`test_batch.py`) is `(name, cfg, gcode_lines, expect)`. `cfg` is relative to
this folder; case configs live in `cases/` and start with `[include ../base_corexy.cfg]`.
`expect` is one of:

- `"pass"`: klippy exits 0, reports no G-code error, and the log shows KRAP's move check
  installed (`KRAP: red zone check installed`);
- `("pass", text)`: the same, and `text` is in the log;
- `("fail", text)`: klippy exits non-zero, and the first G-code error it reports contains
  `text`;
- `("fail", text, forbidden)`: the same, and that first error doesn't contain `forbidden` (a
  non-empty string), such as a refusal at `G28` that must not be the backstop's;
- a dict from a tree-name prefix (`"mainline"`, `"kalico"`, `"kalico-main"`) to one of those
  or to `"skip"`, which skips that tree without starting klippy (for an option one tree doesn't
  know, such as Kalico's `use_sensorless_homing` on mainline). The longest prefix that matches
  the tree's name wins.

`text` must be a non-empty string. A G-code error doesn't end a batch run: klippy sets a
non-zero exit code and runs the rest of the script. So only the run's first error counts, and
the sender (below) logs each error as `KRAP_TEST_GCODE_ERROR: <message>` so the harness can find
it. No run may log an `Internal error`, or an `Unknown command`: that means a command in the
case never ran.

`base_corexy.cfg` is a CoreXY printer, 250 x 250 x 200, on the stm32f407 dictionary: X homes
to 0 (`homing_retract_dist: 60`), Y to 250 (`homing_retract_dist: 10`), Z to 0. In batch mode
every homing move runs its full length and then counts as triggered.

`krap_test_sender.py` is a klippy module for the tests only (`[krap_test_sender]` in the base
config). It is never installed on a printer. It logs every G-code error (each `!! ...`
response) as `KRAP_TEST_GCODE_ERROR: <message>`. Its commands:

- `KRAP_TEST_ASSERT_POS [X=] [Y=] [Z=]`: a G-code error unless the toolhead is at each given
  coordinate, within 0.01 mm;
- `KRAP_TEST_FOREIGN_HOME`: sends `homing:home_rails_begin` and `homing:home_rails_end` for a
  rail that isn't one of the kinematics' rails, as another module's homing would;
- `KRAP_TEST_BREAK`: makes KRAP's `_home_sweep` raise `ValueError("test fault")`; a G-code
  error if KRAP has no `_home_sweep`, so a renamed method can't let the fault case pass.
