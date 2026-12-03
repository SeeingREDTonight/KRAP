# KRAP: Klipper Red-zone Aware Purge

*Yes, it's really called that. It also really stops your toolhead hitting things.*

KRAP keeps your toolhead out of places it can crash, and plans bed meshing and gantry leveling around those places for you. It's a native Python plugin for **Klipper** and **Kalico**: no macros to copy and no values to paste.

You describe each obstacle (a motor mount, a bed clip, a doorframe-sized nozzle wiper) as a **red zone**. KRAP then:

- **Blocks any move into a red zone**, from any source (macros, the console, the slicer), the same way Klipper blocks moves past the axis limits.
- **Plans the bed mesh around the zones.** It works out the biggest area the probe can reach without the toolhead entering a zone. With a Beacon (or another scanning probe), it can scan the whole bed in one pass that narrows to squeeze between obstacles, then fills the few unreachable points from a surface fitted to their measured neighbours.
- **Plans the QGL probe points** so the gantry levels as wide as it safely can.
- **Fills in your config for you.** Write `krap` instead of numbers in `[bed_mesh]`, `[quad_gantry_level]`, your Z homing position and `[resonance_tester]`, and KRAP puts its planned values there at startup.
- **Learns your gantry pivot points** from your own QGL runs, so QGL needs fewer passes (optional).
- **Exports your zones for the slicer and CAD**: OrcaSlicer collision volumes (travel is routed around them), a custom bed shape that keeps any slicer from printing in them, a bed model that shows them, and keep-out solids for CAD.
- **Parks and purges next to the print**, out of the red zones, as a drop-in replacement for KAMP's `SMART_PARK` and `LINE_PURGE`. The purge can be a line, a squiggle, a dick, a pile of krap (flat or 3D) or your own SVG, optionally scaled to the print's size and time.
- Adds a **KRAP page to Mainsail** with a live map of the zones, mesh plan, QGL points and toolhead, plus a heightmap that leaves out the filled-in points.

> **Status:** red zones, mesh/QGL planning, placeholders and the Mainsail page are working and in daily use. **Adaptive park and purge** (the "Purge" in the name) is new: the P is no longer silent.

![KRAP page in Mainsail](docs/page.png)

---

## Contents

- [Requirements](#requirements)
- [Install](#install)
- [Finding your red zones](#finding-your-red-zones)
- [Configuration](#configuration)
- [Bed mesh](#bed-mesh)
- [QGL](#qgl)
- [Park and purge](#park-and-purge)
- [Slicer export](#slicer-export)
- [The KRAP page](#the-krap-page)
- [Commands](#commands)
- [Updating and uninstalling](#updating-and-uninstalling)
- [Troubleshooting](#troubleshooting-when-krap-hits-the-fan)
- [License](#license)

---

## Requirements

- Klipper or Kalico, recent enough to have `[bed_mesh]` `ADAPTIVE` support.
- Moonraker and Mainsail for the KRAP page (optional; the Klipper side works without them).
- Any probe. The single-pass mesh that squeezes between obstacles needs a scanning probe: Beacon, eddy-ng, or a probe that uses Klipper/Kalico's own `rapid_scan` mesh method. Other probes get a mesh stitched together from several smaller ones.
- eddy-ng on mainline Klipper: the one-pass scan needs eddy-ng's own `bed_mesh.py` patch (its `install.sh` makes it). Without the patch, when a rapid scan is requested and a zone is in the way, KRAP meshes around the zones without the one-pass scan (stitched from several scans, or the largest clear area when only one scan fits) and says so once.
- Tested on CoreXY with a quad gantry (Sovol SV08). Red zones themselves work on any kinematics.

## Install

### With the install script (recommended)

SSH into your printer, then:

```bash
cd ~
git clone https://github.com/SeeingREDTonight/KRAP.git
cd KRAP
./install.sh
```

The script:

1. Links `krap.py`, `krap_redzone.py` and `krap_purge.py` into Klipper. It uses `klippy/plugins/` on Kalico and `klippy/extras/` on mainline Klipper, chosen automatically.
2. Links the KRAP page component into Moonraker.
3. Hides those links from Klipper's and Moonraker's git, so the update manager doesn't call them "dirty".
4. Copies `krap.cfg` into a `krap/` folder in your config folder. **An existing `krap.cfg` is never overwritten.** If an older install left `krap.cfg` loose in the config folder, it offers to move it into `krap/` and update the include in `printer.cfg` (backup: `printer.cfg.before-krap-folder`).
5. Asks before adding `[include krap/krap.cfg]` as the first line of `printer.cfg`, and keeps a backup (`printer.cfg.before-krap`).
6. Adds `[krap_ui]` to `moonraker.conf`, and asks whether to add KRAP to the update manager.
7. Adds the KRAP link to Mainsail's sidebar (`.theme/navi.json`), keeping any links already there.
8. Asks before restarting Klipper and Moonraker.

Re-running it is safe, and fixes broken links. If your folders aren't in the usual places, tell it where they are:

```bash
KLIPPER_DIR=~/kalico MOONRAKER_DIR=~/moonraker CONFIG_DIR=~/printer_data/config ./install.sh
```

Options: `--yes` answers yes to every question, and `--uninstall` removes everything the script added except your config files.

After installing, **KRAP does nothing until you add red zones.** Freshly installed KRAP is harmless. Keep it that way by measuring them next: see [Finding your red zones](#finding-your-red-zones).

### Manual install

<details>
<summary>Step by step, if you'd rather not run the script</summary>

```bash
cd ~ && git clone https://github.com/SeeingREDTonight/KRAP.git

# Kalico:
ln -sf ~/KRAP/klippy/krap.py         ~/klipper/klippy/plugins/krap.py
ln -sf ~/KRAP/klippy/krap_redzone.py ~/klipper/klippy/plugins/krap_redzone.py
ln -sf ~/KRAP/klippy/krap_purge.py   ~/klipper/klippy/plugins/krap_purge.py
# mainline Klipper: same three lines, but into ~/klipper/klippy/extras/

# KRAP page
ln -sf ~/KRAP/moonraker/krap_ui.py ~/moonraker/moonraker/components/krap_ui.py

# keep the update manager from reporting Klipper/Moonraker as dirty
echo "klippy/plugins/krap*.py" >> ~/klipper/.git/info/exclude      # or klippy/extras/
echo "moonraker/components/krap_ui.py" >> ~/moonraker/.git/info/exclude

mkdir -p ~/printer_data/config/krap
cp ~/KRAP/config/krap.cfg ~/printer_data/config/krap/
```

Then:

- Put `[include krap/krap.cfg]` on the **first line** of `printer.cfg`. It must come before `[bed_mesh]`, `[quad_gantry_level]` and your probe section for placeholders to work.
- Add the contents of [`moonraker/moonraker.conf.example`](moonraker/moonraker.conf.example) to `moonraker.conf`.
- Add the entry in [`mainsail/navi.json`](mainsail/navi.json) to `~/printer_data/config/.theme/navi.json`. Create the file if it doesn't exist; it's a JSON list, so put the entry inside the existing `[ ]`.
- Restart Moonraker and Klipper.

</details>

---

## Finding your red zones

A red zone is a box the **nozzle** must never enter. You measure it by homing the printer and slowly jogging the toolhead towards the obstacle until it nearly touches, then reading the position Mainsail shows.

### How zone values work

Each zone is a `[krap_redzone <name>]` section in `krap.cfg`. Values are **nozzle coordinates**: the same numbers Mainsail's toolhead panel shows.

| Setting | Meaning |
|---|---|
| `x_min: 318` | the zone starts at X318 and goes **up** (to the right) |
| `x_max: 19` | the zone starts at X19 and goes **down** (to the left) |
| `y_min` / `y_max` | the same for Y: `y_max` covers the front, `y_min` the back |
| `z_min` / `z_max` | the same for Z (optional) |
| *(left out)* | the zone carries on forever in that direction |

A position is blocked only if it's inside the range on **every** axis given. The values themselves are safe: the nozzle may touch the edge and slide along it.

So the zone for a front-left corner obstacle is just two numbers: "left of X19 **and** in front of Y27".

| Obstacle in the… | Settings to use |
|---|---|
| front-left corner | `x_max`, `y_max` |
| front-right corner | `x_min`, `y_max` |
| back-left corner | `x_max`, `y_min` |
| back-right corner | `x_min`, `y_min` |
| along the whole front edge | `y_max` only |
| partway along an edge (a wiper) | `x_min`, `x_max`, plus `y_max` (front) or `y_min` (back) |
| an island in the middle | `x_min`, `x_max`, `y_min`, `y_max` |

### Before you start

- **Remove or disable any existing red zones** for the obstacle you're measuring (`KRAP_SET ENABLE=0`), or KRAP will stop you short of it.
- **Check the whole toolhead**, not just the nozzle. Probes (a Beacon hangs below and behind the nozzle), fan ducts, cable chains and umbilicals usually hit first. You're measuring the first contact of anything.
- **Think about height.** On a printer whose gantry moves in Z (Voron 2.4, SV08 and similar), obstacles on the gantry move with it, so measure at any height and leave Z out of the zone. If the obstacle is fixed to the frame or bed (a bed clip, a wiper), measure with the nozzle at the lowest height it will travel at, and look at the [Z note](#obstacles-that-are-only-low-down) below.
- **Keep your hands clear**, and keep one hand near the emergency stop for the first few moves.

### Step by step: one corner obstacle

This example measures an obstacle in the **front-left** corner. For other corners, swap the directions as shown in the table above.

**1. Home everything and lift Z.**

```
G28
G90
G1 Z10 F600
```

**2. Find the Y edge (how far forward the obstacle reaches).**

Move to the far left, well behind the obstacle, near the middle of the bed in Y:

```
G1 X0 Y150 F3000
```

If X0 itself isn't reachable that far left, use the lowest X you can. The idea is to line the toolhead up with the obstacle, then approach it in Y only.

Now jog **towards the front** (minus Y) with Mainsail's jog buttons:

- 10 mm steps while there's plenty of room;
- 1 mm steps once you're within about 15 mm;
- 0.1 mm steps for the last millimetre.

Watch from the side. Stop when the toolhead nearly touches the obstacle, or when a piece of paper slid between them starts to drag. Read **Y** from Mainsail's toolhead panel, or send `M114`. Call it **Y_edge**.

**3. Find the X edge (how far right the obstacle reaches).**

Move back out, then to the front of the bed, well to the right of the obstacle:

```
G1 Y150 F3000
G1 X150 F3000
G1 Y0 F3000
```

If Y0 isn't reachable there, use the lowest Y you can.

Jog **towards the left** (minus X) the same way: big steps, then small, then 0.1 mm. Stop at the first near-contact and read **X**. Call it **X_edge**.

**4. Write the zone.** In `krap.cfg`:

```ini
[krap_redzone front_left]
x_max: 19     # X_edge
y_max: 27     # Y_edge
```

**5. Add clearance.** Rather than rounding your numbers, set a `margin` in `[krap]`. It grows every zone by that many mm on each side:

```ini
[krap]
margin: 3
```

**6. Restart and check.** Send `RESTART`, home, then:

```
KRAP_ZONES
KRAP_TEST X=5 Y=5
```

`KRAP_ZONES` lists the zones as KRAP sees them, margin included. `KRAP_TEST` checks a move from the current position without making it, and should report `BLOCKED by 'front_left'`.

Then test it for real, slowly, from a safe spot:

```
G1 X50 Y50 F3000
G1 X5 Y5 F600
```

The second move should be refused with an error starting `KRAP: move enters red zone 'front_left'`, and the toolhead shouldn't move at all.

Finally open the KRAP page: the zone should be drawn as a red hatched box exactly where the obstacle is.

### Example: a wiper on the front edge

A nozzle wiper 40 mm wide and 10 mm deep, in the middle of the front edge of a 337 mm wide bed. It doesn't reach a corner, so it needs **both** side edges: `x_min` for its left edge and `x_max` for its right. Its front is the edge of the machine, so only the back edge (`y_max`) is needed in Y.

```ini
[krap_redzone wiper]
x_min: 148.5    # left edge:  168.5 - 20
x_max: 188.5    # right edge: 168.5 + 20
y_max: 10       # back edge; no y_min, so it runs to the front of the machine
enforce: printing
probing: allow  # optional: let bed mesh and QGL pass over it (see below)
```

To measure one, find each edge in turn as in the steps above. Line up in front of or beside the wiper, then jog towards it on one axis at a time: towards it in X from the left (gives `x_min`), from the right (`x_max`), and towards the front in Y from behind it (`y_max`).

### Zones that only apply while printing

Some things should only be off-limits to the print itself. A wiper is the obvious one: start, end and filament-change macros need to reach it, but the print must never touch it. Add `enforce: printing` to the zone:

- **While a print is actively running**, the zone is enforced like any other, including inside macros the print file calls, such as `PRINT_START`.
- **At any other time** (standby, paused, complete, cancelled or error), the zone is off, so any macro or manual move can reach it. That includes filament changes and parking, because a paused print counts as not printing.

Things to know:

- **A wipe inside `PRINT_START` is blocked.** The print is already running when the slicer's start code calls it. Do the wipe before starting the print, or after a `PAUSE`.
- **Mesh and QGL planning still avoid the zone** by default, because they usually run inside `PRINT_START`, while the zone is enforced. If the probe can pass over it, use `probing: allow` (below).
- The KRAP page draws these zones in amber, hatched while they're enforced and dashed while they aren't, and `KRAP_ZONES` and `KRAP_TEST` say whether they apply right now.
- They rely on `print_stats`, which Klipper only has with `[virtual_sdcard]`. Without it, printing-only zones are never enforced.

### Letting the probe pass over a zone

Many wipers are low enough that the toolhead clears them at probing height. By default, bed mesh and QGL still plan around every zone: the mesh scans around it and fills in the points it can't reach. Add `probing: allow` to a zone and:

- **mesh and QGL planning ignore it**, so the mesh measures the bed over it;
- **it doesn't block moves while KRAP runs a bed mesh or QGL**, even during a print;
- **it still blocks everything else**, including the print itself if it's a printing-only zone.

```ini
[krap_redzone wiper]
x_min: 148.5
x_max: 188.5
y_max: 10
enforce: printing
probing: allow
```

**Only use it if the toolhead really clears the obstacle** at your probing height: `horizontal_move_z` in `[bed_mesh]` and `[quad_gantry_level]`, and the scan height for scanning probes. Check by moving the nozzle over it at that height before trusting it. The exemption covers `BED_MESH_CALIBRATE` (when `override_bed_mesh` is on), `KRAP_MESH` and `QUAD_GANTRY_LEVEL`.

### Obstacles that are only low down

If something only sticks up a little (a bed clip, a purge bucket), add `z_max` so the zone only applies below that height:

```ini
[krap_redzone bed_clip]
x_min: 150
x_max: 170
y_max: 8
z_max: 4      # blocked only while the nozzle is below Z4
```

To find `z_max`, park the nozzle just beside the obstacle and jog Z down until the lowest part of the toolhead is level with the top of the obstacle. Read Z.

### Homing past a zone

Homing runs an axis all the way to its endstop, wherever the other axis happens to be. On a printer with at least one red zone, KRAP checks X and Y homes against the zones, in two places:

- **At `G28`, before the home starts.** If the axis being homed would sweep through a zone at the other axis's position, the `G28` is refused, and the motors stay on. In refuse mode (the default) that `G28` hasn't moved anything.
- **Inside the home**, whatever started it. A refusal there stops the home, and Klipper turns the motors off, as for any failed `G28`. Move the toolhead clear and home again.

A refusal looks like this:

```
KRAP: homing Y at X112.50 would cross red zone 'rear_z_post' (X60.00..150.00); move X out of that range first, or set homing_clearance: move with homing_clearance_axes: y
```

The zones that count are the ones that block moves right now: enabled zones, and printing-only zones while a print is running. `probing: allow` makes no difference here, since homing isn't a mesh. With Z homed, a zone that is only low down (`z_max`) blocks only if the toolhead is below it; with Z not homed, every zone counts as full height, except at a `G28` that `[safe_z_home]` or Beacon's homing lifts (below). `KRAP_SET ENABLE=0`, or switching a zone off, turns these checks off too.

A home is judged against every zone once every `require_homed` axis other than the one homing is homed. With the default `xy`, that is the other axis. Before that, a zone counts only once the axes it limits, other than the one homing, are homed (see below). With `require_homed: xyz` and Z not homed, that leaves out every zone with a Z limit.

**Order matters.** A bare `G28` homes X, then Y. Y homes first with `[safe_z_home] home_y_before_x` (Kalico only; mainline's `[safe_z_home]` has no such option), or with Beacon's homing (`[beacon] home_xy_position`) and `[beacon] home_y_before_x` (mainline and Kalico). The `G28` check only judges an axis with what is known before the `G28` starts, so when X homes first, Y is judged inside the home, at the X position X's home ended at. Take the rear post in the example below, in refuse mode, with X homed and standing at X100: `G28 Y` is refused, because Y would home at X100, through the post. A bare `G28` from the same spot runs: X homes first, ends its home on its endstop at X0, clear of the post, and Y homes from there.

**What can't be checked.** A home whose other axis isn't homed can't be protected by either check from a zone that limits that axis: nothing knows where that axis is. On a cold `G28` that is always the first axis to home. A zone that doesn't limit that other axis is still checked, but only by the check inside the home, so a refusal turns the motors off; the check at `G28` doesn't judge such a home. That zone counts once the axes it limits, other than the one homing, are homed, as for ordinary moves: a full-depth bar (X and Z limits, no Y), say, once Z is homed. If the toolhead could be standing where that home would hit something, move it clear by hand first.

`[safe_z_home]` lifts Z by its `z_hop` before homing X and Y, and so does Beacon's homing (`[beacon] home_xy_position`), by its `home_z_hop`. With Z homed and below that lift, the `G28` check judges at the Z before the lift, so for a zone that is only low down it can refuse a home that would pass at the lifted height. Lift Z first. While Z isn't homed, it judges at the lift.

**A low zone where the first axis ends its home.** Take a low zone (`z_max`) that covers the first-homed axis's post-home position (X0, say, when X homes first, to the left), anywhere along the other axis's travel. With a `[safe_z_home]` that lifts (`z_hop` above 0), or Beacon's homing with `home_z_hop` above 0 (Beacon's default is 0), a cold `G28` judges it at that lift: if its top, plus `[krap] margin`, is at or below the lift, it doesn't block; a taller one counts as full height. This needs the `G28` KRAP wraps to be `[safe_z_home]`'s or Beacon's own; a `[gcode_macro G28]` that renames it is fine. If another module takes over `G28` between them, every zone counts as full height. Beacon runs `home_gcode_pre_xy`, `home_gcode_pre_x` and `home_gcode_pre_y` after the lift, and the first-homed axis's `home_gcode_post_x` or `home_gcode_post_y` between the X and Y homes. The check inside a home uses the lift only while Z is still unhomed and the reported Z is still the lift. A hook that changes the reported Z makes that home count every zone as full height. One that marks Z homed (`SET_KINEMATIC_POSITION`, say) has it judged at that Z. A `FORCE_MOVE` of Z isn't seen, since the reported Z doesn't change, so KRAP still judges at the lift.

Without such a lift, every zone counts as full height while Z isn't homed, because the reported Z can be left over from before the motors went off. That is the case with neither `[safe_z_home]` nor Beacon's homing, or with a lift of 0 (`z_hop: 0`, or Beacon's default `home_z_hop`). It is also the case under a `[homing_override]` script that lifts Z and then leaves Z unhomed through its X/Y homes: with `CLEAR_HOMED=Z` after the lift, with `SET_HOMED` without Z, or with a `FORCE_MOVE` lift.

The lift is a height above where the nozzle started, at that XY. If the nozzle could start below the bed (parked over a lower purge bucket, say), or the bed or gantry can be tilted before levelling, keep a low zone's top below the lift by more than that.

A low zone that counts as full height there blocks every cold `G28` (with the default `require_homed`): the check inside the home refuses the second axis, and the motors go off. Moving the toolhead first doesn't help, since a bare `G28` homes the first axis back to the same place, and `homing_clearance: move` refuses it too. Don't shrink or move the zone off the real obstacle to get past this. For now there are two ways through, in a macro:

- **Home one axis at a time**, moving the first one out of the zone's range in between: `G28 X`, then `G1 X…` to a spot clear of the zone, then `G28 Y` and `G28 Z`. The zone stays on, and Y's home is still checked. While Y isn't homed (with the default `require_homed`), KRAP checks that `G1 X` only against zones that limit neither Y nor, while Z isn't homed, Z: not against this zone, so pick a spot you know is clear. Under `[safe_z_home]` or Beacon's homing, each of these `G28`s (`G28 X`, `G28 Y` and `G28 Z`) lifts Z by its lift while Z isn't homed, so Z rises three times before it homes: make sure there's room for that.
- **Switch that zone off around the home**: `KRAP_SET ENABLE=0 ZONE=<name>`, then `G28`, then `KRAP_SET ENABLE=1 ZONE=<name>`. That zone protects nothing during the home. If the `G28` fails, the macro stops there, and the zone stays off until you send `KRAP_SET ENABLE=1 ZONE=<name>`.

If KRAP's homing check itself fails, the home is refused with a message saying so. `KRAP_SET ENABLE=0` turns the zones off until the next restart.

#### Moving clear first (`homing_clearance: move`)

By default (`homing_clearance: refuse`) KRAP only refuses. With `homing_clearance: move`, a `G28` that homes the one axis named in `homing_clearance_axes` (x or y) goes like this, depending on the other axis:

- **The other axis is homed, and this `G28` doesn't home it first** (such as `G28 Y` on a homed printer). If the home would cross a zone, KRAP first moves the other axis to that zone's face **on its own homing side**: the end of the zone its endstop is at. The target doesn't depend on where the toolhead is. This needs the axis being homed and Z homed too; otherwise the `G28` is refused, and the message says what to do.
- **The other axis homes first in this `G28`** (a cold or bare `G28`). Nothing is moved. KRAP works out where the other axis will end its home, and refuses the `G28` before it starts if homing from there would cross a zone.
- **The other axis isn't homed, and this `G28` doesn't home it first.** If any zone applies right now, the `G28` is refused with "home X first" (or Y). So name the axis a `G28` homes second: Y, or X with `home_y_before_x`.

About the move:

- KRAP first lifts Z to `homing_z_hop` if Z is lower (default: `[safe_z_home]`'s `z_hop`, else `[beacon] home_z_hop` if Beacon homes and it is set, else 10; never above the Z travel). That is a height, not a distance: on a re-home above it, the move is made at the current height.
- The move is a straight line along the other axis only. The lift, the move (at the current Z and at the lifted Z) and the home from the target are all checked before anything moves. If any of them would cross a zone, the `G28` is refused and nothing moves.
- KRAP reports it: `KRAP: X 112.50 -> 60.00 before homing Y (red zone 'rear_z_post')`.
- With Z homed and below a low zone's top, a refusal says to lift Z to the zone's top or higher (for a cold `G28` it also offers homing the other axis first and moving it to the zone's face). That is only said when the top is within the Z travel.

Homes of the other axis are still checked as in refuse mode, and the check inside the home stays on for both. `homing_clearance_axes` takes one axis only: a cold `G28` always homes its first axis with the other unknown, so `xy` would refuse every cold `G28`.

**Example: a Trident's rear Z post.** X homes to X0 (left), Y homes to the back, and the rear Z post is in the way from X60 to X150, behind Y200:

```ini
[krap]
homing_clearance: move
homing_clearance_axes: y

[krap_redzone rear_z_post]
x_min: 60
x_max: 150
y_min: 200
```

On a `G28 Y` with X, Y and Z homed and X between 60 and 150, KRAP lifts Z if needed, moves X to 60, then homes Y. A cold `G28` needs no move: X homes first and ends its home left of the post.

`x_min` must be at least X's post-home position plus `margin`. X ends its home on its endstop (`position_endstop`), or, on Kalico with `use_sensorless_homing` (on by default with a virtual endstop), `homing_retract_dist` off it. Any less, and X's home ends inside the post's range: KRAP refuses a cold `G28`, and a `G28 Y` that would need the move too. If X homes to the right instead, the face is `x_max`, which must be at most X's post-home position minus `margin`.

#### `[homing_override]` and `G28` macros

- **`[homing_override]`:** KRAP judges the `G28`s its script sends, each at the positions of that moment, so the script's own moves between homes count. A `G28` the override passes straight through, because it names none of the override's `axes`, is judged itself.
- **`SET_KINEMATIC_POSITION`** marks X, Y and Z homed unless told otherwise (`SET_HOMED` defaults to `xyz`), so KRAP takes the X and Y it sets as real; after motors off they aren't. `[homing_override] set_position_x` and `set_position_y` do the same for X and Y: they mark the axis homed at that position, which may be stale. Either way, a home of an axis marked homed like this is judged from that position, which can be a shorter sweep than the real one. In a homing script, use `SET_KINEMATIC_POSITION Z=0 SET_HOMED=Z`.
- **A `[gcode_macro G28]` with `rename_existing`:** KRAP judges the renamed command the macro calls (for example `G28.1`), not the macro.

Either way, a refusal stops the script or macro at that `G28`, and whatever it did before has already happened. The check inside the home applies too.

### Measuring tips

- **Measure each edge twice**, approaching from a little further away the second time. The two readings should agree within a few tenths of a millimetre.
- **Never measure with the motors off.** Pushing the toolhead by hand loses its position, so the numbers would mean nothing. KRAP only enforces zones once X and Y are homed for the same reason (see `require_homed`). A zone that only limits Z (no X or Y limits) is enforced as soon as Z is homed.
- **Check the homing position.** KRAP can't check every home (see [Homing past a zone](#homing-past-a-zone)), so make sure homing itself doesn't drive into an obstacle.
- **Several obstacles?** Give each its own section with its own name, such as `[krap_redzone front_right]` or `[krap_redzone wiper]`.
- **Check them by eye afterwards** with `KRAP_ZONE_TOUR ZONE=name`. It raises the nozzle to `Z` (10 mm), goes round the zone `CLEARANCE` mm (5) outside it, slowly, and pauses at each corner so you can see how close the nozzle comes to the real obstacle. It does one zone per run, so running the next one is your go-ahead to continue. Sides it can't trace without crossing a zone, or along the edge of travel, are skipped. The normal zone checks stay on throughout. It's meant for checking your measurements, not for finding where a new obstacle is: measure first.

---

## Configuration

Everything lives in `krap/krap.cfg`. Every `[krap]` option is optional.

**One folder for everything KRAP.** KRAP keeps all its files in the `krap/` folder next to `krap.cfg`: the QGL and mesh logs (`krap_qgl.json`, `krap_mesh.json`), speed test results (`krap_scan_speed.csv` / `.json`) and the slicer and CAD exports. Nothing ends up loose in your config folder. Files left loose by older versions are moved in at startup (never over a file that's already there). `data_folder:` in `[krap]` changes the folder; it's relative to the config folder.

```ini
[krap]
#enabled: True            # master switch (KRAP_SET ENABLE=0/1 at runtime)
#margin: 0                # mm added around every zone
#require_homed: xy        # zones are enforced once these axes are homed
#                           (or once the axes a zone limits are: a Z-only zone needs Z)
#override_bed_mesh: True  # BED_MESH_CALIBRATE from anywhere goes through KRAP
#full_mesh: continuous    # continuous | multi | single (see Bed mesh)
#max_scans: 4             # most scans a multi mesh may use
#mesh_accel: 0            # acceleration for BED_MESH_CALIBRATE only, put back after (0 = leave it)
#mesh_max_age: 0          # hours; check a mesh loaded with BED_MESH_PROFILE LOAD
#mesh_max_temp_diff: 0    # bed C; ...or made at a different bed temperature (0 = off)
#mesh_stale_action: warn  # warn, error (stop the macro) or rescan
#qgl_log: False           # log QGL runs (needed to learn the gantry corners)
#qgl_data_file:           # where the QGL log is kept (default: krap/krap_qgl.json)
#resonance_z: 20          # Z for [resonance_tester] probe_points: krap
#homing_clearance: refuse     # refuse | move
#homing_clearance_axes:       # move mode only, and required there: the one axis (x or y)
#                             # whose home first moves the other axis clear
#homing_z_hop:                # move mode: lift to this Z first if lower
#                             # (default: [safe_z_home] z_hop if set, else
#                             # [beacon] home_z_hop if Beacon homes and sets it,
#                             # else 10)

# Planner
#bed_min: 0,0             # bed corners in machine coordinates
#bed_max: 337,347         #   (default: the X/Y travel limits)
#probe_inset: 5           # keep the probe this far inside the bed edge
#probe_offset: 0,29.5     # default: read from your probe section
#mesh_direction: x        # default: [beacon] mesh_main_direction
#mesh_overscan: 1         # default: [beacon] mesh_overscan
#mesh_spacing: 5.2,3.9    # mm between points; default: from probe_count.
                          #   PROBE_COUNT= on the command still wins
#adaptive_margin: 5       # KRAP_MESH ADAPTIVE=1 margin around objects

[krap_redzone front_left]
x_max: 19
y_max: 27
#z_min / z_max            # leave out = every height
#enforce: always          # or "printing": only while a print is running
#probing: avoid           # or "allow": bed mesh and QGL may pass over it
#enabled: True            # start disabled with False
```

### Bed limits

If your nozzle can travel past the edge of the bed, set `bed_min` and `bed_max` to where the bed actually is. KRAP then keeps the probe on the bed (minus `probe_inset`) when planning meshes and QGL points. If you leave them out, the bed is assumed to cover the full travel.

### Placeholders: let KRAP fill in your config

Instead of working out mesh limits, QGL points and homing positions yourself, write `krap`:

```ini
[bed_mesh]
mesh_min: krap
mesh_max: krap
zero_reference_position: krap   # the Z homing spot

[quad_gantry_level]
points: krap
gantry_corners: krap    # only after learning them, see QGL

[beacon]                # or [safe_z_home]
home_xy_position: krap  # the Z homing spot (see below)

[resonance_tester]
probe_points: krap      # the centre of travel, at Z resonance_z (20)
```

At startup KRAP replaces each `krap` with values planned from your zones, bed limits and probe offset, before Klipper reads those sections. Change a zone, restart, and everything follows. This only works if `[include krap/krap.cfg]` comes **before** those sections, so make it the first line of `printer.cfg`.

The **Z homing spot** is where the probe measures Z: the centre of the bed. The nozzle sits one probe offset away from it. The sections mean different things by `home_xy_position`, and KRAP fills each one accordingly:

- `[beacon]` and `zero_reference_position` get the probe spot. Beacon moves the nozzle so the probe is over it (proximity homing), or puts the nozzle on it (contact homing).
- `[safe_z_home]` gets the nozzle spot, so the probe lands on the probe spot.

Either way the mesh's zero is the spot Z was homed on. If the nozzle would be in a red zone (with a Beacon: at either spot), or the probe off the bed, KRAP uses the nearest spot where everything is fine. The **resonance point** is the centre of travel, moved the same way if it's in a zone. `KRAP_CALC` prints both, and `KRAP_CENTER` drives the toolhead to either one.

On Kalico you can also use `${krap.mesh_min}`, `${krap.mesh_max}`, `${krap.qgl_points}`, `${krap.home_xy}` (nozzle spot), `${krap.home_probe_xy}` (probe spot) and `${krap.resonance_point}` anywhere Kalico allows `${section.option}`.

---

## Bed mesh

With `override_bed_mesh: True` (the default), **every** `BED_MESH_CALIBRATE` goes through KRAP: from Mainsail, KlipperScreen, HelixScreen, your print-start macro or the slicer. You don't need to change any macros.

| You send | KRAP does |
|---|---|
| `BED_MESH_CALIBRATE` | full bed mesh, avoiding the zones (see below) |
| `BED_MESH_CALIBRATE ADAPTIVE=1` | mesh only where the print is, kept inside the safe area |
| `BED_MESH_CALIBRATE MESH_MIN=… MESH_MAX=…` | your area, trimmed to the safe area if needed |
| anything with `MESH_RADIUS` (round beds) | passed straight through untouched |
| any mesh while KRAP is off (`KRAP_SET ENABLE=0`) | one scan of the largest area clear of the zones, so a forgotten `ENABLE=0` can't mesh into them |

### Full-bed modes (`full_mesh`)

- **`continuous`** (default, scanning probes): one scan of the whole bed. Rows near the obstacles get shorter to squeeze between them, and the few points the probe can't reach are filled in (see below). Works with Beacon's own scan, and with probes using the `rapid_scan` mesh method on Klipper or Kalico, including eddy-ng (on mainline Klipper, with eddy-ng's `bed_mesh.py` patch installed).
- **`multi`**: several rectangular meshes, each clear of the zones, stitched into one, then the gaps are filled the same way. Each later scan is levelled to the earlier ones over the points they share. The console says how many points that was and how well they agree afterwards, with a `!!` warning when there are fewer than 3 or they differ by more than 0.03 mm (a weak seam), or when a scan shares none. Used automatically for probes that can't do a continuous scan.
- **`single`**: one plain rectangle, the largest the probe can reach without entering a zone. No filling.

**Filling the unreachable points.** Each one gets a surface fitted to its 20 nearest measured points: a plane, or a gentle curve on a coarse mesh where those points are spread over more than 40 mm. The value is kept within the measured range. This was checked by hiding corner-shaped patches of a real 51 × 71 mesh, also thinned to 26 × 36, 17 × 24 and 11 × 15, and filling them back in. Typical error was 5–8 µm, about half that of the old slope-continuation fill. The worst cases were 40–75 µm: a third of the old fill's worst on the dense mesh, and about the same on the thinned ones. Filled points are still a guess, so the KRAP page leaves them out of its numbers.

### Scanning around obstacles

A continuous scan doesn't have to give up on rows an obstacle cuts in two. Where a zone sits in the middle of an edge, like a wiper, KRAP scans the stretch on one side, detours around the zone along a clear row, scans the other side, then carries on. Only the points the probe truly can't reach are filled in. This works for Beacon scans and for `rapid_scan` probes.

### Zones the probe can pass over

By default the mesh plans around **every** zone, including [printing-only](#zones-that-only-apply-while-printing) ones, because meshing usually runs inside `PRINT_START`, while the print is already running. If the toolhead clears a zone at probing height, such as a low wiper, add `probing: allow` to it. The mesh then measures straight over it, and the zone doesn't block the mesh's moves. See [Letting the probe pass over a zone](#letting-the-probe-pass-over-a-zone).

### Checking a reused mesh (optional)

If your print start loads a saved mesh (`BED_MESH_PROFILE LOAD=…`) instead of making a new one, KRAP can check it's still fit to use. KRAP notes when, and at what bed temperature, each mesh it runs was made. Set `mesh_max_age` (hours) and/or `mesh_max_temp_diff` (°C) in `[krap]`, and loading a mesh that's older, or that was made at a bed temperature further away than that from now, does what `mesh_stale_action` says: `warn` (the default) loads it and prints a warning, `error` stops the macro without loading it, and `rescan` makes the mesh again instead of loading the old one. A mesh KRAP has no record of (one made before this, or one replaced since) counts as stale. Both are off unless you set them; if you mesh right before every print, you don't need this.

### The result

Whichever mode is used, the result is a normal Klipper mesh profile that Mainsail displays as usual. Mainsail can't tell which points were filled in, so use the [KRAP page's heightmap](#the-krap-page) for that.

Beacon users keep Beacon's features: multiple passes (`mesh_runs`), averaging, zero reference and so on. KRAP only changes where the probe goes.

Adaptive meshes made by Klipper or Beacon aren't saved as a profile. When KRAP has to work out the adaptive area itself (probes that can't do it safely on their own), the mesh is kept as `krap_adaptive` so it doesn't replace `default`. `SAVE_CONFIG` then saves it too; remove it with `BED_MESH_PROFILE REMOVE=krap_adaptive` if you don't want it.

### Finding your fastest accurate scan speed

> **This branch (`scan-lab`)** adds the scan tests below: `KRAP_SCAN_SPEED_TEST`, `KRAP_SCAN_TEST` and `KRAP_MESH_DENSITY`. They live in `klippy/krap_lab.py`, which KRAP loads by itself when the file sits next to `krap.py` (`install.sh` links it). On `main` the file and these commands aren't there. To have Moonraker update from this branch, add `primary_branch: scan-lab` to `[update_manager krap]`.

`KRAP_SCAN_SPEED_TEST` works out how fast your scanning probe (Beacon, or a `rapid_scan` probe) can scan before the mesh gets less accurate:

1. It scans a test area in the middle of the bed twice, slowly (`REF_SPEED`, 20 mm/s). The area is up to 200 × 120 mm, always inside the zone-safe mesh area, and includes your `zero_reference_position`. The difference between the two slow scans is your probe's own noise.
2. It scans the same area at rising speeds (50 mm/s up to your `max_velocity`) and compares each scan with the average of the two slow ones.
3. Before judging, it removes drift: an overall height offset and any tilt across the area. Over the minutes the test takes, temperatures change and the toolhead, gantry and bed move a little. That shows up as offset and tilt and has nothing to do with speed.
4. A speed passes if what's left is under `TOLERANCE` (0.010 mm RMS, or twice the probe's noise if that's bigger), both overall and at the row ends where the toolhead turns round, with no point off by more than `MAX_DEVIATION` (0.025 mm).
5. It recommends the fastest speed where every speed up to it passed, for `speed:` in `[bed_mesh]`.

The defaults are set for printing. A good first layer has a margin of roughly ±0.02 mm, so a scan that's a few microns off makes no visible difference. A good scanning probe often passes at every speed, and then the speed comes down to how long you want meshes to take and how hard you're happy for the toolhead to turn round at the row ends. Lower `TOLERANCE` and `MAX_DEVIATION` if you want to see where the probe's own limit is.

Home first and let things settle (bed at temperature for a few minutes, nozzle either cold or held at a steady temperature) so there's less drift. The test takes a few minutes, mostly the slow scans. Your loaded mesh is restored afterwards.

**Results.** The console gets one line per speed: pass or FAIL, then the average and maximum height difference from the slow scans (in mm, drift removed), with the maximum also shown as a percentage of a 0.2 mm layer to put it in scale (`LAYER_HEIGHT=` changes the layer it compares against; it doesn't affect pass or fail). Then you get the recommendation, and a note if the surface drifted noticeably during the test. The details go to two files in the `krap/` folder:

- `krap_scan_speed.csv`, one row per scan, ready for a spreadsheet: pass/fail, average, max, RMS overall, at the row ends and in the middle, offset, tilt X/Y, scan lag, scan time, the probe's sample counts, and bed, nozzle and Beacon coil temperatures at the start and end.
- `krap_scan_speed.json`, the same plus every scan's full height matrix.

What the extra columns mean:

- **offset**: the whole surface moved up or down. Normal sensor drift.
- **tilt X / Y**: the difference slopes across the area, usually from things warming up or cooling down. If the drift check (below) shows a similar tilt, it's drift, not speed.
- **row ends / middle**: error where the toolhead turns round at the end of each row versus along the straight part. Row ends usually get worse first as speed rises.
- **scan lag**: the readings land a little after the point they were taken at, so alternate rows (scanned in opposite directions) shift opposite ways. A lag that grows steadily with speed is a real speed limit. If it jumps around, it's noise.

Unless you add `DRIFT_CHECK=0`, the test finishes with one more slow scan, `krap_speed_ref_end`. Comparing it with the first slow scans shows how much things moved during the test, with no speed involved.

**Chart on the KRAP page.** After a test, a *Scan speed test* card appears on the KRAP page (until the next restart). It plots average, max, row-end and middle error against speed, with the pass limits and the recommended speed marked. Hover a speed to see its numbers, or click it to open its heightmap difference in the compare view.

Every scan is kept for the session as its own mesh profile: `krap_speed_ref_a` and `krap_speed_ref_b` (the slow scans), then `krap_speed_0050`, `krap_speed_0075` and so on. A new test replaces them. They'd be written into `printer.cfg` by `SAVE_CONFIG`, so remove them first with `KRAP_SCAN_SPEED_TEST CLEAR=1`.

**Comparing meshes on the KRAP page.** On the heightmap card, tick *compare two meshes* and pick two profiles, for example `krap_speed_0500` minus `krap_speed_ref_a`. The map then shows the difference (red higher, blue lower, on a scale centred on zero) with RMS, worst point, offset removed, tilt, scan lag and RMS without tilt. It works with any two saved meshes, not just speed test ones.

Options: `SPEEDS=100,200,400` to choose speeds (or `SPEED_MIN=100 SPEED_MAX=1200 STEPS=8` for an even spread), `REF_SPEED=`, `TOLERANCE=`, `MAX_DEVIATION=`, `WIDTH=`/`HEIGHT=` for the test area, and `ROWS=`. Speeds the toolhead can't reach within each row, because of your acceleration, are flagged, since they weren't really tested at full speed.

### Mesh experiments

A few more tests for anyone curious about how far a scanning probe can be pushed. They all scan the same test area as the speed test, compare against slow reference scans with drift (offset and tilt) removed, print one line per result with the average and maximum difference (and the maximum as a share of a 0.2 mm layer), and write `krap_scan_test_<name>.csv` / `.json` to the `krap/` folder. The results also appear in a *Mesh experiments* card on the KRAP page until the next restart. Every scan is kept as a `krap_test_*` mesh for the compare view; `KRAP_SCAN_TEST CLEAR=1` removes them before `SAVE_CONFIG`.

- **`KRAP_SCAN_TEST TEST=direction`** (Beacon only): scans along X, then along Y, then both again, at your mesh speed (`SPEED=` to change). It reports each direction on its own, X twice averaged, X and Y crossed, and all four averaged, plus how much the X and Y passes disagree. An error that depends on direction (a reading delay, say) flips sign between them, so crossing should beat scanning the same way twice if there's any to cancel. The area is kept 10 mm further inside the safe area, because Beacon's turns overshoot the area a little in whichever direction it's scanning.
- **`KRAP_SCAN_TEST TEST=overlap`**: one run at your mesh speed, then 2 runs at twice the speed and 3 runs at three times (about the same time each), with a single run at those speeds for comparison. `RUNS=1,2,4` picks the run counts. Beacon reverses its path on every other run and takes the median of all readings at each point, so it cancels direction errors as well as averaging noise. On `rapid_scan` probes KRAP averages separate scans itself.
- **`KRAP_SCAN_TEST TEST=height`**: scans at your normal height, half a millimetre lower and a millimetre higher (`HEIGHTS=1.5,3` to choose), then at the normal height again to measure repeat noise. If the probe's distance model is slightly off, the bed's shape reads a little larger or smaller at different heights: the test fits that as a percentage ("features read +1.2% larger") and shows what's left once it's taken out. Heights outside the probe's calibrated range are skipped. On Beacon it changes `trigger_distance` for the scan only; on `rapid_scan` probes give `HEIGHTS=normal,other,...` and it uses `HORIZONTAL_MOVE_Z`.
- **`KRAP_SCAN_TEST TEST=accel`**: the same fast scan at several acceleration limits, at your mesh speed or `SPEED=`. By default it tests 2000, 5000, 10000 and 20000 below your current limit, plus the limit itself; `ACCELS=3000,6000` picks them, or `ACCEL_MIN=2000 STEPS=10` spreads 10 evenly up to your limit (`ACCEL_MAX=` to stop lower). For each it reports how far the toolhead travels before it reaches full speed (the same again to stop), and how much of each row runs at full speed, or the top speed it actually reaches when the rows are too short. The time is each whole scan, to weigh accuracy against time. Acceleration mostly changes the error at the row ends, where the toolhead turns round, so each line also gives the row-end and middle error separately, plus a note when the toolhead barely reaches full speed along a row. Your acceleration limit is put back afterwards, even if a scan fails.
  Acceleration mostly affects scan accuracy along the whole row, and above about 10000 the time saved gets small. To scan at a lower acceleration than you print with, set `mesh_accel` in `[krap]`: every `BED_MESH_CALIBRATE` that goes through KRAP runs at that acceleration and puts yours back afterwards (even if the mesh fails). The scan tests use the acceleration set at the time, so the accel test can vary it.
- **`KRAP_SCAN_TEST TEST=warp`**: how the bed and frame change shape as they heat. Start it right after you start heating, or give `BED_TEMP=` and it sets the bed and starts the clock. It makes a quick, coarse scan of the whole safe area (5 rows; `ROWS=` to change) every `INTERVAL` minutes (3), and in between parks the probe up at `PARK_Z` (50) over the corner of travel furthest from the bed, so the probe itself warms as little as possible. Each line shows how much the shape changed since the last scan (offset left out: Z homing takes care of the whole bed moving). It stops once the shape has changed less than `TOLERANCE` (0.010 mm) since both of the previous two scans, or at `MAX_TIME` (45 minutes), and reports how long a soak it takes before a mesh stays within tolerance. The probe's temperature is logged too; if it still warmed noticeably, run `TEST=probe` to see how much of the change that explains. The KRAP page charts how far off a mesh made at each time would be by the end. Klipper can't stop a running command short of an emergency stop, which is why `MAX_TIME` is there.
- **`KRAP_SCAN_TEST TEST=probe`** (Beacon with contact mode): Beacon's reading against the truth as its coil warms. The nozzle hovers at `HOVER` (your scan height) with the probe over one spot (the zero reference, or `X=` `Y=`), and KRAP reads it every `INTERVAL` seconds (10). Every `STEP` degrees (5) of coil temperature it does a contact tap on that same spot, which measures the real distance; reading minus real distance is the probe's own drift, with the bed and frame moving taken out. It stops when the coil temperature levels off (less than 1 °C over `STABLE_TIME`, 5 minutes) or at `MAX_TIME` (60), and reports the drift in µm per °C and as a share of a layer, with a chart on the KRAP page. Run it after `TEST=warp` has settled, with the bed hot and the nozzle cold: contact taps need the hotend below Beacon's limit, and KRAP refuses to start within 10 °C of it. Beacon's own temperature compensation is part of what's measured. Each tap is Beacon's own contact probe: it taps `SAMPLES` times and retries when they spread wider than `SAMPLES_TOLERANCE` (both from your Beacon config unless you give them); the test shows how closely each tap's samples agreed and any retries, so you can see how good the reference is. If a tap fails for good, the test stops with Beacon's error but keeps and writes everything measured up to then (the warp test does the same).
- **`KRAP_MESH_DENSITY [PROFILE=]`** works out how many points a mesh really needs, without scanning. It takes a dense saved mesh (yours, or make one with `BED_MESH_CALIBRATE PROBE_COUNT=51,71 PROFILE=dense`), thins it out to wider spacings, and uses Klipper's own interpolation to measure how far each thinner mesh lands from the measured points. It checks two cases: rows only (for scanning probes, points along a row cost almost nothing, rows cost time) and both directions (for probes that tap each point). It recommends the widest spacing where it and every finer one keep 99% of points within `TOLERANCE` (0.010 mm), with a rough scan time. Slope-filled points are left out of the scoring.

- **`KRAP_MESH_SHAPE [PROFILE=] [NOTE=]`** splits a saved mesh into tilt (left to right, front to back), bow along X and along Y (edges against the middle), twist (the saddle that frame or gantry racking makes) and whatever's left, all in mm. It doesn't scan. Each run adds a line to `krap_mesh_shape.csv`, so you can compare before and after changing the gantry, the bed mounting and so on; `NOTE=` (one word) labels the run. Slope-filled points are left out.

On the compare view, points KRAP filled in (in either mesh) are now left out of the numbers too, so the extrapolated corners don't count as the "worst" point.

---

## QGL

### Safe probe points

`points: krap` in `[quad_gantry_level]` places the four QGL probe points as far apart as possible, with the probe inside the bed and the **nozzle** (QGL moves the nozzle, not the probe) clear of every zone. `KRAP_CALC` prints them if you'd rather paste numbers. Zones with `probing: allow` are ignored here too, and don't block QGL's moves. QGL flies straight from wherever the toolhead is to its first point, so KRAP first takes it there along a zone-safe route (raised to `horizontal_move_z`).

### Learning the gantry corners (optional)

QGL works out each Z motor's correction from `gantry_corners`: where the gantry pivots on each Z drive. Stock values are often a guess, and a wrong guess means extra QGL passes. KRAP can learn the real pivots from your own QGL runs:

1. Set `qgl_log: True` in `[krap]` and restart.
2. Run `QUAD_GANTRY_LEVEL` a few times, ideally starting from a tilted gantry: turn the motors off, nudge one corner, home, then QGL.
3. Run `KRAP_QGL_CORNERS` to see the fitted corners, their uncertainty, and how much a first correction would leave over with the current and fitted corners. That last estimate comes from the fit itself, so it also checks the fit on runs it hasn't seen. Each run is left out in turn, the corners are fitted from the rest, and KRAP reports how well they predict the left-out run's corrections, next to your current corners, plus how much the corners moved between those fits. A fit that predicts runs it never saw, and barely moves, is one to trust.
4. When it says the fit is trusted, run `KRAP_QGL_CORNERS APPLY=1`, then set `gantry_corners: krap` in `[quad_gantry_level]` so they're used after every restart.

`KRAP_QGL_LOG` lists recent runs (each pass's range, which corner was furthest out) and checks each Z motor for **slack**: a motor that consistently moves a little more or less than asked when going down. A motor flagged there is worth checking for belt tension or a loose pulley.

Logging is **off by default** and stays on your printer. Data is kept in `krap/krap_qgl.json`.

---

## Park and purge

Add `[krap_purge]` to `krap.cfg` (the template has every option, commented) and restart. You get:

| Command | KAMP name | What it does |
|---|---|---|
| `KRAP_PARKING` | `SMART_PARK` | park at the start of the planned purge, at `park_height`, ready to heat up there |
| `PURGE_KRAP` | `LINE_PURGE` | draw the purge next to the print |

The KAMP names are added only if nothing else uses them. If KAMP is installed, its macros are left alone and KRAP logs a warning; set `kamp_aliases: force` to replace them, or `off` to never add them. Any `[krap_purge]` option you don't set falls back to KAMP's `_KAMP_Settings` value when KAMP is installed (`purge_height`, `purge_margin`, `purge_amount`, `flow_rate`, `tip_distance`, `smart_park_height`), so switching over needs no retuning.

Use them in your start macro where KAMP's would go, after the bed mesh, with the nozzle hot:

```
KRAP_PARKING        ; while heating
...
PURGE_KRAP
```

### Where the purge goes

KRAP uses the print's objects (`[exclude_object]`, which needs object labelling turned on in the slicer) and finds a spot that:

- stays `margin` away from the print, and `edge_margin` from the bed edge and from every enabled red zone, printing-only ones included, since the print is running;
- prefers the **front** of the print, **centred on the middle of the bed's X axis**;
- falls back to the sides or the back, then anywhere on the bed that fits.

Change the preferences with `side` (front, back, left, right, any), `align` (`bed` centre or `print` centre) and `direction` (`+x`, `-x`, `+y`, `-y`, or `auto`), or pin it with `location: X,Y`. `SHAPE`, `SIDE`, `DIRECTION`, `LOCATION` and `PRINT_TIME` also work as parameters for a single purge, for example `PURGE_KRAP SHAPE=squiggle SIDE=left`.

**Try it without printing:** `PURGE_KRAP PREVIEW=1` plans the purge and draws it on the KRAP page map (Purge layer) without moving anything. With no print running there are no objects, so it plans for an empty bed: front and centre. During a print (or a paused one) it plans around that print's objects.

### Shapes

| `shape` | What it draws | Bigger print | Longer print |
|---|---|---|---|
| `line` | KAMP's purge line, 1 mm of filament per mm | longer: 15 to 30 mm | fatter |
| `squiggle` | a zigzag | longer: 15 to 30 mm | taller zigzags |
| `dick` | exactly what you think: side on, symmetrical, in one stroke | longer shaft | bigger lobes |
| `krap` | the emoji pile, outlined flat: three rounded tiers and a tip, about 20 mm wide | wider and taller | wider and taller |
| `krap_3d` | a real little pile without moving in X or Y: three dabs in one spot, each extruded while the nozzle rises, biggest first (`pile_amount`, 12 mm of filament) | more filament, taller tiers | more filament, taller tiers |
| `svg` | your own drawing from `svg_file` | bigger (`svg_scale`) | bigger (`svg_scale`) |
| `excit3d` | the Excit3D logo: nozzle, lettering and swoosh, `svg_size` wide (30 mm, about 53 mm of filament) | bigger (`svg_scale`) | bigger (`svg_scale`) |

With scaling off, the line and squiggle are `amount` long (30 mm, like KAMP), and everything else is the middle size.

The line puts down `line_extrusion` mm of filament per mm (1.0). The squiggle's zigzags are `squiggle_height` tall (4 mm) and `squiggle_pitch` long (4 mm per full zigzag).

`svg` draws every outline in the file (paths, polygons, circles, rectangles and so on, with transforms), scaled so its largest side is `svg_size` mm. That's how to purge a printer logo: export it as an SVG and point `svg_file` at it.

`excit3d` is built in, so it needs no file. It's drawn in a set order so the detail comes out clean: the swoosh first, as one thick line (as wide as the swoosh plus a line, about 0.9 mm at 30 mm, drawn slower so the flow stays the same) from its right end to the left, which is where the hotend finishes priming; then the nozzle, which starts right where the swoosh ends; then the lettering in reading order, E x c i t 3 D. The swoosh still touches the letters, as it does in the logo. Logos always stay the right way up (it only turns if you give `DIRECTION=`).

`krap_3d` stands about 2.5 mm off the bed and takes about 2.5 seconds at a 12 mm³/s flow rate. The plastic decides its exact shape, so every pile is a little different. It's placed like any other purge, away from the print, and afterwards KRAP lifts straight up to snap it off the nozzle instead of wiping.

### Scaling to the print

Off by default. With `scale_size: True`, the print's longest side is placed within `size_range` (30 to 250 mm by default): the smallest print gets the smallest purge, the biggest gets the biggest. With `scale_time: True`, the slicer's time estimate is used the same way, within `time_range` (15 minutes to 8 hours). Line and squiggle lengths run from `min_length` (15 mm) to `amount` (30 mm); the other dimensions from 0.7x to 1.3x (`scale_range`). KRAP reads the estimate from the G-code file's comments (PrusaSlicer, SuperSlicer, OrcaSlicer, Cura and Simplify3D formats), or you can pass it: `PURGE_KRAP PRINT_TIME=2h30m`.

### Good to know

- The fat KAMP-style line needs `max_extrude_cross_section: 5` in `[extruder]`, just like KAMP. Without it, KRAP thins the line to fit and tells you.
- The purge is checked against the red zones like every other move, so a bad setting fails safely instead of crashing. If a move is refused, your G-code state (absolute/relative, speed and flow factors) is still put back.
- Park and purge positions are machine positions: an X/Y `SET_GCODE_OFFSET` or `G92` shift is taken out, so the purge lands where it was planned. A Z offset (babystepping) still applies, as it does to the first layer.
- The purge runs at 100% speed and flow whatever `M220`/`M221` (or Mainsail's sliders) are set to, so it extrudes what was planned at the flow rate planned; your settings come back afterwards.

---

## Slicer export

KRAP stops a bad move at the printer, which saves the hardware but fails the print. Giving the slicer the same zones means it never plans that move in the first place.

Run `KRAP_EXPORT`, or press **Export files** on the KRAP page. It writes these to the `krap/` folder, where you can download them from Mainsail's file manager or the links on the page:

| File | Use it for |
|---|---|
| `krap_slicer_orca_volumes.txt` | **OrcaSlicer 2.5+**: paste into Printer settings → Basic information → Printable space → **Toolhead collision volumes** (Advanced mode). Orca routes travel moves around them, cuts brims and supports back, and won't let you place a model in one. |
| `krap_bed_shape.stl` | **Any slicer, custom bed shape**: Printer settings → Bed shape → Shape: **Custom**. The bed outline with each zone cut out as a notch, in printer coordinates. The slicer won't let a model sit in a notch or print there. Travel moves aren't rerouted. |
| `krap_bed_model.stl` | **Any slicer, custom bed model**: Printer settings → Bed shape → **Model**. A plate the size of your bed with a block on each zone, centred so it lines itself up. Visual only. |
| `krap_cad_keepout.stl` / `krap_cad_keepout.step` | **CAD keep-out reference**: one solid per zone, in printer coordinates, from Z0 to the top of the Z travel, for designing parts around the obstacles. |

Shape and model work together: load the shape to keep prints out of the zones, and the model to see them.

**Don't import the zones as a model.** Slicers move imported models to the middle of the bed and would try to print them. Use the collision-volume text or the bed model as described.

For the bed model to line up, the slicer's bed shape must match KRAP's bed: the same size and origin. That's the travel area, or `bed_min`/`bed_max` if you set them. `KRAP_EXPORT` prints the size it used. Zone blocks are 10 mm tall, or the zone's `z_max` if lower, so they're visible without filling the view.

The Orca text is also shown live on the KRAP page with a copy button, so you don't need to export just for that.

How zones are exported:

- **Margin included:** the boxes are the shape KRAP actually enforces.
- **Open-ended sides are cut at the travel limits.** A zone with only `x_max` and `y_max` becomes a box from the corner of the machine. A zone with no Z limits runs from Z0 to the top of the Z travel, which Orca writes as a full-height volume.
- **The bed shape can only notch zones that reach the bed edge.** Slicers use just the outer outline, so a zone in the middle of the bed would be a hole. `KRAP_EXPORT` lists any zone it had to leave out. If zones split the bed into separate pieces (pieces that only touch at a corner count as separate), the shape is the largest piece. KRAP checks the outline against the zones before writing it.
- Zones you've switched off (`enabled: False` or `KRAP_SET`) are left out.
- **Printing-only zones are included.** Slicer volumes only apply to the print, which is exactly when those zones are enforced.

Slicers in the PrusaSlicer family (PrusaSlicer, SuperSlicer, preFlight) have no separate keep-out feature, so the bed shape does that job there. Tested in preFlight: a model placed in a notch won't slice. KRAP still enforces the zones at the printer.

Orca doesn't check moves inside firmware macros such as `PRINT_START`. That's still KRAP's job.

---

## The KRAP page

Open **KRAP** in Mainsail's sidebar, or go to `http://<printer>/server/krap`.

- **Map:** travel, bed, probe reach, red zones (printing-only ones in amber: hatched while enforced, dashed while not), the last planned purge, the planned mesh (scan path or scan rectangles, with filled-in points marked), the last mesh, QGL points (nozzle and probe), print objects and the toolhead, live. Hover for coordinates and whether that spot is blocked.
- **Red zones:** turn zones on and off without a restart. Turning one off asks for confirmation. Printing-only zones are tagged "while printing" and say whether they're enforced right now; zones with `probing: allow` are tagged "probing passes over".
- **Machine / Mesh plan / QGL points:** what KRAP planned and where each value came from (including the Z homing spot and the resonance point), with ready-to-paste config.
- **Slicer export:** the zones as OrcaSlicer collision volumes, ready to copy, and a button that writes the bed shape, bed model and CAD files.
- **Heightmap:** the loaded mesh profile, top-down, with the filled-in points left out. The colour scale and the range only use measured points. Hover for values; tick the box to show the filled points hatched.

![Heightmap with filled points shown](docs/heightmap.png)

The page only uses Moonraker's normal printer API. If it says Moonraker refused the request, add your computer to `trusted_clients` in `moonraker.conf`.

---

## Commands

| Command | What it does |
|---|---|
| `KRAP_ZONES` | list the red zones (margin included), whether each is on, and whether printing-only zones apply right now |
| `KRAP_SET ENABLE=0\|1 [ZONE=name]` | turn all zones, or one zone, off or on until restart |
| `KRAP_TEST X= Y= [Z=] [X0= Y0= Z0=]` | check whether a move (from the current position, or from X0/Y0/Z0) would enter a zone, without moving; also says if a printing-only zone would block it during a print |
| `KRAP_CALC` | print the plan: probe reach, mesh area, QGL points, filled placeholders |
| `KRAP_MESH [ADAPTIVE=1] [...]` | red-zone-safe mesh; the same as `BED_MESH_CALIBRATE` when `override_bed_mesh` is on |
| `KRAP_QGL_CORNERS [APPLY=1] [RESET=1]` | fit the QGL gantry corners from logged runs; apply them, or clear the data |
| `KRAP_QGL_LOG [COUNT=n]` | recent QGL runs and the Z motor slack check |
| `KRAP_PARKING` | park at the start of the planned purge (KAMP: `SMART_PARK`) |
| `PURGE_KRAP [SHAPE=] [SIDE=] [DIRECTION=] [LOCATION=x,y] [PRINT_TIME=] [PREVIEW=1]` | adaptive purge next to the print (KAMP: `LINE_PURGE`) |
| `KRAP_SCAN_SPEED_TEST [SPEEDS= or SPEED_MIN= SPEED_MAX= STEPS=] [REF_SPEED=] [TOLERANCE=] [MAX_DEVIATION=] [DRIFT_CHECK=] [LAYER_HEIGHT=]` | find the fastest scan speed that still matches a slow scan; keeps each scan as a `krap_speed_*` mesh (`CLEAR=1` removes them); writes details to `krap_scan_speed.csv` and `.json`, and a chart on the KRAP page |
| `KRAP_CENTER [TARGET=bed\|travel]` | move the toolhead to the Z homing spot (bed centre) or the centre of travel, around the zones |
| `KRAP_SCAN_TEST TEST=direction\|overlap\|height\|accel\|warp\|probe` | mesh experiments: X vs Y passes, more runs at higher speed, scan height, scan acceleration, bed warping as it heats, probe drift as it warms; `CLEAR=1` removes the `krap_test_*` meshes |
| `KRAP_MESH_DENSITY [PROFILE=] [TOLERANCE=]` | how many mesh points are really needed, worked out from a dense saved mesh |
| `KRAP_MESH_SHAPE [PROFILE=] [NOTE=]` | split a saved mesh into tilt, bow, twist and the rest; keeps a history in `krap_mesh_shape.csv` |
| `KRAP_ZONE_TOUR ZONE= [CLEARANCE=5] [Z=10] [SPEED=20] [PAUSE=2]` | trace round one zone, `CLEARANCE` mm outside it, pausing at each corner, to check it by eye |
| `KRAP_EXPORT` | write the zones as OrcaSlicer collision volumes, a slicer bed shape and bed model, and CAD keep-out files into the `krap/` folder |

---

## Updating and uninstalling

If you let the installer add KRAP to Moonraker's update manager, KRAP shows up in Mainsail's **Machine → Update Manager** like everything else. (That needs this repository to be public.) Otherwise:

```bash
cd ~/KRAP && git pull
```

Then restart Klipper. Updating never touches your `krap.cfg`. After updating from a version that kept its files loose in the config folder, run `~/KRAP/install.sh` once to move `krap.cfg` into `krap/` too; KRAP moves its other files itself.

To clear KRAP off your printer:

```bash
~/KRAP/install.sh --uninstall
```

This removes the links, the git excludes and the sidebar entry. It deliberately leaves your config alone. Then:

- remove `[include krap/krap.cfg]` from `printer.cfg`, and replace any `krap` placeholders with numbers **first**, or Klipper won't start;
- remove `[krap_ui]` and `[update_manager krap]` from `moonraker.conf`;
- delete the `krap/` folder in your config folder (config, logs and exports) and `~/KRAP` if you like.

---

## Troubleshooting (when KRAP hits the fan)

- **Klipper won't start: "`gantry_corners` is 'krap' but…"**: there's not enough learned QGL data yet. Put numbers back in `gantry_corners`, turn on `qgl_log`, run a few QGLs, then switch back.
- **"Can not update MCU … as it is shutdown" after a restart**: the MCU was already in shutdown when Klipper restarted. Send `FIRMWARE_RESTART`.
- **A move I expected to work is refused**: `KRAP_TEST` with the move's start and end shows which zone it hits. Remember that `margin` makes every zone bigger, and moves are checked along their whole path, not just the end point.
- **The mesh is several scans instead of one continuous scan**: continuous needs Beacon's own proximity scan (not `PROBE_METHOD=contact`), or `METHOD=rapid_scan` on a probe that supports it. Anything else falls back to stitched scans. Check `full_mesh` in `[krap]` too.
- **"KRAP: bed_mesh won't rapid-scan with … here, so KRAP meshes around the zones without it."**: `bed_mesh` wouldn't do a `rapid_scan` with that probe, so KRAP meshed around the zones without the one-pass scan: stitched from several scans, or the largest clear area when only one scan fits. It says this once per Klipper session. With eddy-ng on mainline Klipper the message adds a hint: run eddy-ng's `install.sh`, which patches `bed_mesh.py` to allow the scan. Either way the mesh is slower, but it stays out of the zones.
- **The KRAP page isn't in the sidebar**: check `.theme/navi.json` in your config folder, then hard-refresh Mainsail (Ctrl+F5).

---

## License

GPLv3, the same as Klipper. See [LICENSE](LICENSE).

KRAP is by Red ([SeeingREDTonight](https://github.com/SeeingREDTonight)), who is fully aware of what he named it.
