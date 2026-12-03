# Finding your red zones

A red zone is a box the **nozzle** must never enter. You measure it by homing the printer and slowly jogging the toolhead towards the obstacle until it nearly touches, then reading the position Mainsail shows.

## How zone values work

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

## Before you start

- **Remove or disable any existing red zones** for the obstacle you're measuring (`KRAP_SET ENABLE=0`), or KRAP will stop you short of it.
- **Check the whole toolhead**, not just the nozzle. Probes (a Beacon hangs below and behind the nozzle), fan ducts, cable chains and umbilicals usually hit first. You're measuring the first contact of anything.
- **Think about height.** On a printer whose gantry moves in Z (Voron 2.4, SV08 and similar), obstacles on the gantry move with it, so measure at any height and leave Z out of the zone. If the obstacle is fixed to the frame or bed (a bed clip, a wiper), measure with the nozzle at the lowest height it will travel at, and look at the [Z note](#obstacles-that-are-only-low-down) below.
- **Keep your hands clear**, and keep one hand near the emergency stop for the first few moves.

## Step by step: one corner obstacle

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

KRAP checks every `G28` against the zones too, but a home can't be checked while the other axis's position is unknown. Read [Homing past a red zone](homing.md) before you rely on it, especially with a low zone, a Beacon, or a homing macro.

## Example: a wiper on the front edge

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

## Zones that only apply while printing

Some things should only be off-limits to the print itself. A wiper is the obvious one: start, end and filament-change macros need to reach it, but the print must never touch it. Add `enforce: printing` to the zone:

- **While a print is actively running**, the zone is enforced like any other, including inside macros the print file calls, such as `PRINT_START`.
- **At any other time** (standby, paused, complete, cancelled or error), the zone is off, so any macro or manual move can reach it. That includes filament changes and parking, because a paused print counts as not printing.

Things to know:

- **A wipe inside `PRINT_START` is blocked.** The print is already running when the slicer's start code calls it. Do the wipe before starting the print, or after a `PAUSE`.
- **Mesh and QGL planning still avoid the zone** by default, because they usually run inside `PRINT_START`, while the zone is enforced. If the probe can pass over it, use `probing: allow` (below).
- The KRAP page draws these zones in amber, hatched while they're enforced and dashed while they aren't, and `KRAP_ZONES` and `KRAP_TEST` say whether they apply right now.
- They rely on `print_stats`, which Klipper only has with `[virtual_sdcard]`. Without it, printing-only zones are never enforced.

## Letting the probe pass over a zone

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

## Obstacles that are only low down

If something only sticks up a little (a bed clip, a purge bucket), add `z_max` so the zone only applies below that height:

```ini
[krap_redzone bed_clip]
x_min: 150
x_max: 170
y_max: 8
z_max: 4      # blocked only while the nozzle is below Z4
```

To find `z_max`, park the nozzle just beside the obstacle and jog Z down until the lowest part of the toolhead is level with the top of the obstacle. Read Z.

## Measuring tips

- **Measure each edge twice**, approaching from a little further away the second time. The two readings should agree within a few tenths of a millimetre.
- **Never measure with the motors off.** Pushing the toolhead by hand loses its position, so the numbers would mean nothing. KRAP only enforces zones once X and Y are homed for the same reason (see `require_homed`). A zone that only limits Z (no X or Y limits) is enforced as soon as Z is homed.
- **Check the homing position.** KRAP can't check every home (see [Homing past a red zone](homing.md)), so make sure homing itself doesn't drive into an obstacle.
- **Several obstacles?** Give each its own section with its own name, such as `[krap_redzone front_right]` or `[krap_redzone wiper]`.
- **Check them by eye afterwards** with `KRAP_ZONE_TOUR ZONE=name`. It raises the nozzle to `Z` (10 mm), goes round the zone `CLEARANCE` mm (5) outside it, slowly, and pauses at each corner so you can see how close the nozzle comes to the real obstacle. It does one zone per run, so running the next one is your go-ahead to continue. Sides it can't trace without crossing a zone, or along the edge of travel, are skipped. The normal zone checks stay on throughout. It's meant for checking your measurements, not for finding where a new obstacle is: measure first.
