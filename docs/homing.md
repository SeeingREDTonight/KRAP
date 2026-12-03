# Homing past a red zone

Homing drives an axis all the way to its endstop, wherever the other axis happens to be. If a red zone sits in that path, the toolhead goes straight through it. KRAP checks every X and Y home against the zones so that doesn't happen.

## The short version

- **You don't need to set anything.** With at least one red zone, KRAP checks X and Y homes and refuses one that would cross a zone.
- **If a `G28` is refused**, the message names the zone and, when moving the other axis would clear it, the range to move it out of. Move it, then home again.
- **If an obstacle is always in a home's path**, `homing_clearance: move` makes KRAP move the toolhead clear first. See [Moving clear automatically](#moving-clear-automatically).
- **Before the first home after the motors were off**, KRAP doesn't know where the toolhead is, so it can't fully protect that home. Don't leave the toolhead parked where homing could drive it into something. See [What KRAP can't check](#what-krap-cant-check).

## What a refusal looks like

```
KRAP: homing Y at X112.50 would cross red zone 'rear_z_post' (X60.00..150.00); move X out of that range first, or set homing_clearance: move with homing_clearance_axes: y
```

KRAP checks in two places:

1. **When you send `G28`, before anything moves.** A refusal here leaves the motors on, and (in the default refuse mode) nothing has moved.
2. **Inside the home itself**, however it was started. A refusal here stops the home, and Klipper turns the motors off, as for any failed `G28`. Move the toolhead clear and home again.

## Homing order

A bare `G28` homes X, then Y. Y goes first if you set `home_y_before_x` in `[safe_z_home]` (Kalico only) or in `[beacon]` with Beacon's homing (mainline and Kalico).

Order changes the answer. When you send `G28`, KRAP only knows where things are right now, so the second axis is judged inside the home, at wherever the first axis ended up.

Take a rear post from X60 to X150, with X homed and the toolhead at X100:

- `G28 Y` is refused: Y would home through the post at X100.
- A bare `G28` runs: X homes first, to X0, clear of the post, and Y homes from there.

## What KRAP can't check

Nothing knows where an unhomed axis is. On a cold `G28`, the first axis homes while the other one is unknown, so KRAP can't check it against a zone whose position depends on that other axis.

Zones that don't depend on the other axis are still checked, but only inside the home, so a refusal turns the motors off.

If the toolhead could be standing where that first home would hit something, move it clear by hand first.

## Moving clear automatically

By default (`homing_clearance: refuse`) KRAP only refuses. With `homing_clearance: move`, KRAP moves the other axis out of the way before homing the axis named in `homing_clearance_axes`.

**Example: a Trident's rear Z post.** X homes to X0 (left), Y homes to the back, and the post is in the way from X60 to X150, behind Y200:

```ini
[krap]
homing_clearance: move
homing_clearance_axes: y

[krap_redzone rear_z_post]
x_min: 60
x_max: 150
y_min: 200
```

- **`G28 Y` with everything homed and X between 60 and 150:** KRAP lifts Z if needed, moves X to 60, then homes Y.
- **A cold `G28`:** no move needed. X homes first and ends left of the post.

When it moves, KRAP says so:

```
KRAP: X 112.50 -> 60.00 before homing Y (red zone 'rear_z_post')
```

### What it does in each case

| When you home the named axis and the other axis is… | KRAP… |
|---|---|
| homed, and not homed again by this `G28` (`G28 Y` on a homed printer) | moves the other axis to the zone's face on its endstop side, if the home would cross a zone. This needs the axis being homed and Z homed too. Otherwise the `G28` is refused and the message says what to do. |
| homed first by this same `G28` (a cold or bare `G28`) | moves nothing. It works out where the other axis will end up, and refuses the `G28` up front if homing from there would cross a zone. The message gives the way through: home the other axis, move it to the zone's face, then home this one. |
| not homed, and not homed by this `G28` | refuses with "home X first" (or Y) if any zone applies. So name the axis a `G28` homes second. |

Homes of the other axis are checked as in refuse mode.

### How the move works

1. KRAP lifts Z to `homing_z_hop` if it's lower. The default is `[safe_z_home]`'s `z_hop`, else Beacon's `home_z_hop` if Beacon homes and sets it, else 10. It never goes above the Z travel.
2. It moves the other axis in a straight line to the zone's face.
3. It homes.

The lift, the move and the home are all checked before anything moves. If any of them would cross a zone, nothing moves. With Z homed and below a low zone's top, the refusal says to lift Z to the zone's top (when that's within the Z travel).

### Only one axis

`homing_clearance_axes` takes x or y, not both. A cold `G28` always homes its first axis with the other one unknown, so `xy` would refuse every cold `G28`.

### Setting the zone's face

In the example, `x_min` must be at least X's post-home position plus `margin`. X's post-home position is its `position_endstop`, or on Kalico with `use_sensorless_homing` (on by default with a virtual endstop), `homing_retract_dist` off it. Any less, and KRAP refuses a cold `G28`, and any `G28 Y` that would need the move.

If X homes to the right, the face is `x_max`, and it must be at most X's post-home position minus `margin`.

## Low zones (`z_max`)

**With Z homed**, a low zone only blocks a home when the toolhead is below its top.

**With Z not homed**, KRAP doesn't know the height, so it treats every zone as full height. The exception is a `G28` that lifts Z first: `[safe_z_home]` lifts by its `z_hop`, and Beacon's homing (`[beacon] home_xy_position`) by its `home_z_hop` (default 0). Then a low zone whose top plus `margin` is at or below the lift doesn't block. A taller one still counts as full height.

The lift is measured from where the nozzle started. If it could start low (parked over a lower purge bucket, say), or the bed or gantry can be tilted before levelling, keep a low zone's top below the lift by more than that.

**With Z homed but below the lift**, the check at `G28` judges at the Z before the lift, so it can refuse a home that would clear the zone once lifted. Lift Z first.

### A low zone that blocks every cold `G28`

If a low zone counts as full height where the first axis ends its home (X0, say), every cold `G28` fails: the second axis is refused inside the home and the motors go off. Moving the toolhead first doesn't help, because `G28` homes the first axis back to the same spot, and `homing_clearance: move` refuses it too.

Don't shrink the zone off the real obstacle to get past this. Use one of these in a macro instead:

- **Home one axis at a time:** `G28 X`, then `G1 X…` to a spot clear of the zone, then `G28 Y` and `G28 Z`. The zone stays on and Y's home is still checked. While Y isn't homed, that `G1 X` isn't checked against this zone, so pick a spot you know is clear. With a lift, Z rises once per `G28` (three times) before it homes, so leave room for that.
- **Switch the zone off around the home:** `KRAP_SET ENABLE=0 ZONE=<name>`, `G28`, `KRAP_SET ENABLE=1 ZONE=<name>`. The zone protects nothing during the home, and if the `G28` fails it stays off until you turn it back on.

### When the lift isn't trusted

KRAP only uses the lift when the `G28` it wraps is `[safe_z_home]`'s or Beacon's own. A `[gcode_macro G28]` that renames it is fine. Every zone counts as full height while Z isn't homed when:

- there's no `[safe_z_home]` or Beacon homing, or the lift is 0;
- another module takes over `G28` between KRAP and the lifter;
- a `[homing_override]` lifts Z and then leaves Z unhomed with `CLEAR_HOMED=Z`, `SET_HOMED` without Z, or a `FORCE_MOVE`.

That's because the reported Z may be left over from before the motors went off.

Beacon runs its hooks after the lift: `home_gcode_pre_xy`, `home_gcode_pre_x` and `home_gcode_pre_y`, and the first-homed axis's `home_gcode_post_x` or `home_gcode_post_y` between the X and Y homes. Inside a home, KRAP only trusts the lift while Z is unhomed and the reported Z is still the lift:

- A hook that changes the reported Z makes that home count every zone as full height.
- A hook that marks Z homed (`SET_KINEMATIC_POSITION`) has it judged at that Z.
- A `FORCE_MOVE` of Z isn't seen, so KRAP still judges at the lift.

## Which zones count

- Enabled zones, and printing-only zones during a print: the same ones that block moves.
- `probing: allow` makes no difference to homing.
- `KRAP_SET ENABLE=0`, or switching a zone off, turns the homing checks off too.
- If KRAP's homing check itself fails, the home is refused with a message saying so.

Every zone counts once the other `require_homed` axes are homed (with the default `xy`, that's the other axis). Before that, a zone counts once the axes it limits, other than the one homing, are homed. So with `require_homed: xyz` and Z not homed, zones with a Z limit are left out.

## `[homing_override]` and `G28` macros

- **`[homing_override]`:** KRAP judges each `G28` its script sends, at the positions of that moment, so the script's own moves between homes count. A `G28` the override passes straight through (naming none of its `axes`) is judged itself.
- **`SET_KINEMATIC_POSITION`** marks X, Y and Z homed unless told otherwise, and `[homing_override] set_position_x` / `set_position_y` mark that axis homed. KRAP takes those positions as real, though after the motors were off they may not be, so a home can be judged from the wrong place. In a homing script, use `SET_KINEMATIC_POSITION Z=0 SET_HOMED=Z`.
- **A `[gcode_macro G28]` with `rename_existing`:** KRAP judges the renamed command the macro calls (for example `G28.1`), not the macro.

A refusal stops the script or macro at that `G28`. Whatever ran before it has already happened.
