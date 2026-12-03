# Homing past a red zone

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

## Moving clear first (`homing_clearance: move`)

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

## `[homing_override]` and `G28` macros

- **`[homing_override]`:** KRAP judges the `G28`s its script sends, each at the positions of that moment, so the script's own moves between homes count. A `G28` the override passes straight through, because it names none of the override's `axes`, is judged itself.
- **`SET_KINEMATIC_POSITION`** marks X, Y and Z homed unless told otherwise (`SET_HOMED` defaults to `xyz`), so KRAP takes the X and Y it sets as real; after motors off they aren't. `[homing_override] set_position_x` and `set_position_y` do the same for X and Y: they mark the axis homed at that position, which may be stale. Either way, a home of an axis marked homed like this is judged from that position, which can be a shorter sweep than the real one. In a homing script, use `SET_KINEMATIC_POSITION Z=0 SET_HOMED=Z`.
- **A `[gcode_macro G28]` with `rename_existing`:** KRAP judges the renamed command the macro calls (for example `G28.1`), not the macro.

Either way, a refusal stops the script or macro at that `G28`, and whatever it did before has already happened. The check inside the home applies too.
