# Configuration

Everything lives in `krap/krap.cfg`. Every `[krap]` option is optional.

**One folder for everything KRAP.** KRAP keeps all its files in the `krap/` folder next to `krap.cfg`: the QGL and mesh logs (`krap_qgl.json`, `krap_mesh.json`) and the slicer and CAD exports. Nothing ends up loose in your config folder. Files left loose by older versions are moved in at startup (never over a file that's already there). `data_folder:` in `[krap]` changes the folder; it's relative to the config folder.

Every option, with what it does and its default, is in [`config/krap.cfg`](../config/krap.cfg), the file the installer copies to `krap/krap.cfg`. The ones you're most likely to touch are `margin` (mm added around every zone), `full_mesh` (see [Bed mesh](bed-mesh.md)), `bed_min`/`bed_max` (below) and `homing_clearance` (see [Homing](homing.md)).

A red zone is one section per obstacle:

```ini
[krap_redzone front_left]
x_max: 19
y_max: 27
#z_min / z_max            # leave out = every height
#enforce: always          # or "printing": only while a print is running
#probing: avoid           # or "allow": bed mesh and QGL may pass over it
#enabled: True            # start disabled with False
```

## Bed limits

If your nozzle can travel past the edge of the bed, set `bed_min` and `bed_max` to where the bed actually is. KRAP then keeps the probe on the bed (minus `probe_inset`) when planning meshes and QGL points. If you leave them out, the bed is assumed to cover the full travel.

## Placeholders: let KRAP fill in your config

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
