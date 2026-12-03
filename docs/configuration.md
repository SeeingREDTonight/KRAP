# Configuration

Everything lives in `krap/krap.cfg`. Every `[krap]` option is optional.

**One folder for everything KRAP.** KRAP keeps all its files in the `krap/` folder next to `krap.cfg`: the QGL and mesh logs (`krap_qgl.json`, `krap_mesh.json`) and the slicer and CAD exports. Nothing ends up loose in your config folder. Files left loose by older versions are moved in at startup (never over a file that's already there). `data_folder:` in `[krap]` changes the folder; it's relative to the config folder.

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
