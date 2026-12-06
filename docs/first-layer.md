# First-layer test

`KRAP_FIRST_LAYER` prints a single 0.2 mm layer over the whole bed, as close to the red zones as their margin allows, including any strip between them. It's for checking your first layer everywhere at once: where the mesh, Z offset or probe leave the nozzle too close or too far.

## Setting it up

Uncomment `[krap_first_layer]` and `[gcode_macro KRAP_FIRST_LAYER]` at the end of `krap.cfg` and restart. The macro is what gives Mainsail its input fields; the defaults in it are what the fields start with:

| Field | Default | |
|---|---|---|
| `BED` | 110 | bed temperature |
| `EXTRUDER` | 260 | nozzle temperature |
| `SURFACE` | Engineering Plate | build plate, passed to your print start |
| `FILAMENT` | ABS | filament type, passed to your print start |
| `SPEED` | 80 | mm/s while printing the layer |
| `ACCEL` | 3000 | mm/s² while printing the layer |

Plate and filament names may use letters, digits, spaces and `_ . + -`.

`print_start` in `[krap_first_layer]` is the line that starts the print, with `{extruder}`, `{bed}`, `{layer}`, `{surface}` and `{filament}` filled in. The default matches OrcaSlicer-style `PRINT_START` macros:

```
PRINT_START EXTRUDER={extruder} BED={bed} LAYER={layer} FILAMENT="{filament}" MATERIAL="{filament}" EXCLUDE=1 SURFACE="{surface}"
```

## What it does

1. Works out the rows: the bed (and travel) area, minus every enabled red zone with its margin, half a line width in from every edge. Lines are 1.1 × your nozzle diameter wide.
2. Writes `krap_first_layer.gcode` to your G-code folder and starts it, so pause, cancel and progress work like any print. The file defines no print objects, so an adaptive `BED_MESH_CALIBRATE` from your print start becomes KRAP's full-bed mesh, which scans between the zones too.
3. Your print start heats and meshes as usual. KRAP's purge (`PURGE_KRAP` / `LINE_PURGE`) skips itself for this file, and parking (`KRAP_PARKING` / `SMART_PARK`) goes to the front of the bed instead: the layer covers the bed, so there is nowhere to put one, and the nozzle would print over it.
4. Prints the layer from the front to the back, row by row. Since the file can't know where the print start leaves the toolhead, it first goes to the bed centre with `KRAP_CENTER` (around the zones), then along a clear route to the middle of the front row, and runs along that row to the start. Rows join straight back where they line up; where a row gets shorter or longer at a zone, the nozzle travels along a clear row instead of cutting the corner.
5. Puts your acceleration limit back and runs `PRINT_END`.

The console says how much filament and time the layer will take. On a 337 × 346 mm bed with a 0.5 mm nozzle that's about 8 m and 40 minutes at 80 mm/s.

## Good to know

- The first row primes the nozzle, so its first few centimetres can be thin.
- Outside the area the probe can reach, the mesh holds its edge values, so the very edges of the bed show how far that guess is off.
- Flow comes from the line's size alone, not your filament's flow ratio.
- If you cancel the print partway, the test's acceleration stays until the next print sets its own or Klipper restarts.
- Each row has to be one stretch: zones that touch the bed's sides (motor mounts, clips at the edges) are fine. A zone in the middle of the bed is refused rather than routed around.
