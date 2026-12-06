# Commands

| Command | What it does |
|---|---|
| `KRAP_ZONES` | list the red zones (margin included), whether each is on, and whether printing-only zones apply right now |
| `KRAP_SET ENABLE=0\|1 [ZONE=name]` | turn all zones, or one zone, off or on until restart |
| `KRAP_TEST X= Y= [Z=] [X0= Y0= Z0=]` | check whether a move (from the current position, or from X0/Y0/Z0) would enter a zone, without moving; also says if a printing-only zone would block it during a print |
| `KRAP_CALC` | print the plan: probe reach, mesh area, QGL points, filled placeholders |
| `KRAP_MESH [ADAPTIVE=1] [...]` | red-zone-safe mesh; the same as `BED_MESH_CALIBRATE` when `override_bed_mesh` is on |
| `KRAP_QGL_CORNERS [APPLY=1] [RESET=1]` | fit the QGL gantry corners from logged runs; apply them, or clear the data |
| `KRAP_QGL_LOG [COUNT=n]` | recent QGL runs and the Z motor slack check |
| `KRAP_PARKING` | park at the start of the planned purge, or over the front edge of the bed when there's no room for one (KAMP: `SMART_PARK`) |
| `PURGE_KRAP [SHAPE=] [SIDE=] [DIRECTION=] [LOCATION=x,y] [PRINT_TIME=] [PREVIEW=1]` | adaptive purge next to the print (KAMP: `LINE_PURGE`) |
| `KRAP_FIRST_LAYER [BED=] [EXTRUDER=] [SURFACE=] [FILAMENT=] [SPEED=] [ACCEL=]` | print one 0.2 mm layer over the whole bed, around the zones, to check the first layer everywhere (a macro from `krap.cfg`, see [first-layer test](first-layer.md)) |
| `KRAP_CENTER [TARGET=bed\|travel]` | move the toolhead to the Z homing spot (bed centre) or the centre of travel, around the zones |
| `KRAP_MESH_SHAPE [PROFILE=] [NOTE=]` | split a saved mesh into tilt, bow, twist and the rest; keeps a history in `krap_mesh_shape.csv` |
| `KRAP_ZONE_TOUR ZONE= [CLEARANCE=5] [Z=10] [SPEED=20] [PAUSE=2]` | trace round one zone, `CLEARANCE` mm outside it, pausing at each corner, to check it by eye |
| `KRAP_EXPORT` | write the zones as OrcaSlicer collision volumes, a slicer bed shape and bed model, and CAD keep-out files into the `krap/` folder |
