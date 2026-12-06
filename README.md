# KRAP: Klipper Red-zone Aware Purge

*Yes, it's really called that. It also really stops your toolhead hitting things.*

Every printer has something the toolhead can hit: a motor mount, a bed clip, a nozzle wiper the size of a doorframe. Usually you remember where they are and hope every macro does too. KRAP lets you describe each one once, as a **red zone**, and then the printer, the bed mesh, the gantry leveling, the purge and your slicer all work around it.

It's a native Python plugin for **Klipper** and **Kalico**. There are no macros to copy and no values to paste.

![KRAP page in Mainsail](docs/page.png)

## Getting started

You need Klipper or Kalico (recent enough to have `[bed_mesh]` `ADAPTIVE` support) and any probe. Moonraker and Mainsail are only needed for the KRAP page. KRAP is tested on a CoreXY with a quad gantry (a Sovol SV08), and red zones work on any kinematics.

```bash
cd ~
git clone https://github.com/SeeingREDTonight/KRAP.git
cd KRAP
./install.sh
```

The script links the plugin into Klipper (or Kalico) and Moonraker, copies an example `krap.cfg` into a `krap/` folder in your config, and asks before it touches `printer.cfg`. Then [measure your red zones](docs/red-zones.md). That part is some careful jogging with a printer you'd like to keep, and it's the one job KRAP can't do for you.

## What it does

| | |
|---|---|
| [**Blocks moves into a red zone**](docs/red-zones.md) | Macros, the console, the slicer: anything that asks the toolhead into a zone is refused, the same way Klipper refuses a move past the axis limits. Moves are checked along their whole path, so a diagonal that clips a corner doesn't sneak through. |
| [**Checks homing**](docs/homing.md) | `G28` is checked against the zones too, and KRAP can move one axis clear before homing the other. |
| [**Meshes around the zones**](docs/bed-mesh.md) | Every `BED_MESH_CALIBRATE` goes through KRAP. A scanning probe gets one pass whose rows shorten to squeeze between obstacles; other probes get several meshes stitched together, or the largest clear area when only one fits. The few points the probe can't reach are filled from their measured neighbours. |
| [**Levels the gantry as wide as it safely can**](docs/qgl.md) | QGL points go as far apart as the zones allow. KRAP can also learn where your gantry really pivots from your own QGL runs. (Stock `gantry_corners` are often a guess. Now you know whose.) |
| [**Fills in your config**](docs/configuration.md) | Write `krap` instead of numbers in `[bed_mesh]`, `[quad_gantry_level]`, your Z homing position and `[resonance_tester]`. Move a zone, restart, and everything follows. |
| [**Parks and purges next to the print**](docs/purge.md) | A drop-in for KAMP's `SMART_PARK` and `LINE_PURGE`, beside your objects and out of the zones. The purge can be a line, a squiggle, a dick, a pile of krap (flat or 3D) or your own SVG. This is the "Purge" in the name; the P is no longer silent. |
| [**Tests the first layer everywhere**](docs/first-layer.md) | `KRAP_FIRST_LAYER` prints one layer over the whole bed, up to the zones and between them, through your own print start, so you can see where the first layer is too close or too far. Bed and nozzle temperature, plate, filament, speed and acceleration are fields on the macro button. |
| [**Tells your slicer**](docs/slicer-export.md) | OrcaSlicer collision volumes so travel routes around the zones (an optional Orca plugin keeps them in sync with the printer), a bed shape that keeps any slicer from printing there, a bed model, and keep-out solids for CAD. |
| [**Shows its work**](docs/krap-page.md) | A Mainsail page with a live map of the zones, mesh plan, QGL points and toolhead, and a heightmap that leaves filled-in points out of its numbers, since a guess shouldn't get a vote. |

Also: [installing, updating and uninstalling](docs/install.md), [every command](docs/commands.md), and [troubleshooting](docs/troubleshooting.md) for when KRAP hits the fan.

## License

GPLv3, the same as Klipper. See [LICENSE](LICENSE).

KRAP is by Red ([SeeingREDTonight](https://github.com/SeeingREDTonight)), who is fully aware of what he named it.
