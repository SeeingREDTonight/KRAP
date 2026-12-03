# KRAP: Klipper Red-zone Aware Purge

*Yes, it's really called that. It also really stops your toolhead hitting things.*

Every printer has something the toolhead can hit: a motor mount, a bed clip, a nozzle wiper the size of a doorframe. Usually you remember where they are and hope every macro does too. KRAP lets you describe each one once, as a **red zone**, and then the printer, the bed mesh, the gantry leveling, the purge and your slicer all work around it.

It's a native Python plugin for **Klipper** and **Kalico**. There are no macros to copy and no values to paste.

![KRAP page in Mainsail](docs/page.png)

## What it does

**It blocks moves into a red zone.** Macros, the console, the slicer: anything that asks the toolhead to enter a zone is refused, the same way Klipper refuses a move past the axis limits. Moves are checked along their whole path, so a diagonal that clips a corner doesn't sneak through. `G28` is checked too, and KRAP can move one axis clear before homing the other. [Finding and setting up your red zones](docs/red-zones.md)

**It plans the bed mesh around them.** KRAP takes over `BED_MESH_CALIBRATE`, so every caller gets a mesh that stays out of the zones. With a Beacon or another scanning probe, it scans the whole bed in one pass whose rows get shorter to squeeze between the obstacles. Without one, it stitches several smaller meshes together and reports how well the seams line up. The few points the probe can't reach are filled from a surface fitted to their measured neighbours; in tests on a real 51 × 71 mesh, a filled point was typically off by 5-8 µm. [Bed mesh](docs/bed-mesh.md)

**It levels the gantry as wide as it safely can.** The QGL probe points go as far apart as the zones allow, and KRAP takes the toolhead to the first one along a safe route. If you let it log your QGL runs, it can also learn where your gantry really pivots, so leveling needs fewer passes. (Stock `gantry_corners` are often a guess. Now you know whose.) [QGL](docs/qgl.md)

**It fills in your config.** Write `krap` instead of numbers in `[bed_mesh]`, `[quad_gantry_level]`, your Z homing position and `[resonance_tester]`, and KRAP puts its planned values there at startup. Move a zone, restart, and everything follows. [Configuration](docs/configuration.md)

**It parks and purges next to the print.** `KRAP_PARKING` and `PURGE_KRAP` replace KAMP's `SMART_PARK` and `LINE_PURGE`, and answer to the KAMP names when nothing else has claimed them. The purge goes beside your objects, out of the red zones, and can scale with the print's size and time. The shape is up to you: a line, a squiggle, a dick, a pile of krap (flat or 3D) or your own SVG. This is the "Purge" in the name; the P is no longer silent. [Park and purge](docs/purge.md)

**It tells your slicer.** `KRAP_EXPORT` writes the zones as OrcaSlicer collision volumes, so travel moves route around them, and as a custom bed shape that keeps any slicer from printing there. You also get a bed model that shows the zones, and keep-out solids for CAD. [Slicer export](docs/slicer-export.md)

**It shows its work.** The KRAP page in Mainsail's sidebar draws a live map of the zones, the mesh plan, the QGL points and the toolhead, and lets you turn zones on and off without a restart. Its heightmap leaves the filled-in points out of the numbers, since a guess shouldn't get a vote. [The KRAP page](docs/krap-page.md)

## Getting started

You need Klipper or Kalico (recent enough to have `[bed_mesh]` `ADAPTIVE` support) and any probe. Moonraker and Mainsail are only needed for the KRAP page. KRAP is tested on a CoreXY with a quad gantry (a Sovol SV08), and red zones work on any kinematics. The details, including what each probe can do, are in [Installing](docs/install.md).

```bash
cd ~
git clone https://github.com/SeeingREDTonight/KRAP.git
cd KRAP
./install.sh
```

The script links the plugin into Klipper (or Kalico) and Moonraker, copies an example `krap.cfg` into a `krap/` folder in your config, and asks before it touches `printer.cfg`. Then [measure your red zones](docs/red-zones.md). That part is some careful jogging with a printer you'd like to keep, and it's the one job KRAP can't do for you.

## Documentation

| | |
|---|---|
| [Installing, updating and uninstalling](docs/install.md) | requirements, the install script, a manual install, updates |
| [Finding your red zones](docs/red-zones.md) | measuring obstacles step by step, printing-only zones, low zones, homing past a zone |
| [Configuration](docs/configuration.md) | every `[krap]` option, bed limits, the `krap` placeholders |
| [Bed mesh](docs/bed-mesh.md) | full-bed modes, scanning around obstacles, checking a reused mesh, mesh shape |
| [QGL](docs/qgl.md) | safe probe points, learning the gantry corners |
| [Park and purge](docs/purge.md) | where the purge goes, shapes, scaling to the print |
| [Slicer export](docs/slicer-export.md) | OrcaSlicer volumes, bed shape and model, CAD files |
| [The KRAP page](docs/krap-page.md) | what the Mainsail page shows |
| [Commands](docs/commands.md) | every KRAP command and its parameters |
| [Troubleshooting](docs/troubleshooting.md) | for when KRAP hits the fan |

## License

GPLv3, the same as Klipper. See [LICENSE](LICENSE).

KRAP is by Red ([SeeingREDTonight](https://github.com/SeeingREDTonight)), who is fully aware of what he named it.
