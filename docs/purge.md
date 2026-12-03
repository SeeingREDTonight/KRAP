# Park and purge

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

## Where the purge goes

KRAP uses the print's objects (`[exclude_object]`, which needs object labelling turned on in the slicer) and finds a spot that:

- stays `margin` away from the print, and `edge_margin` from the bed edge and from every enabled red zone, printing-only ones included, since the print is running;
- prefers the **front** of the print, **centred on the middle of the bed's X axis**;
- falls back to the sides or the back, then anywhere on the bed that fits.

Change the preferences with `side` (front, back, left, right, any), `align` (`bed` centre or `print` centre) and `direction` (`+x`, `-x`, `+y`, `-y`, or `auto`), or pin it with `location: X,Y`. `SHAPE`, `SIDE`, `DIRECTION`, `LOCATION` and `PRINT_TIME` also work as parameters for a single purge, for example `PURGE_KRAP SHAPE=squiggle SIDE=left`.

**Try it without printing:** `PURGE_KRAP PREVIEW=1` plans the purge and draws it on the KRAP page map (Purge layer) without moving anything. With no print running there are no objects, so it plans for an empty bed: front and centre. During a print (or a paused one) it plans around that print's objects.

## Shapes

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

## Scaling to the print

Off by default. With `scale_size: True`, the print's longest side is placed within `size_range` (30 to 250 mm by default): the smallest print gets the smallest purge, the biggest gets the biggest. With `scale_time: True`, the slicer's time estimate is used the same way, within `time_range` (15 minutes to 8 hours). Line and squiggle lengths run from `min_length` (15 mm) to `amount` (30 mm); the other dimensions from 0.7x to 1.3x (`scale_range`). KRAP reads the estimate from the G-code file's comments (PrusaSlicer, SuperSlicer, OrcaSlicer, Cura and Simplify3D formats), or you can pass it: `PURGE_KRAP PRINT_TIME=2h30m`.

## Good to know

- The fat KAMP-style line needs `max_extrude_cross_section: 5` in `[extruder]`, just like KAMP. Without it, KRAP thins the line to fit and tells you.
- The purge is checked against the red zones like every other move, so a bad setting fails safely instead of crashing. If a move is refused, your G-code state (absolute/relative, speed and flow factors) is still put back.
- Park and purge positions are machine positions: an X/Y `SET_GCODE_OFFSET` or `G92` shift is taken out, so the purge lands where it was planned. A Z offset (babystepping) still applies, as it does to the first layer.
- The purge runs at 100% speed and flow whatever `M220`/`M221` (or Mainsail's sliders) are set to, so it extrudes what was planned at the flow rate planned; your settings come back afterwards.
