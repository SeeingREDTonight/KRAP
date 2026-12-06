# Bed mesh

With `override_bed_mesh: True` (the default), **every** `BED_MESH_CALIBRATE` goes through KRAP: from Mainsail, KlipperScreen, HelixScreen, your print-start macro or the slicer. You don't need to change any macros.

| You send | KRAP does |
|---|---|
| `BED_MESH_CALIBRATE` | full bed mesh, avoiding the zones (see below) |
| `BED_MESH_CALIBRATE ADAPTIVE=1` | mesh only where the print is, kept inside the safe area; a print reaching between or past the zones gets the full-bed mode over its area (see below) |
| `BED_MESH_CALIBRATE MESH_MIN=… MESH_MAX=…` | your area, trimmed to the safe area if needed |
| anything with `MESH_RADIUS` (round beds) | passed straight through untouched |
| any mesh while KRAP is off (`KRAP_SET ENABLE=0`) | one scan of the largest area clear of the zones, so a forgotten `ENABLE=0` can't mesh into them |

## Full-bed modes (`full_mesh`)

- **`continuous`** (default, scanning probes): one scan of the whole bed. Rows near the obstacles get shorter to squeeze between them, and the few points the probe can't reach are filled in (see below). Which probes can do it: see [Which mesh your probe gets](#which-mesh-your-probe-gets).
- **`multi`**: several rectangular meshes, each clear of the zones, stitched into one, then the gaps are filled the same way. Used automatically when a continuous scan isn't possible.
- **`single`**: one plain rectangle, the largest the probe can reach without entering a zone. No filling.

**Adaptive meshes near the zones.** When the print's area fits in one clear rectangle, an adaptive mesh is that rectangle. When it doesn't (say a wide print that also reaches into the strip between two front motor mounts), the full-bed mode (`continuous` or `multi`) runs over the print's area instead, at the same point spacing as a full mesh, so no part of the print is left unmeshed. It's saved as `krap_adaptive` (see below). With `single`, or a probe that can't do either mode, it stays the largest clear rectangle.

**How `multi` stitches.** Each later scan is levelled to the earlier ones over the points they share. The console says how many points that was and how well they agree afterwards. A `!!` warning marks a weak seam: fewer than 3 shared points, a difference of more than 0.03 mm, or a scan that shares none.

**Filling the unreachable points.** Each one is estimated from its 20 nearest measured points, and kept within the measured range. Usually that's a flat plane through them; on a coarse mesh, where those points spread over more than 40 mm, it's a gentle curve.

How good is the guess? In tests that hid corner-shaped patches of a real 51 × 71 mesh (and the same mesh thinned to 26 × 36, 17 × 24 and 11 × 15) and filled them back in, the typical error was 5-8 µm and the worst 40-75 µm. Filled points are still a guess, so the KRAP page leaves them out of its numbers.

## Which mesh your probe gets

| Probe, and how it's asked to mesh | Full-bed mesh |
|---|---|
| Beacon, its own proximity scan | `continuous` |
| Beacon with `PROBE_METHOD=contact` | `multi` (stitched) |
| A probe using the `rapid_scan` mesh method (`METHOD=rapid_scan`), on Klipper or Kalico | `continuous` |
| eddy-ng on mainline Klipper, with eddy-ng's `bed_mesh.py` patch (its `install.sh` makes it) | `continuous` |
| A `rapid_scan` request that `bed_mesh` would turn down, such as eddy-ng on mainline Klipper without the patch | stitched from several scans, or the largest clear area when only one scan fits. KRAP says so once per Klipper session, with a hint to run eddy-ng's `install.sh` when that's the cause. |
| Any other probe | `multi` (stitched) |

That's with the default `full_mesh: continuous`. Setting `full_mesh` to `multi` or `single` in `[krap]` gets you that mode instead. Every fallback is slower, but it stays out of the zones.

## Scanning around obstacles

A continuous scan doesn't have to give up on rows an obstacle cuts in two. Where a zone sits in the middle of an edge, like a wiper, KRAP scans the stretch on one side, detours around the zone along a clear row, scans the other side, then carries on. Only the points the probe truly can't reach are filled in. This works for Beacon scans and for `rapid_scan` probes.

## Zones the probe can pass over

The mesh plans around every zone, [printing-only](red-zones.md#zones-that-only-apply-while-printing) ones included, since meshing usually runs inside `PRINT_START`. If the toolhead clears a zone at probing height, [`probing: allow`](red-zones.md#letting-the-probe-pass-over-a-zone) lets the mesh measure straight over it.

## Checking a reused mesh (optional)

If you mesh before every print, skip this. It's off by default.

If your print start loads a saved mesh (`BED_MESH_PROFILE LOAD=…`), KRAP can check it's still fit to use. It notes when, and at what bed temperature, each mesh was made. Set either or both limits in `[krap]`:

- `mesh_max_age`: hours
- `mesh_max_temp_diff`: °C away from the bed temperature now

A mesh past either limit, or one KRAP has no record of, gets `mesh_stale_action`:

- `warn` (default): loads it with a warning
- `error`: stops the macro
- `rescan`: makes a new one

## The result

Whichever mode is used, the result is a normal Klipper mesh profile that Mainsail displays as usual. Mainsail can't tell which points were filled in, so use the [KRAP page's heightmap](krap-page.md) for that.

Beacon users keep Beacon's features: multiple passes (`mesh_runs`), averaging, zero reference and so on. KRAP only changes where the probe goes.

Adaptive meshes made by Klipper or Beacon aren't saved as a profile. When KRAP has to work out the adaptive area itself (probes that can't do it safely on their own), the mesh is kept as `krap_adaptive` so it doesn't replace `default`. `SAVE_CONFIG` then saves it too; remove it with `BED_MESH_PROFILE REMOVE=krap_adaptive` if you don't want it.

## Scan tests (scan-lab branch)

The scanning-probe experiments are kept out of KRAP itself, in `klippy/krap_lab.py` on the [`scan-lab` branch](https://github.com/SeeingREDTonight/KRAP/tree/scan-lab): `KRAP_SCAN_SPEED_TEST` (the fastest scan speed that still matches a slow scan), `KRAP_SCAN_TEST` (scan direction, overlap, height, acceleration, bed warping, probe drift) and `KRAP_MESH_DENSITY` (how many mesh points a bed really needs). Put `krap_lab.py` next to `krap.py` and KRAP adds those commands at the next restart; that branch's README describes them.

## Mesh shape and comparing meshes

**Comparing meshes on the KRAP page.** On the heightmap card, tick *compare two meshes* and pick two profiles, for example today's `default` minus last week's. The map then shows the difference (red higher, blue lower, centred on zero) with RMS, worst point, offset removed, tilt, scan lag and RMS without tilt. Points KRAP filled in, in either mesh, are left out of those numbers, so the guessed corners don't count as the worst point.

- **`KRAP_MESH_SHAPE [PROFILE=] [NOTE=]`** splits a saved mesh into tilt (left to right, front to back), bow along X and along Y (edges against the middle), twist (the saddle that frame or gantry racking makes) and whatever's left, all in mm. It doesn't scan. Each run adds a line to `krap_mesh_shape.csv`, so you can compare before and after changing the gantry, the bed mounting and so on; `NOTE=` (one word) labels the run. Filled-in points are left out.
