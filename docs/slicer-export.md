# Slicer export

KRAP stops a bad move at the printer, which saves the hardware but fails the print. Giving the slicer the same zones means it never plans that move in the first place.

Run `KRAP_EXPORT`, or press **Export files** on the KRAP page (which also shows the Orca text live, with a copy button). It writes these to the `krap/` folder, where you can download them from Mainsail's file manager or the links on the page:

| File | Use it for |
|---|---|
| `krap_slicer_orca_volumes.txt` | **OrcaSlicer 2.5+**: paste into Printer settings → Basic information → Printable space → **Toolhead collision volumes** (Advanced mode). Orca routes travel moves around them, cuts brims and supports back, and won't let you place a model in one. |
| `krap_bed_shape.stl` | **Any slicer, custom bed shape**: Printer settings → Bed shape → Shape: **Custom**. The bed outline with each zone cut out as a notch, in printer coordinates. The slicer won't let a model sit in a notch or print there. Travel moves aren't rerouted. |
| `krap_bed_model.stl` | **Any slicer, custom bed model**: Printer settings → Bed shape → **Model**. A plate the size of your bed with a block on each zone, centred so it lines itself up. Visual only. |
| `krap_cad_keepout.stl` / `krap_cad_keepout.step` | **CAD keep-out reference**: one solid per zone, in printer coordinates, from Z0 to the top of the Z travel, for designing parts around the obstacles. |

**Don't import the zones as a model.** Slicers move imported models to the middle of the bed and would try to print them. Use the collision-volume text or the bed model as described.

For the bed model to line up, the slicer's bed shape must match KRAP's bed: the same size and origin. That's the travel area, or `bed_min`/`bed_max` if you set them. `KRAP_EXPORT` prints the size it used. Zone blocks are 10 mm tall, or the zone's `z_max` if lower, so they're visible without filling the view.

How zones are exported:

- **Margin included:** the boxes are the shape KRAP actually enforces.
- **Open-ended sides are cut at the travel limits.** A zone with only `x_max` and `y_max` becomes a box from the corner of the machine. A zone with no Z limits runs from Z0 to the top of the Z travel, which Orca writes as a full-height volume.
- **The bed shape can only notch zones that reach the bed edge.** Slicers use just the outer outline, so a zone in the middle of the bed would be a hole. `KRAP_EXPORT` lists any zone it had to leave out. If zones split the bed into separate pieces (pieces that only touch at a corner count as separate), the shape is the largest piece. KRAP checks the outline against the zones before writing it.
- Zones you've switched off (`enabled: False` or `KRAP_SET`) are left out.
- **Printing-only zones are included.** Slicer volumes only apply to the print, which is exactly when those zones are enforced.

Slicers in the PrusaSlicer family (PrusaSlicer, SuperSlicer, preFlight) have no separate keep-out feature, so the bed shape does that job there (tested in preFlight: a model placed in a notch won't slice).

Orca doesn't check moves inside firmware macros such as `PRINT_START`. That's still KRAP's job.

## Pull the zones into Orca (optional)

Copying and pasting gets old if your zones change. The OrcaSlicer helper plugin (OrcaSlicer 2.5.1 or newer) fetches the zones from the printer and keeps Orca's **Toolhead collision volumes** in step with them.

**Install it:**

1. Get `krap_orca.py`: say yes when `install.sh` offers it and download it from the `krap/` folder in Mainsail, or take it from [`orca/`](../orca/krap_orca.py) in this repo.
2. In Orca, open the Plugins window, choose **Install plugin** and pick the file. Allow it to start a background thread when asked.

**It runs by itself** when Orca starts, when you pick a printer, and whenever slicing starts. If the printer's address answers with KRAP, its zones go into the printer profile. A printer without KRAP is left alone, quietly. The first time, Orca asks whether the plugin may reach your printer: allow it, and the sync carries on.

When the zones change, Orca shows a notice and the printer profile gets an unsaved change. Save the profile to keep them. If they already match, nothing happens.

To sync by hand, or to see why it isn't working, run **Pull red zones from KRAP** in the Plugins window. To stop the automatic sync, set `auto_sync` to `false` in the plugin's **Config** tab.

Good to know:

- It finds the printer through the profile's print host. If that's empty or wrong, set `printer_url` (and `api_key`, if Moonraker needs one) in the plugin's **Config** tab.
- It replaces the whole collision-volume list, so anything you typed in there yourself goes. Put every obstacle in KRAP instead.
- With no enabled red zones, it leaves Orca's list alone.
- It fills the shared list. If "Collision volume behavior" is set to individual per extruder, it stops and says so.
- If Moonraker refuses the request, add your computer to `trusted_clients` in `moonraker.conf`, as for the KRAP page.
- An automatic sync that fails shows a warning once, not on every slice.
