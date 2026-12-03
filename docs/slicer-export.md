# Slicer export

KRAP stops a bad move at the printer, which saves the hardware but fails the print. Giving the slicer the same zones means it never plans that move in the first place.

Run `KRAP_EXPORT`, or press **Export files** on the KRAP page. It writes these to the `krap/` folder, where you can download them from Mainsail's file manager or the links on the page:

| File | Use it for |
|---|---|
| `krap_slicer_orca_volumes.txt` | **OrcaSlicer 2.5+**: paste into Printer settings → Basic information → Printable space → **Toolhead collision volumes** (Advanced mode). Orca routes travel moves around them, cuts brims and supports back, and won't let you place a model in one. |
| `krap_bed_shape.stl` | **Any slicer, custom bed shape**: Printer settings → Bed shape → Shape: **Custom**. The bed outline with each zone cut out as a notch, in printer coordinates. The slicer won't let a model sit in a notch or print there. Travel moves aren't rerouted. |
| `krap_bed_model.stl` | **Any slicer, custom bed model**: Printer settings → Bed shape → **Model**. A plate the size of your bed with a block on each zone, centred so it lines itself up. Visual only. |
| `krap_cad_keepout.stl` / `krap_cad_keepout.step` | **CAD keep-out reference**: one solid per zone, in printer coordinates, from Z0 to the top of the Z travel, for designing parts around the obstacles. |

Shape and model work together: load the shape to keep prints out of the zones, and the model to see them.

**Don't import the zones as a model.** Slicers move imported models to the middle of the bed and would try to print them. Use the collision-volume text or the bed model as described.

For the bed model to line up, the slicer's bed shape must match KRAP's bed: the same size and origin. That's the travel area, or `bed_min`/`bed_max` if you set them. `KRAP_EXPORT` prints the size it used. Zone blocks are 10 mm tall, or the zone's `z_max` if lower, so they're visible without filling the view.

The Orca text is also shown live on the KRAP page with a copy button, so you don't need to export just for that.

How zones are exported:

- **Margin included:** the boxes are the shape KRAP actually enforces.
- **Open-ended sides are cut at the travel limits.** A zone with only `x_max` and `y_max` becomes a box from the corner of the machine. A zone with no Z limits runs from Z0 to the top of the Z travel, which Orca writes as a full-height volume.
- **The bed shape can only notch zones that reach the bed edge.** Slicers use just the outer outline, so a zone in the middle of the bed would be a hole. `KRAP_EXPORT` lists any zone it had to leave out. If zones split the bed into separate pieces (pieces that only touch at a corner count as separate), the shape is the largest piece. KRAP checks the outline against the zones before writing it.
- Zones you've switched off (`enabled: False` or `KRAP_SET`) are left out.
- **Printing-only zones are included.** Slicer volumes only apply to the print, which is exactly when those zones are enforced.

Slicers in the PrusaSlicer family (PrusaSlicer, SuperSlicer, preFlight) have no separate keep-out feature, so the bed shape does that job there. Tested in preFlight: a model placed in a notch won't slice. KRAP still enforces the zones at the printer.

Orca doesn't check moves inside firmware macros such as `PRINT_START`. That's still KRAP's job.
