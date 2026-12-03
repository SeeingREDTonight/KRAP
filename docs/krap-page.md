# The KRAP page

Open **KRAP** in Mainsail's sidebar, or go to `http://<printer>/server/krap`.

- **Map:** travel, bed, probe reach, red zones (printing-only ones in amber: hatched while enforced, dashed while not), the last planned purge, the planned mesh (scan path or scan rectangles, with filled-in points marked), the last mesh, QGL points (nozzle and probe), print objects and the toolhead, live. Hover for coordinates and whether that spot is blocked.
- **Red zones:** turn zones on and off without a restart. Turning one off asks for confirmation. Printing-only zones are tagged "while printing" and say whether they're enforced right now; zones with `probing: allow` are tagged "probing passes over".
- **Machine / Mesh plan / QGL points:** what KRAP planned, including the Z homing spots and the resonance point. When a section isn't set to `krap`, it shows the config to paste.
- **Slicer export:** the zones as OrcaSlicer collision volumes, ready to copy, and a button that writes the bed shape, bed model and CAD files.
- **Heightmap:** the loaded mesh profile, top-down, with the filled-in points left out. The colour scale and the range only use measured points. Hover for values; tick the box to show the filled points hatched.

![Heightmap with filled points shown](heightmap.png)

The page only uses Moonraker's normal printer API. If it says Moonraker refused the request, add your computer to `trusted_clients` in `moonraker.conf`.
