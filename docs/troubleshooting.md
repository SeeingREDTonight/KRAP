# Troubleshooting (when KRAP hits the fan)

- **Klipper won't start: "`gantry_corners` is 'krap' but…"**: there's not enough learned QGL data yet. Put numbers back in `gantry_corners`, turn on `qgl_log`, run a few QGLs, then switch back.
- **"Can not update MCU … as it is shutdown" after a restart**: the MCU was already in shutdown when Klipper restarted. Send `FIRMWARE_RESTART`.
- **A move I expected to work is refused**: `KRAP_TEST` with the move's start and end shows which zone it hits. Remember that `margin` makes every zone bigger, and moves are checked along their whole path, not just the end point.
- **The mesh is several scans instead of one continuous scan**: see [Which mesh your probe gets](bed-mesh.md#which-mesh-your-probe-gets), and check `full_mesh` in `[krap]`.
- **"KRAP: bed_mesh won't rapid-scan with … here, so KRAP meshes around the zones without it."**: `bed_mesh` turned down the `rapid_scan`, so KRAP meshed around the zones without it. With eddy-ng on mainline Klipper, run eddy-ng's `install.sh` to patch `bed_mesh.py`. The other cases are in [Which mesh your probe gets](bed-mesh.md#which-mesh-your-probe-gets).
- **The KRAP page isn't in the sidebar**: check `.theme/navi.json` in your config folder, then hard-refresh Mainsail (Ctrl+F5).
