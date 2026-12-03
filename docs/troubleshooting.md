# Troubleshooting (when KRAP hits the fan)

- **Klipper won't start: "`gantry_corners` is 'krap' but…"**: there's not enough learned QGL data yet. Put numbers back in `gantry_corners`, turn on `qgl_log`, run a few QGLs, then switch back.
- **"Can not update MCU … as it is shutdown" after a restart**: the MCU was already in shutdown when Klipper restarted. Send `FIRMWARE_RESTART`.
- **A move I expected to work is refused**: `KRAP_TEST` with the move's start and end shows which zone it hits. Remember that `margin` makes every zone bigger, and moves are checked along their whole path, not just the end point.
- **The mesh is several scans instead of one continuous scan**: continuous needs Beacon's own proximity scan (not `PROBE_METHOD=contact`), or `METHOD=rapid_scan` on a probe that supports it. Anything else falls back to stitched scans. Check `full_mesh` in `[krap]` too.
- **"KRAP: bed_mesh won't rapid-scan with … here, so KRAP meshes around the zones without it."**: `bed_mesh` wouldn't do a `rapid_scan` with that probe, so KRAP meshed around the zones without the one-pass scan: stitched from several scans, or the largest clear area when only one scan fits. It says this once per Klipper session. With eddy-ng on mainline Klipper the message adds a hint: run eddy-ng's `install.sh`, which patches `bed_mesh.py` to allow the scan. Either way the mesh is slower, but it stays out of the zones.
- **The KRAP page isn't in the sidebar**: check `.theme/navi.json` in your config folder, then hard-refresh Mainsail (Ctrl+F5).
