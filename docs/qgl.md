# QGL

## Safe probe points

`points: krap` in `[quad_gantry_level]` places the four QGL probe points as far apart as possible, with the probe inside the bed and the **nozzle** (QGL moves the nozzle, not the probe) clear of every zone. `KRAP_CALC` prints them if you'd rather paste numbers. Zones with `probing: allow` are ignored here too, and don't block QGL's moves. QGL flies straight from wherever the toolhead is to its first point, so KRAP first takes it there along a zone-safe route (raised to `horizontal_move_z`).

## Learning the gantry corners (optional)

QGL works out each Z motor's correction from `gantry_corners`: where the gantry pivots on each Z drive. Stock values are often a guess, and a wrong guess means extra QGL passes. KRAP can learn the real pivots from your own QGL runs:

1. Set `qgl_log: True` in `[krap]` and restart.
2. Run `QUAD_GANTRY_LEVEL` a few times, ideally starting from a tilted gantry: turn the motors off, nudge one corner, home, then QGL.
3. Run `KRAP_QGL_CORNERS` to see the fitted corners, their uncertainty, and how much a first correction would leave over with the current and fitted corners. That last estimate comes from the fit itself, so it also checks the fit on runs it hasn't seen. Each run is left out in turn, the corners are fitted from the rest, and KRAP reports how well they predict the left-out run's corrections, next to your current corners, plus how much the corners moved between those fits. A fit that predicts runs it never saw, and barely moves, is one to trust.
4. When it says the fit is trusted, run `KRAP_QGL_CORNERS APPLY=1`, then set `gantry_corners: krap` in `[quad_gantry_level]` so they're used after every restart.

`KRAP_QGL_LOG` lists recent runs (each pass's range, which corner was furthest out) and checks each Z motor for **slack**: a motor that consistently moves a little more or less than asked when going down. A motor flagged there is worth checking for belt tension or a loose pulley.

Logging is **off by default** and stays on your printer. Data is kept in `krap/krap_qgl.json`.
