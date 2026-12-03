# Installing, updating and uninstalling

## Requirements

- Klipper or Kalico, recent enough to have `[bed_mesh]` `ADAPTIVE` support.
- Moonraker and Mainsail for the KRAP page (optional; the Klipper side works without them).
- Any probe. The single-pass mesh that squeezes between obstacles needs a scanning probe: Beacon, eddy-ng, or a probe that uses Klipper/Kalico's own `rapid_scan` mesh method. Other probes get a mesh stitched together from several smaller ones.
- eddy-ng on mainline Klipper: the one-pass scan needs eddy-ng's own `bed_mesh.py` patch (its `install.sh` makes it). Without the patch, when a rapid scan is requested and a zone is in the way, KRAP meshes around the zones without the one-pass scan (stitched from several scans, or the largest clear area when only one scan fits) and says so once.
- Tested on CoreXY with a quad gantry (Sovol SV08). Red zones themselves work on any kinematics.

## Install

## With the install script (recommended)

SSH into your printer, then:

```bash
cd ~
git clone https://github.com/SeeingREDTonight/KRAP.git
cd KRAP
./install.sh
```

The script:

1. Links `krap.py`, `krap_redzone.py` and `krap_purge.py` into Klipper. It uses `klippy/plugins/` on Kalico and `klippy/extras/` on mainline Klipper, chosen automatically.
2. Links the KRAP page component into Moonraker.
3. Hides those links from Klipper's and Moonraker's git, so the update manager doesn't call them "dirty".
4. Copies `krap.cfg` into a `krap/` folder in your config folder. **An existing `krap.cfg` is never overwritten.** If an older install left `krap.cfg` loose in the config folder, it offers to move it into `krap/` and update the include in `printer.cfg` (backup: `printer.cfg.before-krap-folder`).
5. Asks before adding `[include krap/krap.cfg]` as the first line of `printer.cfg`, and keeps a backup (`printer.cfg.before-krap`).
6. Adds `[krap_ui]` to `moonraker.conf`, and asks whether to add KRAP to the update manager.
7. Adds the KRAP link to Mainsail's sidebar (`.theme/navi.json`), keeping any links already there.
8. Asks before restarting Klipper and Moonraker.

Re-running it is safe, and fixes broken links. If your folders aren't in the usual places, tell it where they are:

```bash
KLIPPER_DIR=~/kalico MOONRAKER_DIR=~/moonraker CONFIG_DIR=~/printer_data/config ./install.sh
```

Options: `--yes` answers yes to every question, and `--uninstall` removes everything the script added except your config files.

After installing, **KRAP does nothing until you add red zones.** Freshly installed KRAP is harmless. Keep it that way by measuring them next: see [Finding your red zones](red-zones.md).

## Manual install

<details>
<summary>Step by step, if you'd rather not run the script</summary>

```bash
cd ~ && git clone https://github.com/SeeingREDTonight/KRAP.git

# Kalico:
ln -sf ~/KRAP/klippy/krap.py         ~/klipper/klippy/plugins/krap.py
ln -sf ~/KRAP/klippy/krap_redzone.py ~/klipper/klippy/plugins/krap_redzone.py
ln -sf ~/KRAP/klippy/krap_purge.py   ~/klipper/klippy/plugins/krap_purge.py
# mainline Klipper: same three lines, but into ~/klipper/klippy/extras/

# KRAP page
ln -sf ~/KRAP/moonraker/krap_ui.py ~/moonraker/moonraker/components/krap_ui.py

# keep the update manager from reporting Klipper/Moonraker as dirty
echo "klippy/plugins/krap*.py" >> ~/klipper/.git/info/exclude      # or klippy/extras/
echo "moonraker/components/krap_ui.py" >> ~/moonraker/.git/info/exclude

mkdir -p ~/printer_data/config/krap
cp ~/KRAP/config/krap.cfg ~/printer_data/config/krap/
```

Then:

- Put `[include krap/krap.cfg]` on the **first line** of `printer.cfg`. It must come before `[bed_mesh]`, `[quad_gantry_level]` and your probe section for placeholders to work.
- Add the contents of [`moonraker/moonraker.conf.example`](../moonraker/moonraker.conf.example) to `moonraker.conf`.
- Add the entry in [`mainsail/navi.json`](../mainsail/navi.json) to `~/printer_data/config/.theme/navi.json`. Create the file if it doesn't exist; it's a JSON list, so put the entry inside the existing `[ ]`.
- Restart Moonraker and Klipper.

</details>

## Updating and uninstalling

If you let the installer add KRAP to Moonraker's update manager, KRAP shows up in Mainsail's **Machine → Update Manager** like everything else. (That needs this repository to be public.) Otherwise:

```bash
cd ~/KRAP && git pull
```

Then restart Klipper. Updating never touches your `krap.cfg`. After updating from a version that kept its files loose in the config folder, run `~/KRAP/install.sh` once to move `krap.cfg` into `krap/` too; KRAP moves its other files itself.

To clear KRAP off your printer:

```bash
~/KRAP/install.sh --uninstall
```

This removes the links, the git excludes and the sidebar entry. It deliberately leaves your config alone. Then:

- remove `[include krap/krap.cfg]` from `printer.cfg`, and replace any `krap` placeholders with numbers **first**, or Klipper won't start;
- remove `[krap_ui]` and `[update_manager krap]` from `moonraker.conf`;
- delete the `krap/` folder in your config folder (config, logs and exports) and `~/KRAP` if you like.
