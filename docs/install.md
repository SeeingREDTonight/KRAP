# Installing, updating and uninstalling

## Requirements

- Klipper or Kalico, recent enough to have `[bed_mesh]` `ADAPTIVE` support.
- Moonraker and Mainsail for the KRAP page (optional; the Klipper side works without them).
- Any probe. The one-pass mesh that squeezes between obstacles needs a scanning probe (Beacon, eddy-ng, or one that uses the `rapid_scan` mesh method); see [Which mesh your probe gets](bed-mesh.md#which-mesh-your-probe-gets). eddy-ng on mainline Klipper also needs eddy-ng's `bed_mesh.py` patch.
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

What it installs, without asking:

- the plugin files, linked into Klipper (`klippy/plugins/` on Kalico, `klippy/extras/` on mainline Klipper, chosen automatically), and the KRAP page component, linked into Moonraker. Both are hidden from git, so the update manager doesn't call Klipper or Moonraker "dirty";
- `krap.cfg`, copied into a `krap/` folder in your config folder. An existing `krap.cfg` is never overwritten;
- `[krap_ui]` in `moonraker.conf`, and a KRAP link in Mainsail's sidebar (`.theme/navi.json`), next to any links already there.

What it asks first:

- whether to add `[include krap/krap.cfg]` as the first line of `printer.cfg`. Your old file is kept as `printer.cfg.before-krap`;
- whether to move a `krap.cfg` left loose in the config folder by an older install into `krap/`, updating the include (backup: `printer.cfg.before-krap-folder`);
- whether to add KRAP to Moonraker's update manager;
- whether to put the [OrcaSlicer helper plugin](slicer-export.md#pull-the-zones-into-orca-optional) in `krap/`, so you can download it from Mainsail;
- whether to restart Klipper and Moonraker.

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

To take KRAP off your printer, in this order:

1. In your config, replace every `krap` placeholder with numbers (`KRAP_CALC` prints the planned values) and remove `[include krap/krap.cfg]` from `printer.cfg`. Klipper won't start with a `krap` value and no KRAP to fill it in.
2. Remove `[krap_ui]` and `[update_manager krap]` from `moonraker.conf`.
3. Run the uninstaller. It removes the links, the git excludes and the sidebar entry, and leaves your config alone:

   ```bash
   ~/KRAP/install.sh --uninstall
   ```

4. Restart Klipper and Moonraker.
5. If you like, delete the `krap/` folder in your config folder (config, logs and exports) and `~/KRAP`.
