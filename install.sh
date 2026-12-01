#!/usr/bin/env bash
# KRAP - Klipper Red-zone Aware Purge: installer
#
#   ./install.sh              install (or re-run to repair links)
#   ./install.sh --uninstall  remove the links and registrations
#   ./install.sh --yes        answer yes to every question
#
# Paths can be overridden with environment variables:
#   KLIPPER_DIR   (default ~/klipper)
#   MOONRAKER_DIR (default ~/moonraker)
#   CONFIG_DIR    (default ~/printer_data/config)
#
# Copyright (C) 2026 SeeingREDTonight (Red)
# This file may be distributed under the terms of the GNU GPLv3 license.
set -euo pipefail

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KLIPPER_DIR="${KLIPPER_DIR:-$HOME/klipper}"
MOONRAKER_DIR="${MOONRAKER_DIR:-$HOME/moonraker}"
CONFIG_DIR="${CONFIG_DIR:-$HOME/printer_data/config}"
YES=0
MODE=install
for arg in "$@"; do
    case "$arg" in
        -y|--yes) YES=1 ;;
        -u|--uninstall) MODE=uninstall ;;
        -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
        *) echo "Unknown option: $arg"; exit 1 ;;
    esac
done

red()  { printf '\033[31m%s\033[0m\n' "$*"; }
grn()  { printf '\033[32m%s\033[0m\n' "$*"; }
info() { printf '  %s\n' "$*"; }
ask() {   # ask "question" -> 0 for yes
    [ "$YES" = 1 ] && return 0
    local a; read -r -p "$1 [y/N] " a
    [[ "$a" =~ ^[Yy] ]]
}

if [ "$(id -u)" = 0 ]; then
    red "Don't run this as root. Run it as the user Klipper runs as."; exit 1
fi
[ -d "$KLIPPER_DIR/klippy" ] || { red "Klipper not found at $KLIPPER_DIR (set KLIPPER_DIR)"; exit 1; }

# Kalico loads plugins from klippy/plugins, mainline Klipper from klippy/extras
if [ -d "$KLIPPER_DIR/klippy/plugins" ]; then
    KDEST="$KLIPPER_DIR/klippy/plugins"; FLAVOUR="Kalico"
else
    KDEST="$KLIPPER_DIR/klippy/extras"; FLAVOUR="Klipper"
fi
MDEST="$MOONRAKER_DIR/moonraker/components"
KFILES=(krap.py krap_redzone.py krap_purge.py)

exclude_add() {   # repo pattern: keep our links out of that repo's git status
    local ex="$1/.git/info/exclude"
    [ -d "$1/.git" ] || return 0
    mkdir -p "$(dirname "$ex")"; touch "$ex"
    grep -qxF "$2" "$ex" || echo "$2" >> "$ex"
}
exclude_del() {
    local ex="$1/.git/info/exclude"
    [ -f "$ex" ] || return 0
    grep -vxF "$2" "$ex" > "$ex.tmp" || true
    mv "$ex.tmp" "$ex"
}
navi() {   # navi add|remove: Mainsail sidebar entry in .theme/navi.json
    python3 - "$CONFIG_DIR/.theme/navi.json" "$SRC/mainsail/navi.json" "$1" <<'EOF'
import json, os, sys
path, entry_file, action = sys.argv[1:4]
entries = []
if os.path.exists(path):
    with open(path) as f:
        entries = json.load(f)
entries = [e for e in entries if e.get("href") != "/server/krap"]
if action == "add":
    with open(entry_file) as f:
        entries += json.load(f)
os.makedirs(os.path.dirname(path), exist_ok=True)
with open(path, "w") as f:
    json.dump(entries, f, indent=2)
    f.write("\n")
EOF
}

restart_services() {
    if ask "Restart Klipper and Moonraker now? (don't do this mid-print)"; then
        sudo systemctl restart moonraker || red "Moonraker restart failed"
        sudo systemctl restart klipper || red "Klipper restart failed"
        info "If Klipper reports an MCU shutdown afterwards, send FIRMWARE_RESTART."
    else
        info "Restart Klipper and Moonraker yourself when ready."
    fi
}

if [ "$MODE" = uninstall ]; then
    echo "Removing KRAP from $FLAVOUR ($KDEST)"
    for f in "${KFILES[@]}"; do
        rm -f "$KDEST/$f"
        exclude_del "$KLIPPER_DIR" "klippy/$(basename "$KDEST")/$f"
    done
    rm -f "$MDEST/krap_ui.py"
    exclude_del "$MOONRAKER_DIR" "moonraker/components/krap_ui.py"
    [ -f "$CONFIG_DIR/.theme/navi.json" ] && navi remove
    grn "Links removed."
    info "Your config is untouched. Remove these yourself:"
    info "  [include krap.cfg] in printer.cfg (and any 'krap' placeholders)"
    info "  [krap_ui] and [update_manager krap] in moonraker.conf"
    info "  krap.cfg, krap_qgl.json, krap_mesh.json and the krap_bed_*, krap_cad_*, krap_slicer_* exports in $CONFIG_DIR"
    restart_services
    exit 0
fi

echo "Installing KRAP for $FLAVOUR"

# 1. Klipper module
for f in "${KFILES[@]}"; do
    ln -sfn "$SRC/klippy/$f" "$KDEST/$f"
    exclude_add "$KLIPPER_DIR" "klippy/$(basename "$KDEST")/$f"
done
info "linked ${KFILES[*]} into $KDEST"

# 2. Moonraker page
if [ -d "$MDEST" ]; then
    ln -sfn "$SRC/moonraker/krap_ui.py" "$MDEST/krap_ui.py"
    exclude_add "$MOONRAKER_DIR" "moonraker/components/krap_ui.py"
    info "linked krap_ui.py into $MDEST"
else
    red "Moonraker not found at $MOONRAKER_DIR: skipping the KRAP page (set MOONRAKER_DIR)"
fi

# 3. Config template (never overwritten)
if [ -d "$CONFIG_DIR" ]; then
    if [ -e "$CONFIG_DIR/krap.cfg" ]; then
        info "krap.cfg already exists: left as it is"
    else
        cp "$SRC/config/krap.cfg" "$CONFIG_DIR/krap.cfg"
        info "copied krap.cfg into $CONFIG_DIR"
    fi
else
    red "Config folder $CONFIG_DIR not found (set CONFIG_DIR): copy config/krap.cfg yourself"
fi

# 4. printer.cfg include: must be the first line so placeholders work
PCFG="$CONFIG_DIR/printer.cfg"
if [ -f "$PCFG" ]; then
    if grep -qE '^\[include krap\.cfg\]' "$PCFG"; then
        info "printer.cfg already includes krap.cfg"
    elif ask "Add [include krap.cfg] as the first line of printer.cfg?"; then
        cp "$PCFG" "$PCFG.before-krap"
        { echo "[include krap.cfg]"; cat "$PCFG.before-krap"; } > "$PCFG"
        info "added (backup: printer.cfg.before-krap)"
    else
        info "Add [include krap.cfg] at the very top of printer.cfg yourself."
    fi
fi

# 5. moonraker.conf: page component and update manager
MCONF="$CONFIG_DIR/moonraker.conf"
if [ -f "$MCONF" ] && [ -d "$MDEST" ]; then
    if ! grep -qE '^\[krap_ui\]' "$MCONF"; then
        printf '\n[krap_ui]\n' >> "$MCONF"
        info "added [krap_ui] to moonraker.conf"
    fi
    if ! grep -qE '^\[update_manager krap\]' "$MCONF" && \
            ask "Add KRAP to Moonraker's update manager?"; then
        cat >> "$MCONF" <<EOF

[update_manager krap]
type: git_repo
path: $SRC
origin: https://github.com/SeeingREDTonight/KRAP.git
primary_branch: main
managed_services: klipper moonraker
EOF
        info "added [update_manager krap] to moonraker.conf"
    fi
fi

# 6. Mainsail sidebar link
if [ -d "$CONFIG_DIR" ]; then
    navi add && info "added the KRAP link to Mainsail's sidebar (.theme/navi.json)"
fi

grn "KRAP installed."
info "Next: measure your red zones (see README) and add them to krap.cfg."
restart_services
