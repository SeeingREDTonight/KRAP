#!/usr/bin/env bash
# KRAP batch-mode tests: set up the Klipper and Kalico trees they run on.
#
#   bash tests/batch/setup_trees.sh        (Linux or WSL)
#   bash -s < tests/batch/setup_trees.sh   (the same, fed on stdin)
#
# For each tree below this clones the repository into $KRAP_BATCH_DIR
# (default ~/krap-batch/trees/<name>), checks out the pinned commit, builds
# Klipper's stm32f407 test config for the MCU dictionary that batch mode
# needs, and makes a Python 3.12 venv with uv holding
# scripts/klippy-requirements.txt. It then writes $KRAP_BATCH_DIR/trees.json,
# the file test_batch.py reads through KRAP_BATCH_TREES. A tree that fails is
# left out of trees.json; why is printed at the end and the full output kept
# in $KRAP_BATCH_DIR/logs/<name>.log. Re-running it reuses what is there.
#
# Environment:
#   KRAP_BATCH_DIR     where everything goes (default ~/krap-batch)
#   KRAP_BATCH_MIRROR  a local git repository that already holds the pinned
#                      commits: clone from it instead of GitHub. It is only
#                      read, by a plain git clone.
#   UV                 the uv to use (default: uv on PATH, else ~/.local/bin/uv)
#
# Needs git, make, gcc, arm-none-eabi-gcc, python3 and uv.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
set -euo pipefail

DIR="${KRAP_BATCH_DIR:-$HOME/krap-batch}"
MIRROR="${KRAP_BATCH_MIRROR:-}"
MIRROR="${MIRROR/#\~/$HOME}"
UV="${UV:-$(command -v uv || echo "$HOME/.local/bin/uv")}"
MAINLINE_URL=https://github.com/Klipper3d/klipper
KALICO_URL=https://github.com/KalicoCrew/kalico

# name, repository, commit, folder KRAP's modules are linked into
TREES=(
    "mainline $MAINLINE_URL e6c3e65fd klippy/extras"
    "kalico-bleeding-edge-v2 $KALICO_URL fb4e09bc7 klippy/plugins"
    "kalico-main $KALICO_URL 122c70c8c klippy/plugins"
)

setup_tree() {   # setup_tree name url commit plugin_dir
    local name=$1 url=$2 commit=$3 plugin_dir=$4
    local tree="$DIR/trees/$name" venv="$DIR/venvs/$name"
    local dict="$DIR/dict/$name-stm32f407.dict"
    echo "== $name: $commit from ${MIRROR:-$url}"
    if [ ! -d "$tree/.git" ]; then
        rm -rf "$tree"
        git clone -q --no-checkout -c core.autocrlf=false \
            "${MIRROR:-$url}" "$tree"
        # point the clone at the public repository, not the mirror, so
        # nothing done in it can reach the mirror
        git -C "$tree" remote set-url origin "$url"
    fi
    git -C "$tree" -c advice.detachedHead=false checkout -q --detach "$commit"
    git -C "$tree" log -1 --format='HEAD %H %ci %s'
    [ -d "$tree/$plugin_dir" ] || { echo "no $plugin_dir in $tree"; return 1; }

    echo "== $name: MCU dictionary (test/configs/stm32f407.config)"
    cp "$tree/test/configs/stm32f407.config" "$tree/.config"
    make -C "$tree" olddefconfig
    make -C "$tree" -j"$(nproc)"
    cp "$tree/out/klipper.dict" "$dict"

    echo "== $name: venv"
    [ -x "$venv/bin/python" ] || "$UV" venv -q --python 3.12 "$venv"
    "$UV" pip install -q --python "$venv/bin/python" \
        -r "$tree/scripts/klippy-requirements.txt"
    "$venv/bin/python" --version
}

mkdir -p "$DIR/trees" "$DIR/venvs" "$DIR/dict" "$DIR/logs"
ok=()
failed=()
for spec in "${TREES[@]}"; do
    read -r name url commit plugin_dir <<<"$spec"
    log="$DIR/logs/$name.log"
    set +e
    ( set -e; setup_tree "$name" "$url" "$commit" "$plugin_dir" ) \
        </dev/null >"$log" 2>&1
    rc=$?
    set -e
    if [ $rc = 0 ]; then
        tree="$DIR/trees/$name"
        ok+=("$name|$tree|$DIR/venvs/$name/bin/python|$DIR/dict/$name-stm32f407.dict|$plugin_dir|$(git -C "$tree" rev-parse HEAD)")
        echo "ok      $name ($(git -C "$tree" rev-parse --short=9 HEAD))"
    else
        failed+=("$name")
        echo "FAILED  $name (exit $rc); last lines of $log:"
        tail -n 25 "$log" | sed 's/^/        /'
    fi
done

python3 - "$DIR/trees.json" "${ok[@]}" <<'EOF'
import json, sys
keys = ("name", "tree", "python", "dict", "plugin_dir", "commit")
trees = [dict(zip(keys, a.split("|"))) for a in sys.argv[2:]]
with open(sys.argv[1], "w") as f:
    json.dump(trees, f, indent=2)
    f.write("\n")
EOF
echo "wrote $DIR/trees.json with ${#ok[@]} tree(s)"
if [ ${#failed[@]} != 0 ]; then
    echo "left out: ${failed[*]}"
    exit 1
fi
