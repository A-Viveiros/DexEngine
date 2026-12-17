#!/usr/bin/env bash
# Clear the outputs of every pipeline stage (1-4) for one dataset, keeping the inputs, so the pipeline can be rerun
# from `read_raw <ds> read`. Run it inside the dexengine:dev container.
#
#   bash custom_scripts/clear_outputs.sh [--dataset hot3d]          # dry run: list what would be deleted
#   bash custom_scripts/clear_outputs.sh [--dataset hot3d] --yes    # delete it
#
# Deleted (under the data root $DEXENGINE_MAIN_ROOT):
#   data/<ds>/*  except data/<ds>/raw   MANO layer, retarget/base layers, INTAKE ledgers, object assets, collect
#   data/_stage/reread_<ds>             the read_raw stage (its raw/ holds only links, which are removed, not followed)
#   precompute/ overfit/ logs/ results/ contact sidecars, wrist cache, f0 shadows, reach maps, RL runs, recordings
# and, in the code checkout, the relative outputs the custom scripts write: clips.txt and logs/.
#
# Kept: data/<ds>/raw, data/body_models, data/assets, data/_stage/<hand> (vendor URDFs the rigs are built from),
# and the built hand rigs in assets/robots/hands/*/mjcf (rebuilding them can change the registered rig hash).
#
# precompute/, overfit/ and logs/ are shared by every dataset under the data root and also hold the per-combo reach
# map (step 8), which takes long to rebuild. Remove the paths from TARGETS below to keep them.

set -euo pipefail

DATASET="hot3d"
CONFIRM=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --dataset) DATASET="${2:?--dataset needs a value}"; shift 2 ;;
        --yes) CONFIRM=1; shift ;;
        -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

ROOT="${DEXENGINE_MAIN_ROOT:?DEXENGINE_MAIN_ROOT is not set (the container sets it to /data)}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DS_DIR="$ROOT/data/$DATASET"

[[ -d "$ROOT/data" ]] || { echo "no data/ under the data root $ROOT" >&2; exit 2; }
[[ -d "$DS_DIR/raw" ]] || { echo "no raw data at $DS_DIR/raw -- wrong dataset or data root?" >&2; exit 2; }

TARGETS=()
for p in "$DS_DIR"/* "$DS_DIR"/.[!.]*; do
    [[ -e "$p" || -L "$p" ]] || continue
    [[ "$p" == "$DS_DIR/raw" ]] && continue
    TARGETS+=("$p")
done
for p in \
    "$ROOT/data/_stage/reread_$DATASET" \
    "$ROOT/precompute" "$ROOT/overfit" "$ROOT/logs" "$ROOT/results" \
    "$REPO/clips.txt" "$REPO/logs"; do
    [[ -e "$p" || -L "$p" ]] && TARGETS+=("$p")
done

if [[ ${#TARGETS[@]} -eq 0 ]]; then
    echo "nothing to clear for $DATASET under $ROOT"
    exit 0
fi

echo "dataset $DATASET · data root $ROOT · code $REPO"
for p in "${TARGETS[@]}"; do
    printf '  %8s  %s\n' "$(du -sh "$p" 2>/dev/null | cut -f1)" "$p"
done

if [[ $CONFIRM -ne 1 ]]; then
    echo "dry run: nothing deleted (add --yes to delete the paths above)"
    exit 0
fi

rm -rf -- "${TARGETS[@]}"
echo "deleted ${#TARGETS[@]} paths; kept $DS_DIR/raw"
