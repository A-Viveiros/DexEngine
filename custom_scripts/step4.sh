#!/usr/bin/env bash
# Stage 4 (record) for one dataset and hand, inside the dexengine:dev container. Run step3.sh first (the campaign).
#
#   bash custom_scripts/step4.sh [--bundle <id>]   # record finalized bundles, append them to the LeRobot dataset

set -euo pipefail

DATASET="hot3d"
GPU=0
CAMPAIGN="${CAMPAIGN:-local01}"
ONLY_BUNDLE=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --bundle) ONLY_BUNDLE="$2"; shift 2 ;;
        *) echo "usage: $0 [--bundle <id>]" >&2; exit 2 ;;
    esac
done

export DEXENGINE_BLAS_PIN_SKIP=1 DEXENGINE_ARM=rby1 DEXENGINE_HAND=xhand_pro

cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT="${DEXENGINE_MAIN_ROOT:?DEXENGINE_MAIN_ROOT is not set (the container sets it to /data)}"
export DEXENGINE_MAIN_ROOT="$ROOT"
MANIFESTS="$ROOT/overfit/rl_manifests/$CAMPAIGN"
MANIFEST="$MANIFESTS/$DEXENGINE_HAND/manifest.json"
export DEXENGINE_RL_QUEUE_ROOT="$ROOT/overfit/rl_queue"
# Pieces and the final dataset sit under /data/data, the folder mounted from the host.
PIECES="$ROOT/data/record_pieces/$CAMPAIGN"
FINAL="$ROOT/data/$DATASET/collect/${DEXENGINE_ARM}_${DEXENGINE_HAND}"
CAMPAIGN_ARGS=(--manifests "$MANIFESTS" --campaign "$CAMPAIGN" --order "$DEXENGINE_HAND" --judge-overflow-wait-h -1)

# git through the copied submodule folder (header). GIT_WORK_TREE overrides the copy's host worktree path, and the
# copy belongs to another user than this container's.
export GIT_DIR="${DEXENGINE_GIT_DIR:-$ROOT/dexengine.git}" GIT_WORK_TREE="$PWD"
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=safe.directory GIT_CONFIG_VALUE_0="*"
if ! git rev-parse --verify -q HEAD > /dev/null; then
    echo "✗ no git folder at $GIT_DIR. From the host: docker cp <academy-ai>/.git/modules/phases/phase-3/src/DexEngine/." \
        "<container>:$GIT_DIR" >&2
    exit 2
fi

# On aarch64 Isaac Sim refuses to start unless libgomp is preloaded (trainer, judge and record sessions).
if [[ "$(uname -m)" == "aarch64" ]]; then
    export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}/lib/aarch64-linux-gnu/libgomp.so.1"
fi
export WANDB_MODE="${WANDB_MODE:-offline}"

[[ -f "$MANIFEST" ]] || { echo "✗ no manifest $MANIFEST: run step3.sh first" >&2; exit 2; }
mapfile -t bundles < <(python3 -c 'import json, sys; [print(b["id"]) for b in json.load(open(sys.argv[1]))["bundles"]]' \
    "$MANIFEST")
for b in "${bundles[@]}"; do
    [[ -z "$ONLY_BUNDLE" || "$b" == "$ONLY_BUNDLE" ]] || continue
    out="$PIECES/$b"
    echo -e "\n===== record $b -> $out"
    # rc 1 = some clips excluded (below the completion threshold or no successful rollout): the rest is stored.
    rc=0
    python scripts/stage4_record.py bundle --hand "$DEXENGINE_HAND" --campaign "$CAMPAIGN" --bundle "$b" \
        --gpu "$GPU" --out "$out" --round orig --queue-root "$DEXENGINE_RL_QUEUE_ROOT" || rc=$?
    [[ $rc -eq 0 || $rc -eq 1 ]] || { echo "✗ record $b failed (rc $rc)" >&2; exit "$rc"; }
    python scripts/stage4_record.py merge append --final "$FINAL" --piece "$out/rounds/orig/dataset" \
        --piece-id "${CAMPAIGN}_$b"
done
echo -e "\nLeRobot dataset: $FINAL · pieces (videos per bundle): $PIECES"
