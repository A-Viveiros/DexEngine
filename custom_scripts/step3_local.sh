#!/usr/bin/env bash
# Stage 3 (RL training via campaign, local mode) for one dataset and hand, inside the dexengine:dev container.
# Run step2.sh first.
#
#   bash custom_scripts/step3_local.sh                 # train all bundles through the campaign (no git checks)
#
# This version skips git verification and uses local files directly. Use only for local development/testing.
# It trades reproducibility and safety for convenience: the campaign runner may still access git if available,
# but no git directory copy is required.
#
# One GPU: the campaign trains and judges on GPU 0. Overflow is always on (--judge-overflow-wait-h -1): at a
# training's end GPU 0 is held for that run's final judges before the next bundle trains, else the judges would wait
# for the next training (~13 h on a GB10) and pass their deadline.

set -euo pipefail

DATASET="hot3d"
CAMPAIGN="${CAMPAIGN:-local01}"
while [[ $# -gt 0 ]]; do
    case "$1" in
        *) echo "usage: $0" >&2; exit 2 ;;
    esac
done

export DEXENGINE_BLAS_PIN_SKIP=1 DEXENGINE_ARM=rby1 DEXENGINE_HAND=xhand_pro

cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT="${DEXENGINE_MAIN_ROOT:?DEXENGINE_MAIN_ROOT is not set (the container sets it to /data)}"
# Ensure DEXENGINE_MAIN_ROOT is exported for Python subprocesses
export DEXENGINE_MAIN_ROOT="$ROOT"
MANIFESTS="$ROOT/overfit/rl_manifests/$CAMPAIGN"
MANIFEST="$MANIFESTS/$DEXENGINE_HAND/manifest.json"
export DEXENGINE_RL_QUEUE_ROOT="$ROOT/overfit/rl_queue"
CAMPAIGN_ARGS=(--manifests "$MANIFESTS" --campaign "$CAMPAIGN" --order "$DEXENGINE_HAND" --judge-overflow-wait-h -1)

# On aarch64 Isaac Sim refuses to start unless libgomp is preloaded.
if [[ "$(uname -m)" == "aarch64" ]]; then
    export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}/lib/aarch64-linux-gnu/libgomp.so.1"
fi
export WANDB_MODE="${WANDB_MODE:-offline}"

# Campaign's training timeout: 3 × estimate from faster GPUs (3.92 h at MI 1600); GB10 trains at ~30 s/iter
# (~13 h at MI 1600), so needs a larger factor.
export DEXENGINE_TRAIN_TIMEOUT_X="${DEXENGINE_TRAIN_TIMEOUT_X:-5}"

echo -e "\n===== manifest"
if [[ -f "$MANIFEST" ]]; then
    python -m dexengine.rl.manifest --verify "$MANIFEST"
else
    python -m dexengine.rl.manifest --hand "$DEXENGINE_HAND" --datasets "$DATASET" --out "$MANIFESTS"
fi

echo -e "\n===== queue root"
mkdir -p "$DEXENGINE_RL_QUEUE_ROOT"
python custom_scripts/stage4_queue_root.py --manifest "$MANIFEST" --queue-root "$DEXENGINE_RL_QUEUE_ROOT" \
    --data-root "$ROOT"

echo -e "\n===== campaign plan"
python3 dexengine/rl/campaign.py "${CAMPAIGN_ARGS[@]}" --stage-hand "$DEXENGINE_HAND"

echo -e "\n===== campaign launch"
log="$ROOT/overfit/logs/campaign_${CAMPAIGN}.log"
mkdir -p "$(dirname "$log")"
setsid nohup python3 dexengine/rl/campaign.py "${CAMPAIGN_ARGS[@]}" --launch > "$log" 2>&1 < /dev/null &
echo "campaign $CAMPAIGN started (pid $!) · log $log"
echo "when finished: bash custom_scripts/step4.sh"
