#!/usr/bin/env bash
# Stage 3 (RL training via campaign) for one dataset and hand, inside the dexengine:dev container. Run step2.sh first.
#
#   bash custom_scripts/step3.sh                 # train all bundles through the campaign
#
# The campaign launches only from a committed code tree, and git does not work in this container: DexEngine is a
# submodule whose git folder is not mounted. After each commit, copy it in from the host (outside the container):
#   docker cp <academy-ai>/.git/modules/phases/phase-3/src/DexEngine/. <container>:/data/dexengine.git
# A stale copy shows the tree as dirty, and the launch is refused.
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
MANIFESTS="$ROOT/overfit/rl_manifests/$CAMPAIGN"
MANIFEST="$MANIFESTS/$DEXENGINE_HAND/manifest.json"
export DEXENGINE_RL_QUEUE_ROOT="$ROOT/overfit/rl_queue"
CAMPAIGN_ARGS=(--manifests "$MANIFESTS" --campaign "$CAMPAIGN" --order "$DEXENGINE_HAND" --judge-overflow-wait-h -1)

# git through the copied submodule folder. GIT_WORK_TREE overrides the copy's host worktree path.
export GIT_DIR="${DEXENGINE_GIT_DIR:-$ROOT/dexengine.git}" GIT_WORK_TREE="$PWD"
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=safe.directory GIT_CONFIG_VALUE_0="*"
if ! git rev-parse --verify -q HEAD > /dev/null; then
    echo "✗ no git folder at $GIT_DIR. From the host: docker cp <academy-ai>/.git/modules/phases/phase-3/src/DexEngine/." \
        "<container>:$GIT_DIR" >&2
    exit 2
fi

# On aarch64 Isaac Sim refuses to start unless libgomp is preloaded.
if [[ "$(uname -m)" == "aarch64" ]]; then
    export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}/lib/aarch64-linux-gnu/libgomp.so.1"
fi
export WANDB_MODE="${WANDB_MODE:-offline}"

# Check for uncommitted changes (campaign launches from clean state only).
if [[ -n "$(git status --porcelain --untracked-files=no)" ]]; then
    echo "✗ the code tree has uncommitted changes (the campaign launches from a committed state only):" >&2
    git status --short --untracked-files=no >&2
    echo "  Commit them on the host, then refresh the git copy." >&2
    exit 2
fi

# Campaign's training timeout: 3 × estimate from faster GPUs (3.92 h at MI 1600); GB10 trains at ~30 s/iter
# (~13 h at MI 1600), so needs a larger factor.
export DEXENGINE_TRAIN_TIMEOUT_X="${DEXENGINE_TRAIN_TIMEOUT_X:-5}"

# shellcheck source=custom_scripts/stage3_prep.sh
source custom_scripts/stage3_prep.sh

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
# The campaign freezes its settings and code fingerprint at its first start (rl_loops/<campaign>/params.json). A
# restart after a code change is refused unless it names why: CHANGE_PARAMS="<why>" (ledger params_history.tsv).
LAUNCH_ARGS=(--launch)
[[ -z "${CHANGE_PARAMS:-}" ]] || LAUNCH_ARGS+=(--change-params "$CHANGE_PARAMS")
setsid nohup python3 dexengine/rl/campaign.py "${CAMPAIGN_ARGS[@]}" "${LAUNCH_ARGS[@]}" > "$log" 2>&1 < /dev/null &
echo "campaign $CAMPAIGN started (pid $!) · log $log"
echo "when finished: bash custom_scripts/step4.sh"
