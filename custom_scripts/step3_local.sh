#!/usr/bin/env bash
# Stage 3 (RL training via campaign, local mode) for one dataset and hand, inside the dexengine:dev container.
# Run step2.sh first.
#
#   bash custom_scripts/step3_local.sh                 # train all bundles through the campaign, from the local files
#
# step3.sh launches from your committed code (a copy of the submodule's git folder). This version launches from the
# files as they are now: it records them in a private snapshot repository inside the container (SNAP_GIT_DIR,
# default /data/dexengine_local.git), so the campaign's clean-tree check passes and its code fingerprint matches what
# actually runs. The snapshot never touches the real repository. Don't edit the code while the campaign runs: it
# re-checks the tree before each bundle and refuses the remaining ones if the files changed.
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

# Snapshot the local files (git cannot reach the submodule's real git folder from this container). .gitignore keeps
# data/, overfit/ and wandb/ out. A run with unchanged files adds no new snapshot.
export GIT_DIR="${SNAP_GIT_DIR:-$ROOT/dexengine_local.git}" GIT_WORK_TREE="$PWD"
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=safe.directory GIT_CONFIG_VALUE_0="*"
export GIT_AUTHOR_NAME=step3_local GIT_AUTHOR_EMAIL=step3_local@localhost
export GIT_COMMITTER_NAME=step3_local GIT_COMMITTER_EMAIL=step3_local@localhost
echo -e "\n===== code snapshot"
[[ -d "$GIT_DIR" ]] || git init -q -b local
git add -A
git diff --cached --quiet && git rev-parse -q --verify HEAD > /dev/null \
    || git commit -q -m "step3_local snapshot $(date -u +%Y-%m-%dT%H:%M:%SZ)"
echo "snapshot $(git rev-parse --short=12 HEAD) of $GIT_WORK_TREE in $GIT_DIR"

# On aarch64 Isaac Sim refuses to start unless libgomp is preloaded.
if [[ "$(uname -m)" == "aarch64" ]]; then
    export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}/lib/aarch64-linux-gnu/libgomp.so.1"
fi
export WANDB_MODE="${WANDB_MODE:-offline}"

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
