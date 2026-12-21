#!/usr/bin/env bash
# Stage 4 (record) for one dataset and hand, inside the dexengine:dev container. Run step3.sh first (the campaign).
#
#   bash custom_scripts/step4.sh [--bundle <id>] [--round orig|aug]   # record finalized bundles, append them to the LeRobot dataset
#
# --round orig (default) draws each clip from the original camera view and skips clips whose object is off-screen at
# the grasp. --round aug adds the placement-augment trajectories (aug rows 0-3), which is where those clips are drawn.
# The round alone sets the augment switch: do not export DEXENGINE_COLLECT_AUG (a value that disagrees with the round
# is refused).

# docker cp ../../.git/modules/phases/phase-3/src/DexEngine/. dexengine-dev:/data/dexengine.git

set -euo pipefail

DATASET="hot3d"
GPU=0
CAMPAIGN="${CAMPAIGN:-local01}"
ONLY_BUNDLE=""
ROUND="orig"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --bundle) ONLY_BUNDLE="$2"; shift 2 ;;
        --round) ROUND="$2"; shift 2 ;;
        *) echo "usage: $0 [--bundle <id>] [--round orig|aug]" >&2; exit 2 ;;
    esac
done

[[ "$ROUND" == "orig" || "$ROUND" == "aug" ]] || { echo "✗ --round must be orig or aug" >&2; exit 2; }
if [[ -n "${DEXENGINE_COLLECT_AUG:-}" ]]; then
    echo "✗ DEXENGINE_COLLECT_AUG is set: the round sets it. Unset it and pass --round $ROUND." >&2
    exit 2
fi

export DEXENGINE_BLAS_PIN_SKIP=1 DEXENGINE_ARM=rby1 DEXENGINE_HAND=xhand_pro

cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT="${DEXENGINE_MAIN_ROOT:?DEXENGINE_MAIN_ROOT is not set (the container sets it to /data)}"
MANIFESTS="$ROOT/overfit/rl_manifests/$CAMPAIGN"
MANIFEST="$MANIFESTS/$DEXENGINE_HAND/manifest.json"
export DEXENGINE_RL_QUEUE_ROOT="$ROOT/overfit/rl_queue"
# Pieces and the final dataset sit under /data/data, the folder mounted from the host.
PIECES="$ROOT/data/record_pieces/$CAMPAIGN"
FINAL="$ROOT/data/$DATASET/collect/${DEXENGINE_ARM}_${DEXENGINE_HAND}"
PIECE_SUFFIX=""
[[ "$ROUND" == "orig" ]] || PIECE_SUFFIX="_$ROUND"  # keeps the ids of the orig pieces already merged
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

# The record sessions run Kit with its extension registry off and check that the pre-filled extension folder is not
# empty. This image's isaacsim[extscache] ships the extensions inside the package and never fills the default
# ~/.local/share/ov/data/exts/v2, so point the check at the package's folder instead.
if [[ -z "${DEXENGINE_KIT_EXT_DIR:-}" && -z "$(ls -A "$HOME/.local/share/ov/data/exts/v2" 2>/dev/null)" ]]; then
    DEXENGINE_KIT_EXT_DIR="$("$ISAACLAB_DIR/env_isaaclab/bin/python" -I -c \
        'import importlib.util as u; print(u.find_spec("isaacsim").submodule_search_locations[0])')/extscache"
    export DEXENGINE_KIT_EXT_DIR
fi

# One render env per session (the reference path). 'auto' sizes the batch from the VRAM torch reports, which on the
# GB10 is the whole unified memory: it picks 4, and the stage-1 record's rollout envs (2.5 m apart) then get batched
# render rooms that need 12 m (rl.env_setup.scene_look) and the record dies.
export V05_BATCH_ENVS="${V05_BATCH_ENVS:-1}"

# The reference rollout-overlap loop. The fast one (record.scene.extras_apply._fast_rollout_loop, default on) still
# unpacks the solids and KD-trees of record.scene.overlap in their older shapes and dies with a ValueError.
export V05_FAST_OVERLAP="${V05_FAST_OVERLAP:-0}"

# The render's 4 random looks per trajectory draw from the visual-augmentation asset mirror (~865 MB, under the
# host-mounted /data/data so it survives the container).
export AUGVIS_ASSETS="${AUGVIS_ASSETS:-$ROOT/data/augvis_assets}"
if [[ ! -f "$AUGVIS_ASSETS/SHA256SUMS" ]]; then
    echo "✗ no visual-augmentation assets at $AUGVIS_ASSETS. Fetch them once (~865 MB):" >&2
    echo "  AUGVIS_ASSETS=$AUGVIS_ASSETS PYTHONPATH=\$PWD $ISAACLAB_DIR/env_isaaclab/bin/python" \
        "dexengine/record/looks/augvis/assets.py" >&2
    exit 2
fi

[[ -f "$MANIFEST" ]] || { echo "✗ no manifest $MANIFEST: run step3.sh first" >&2; exit 2; }
mapfile -t bundles < <(python3 -c 'import json, sys; [print(b["id"]) for b in json.load(open(sys.argv[1]))["bundles"]]' \
    "$MANIFEST")

# Every record checks its clips against one count of extra object slots (K), written once over the full trees.
STATED_K="$ROOT/data/$DATASET/collect/stated_k__${DEXENGINE_ARM}_${DEXENGINE_HAND}.json"
if [[ ! -f "$STATED_K" ]]; then
    echo -e "\n===== K statement"
    python -m dexengine.record.store.slots write --hand "$DEXENGINE_HAND" --arm "$DEXENGINE_ARM" --dataset "$DATASET"
fi

# Augmentation round: generate judged cell bundles (placement candidates) before recording. The cells stage runs the
# judge in modes D (region dump) and L (list judge), which takes ~30-60 min per bundle. Skip for orig round (cells
# not used).
if [[ "$ROUND" == "aug" ]]; then
    # The owner ledger (rl_clip_owner.tsv: the owning checkpoint of each clip) is written from the finished campaign
    # cells, and `sources canon` prints its sha256 and path. Neither the campaign nor the orig round writes it.
    if ! python -m dexengine.record.sources canon --hand "$DEXENGINE_HAND" > /dev/null 2>&1; then
        echo -e "\n===== owner ledger"
        python -m dexengine.rl.owner_ledger --hand "$DEXENGINE_HAND" --campaigns "$CAMPAIGN" --owner-root "$ROOT"
    fi
    # The judge runs under scripts/capped.sh (memory cap via systemd-run), which this container lacks. It then runs
    # unscoped only when the caller states which outer cgroup holds the cap. Here that is none: the container has no
    # Docker memory limit, so the judge's 64G cap is not enforced.
    export CAPPED_OUTER_CGROUP="${CAPPED_OUTER_CGROUP:-dexengine-dev container (no systemd, no docker memory limit)}"
    IFS=$'\t' read -r OWNER_SHA OWNER_LEDGER < <(python -m dexengine.record.sources canon --hand "$DEXENGINE_HAND" | tail -1)

    echo -e "\n===== augmentation cells (modes D · L) for each bundle"
    for b in "${bundles[@]}"; do
        [[ -z "$ONLY_BUNDLE" || "$b" == "$ONLY_BUNDLE" ]] || continue
        echo -e "\n[CELLS] $b · owner $OWNER_SHA"
        # cells.py writes to /data/overfit/hands/<hand>/aug_cells/<campaign>/<bundle>/
        # cells.py needs the code tree in PYTHONPATH so it imports from the right location.
        PYTHONPATH="$PWD:${PYTHONPATH:-}" python3 dexengine/record/augment/cells.py \
            --hand "$DEXENGINE_HAND" --campaign "$CAMPAIGN" --bundle "$b" \
            --owner "$OWNER_LEDGER" --owner-sha "$OWNER_SHA" --gpu "$GPU" \
            || { echo "✗ cells stage failed for $b" >&2; exit 2; }
    done
fi

for b in "${bundles[@]}"; do
    [[ -z "$ONLY_BUNDLE" || "$b" == "$ONLY_BUNDLE" ]] || continue
    out="$PIECES/$b"
    if [[ "$ROUND" == "aug" ]]; then
        # The aug round writes through a shadow data root, and a process on it may not write into the data layers
        # (core.layout.shadow): its work piece has to sit in the run layer, not under /data/data like the orig pieces.
        out="$(python -c 'import sys; from dexengine.core import paths as P; print(P.run_path("run_collect_work", sys.argv[1], root=P.main_root(), campaign=sys.argv[2], bundle=sys.argv[3]))' \
            "$DEXENGINE_HAND" "$CAMPAIGN" "$b")"
    fi
    echo -e "\n===== record $b -> $out"
    # rc 1 = some clips excluded (below the completion threshold or no successful rollout): the rest is stored. A
    # refusal also exits 1, so a stored piece (its info.json) is what tells them apart.
    rc=0
    python scripts/stage4_record.py bundle --hand "$DEXENGINE_HAND" --campaign "$CAMPAIGN" --bundle "$b" \
        --gpu "$GPU" --out "$out" --round "$ROUND" --queue-root "$DEXENGINE_RL_QUEUE_ROOT" || rc=$?
    piece="$out/rounds/$ROUND/dataset"
    # An empty round (every clip skipped, e.g. the object off-screen at the grasp) stores nothing: no merge.
    if [[ $rc -eq 0 && -f "$out/rounds/$ROUND/empty.json" ]]; then
        echo "· $b: empty round, nothing to merge ($out/rounds/$ROUND/empty.json)"
        continue
    fi
    if [[ $rc -gt 1 || ! -f "$piece/meta/info.json" ]]; then
        echo "✗ record $b failed (rc $rc, no stored piece at $piece)" >&2
        exit $((rc > 0 ? rc : 1))
    fi
    python scripts/stage4_record.py merge append --final "$FINAL" --piece "$piece" \
        --piece-id "${CAMPAIGN}_${b}${PIECE_SUFFIX}"
done
echo -e "\nLeRobot dataset: $FINAL · pieces (videos per bundle): $PIECES"
