#!/usr/bin/env bash
# Stage 2 (IK grounding) for one dataset and hand, inside the dexengine:dev container. Run step1.sh first.
#
#   bash custom_scripts/step2.sh            # full run
#   bash custom_scripts/step2.sh --dry-run  # everything up to the grounding chain, which only prints its plan
#   bash custom_scripts/step2.sh --resume   # keep the last judge result; redo bake -> gate -> fold only
#
# Stops at the first failing command. Safe to rerun: the reach map is skipped when it exists and verifies, and the
# grounding chain reuses the trees it already wrote.

set -euo pipefail

DATASET="hot3d"
EMB="bimanual"
GPU=0
GROUND_ARGS=()  # extra stage2_ground.sh options
case "${1:-}" in
    "") ;;
    --dry-run) GROUND_ARGS=(--dry-run) ;;
    --resume) GROUND_ARGS=(--skip-judge) ;;  # reuses f0 + the judge's plans/passed list/IK cache of the chunk
    *) echo "usage: $0 [--dry-run | --resume]" >&2; exit 2 ;;
esac

export DEXENGINE_BLAS_PIN_SKIP=1 DEXENGINE_ARM=rby1 DEXENGINE_HAND=xhand_pro

cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT="${DEXENGINE_MAIN_ROOT:?DEXENGINE_MAIN_ROOT is not set (the container sets it to /data)}"
: "${ISAACLAB_DIR:?ISAACLAB_DIR is not set (the container sets it to /opt/IsaacLab)}"
ISAAC_PY="$ISAACLAB_DIR/env_isaaclab/bin/python"

# On aarch64 Isaac Sim refuses to start unless libgomp is preloaded. scripts/_isaac_env.sh does not set it, so export
# it for every Isaac launch below (the judge and bake runs of stage2_ground.sh included).
if [[ "$(uname -m)" == "aarch64" ]]; then
    export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}/lib/aarch64-linux-gnu/libgomp.so.1"
fi

# The reach map's clearance rebake loads the rby1 Collada meshes in the Isaac Lab venv (step1.sh installs pycollada
# only into the retarget venv).
"$ISAAC_PY" -c "import collada" 2>/dev/null || uv pip install --python "$ISAAC_PY" "pycollada==0.9.2"

# Stage 1 must be complete: its first empty step has to be a stage-2 step (8 and later) or none.
GAP="$(python dexengine/data/stages.py --status --json --datasets "$DATASET" \
    | python -c '
import json, sys
text = sys.stdin.read()
print(json.loads(text[text.index("\n{") + 1:])["rows"][sys.argv[1]]["first_gap"])
' "$DATASET")"
if [[ -n "$GAP" && ! "$GAP" =~ ^8 ]]; then
    echo "✗ stage 1 is not complete for $DATASET: first empty step is '$GAP'. Run custom_scripts/step1.sh." >&2
    exit 2
fi

# 8  IK pool (reach map), once per arm+hand.
# build_reach_map.sh samples wrist poses from the TACO wrist cache only (arm_ik.resolve_combo hard-codes "taco"). This
# setup has no TACO data, so point that cache at hot3d's. Trade-off: the map covers hot3d's wrist range, not TACO's.
echo -e "\n===== step 8 -- reach map"
TACO_WRIST="$ROOT/precompute/taco/robots/$DEXENGINE_HAND"
mkdir -p "$TACO_WRIST"
for side in right left; do
    if [[ ! -e "$TACO_WRIST/wrist_poses_$side" ]]; then
        ln -s "$ROOT/precompute/$DATASET/robots/$DEXENGINE_HAND/wrist_poses_$side" "$TACO_WRIST/wrist_poses_$side"
    fi
done
verify_reach_map() { bash scripts/build_reach_map.sh "$DEXENGINE_ARM" "$DEXENGINE_HAND" --verify-only; }
if ! verify_reach_map; then
    bash scripts/build_reach_map.sh "$DEXENGINE_ARM" "$DEXENGINE_HAND" "$GPU"
    # The build skips sides whose map already exists, and then skips the desk-clearance rebake too. A map left with an
    # incomplete clearance sidecar (an earlier rebake failed) would stay broken, so rebake it here the way the build
    # script does, with one log per worker.
    if ! verify_reach_map; then
        POOL="$(python -m dexengine.core.paths --what pool_root)"
        COMBO="${DEXENGINE_ARM}_${DEXENGINE_HAND}"
        pids=()
        for w in 0 1 2 3 4 5; do
            "$ISAAC_PY" -m dexengine.placement.reach_map.clearance --pool-root "$POOL" --arm "$DEXENGINE_ARM" \
                --hand "$DEXENGINE_HAND" --worker "$w/6" >"$POOL/clr_${COMBO}_w$w.log" 2>&1 &
            pids+=($!)
        done
        for p in "${pids[@]}"; do
            wait "$p" || { echo "✗ clearance rebake failed — see $POOL/clr_${COMBO}_w*.log" >&2; exit 2; }
        done
        verify_reach_map
    fi
fi

# 8b  one-hand scene templates (rewrites assets/robots/hands/<hand>/scene_blocks for the local rig)
echo -e "\n===== step 8b -- one-hand scene templates"
python dexengine/placement/uni_layout.py --extract-for "$DEXENGINE_HAND"

# Clips to ground: the dataset's stage-1 clips that pass the candidate filters.
echo -e "\n===== candidates"
python dexengine/data/candidates.py --dataset "$DATASET" --emb "$EMB" --out clips.txt

# 9  grounding chain: f0 -> judge -> bake -> retime -> gate -> fold, writing trees under data/<ds>/trees.
echo -e "\n===== step 9 -- grounding"
LEDGER_KEY="$(python -m dexengine.data.rules --ledger-key "$DATASET" --emb "$EMB")"
read -r -a LAUNCH_FLAGS <<<"$(python -m dexengine.data.rules --launch-flags "$DATASET")"
# The judge refuses an existing p0/ folder (it appends, so two attempts would mix). A judge that died before writing
# anything leaves p0/ with only empty files; clear that. Anything with content is a real attempt: leave it to the user.
JUDGE_P0="$ROOT/overfit/hands/$DEXENGINE_HAND/chunks/G1a_${LEDGER_KEY}_01/p0"
if [[ -d "$JUDGE_P0" && -z "${GROUND_ARGS[*]}" ]]; then
    if [[ -z "$(find "$JUDGE_P0" -type f -size +0 -print -quit)" ]]; then
        echo "[step2] clearing $JUDGE_P0 (an earlier judge wrote nothing into it)"
        rm -rf "$JUDGE_P0"
    else
        echo "✗ $JUDGE_P0 holds an earlier judge's output. Rerun with --resume to keep it, or delete it to judge again." >&2
        exit 2
    fi
fi
# The chain ends with a retry round (D37) that re-judges the out-of-budget clips into chunk G1ar_<key>_01 (and
# G1arr_... for a second round). A resume redoes the bake, so the retry round runs again and needs a new judge folder:
# move earlier retry chunks aside (not deleted) instead of failing on their existing p0/.
if [[ "${GROUND_ARGS[*]}" == "--skip-judge" ]]; then
    CHUNKS="$ROOT/overfit/hands/$DEXENGINE_HAND/chunks"
    STALE="$ROOT/overfit/hands/$DEXENGINE_HAND/stale_chunks/$(date +%Y%m%dT%H%M%S)"
    for retry in "$CHUNKS"/G1ar*_"${LEDGER_KEY}"_01; do
        [[ -d "$retry" ]] || continue
        mkdir -p "$STALE"
        echo "[step2] moving the earlier retry chunk $retry to $STALE/"
        mv "$retry" "$STALE/"
    done
fi
bash scripts/stage2_ground.sh --arm "$DEXENGINE_ARM" --hand "$DEXENGINE_HAND" --dataset "$DATASET" --emb "$EMB" \
    --clips clips.txt --gpu "$GPU" --tag "G1a_${LEDGER_KEY}_01" --fold "${LAUNCH_FLAGS[@]}" "${GROUND_ARGS[@]}"
