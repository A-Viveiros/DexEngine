#!/usr/bin/env bash
# Render the intermediate results of stages 1 and 2 for one dataset, inside the dexengine:dev container, with the
# viewer tool of docs/pipeline.md (dexengine.record.viz.retarget_render, retarget venv). Per clip it writes:
#
#   outputs/viz/<ds>/<clip>/1_retarget.mp4   stage 1: the robot hands retargeted from the human hands (floating hands)
#   outputs/viz/<ds>/<clip>/2_grounded.mp4   stage 2: the stage-2 tree (placed on the desk and retimed)
#   outputs/viz/<ds>/<clip>/compare.mp4      both side by side (they have different time axes: stage 2 is retimed)
#
#   bash custom_scripts/visualize.sh                     # every clip stage 2 adopted
#   bash custom_scripts/visualize.sh --clip <clip>       # one clip (any clip with a retarget folder)
#   bash custom_scripts/visualize.sh --dataset <ds>
#
# The documented first step, dexengine.record.viz.mano_render (source MANO hands), reads TACO only, so the camera
# sidecar it would write comes from custom_scripts/viz_camera.py instead. Stage 3 draws no frames
# (docs/pipeline.md, "Training and judging draw no frames"): its robot videos come from the stage-4 record, so this
# script only reports the stage-3 state of each clip.

set -euo pipefail

DATASET="hot3d"
EMB="bimanual"
ONLY_CLIP=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --dataset) DATASET="${2:?--dataset needs a value}"; shift 2 ;;
        --clip) ONLY_CLIP="${2:?--clip needs a value}"; shift 2 ;;
        -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

export DEXENGINE_BLAS_PIN_SKIP=1 DEXENGINE_ARM=rby1 DEXENGINE_HAND=xhand_pro
cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT="${DEXENGINE_MAIN_ROOT:?DEXENGINE_MAIN_ROOT is not set (the container sets it to /data)}"
COMBO="${DEXENGINE_ARM}_${DEXENGINE_HAND}"
RETARGET="$ROOT/data/$DATASET/retarget/$DEXENGINE_HAND/$EMB"
TREES="$ROOT/data/$DATASET/trees/$COMBO/$EMB"
LEDGER="$ROOT/overfit/hands/$DEXENGINE_HAND/chunks/G1a_$(python -m dexengine.data.rules --ledger-key "$DATASET" --emb "$EMB")_01/status_ledger.tsv"
BUNDLES="$ROOT/overfit/hands/$DEXENGINE_HAND/bundles/$DATASET"
OUT_ROOT="outputs/viz/$DATASET"

[[ -d "$RETARGET" ]] || { echo "✗ no stage-1 retarget output at $RETARGET. Run custom_scripts/step1.sh." >&2; exit 2; }

if [[ -n "$ONLY_CLIP" ]]; then
    CLIPS=("$ONLY_CLIP")
elif [[ -f "$LEDGER" ]]; then
    mapfile -t CLIPS < <(awk -F'\t' '$2 == "ADOPTED" {print $1}' "$LEDGER")
else
    echo "✗ no stage-2 status ledger ($LEDGER): pass --clip <clip> to render stage 1 only." >&2
    exit 2
fi
[[ ${#CLIPS[@]} -gt 0 ]] || { echo "✗ stage 2 adopted no clip ($LEDGER)" >&2; exit 2; }

# render <scene dir> <trajectory under 0/> <out mp4>
render() {
    python custom_scripts/viz_camera.py --scene-dir "$1" --traj "$2" --out "$3.cam.json"
    python -m dexengine.record.viz.retarget_render --cam_json "$3.cam.json" --out "$3" --traj "$2" 2>&1 \
        | grep -v -e "eglGetCurrentContext" -e "^Exception ignored" -e "^Traceback" -e "^  File" -e "^    " || true
    [[ -s "$3" ]] || { echo "✗ render failed: $3" >&2; return 1; }
}

failed=0
for clip in "${CLIPS[@]}"; do
    out="$OUT_ROOT/$clip"
    mkdir -p "$out"
    echo -e "\n===== $clip"

    # Stage 1: a retry clip (<clip>_t<N>) is a re-cut of its parent's retarget folder.
    src="$RETARGET/$clip"
    [[ -d "$src" ]] || src="$RETARGET/${clip%_t[0-9]*}"
    if [[ -f "$src/0/trajectory_ikrollout.npz" ]]; then
        render "$src" trajectory_ikrollout.npz "$out/1_retarget.mp4" || failed=1
    else
        echo "  stage 1: no retarget trajectory for $clip ($src)"
    fi

    tree="$TREES/${clip}_pl_rt"
    if [[ -f "$tree/0/trajectory_kinematic.npz" ]]; then
        render "$tree" trajectory_kinematic.npz "$out/2_grounded.mp4" || failed=1
    else
        echo "  stage 2: no tree for $clip (not adopted?)"
    fi

    if [[ -s "$out/1_retarget.mp4" && -s "$out/2_grounded.mp4" ]]; then
        ffmpeg -loglevel error -y -i "$out/1_retarget.mp4" -i "$out/2_grounded.mp4" \
            -filter_complex "[0:v][1:v]hstack=inputs=2" -pix_fmt yuv420p "$out/compare.mp4"
        echo "  side by side -> $out/compare.mp4"
    fi

    bundle="$(grep -lx "$clip" "$BUNDLES"/"$DATASET"_[0-9]*.txt 2>/dev/null | head -1 || true)"
    if [[ -n "$bundle" ]]; then
        run="$(basename "$bundle" .txt)"
        ckpt="$(ls "$ROOT"/logs/skrl/dexengine/"$run"/checkpoints/agent_*.pt 2>/dev/null | sort -V | tail -1 || true)"
        echo "  stage 3: bundle $run · latest checkpoint ${ckpt:-none yet} (no frames before stage 4)"
    else
        echo "  stage 3: not in a bundle yet (run custom_scripts/step3.sh)"
    fi
done

echo -e "\nvideos under $(pwd)/$OUT_ROOT"
exit "$failed"
