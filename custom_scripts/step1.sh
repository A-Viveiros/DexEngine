#!/usr/bin/env bash
# Stage 1 (retargeting + base layer) for one dataset and hand, inside the dexengine:dev container.
#
#   bash custom_scripts/step1.sh
#
# Stops at the first failing command. Safe to rerun: step 1 (read + intake) is skipped when the dataset's MANO layer
# already exists, and the later steps reuse fresh outputs. To start over, run custom_scripts/clear_outputs.sh --yes.

set -euo pipefail

DATASET="hot3d"
export DEXENGINE_BLAS_PIN_SKIP=1 DEXENGINE_ARM=rby1 DEXENGINE_HAND=xhand_pro

cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT="${DEXENGINE_MAIN_ROOT:?DEXENGINE_MAIN_ROOT is not set (the container sets it to /data)}"
: "${ISAACLAB_DIR:?ISAACLAB_DIR is not set (the container sets it to /opt/IsaacLab)}"

# Step 2e reads the rby1 arm's Collada meshes. pycollada is missing from images built before it was added to the
# retarget extra in pyproject.toml; install it into the retarget venv for those.
python -c "import collada" 2>/dev/null || python -m pip install --quiet "pycollada==0.9.2"

# The object USD bake needs Isaac Lab's core package. The image build leaves it out: its dependency flatdict 4.0.1
# cannot build under setuptools >= 81 (no pkg_resources). Install it with an older setuptools when missing.
ISAAC_PY="$ISAACLAB_DIR/env_isaaclab/bin/python"
if ! "$ISAAC_PY" -c "import isaaclab" 2>/dev/null; then
    uv pip install --python "$ISAAC_PY" "setuptools<81"
    uv pip install --python "$ISAAC_PY" --no-build-isolation "flatdict==4.0.1"
    uv pip install --python "$ISAAC_PY" --no-build-isolation -e "$ISAACLAB_DIR/source/isaaclab"
fi

# Run one stage-1 step with the exact commands the stage table emits for it (the same env and arguments as
# `stages.py --status` names). Steps 6 and 7 only have commands once the earlier steps wrote their inputs.
run_step() {
    local plan
    plan="$(mktemp)"
    python dexengine/data/stages.py --datasets "$DATASET" --emit-run "$1" | grep -v '^\[[A-Z_]*\]' >"$plan"
    python - "$plan" <<'EOF'
import json
import shlex
import subprocess
import sys

plan = json.load(open(sys.argv[1]))
skip = plan.get("not_applicable")
print(f"\n===== step {plan['stage']}" + (f" -- not applicable: {skip}" if skip else ""), flush=True)
for run in plan["runs"]:
    print("$ " + shlex.join(run["argv"]), flush=True)
    rc = subprocess.run(run["argv"]).returncode
    if rc:
        sys.exit(f"step {plan['stage']} failed (rc {rc})")
EOF
    rm -f "$plan"
}

# Isaac Sim tools run in the Isaac Lab venv, not the retarget venv that is first on PATH. On aarch64 Isaac Sim refuses
# to start unless libgomp is preloaded.
isaac() {
    (
        # shellcheck disable=SC1091
        source "$ISAACLAB_DIR/env_isaaclab/bin/activate"
        if [[ "$(uname -m)" == "aarch64" ]]; then
            export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}/lib/aarch64-linux-gnu/libgomp.so.1"
        fi
        "$ISAACLAB_DIR/isaaclab.sh" -p "$@"
    )
}

# 1  raw capture -> MANO layer -> retargeted xhand_pro clips -> ingested into data/<ds>
if [[ -n "$(ls -A "$ROOT/data/$DATASET/mano" 2>/dev/null)" ]]; then
    echo "===== step 1 -- skipped: $ROOT/data/$DATASET/mano exists (clear_outputs.sh to redo it)"
else
    python -m dexengine.data.read_raw "$DATASET" read
    python -m dexengine.data.read_raw "$DATASET" intake "$DEXENGINE_HAND"
fi

run_step 2   # base layer: standardize the retargeted clips (frame alignment, duplicate objects, collision parts)
run_step 2b  # articulated part pairs (oakink2 only)
run_step 2c  # articulated joint values (arctic only)
run_step 2d  # contact sidecar: per-finger human contact with every object
run_step 2e  # wrist tilt: move the robot wrist housing out of the desk
run_step 3   # cases: which hand holds which object

# Step 4 measures the main objects on their Isaac USDs: bake every object of the dataset (convex collision parts
# included), then dump the PhysX-cooked hulls the judge reads.
echo -e "\n===== object USDs (Isaac Sim) for step 4"
isaac dexengine/robots/objects/usd_bake.py --batch --dataset "$DATASET" --decompose_missing --headless
isaac dexengine/robots/objects/cooked_hull.py --dataset "$DATASET" --headless

run_step 4   # object roles: main / shared / support / background
run_step 4b  # quality: our assignment vs the dataset's own labels
run_step 5   # contact sidecar for each hand's main object
run_step 2f  # hand clear: flag hands through still objects, drop overlapping/jumping objects
run_step 5b  # support gap: main object neither held nor supported
run_step 6   # wrist cache: robot wrist pose per frame
run_step 7   # f0: repair the first-frame pose in a shadow copy

# Long-clip split (D36) and aerial tail cut (D41), then the steps above rerun on the new pieces.
ARM="$DEXENGINE_ARM" CAMPAIGN_DIR=logs/split python -m dexengine.data.stage1.split_apply "$DEXENGINE_HAND" \
    --datasets "$DATASET"
run_step 7   # f0 again: split_apply does not run it on the pieces it re-cut (finished clips are reused)

python dexengine/data/stages.py --status --datasets "$DATASET"
