# Stage 3 preparation shared by step3.sh and step3_local.sh (sourced from the code tree, after DEXENGINE_ARM,
# DEXENGINE_HAND and ROOT are set): the trainer's Python packages, the vendor mesh link and the robot USDs. Each step
# is skipped when already done; a recreated container redoes the package installs.

: "${ISAACLAB_DIR:?ISAACLAB_DIR is not set (the container sets it to /opt/IsaacLab)}"
ISAAC_PY="$ISAACLAB_DIR/env_isaaclab/bin/python"
COMBO="${DEXENGINE_ARM}_${DEXENGINE_HAND}"
USD_ROOT="$ROOT/data/usd_cache/robots/full_robot_gen"

# The trainer is written against skrl 1.4.3 (docs/installation.md; dexengine/rl/train/klsafe_ppo.py copies its PPO
# update). Isaac Lab's installer only asks for skrl>=1.4.3, and 2.x moved PPO_DEFAULT_CONFIG away.
# The checks run isolated (-I): the code tree holds a wandb/ folder of offline runs, which a plain `import wandb` from
# here picks up as an empty namespace package even when the real one is missing.
echo -e "\n===== trainer packages"
if [[ "$("$ISAAC_PY" -I -c 'import skrl; print(skrl.__version__)' 2>/dev/null)" != "1.4.3" ]]; then
    uv pip install --python "$ISAAC_PY" "skrl==1.4.3"
fi
# The launcher always passes --wandb to a training run, and rank 0 imports wandb. Offline mode (WANDB_MODE, set by
# the caller) needs no account or network: runs are written under wandb/ in the code tree (upload with `wandb sync`).
if ! "$ISAAC_PY" -I -c 'import wandb; wandb.init' 2>/dev/null; then
    uv pip install --python "$ISAAC_PY" wandb
fi

# Isaac's URDF importer resolves the vendor hand meshes relative to the URDF in the code tree (data/_stage/...), while
# this container keeps them under the data root. A link makes both read the same files (data/ is gitignored).
mkdir -p data
[[ -e data/_stage ]] || ln -s "$ROOT/data/_stage" data/_stage

echo -e "\n===== robot USDs"
if [[ ! -f "$USD_ROOT/$COMBO/$COMBO.usd" ]]; then
    # shellcheck disable=SC1091
    (source scripts/_isaac_env.sh && python scripts/build_robot_usd.py --arm "$DEXENGINE_ARM" --hand "$DEXENGINE_HAND")
fi
if [[ ! -f "$USD_ROOT/${COMBO}_mi/${COMBO}_mi.usd" ]]; then  # render body (the trainer spawns its collider variant)
    # shellcheck disable=SC1091
    (source scripts/_isaac_env.sh && python dexengine/robots/usd/render_body.py --src-dir "$USD_ROOT/$COMBO" \
        --out-dir "$USD_ROOT/${COMBO}_mi")
fi
# Arm-collider variants (_armhull, _mi_armhull + their split copies), the bodies the trainer spawns.
if ! python dexengine/robots/usd/collider_rev.py --arm "$DEXENGINE_ARM" --hand "$DEXENGINE_HAND" --verify-only; then
    python dexengine/robots/usd/collider_rev.py --arm "$DEXENGINE_ARM" --hand "$DEXENGINE_HAND" --force
fi
