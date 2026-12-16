#!/usr/bin/env bash
# Stage the Inspire RH56F1 (F1) hand files under <data root>/data/_stage/inspire_f1/, reproducibly.
#
# Why: the F1 URDFs and meshes come from the company's private ardia-robotics repository (and the meshes from the
#     Inspire CAD), so they never enter this public fork (data/ is git-ignored) and `python -m
#     dexengine.robots.vendor fetch` cannot reach them. This script is the recipe instead: it checks the source files
#     byte for byte, copies them, narrows the motor limits to the real hand's range and checks the result.
#
# Motor limits (decided 2026-12-15, see scripts/anvil/README.md): the vendor URDF lets the four finger base joints
#     (*_1) reach 87.6 deg and the thumb flexion (thumb_2) 27.2 deg; the real hand stops at 84 deg and 25 deg (the
#     control adapter's register range, = the RH56F1 user manual, Tab. 35). The retargeting IK clips at the URDF
#     limits, so the copy carries the real range. Nothing else changes: the coupled (mimic) joints keep their limits.
#
# Usage:  scripts/anvil/stage_inspire_f1.sh <ardia-robotics clone> [data root]
#   The clone must hold the meshes (run its scripts/fetch_assets.sh first). Data root defaults to this checkout.
#   A source that differs from the checked one stops the script before anything is written.
set -euo pipefail
MARK="[stage_inspire_f1]"
[ $# -ge 1 ] && [ "$1" != "-h" ] && [ "$1" != "--help" ] || { sed -n 2,17p "$0"; exit 2; }
SRC="$1/packages/description"
DATA_ROOT="${2:-$(cd "$(dirname "$0")/../.." && pwd)}"
DEST="$DATA_ROOT/data/_stage/inspire_f1"

# Source: ardia-robotics branch dev, commit e08ecce4 (PR #163, 2026-11-10). Per side: URDF sha256 · sha256 of the
# sorted `sha256sum *` listing of the 27 STL meshes · staged (limit-narrowed) URDF sha256.
declare -A URDF_FILE=([right]=RH56F1_R.urdf [left]=RH56F1_L.urdf)
declare -A SRC_URDF=(
  [right]=ac4faf5dd544801c196ad2d824660d22b0b7b0bc4057ae6eaf601b7fbb08592c
  [left]=4abbba5793c7a3bbc5556f06cc4090ce1c00a0f21272d827f927acde6e93ed96
)
declare -A SRC_MESHES=(
  [right]=9f559cc7f0be7c5d2f718af82f31baa8d7964ea487b2fea118a64993977283f7
  [left]=93edf69737d8c8435413d899d8292213ee29a12a935290b8c11b3d3c69cc1835
)
declare -A STAGED_URDF=(
  [right]=dc2ed745aaf7e61288822dfbbfdadf99fd5ac32fa87d7e320d08352f9f694947
  [left]=f9909e2ad5b1619bc70e00578ae6cdd03dc34eef6c8778af2ff143ccc60da231
)
# upper= values: vendor (87.6 deg, 27.2 deg) → real hand (84 deg = radians(84), 25 deg = radians(25)).
readonly FINGER_UPPER_SRC=1.5285593588966337 FINGER_UPPER_REAL=1.4660765716752369
readonly THUMB2_UPPER_SRC=0.4745550236172582 THUMB2_UPPER_REAL=0.4363323129985824

sha() { sha256sum "$1" | cut -c1-64; }
meshes_sha() { (cd "$1" && sha256sum -- * | sha256sum | cut -c1-64); }
die() { echo "$MARK $*" >&2; exit 1; }

# 1. Check every source file before writing anything.
for side in right left; do
  pkg="$SRC/inspire_rh56f1_${side}_description"
  urdf="$pkg/urdf/${URDF_FILE[$side]}"
  [ -f "$urdf" ] || die "no source URDF $urdf — is $1 an ardia-robotics clone (branch dev)?"
  [ -d "$pkg/meshes" ] && [ -n "$(ls -A "$pkg/meshes")" ] || die "no meshes in $pkg/meshes — run scripts/fetch_assets.sh in the clone"
  [ "$(sha "$urdf")" = "${SRC_URDF[$side]}" ] || die "$urdf differs from the checked source (sha256 $(sha "$urdf")); the vendor file changed — review it and update this script"
  [ "$(meshes_sha "$pkg/meshes")" = "${SRC_MESHES[$side]}" ] || die "$pkg/meshes differs from the checked source meshes"
done

# 2. Copy to a temporary folder, narrow the limits, check, then replace the staged copy.
mkdir -p "$DATA_ROOT/data/_stage"
TMP="$(mktemp -d "$DATA_ROOT/data/_stage/.inspire_f1.XXXXXX")"
trap 'rm -rf "$TMP"' EXIT
for side in right left; do
  name="inspire_rh56f1_${side}_description"
  cp -r "$SRC/$name" "$TMP/$name"
  # Renamed to RH56F1_<side>.urdf: HandSpec.vendor_urdf names both sides with one {side} template.
  urdf="$TMP/$name/urdf/RH56F1_${side}.urdf"
  mv "$TMP/$name/urdf/${URDF_FILE[$side]}" "$urdf"
  sed -i "s/upper=\"$FINGER_UPPER_SRC\"/upper=\"$FINGER_UPPER_REAL\"/g; s/upper=\"$THUMB2_UPPER_SRC\"/upper=\"$THUMB2_UPPER_REAL\"/g" "$urdf"
  [ "$(sha "$urdf")" = "${STAGED_URDF[$side]}" ] || die "staged $side URDF sha256 $(sha "$urdf") ≠ ${STAGED_URDF[$side]}"
done
rm -rf "$DEST"
mv "$TMP" "$DEST"
trap - EXIT
echo "$MARK staged $DEST (right + left as urdf/RH56F1_<side>.urdf; finger *_1 upper 84 deg, thumb_2 upper 25 deg; sha256 checked)"
