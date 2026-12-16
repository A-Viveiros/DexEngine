#!/usr/bin/env bash
# Stage the Inspire RH56F1 (F1) hand files under <data root>/data/_stage/inspire_f1/, reproducibly.
#
# Why: the F1 URDFs and meshes come from the company's private ardia-robotics repository (and the meshes from the
#     Inspire CAD), so they never enter this public fork (data/ is git-ignored) and `python -m
#     dexengine.robots.vendor fetch` cannot reach them. This script is the recipe instead: it checks the source files
#     byte for byte, copies them and renames each URDF to RH56F1_<side>.urdf (HandSpec.vendor_urdf names both sides
#     with one {side} template). The URDF content is NOT edited.
#
# Kept as the company exports them (decided 2026-12-16 on the advice of the company's robotics team, see
#     scripts/anvil/README.md): the motor limits (finger *_1 87.6 deg, thumb_2 27.2 deg; the control adapter's
#     register range would give 84/25 deg) and the left thumb (not the exact mirror of the right one: thumb_2 part
#     rotated 7.42 deg, ~6 mm at the thumb tip). An earlier version of this script edited both (commits 46ddeb8 and
#     06106b3).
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

# Source: ardia-robotics branch dev, commit e08ecce4 (PR #163, 2026-11-10). Per side: URDF sha256 (also the staged
# copy's, the content is not edited) · sha256 of the sorted `sha256sum *` listing of the 27 STL meshes.
declare -A URDF_FILE=([right]=RH56F1_R.urdf [left]=RH56F1_L.urdf)
declare -A SRC_URDF=(
  [right]=ac4faf5dd544801c196ad2d824660d22b0b7b0bc4057ae6eaf601b7fbb08592c
  [left]=4abbba5793c7a3bbc5556f06cc4090ce1c00a0f21272d827f927acde6e93ed96
)
declare -A SRC_MESHES=(
  [right]=9f559cc7f0be7c5d2f718af82f31baa8d7964ea487b2fea118a64993977283f7
  [left]=93edf69737d8c8435413d899d8292213ee29a12a935290b8c11b3d3c69cc1835
)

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

# 2. Copy to a temporary folder, rename the URDFs, check, then replace the staged copy.
mkdir -p "$DATA_ROOT/data/_stage"
TMP="$(mktemp -d "$DATA_ROOT/data/_stage/.inspire_f1.XXXXXX")"
trap 'rm -rf "$TMP"' EXIT
for side in right left; do
  name="inspire_rh56f1_${side}_description"
  cp -r "$SRC/$name" "$TMP/$name"
  urdf="$TMP/$name/urdf/RH56F1_${side}.urdf"
  mv "$TMP/$name/urdf/${URDF_FILE[$side]}" "$urdf"
  [ "$(sha "$urdf")" = "${SRC_URDF[$side]}" ] || die "staged $side URDF sha256 $(sha "$urdf") ≠ ${SRC_URDF[$side]}"
done
rm -rf "$DEST"
mv "$TMP" "$DEST"
trap - EXIT
echo "$MARK staged $DEST (right + left as urdf/RH56F1_<side>.urdf, content as exported; sha256 checked)"
