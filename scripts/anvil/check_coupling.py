#!/usr/bin/env python3
"""Check criterion 1 of the Anvil layer-1 plan on stage-1 outputs: every coupled joint stays on its ratio.

Criterion 1 (plans/inspire-f1-dof.md): |coupled − ratio × motor| < 0.5° on every row of the stage-1
``trajectory_kinematic.npz``, for every coupled joint of every side the scene has. The ratios come from the HandSpec
(``coupled_joint_names_right``, ``coupling_ratios``, ``coupling_source_idx``). The NPZ stores ``qpos`` without joint
names, so the columns are read from the clip's ``scene.xml`` (the folder above the NPZ's), which stage 1 compiles
into the same qpos layout. That file stores the ratios with 6 significant digits (1.16085 for the F1's
1.1608479), so a clean output still shows about 0.0001° against the HandSpec ratio.

Usage (retargeting environment, from the repository root):
    python scripts/anvil/check_coupling.py --hand inspire_f1 <trajectory_kinematic.npz> [...]
    python scripts/anvil/check_coupling.py --hand inspire_f1 --tol-deg 0.5 \
        <data root>/processed/<ds>/inspire_f1/*/*/*/trajectory_kinematic.npz

Exit code: 0 when every file passes, 1 when any coupled joint exceeds the tolerance. Bad input (unknown hand, a hand
without coupled joints, missing scene, qpos width that does not match the scene) raises.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Final

import mujoco
import numpy as np

from dexengine.core.hands import HAND_REGISTRY

DEFAULT_TOL_DEG: Final[float] = 0.5
SIDES: Final[tuple[str, ...]] = ("right", "left")


@dataclass(frozen=True)
class CouplingError:
    """Worst coupling error of one coupled joint over all rows of one file."""

    side: str
    joint: str
    motor: str
    ratio: float
    max_deg: float
    row: int


def scene_of(npz: Path) -> Path:
    """The ``scene.xml`` stage 1 used for ``npz`` (``<task>/scene.xml`` next to the ``<task>/<data id>/`` folder).

    Args:
        npz: A stage-1 ``trajectory_kinematic.npz``.

    Returns:
        The scene file path.
    """
    return npz.resolve().parent.parent / "scene.xml"


def _on_side(name: str, side: str) -> str:
    """HandSpec right-side joint name → the same joint on ``side``."""
    return name.replace("right_", f"{side}_", 1)


def coupling_errors(npz: Path, hand: str, scene: Path | None = None) -> list[CouplingError]:
    """Worst |coupled − ratio × motor| of every coupled joint, per side present in the clip's scene.

    Args:
        npz: A stage-1 ``trajectory_kinematic.npz``.
        hand: HandSpec name whose coupling tables apply.
        scene: The MJCF whose qpos layout the file uses; the clip's ``scene.xml`` (``scene_of``) when None.

    Returns:
        One entry per coupled joint and side, in HandSpec order, right side first.

    Raises:
        ValueError: The hand has no coupled joints, the qpos width does not match the scene, or the scene has none of
            the hand's coupled joints.
        FileNotFoundError: The scene file is missing.
    """
    spec = HAND_REGISTRY[hand]
    if not spec.coupled_joint_names_right:
        raise ValueError(f"{hand} has no coupled joints: criterion 1 does not apply")
    scene = scene or scene_of(npz)
    if not scene.is_file():
        raise FileNotFoundError(f"{npz}: scene file {scene} is missing")
    model = mujoco.MjModel.from_xml_path(str(scene))
    with np.load(npz, allow_pickle=False) as z:
        qpos = np.asarray(z["qpos"], dtype=float)
    if qpos.ndim != 2 or qpos.shape[1] != model.nq:
        raise ValueError(f"{npz}: qpos shape {qpos.shape} does not match the scene's nq={model.nq}")

    out = []
    for side in SIDES:
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, _on_side(spec.coupled_joint_names_right[0], side)) < 0:
            continue  # this side is not in the scene (one-hand embodiment)
        for dep, ratio, src in zip(
            spec.coupled_joint_names_right, spec.coupling_ratios, spec.coupling_source_idx, strict=True
        ):
            joint, motor = _on_side(dep, side), _on_side(spec.finger_joint_names_right[src], side)
            err = np.abs(qpos[:, model.joint(joint).qposadr[0]] - ratio * qpos[:, model.joint(motor).qposadr[0]])
            row = int(np.argmax(err))
            out.append(CouplingError(side, joint, motor, ratio, math.degrees(float(err[row])), row))
    if not out:
        raise ValueError(f"{npz}: the scene {scene} has none of {hand}'s coupled joints")
    return out


def main(argv: list[str] | None = None) -> int:
    """Check each file and print the worst error per coupled joint.

    Args:
        argv: Command-line arguments (``sys.argv[1:]`` when None).

    Returns:
        0 when every file passes, 1 otherwise.
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hand", required=True, help="HandSpec name, e.g. inspire_f1")
    ap.add_argument("--tol-deg", type=float, default=DEFAULT_TOL_DEG)
    ap.add_argument("npz", nargs="+", type=Path)
    args = ap.parse_args(argv)

    failed = 0
    for npz in args.npz:
        errors = coupling_errors(npz, args.hand)
        worst = max(errors, key=lambda e: e.max_deg)
        ok = worst.max_deg < args.tol_deg
        failed += not ok
        print(f"{'OK   ' if ok else 'FAIL '} {npz}: worst {worst.max_deg:.4f}° ({worst.joint}, row {worst.row})")
        for e in errors:
            print(f"      {e.joint:24s} = {e.ratio:.7g} × {e.motor:22s} max {e.max_deg:.4f}° (row {e.row})")
    print(f"{len(args.npz) - failed}/{len(args.npz)} files within {args.tol_deg}°")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
