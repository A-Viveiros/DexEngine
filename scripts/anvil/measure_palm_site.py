#!/usr/bin/env python3
"""Measure a hand's ``palm_site_offset`` from stage-1 outputs (the palm site registration of the HandSpec docs).

Stage 1 welds the rig's ``{side}_palm`` site to the MANO wrist (paper Sec. B.1: the robot palm frame is tied to the MANO
wrist pose) and holds the fingertips more strongly. A site in the wrong place of the robot hand therefore shows up as
a palm error that stays nearly the same **in the hand's own frame**. This script measures that error as a vector.

For every output row j of a clip (``<clip>/0/trajectory_kinematic.npz``, compiled on the clip's ``scene.xml``), and
every side:

1. put the scene in that row's ``qpos`` and read the pose (p, R) of the site's body, the HandSpec ``palm_fk_body``;
2. read the human wrist w of the reference frame the pipeline pairs with that row, ``min(j + WINDOW // 2 + 1, T - 1)``
   (the pairing of ``retarget.ik.post.post_filter_errors``);
3. ``v_j = R^T (w - site)``: the arrow from today's site to the human wrist, seen from the hand.

The arrow's length is the palm error the pipeline reports; this is checked on every row, so the pairing cannot drift
from the pipeline's. The median of the arrows is how far the site must move; the new offset is the current site
position plus that median, in right ``palm_fk_body`` coordinates (the left side is read with Y flipped, the same
mirror the rig builder applies). This is the HandSpec docstring's ``s* = -mean_i R_i^T (site_i - target_i)``, with the
median as the robust centre and the mean reported next to it.

The spread of the arrows says whether a fixed offset can fix the error at all: a tight cloud is a misplaced site, a
wide one is a pose-dependent error (hand proportions) that no offset removes. The predicted palm error with the new
site, ``|v_j - median|``, assumes the IK keeps the same poses; a stage-1 rerun with the new rig is the real check.

Usage (retargeting environment, repository root; one or more clip folders, each with ``scene.xml`` and
``0/trajectory_kinematic.npz``):
    python scripts/anvil/measure_palm_site.py --hand inspire_f1 --keypoints-root <mano layer>/bimanual \
        [--meshdir DIR] [--json OUT.json] [--rows-dir DIR] <clip folder> [...]

``--meshdir`` replaces the scene's ``meshdir``/``texturedir`` for clips copied from another machine whose relative
mesh paths no longer resolve (the kinematics do not depend on the meshes, but MuJoCo compiles them).
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Final

import mujoco
import numpy as np

from dexengine.core.hands import HAND_REGISTRY
from dexengine.retarget.ik.inputs import Keypoints, load_keypoints, wrist_col
from dexengine.retarget.ik.outputs import PALM_VALID_M
from dexengine.retarget.ik.post import WINDOW, post_filter_errors

SIDES: Final[tuple[str, ...]] = ("right", "left")
MIRROR: Final[np.ndarray] = np.array([1.0, -1.0, 1.0])  # left side read in right coordinates (rig builder's mirror)
SOURCE_SHIFT: Final[int] = WINDOW // 2 + 1  # output row j pairs with reference frame j + SOURCE_SHIFT (post.py)
LENGTH_TOL_M: Final[float] = 1e-9  # |arrow| must equal the pipeline's palm error to this (same FK, same pairing)


@dataclass(frozen=True)
class SideSummary:
    """Arrow statistics of one side (or both pooled), in right ``palm_fk_body`` coordinates, millimetres."""

    rows: int
    median_mm: tuple[float, float, float]
    mean_mm: tuple[float, float, float]
    error_now_median_mm: float
    spread_median_mm: float
    spread_p90_mm: float


def side_on(name: str, side: str) -> str:
    """HandSpec right-side name → the same name on ``side``."""
    return name.replace("right_", f"{side}_", 1)


def load_scene(scene: Path, meshdir: Path | None) -> mujoco.MjModel:
    """Compile a clip's ``scene.xml``, optionally with its mesh and texture folders replaced.

    Args:
        scene: The clip's ``scene.xml``.
        meshdir: Folder that replaces ``meshdir`` and ``texturedir``; None keeps the file's own.

    Returns:
        The compiled model.
    """
    if meshdir is None:
        return mujoco.MjModel.from_xml_path(str(scene))
    xml = scene.read_text()
    for attr in ("meshdir", "texturedir"):
        xml = re.sub(rf'{attr}="[^"]*"', f'{attr}="{meshdir.resolve()}/"', xml)
    return mujoco.MjModel.from_xml_string(xml)


def palm_site_ids(model: mujoco.MjModel, hand: str, side: str) -> tuple[int, int]:
    """(site id, body id) of ``{side}_palm`` and the body it must sit on, the HandSpec ``palm_fk_body``.

    Raises:
        ValueError: The site or body is missing, or the site sits on another body (its offset would then be in
            another frame than the HandSpec's).
    """
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_palm")
    body_name = side_on(HAND_REGISTRY[hand].palm_fk_body_right, side)
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    if site < 0 or body < 0:
        raise ValueError(f"{hand} {side}: scene has no site {side}_palm or no body {body_name}")
    if int(model.site_bodyid[site]) != body:
        host = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.site_bodyid[site]))
        raise ValueError(f"{hand} {side}: {side}_palm sits on {host}, not on the palm_fk_body {body_name}")
    return site, body


def wrist_targets(kp: Keypoints, rows: int, side: str) -> np.ndarray:
    """(rows, 3) human wrist positions paired with output rows 0..rows-1, as ``post_filter_errors`` pairs them."""
    src = np.minimum(np.arange(rows) + SOURCE_SHIFT, kp.T - 1)
    return kp.ref[src, wrist_col(side), :3]


def site_arrows(model: mujoco.MjModel, qpos: np.ndarray, targets: np.ndarray, site: int, body: int) -> np.ndarray:
    """(rows, 3) arrows from the site to its target, in the body's frame: ``R^T (target - site)`` per row.

    Args:
        model: Compiled scene.
        qpos: (rows, nq) output rows.
        targets: (rows, 3) target positions, world frame.
        site: Site id.
        body: Id of the body whose frame the arrows are expressed in.

    Returns:
        The arrows (m).
    """
    data = mujoco.MjData(model)
    out = np.empty((len(qpos), 3))
    for j, row in enumerate(qpos):
        data.qpos[:] = row
        mujoco.mj_kinematics(model, data)
        rot = data.xmat[body].reshape(3, 3)
        out[j] = rot.T @ (targets[j] - data.site_xpos[site])
    return out


def summarize(arrows: np.ndarray) -> SideSummary:
    """Statistics of arrows already in right coordinates; the spread is the distance of each arrow to their median,
    i.e. the palm error left if the site moved by that median and the IK kept its poses."""
    med = np.median(arrows, axis=0)
    spread = np.linalg.norm(arrows - med, axis=1)
    return SideSummary(
        rows=len(arrows),
        median_mm=tuple(np.round(1e3 * med, 2)),
        mean_mm=tuple(np.round(1e3 * arrows.mean(axis=0), 2)),
        error_now_median_mm=round(float(1e3 * np.median(np.linalg.norm(arrows, axis=1))), 2),
        spread_median_mm=round(float(1e3 * np.median(spread)), 2),
        spread_p90_mm=round(float(1e3 * np.percentile(spread, 90)), 2),
    )


def measure_clip(clip: Path, kp: Keypoints, hand: str, meshdir: Path | None) -> dict[str, np.ndarray]:
    """Arrows (right coordinates) and the current site position of each side of one clip.

    Raises:
        ValueError: An arrow's length differs from the pipeline's palm error (pairing or frame mismatch), or the
            site sits on the wrong body.
    """
    model = load_scene(clip / "scene.xml", meshdir)
    qpos = np.load(clip / "0" / "trajectory_kinematic.npz")["qpos"]
    palm_err, _ = post_filter_errors(model, qpos, kp)
    out: dict[str, np.ndarray] = {}
    for side in SIDES:
        site, body = palm_site_ids(model, hand, side)
        arrows = site_arrows(model, qpos, wrist_targets(kp, len(qpos), side), site, body)
        gap = float(np.max(np.abs(np.linalg.norm(arrows, axis=1) - palm_err[side])))
        if gap > LENGTH_TOL_M:
            raise ValueError(f"{clip.name} {side}: arrow length differs from post_filter_errors by {gap:.3g} m")
        flip = MIRROR if side == "left" else np.ones(3)
        out[side] = arrows * flip
        out[f"{side}_site_now"] = model.site_pos[site] * flip
    return out


def grasp_rows(kp: Keypoints, rows: int) -> np.ndarray:
    """(rows,) True where a human fingertip touches an object in the paired reference frame (as analysed in 3.4)."""
    src = np.minimum(np.arange(rows) + SOURCE_SHIFT, kp.T - 1)
    return kp.contact_ref[src].any(axis=1)


def valid_share(errors: dict[str, np.ndarray], mask: np.ndarray | None = None) -> float:
    """Share (%) of rows whose worst palm error over both sides is within the stage-1 limit (``PALM_VALID_M``)."""
    worst = np.fmax(errors["right"], errors["left"])
    ok = worst <= PALM_VALID_M
    if mask is not None:
        ok = ok[mask]
    return round(float(100 * ok.mean()), 1) if len(ok) else float("nan")


def run(clips: list[Path], kp_root: Path, hand: str, meshdir: Path | None, rows_dir: Path | None) -> dict:
    """Measure every clip and pool the result.

    Returns:
        A JSON-ready report: per side and pooled statistics, the proposed offset (m, right ``palm_fk_body``
        coordinates), per-clip medians and the current/predicted share of valid rows.
    """
    per_clip, arrows = [], {s: [] for s in SIDES}
    grasp, site_now = [], None
    for clip in clips:
        kp = load_keypoints(str(kp_root / clip.name / "0" / "trajectory_keypoints.npz"), WINDOW)
        res = measure_clip(clip, kp, hand, meshdir)
        if site_now is None:
            site_now = res["right_site_now"]
        for side in SIDES:
            if not np.allclose(res[f"{side}_site_now"], site_now, atol=1e-9):
                raise ValueError(f"{clip.name} {side}: site position differs from the first clip's (other rig?)")
            arrows[side].append(res[side])
        grasp.append(grasp_rows(kp, len(res["right"])))
        per_clip.append(
            {
                "clip": clip.name,
                "rows": len(res["right"]),
                **{f"{s}_median_mm": tuple(np.round(1e3 * np.median(res[s], axis=0), 1)) for s in SIDES},
            }
        )
        if rows_dir is not None:
            rows_dir.mkdir(parents=True, exist_ok=True)
            np.savez(rows_dir / f"{clip.name}.npz", grasp=grasp[-1], **{s: res[s] for s in SIDES})
        print(f"[palm_site] {clip.name}: {per_clip[-1]}", flush=True)
    a = {s: np.concatenate(arrows[s]) for s in SIDES}
    g = np.concatenate(grasp)
    pooled = np.concatenate([a["right"], a["left"]])
    shift = np.median(pooled, axis=0)
    now = {s: np.linalg.norm(a[s], axis=1) for s in SIDES}
    after = {s: np.linalg.norm(a[s] - shift, axis=1) for s in SIDES}
    return {
        "hand": hand,
        "clips": len(clips),
        "site_now_m": [round(float(x), 6) for x in site_now],
        "right": asdict(summarize(a["right"])),
        "left_mirrored": asdict(summarize(a["left"])),
        "pooled": asdict(summarize(pooled)),
        "proposed_offset_m": [round(float(x), 4) for x in site_now + shift],
        "valid_rows_pct": {"now": valid_share(now), "predicted": valid_share(after)},
        "valid_grasp_rows_pct": {"now": valid_share(now, g), "predicted": valid_share(after, g)},
        "per_clip": per_clip,
    }


def main(argv: list[str] | None = None) -> int:
    """CLI entry: measure, print the report, optionally write it as JSON."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("clips", nargs="+", type=Path, help="clip folders (scene.xml + 0/trajectory_kinematic.npz)")
    ap.add_argument("--hand", required=True, choices=sorted(HAND_REGISTRY))
    ap.add_argument("--keypoints-root", required=True, type=Path, help="<mano layer>/<emb>: <clip>/0/keypoints")
    ap.add_argument("--meshdir", type=Path, help="replace the scenes' meshdir/texturedir (copied clips)")
    ap.add_argument("--json", type=Path, help="write the report here")
    ap.add_argument("--rows-dir", type=Path, help="write per-clip arrows (right coordinates) here, for plots")
    a = ap.parse_args(argv)
    report = run(sorted(a.clips), a.keypoints_root, a.hand, a.meshdir, a.rows_dir)
    text = json.dumps(report, indent=2)
    print(text)
    if a.json:
        a.json.parent.mkdir(parents=True, exist_ok=True)
        a.json.write_text(text + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
