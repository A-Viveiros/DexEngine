"""f0 repair outputs: write the repaired frame-0 pose into the tree in place, or as separate outputs (pad frames,
wrist sidecar and qpos). The object repair's window rows are written by repair_obj_write."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import numpy as np

from dexengine.core.paths import PLACEMENT_SFX, WRIST_SIDECAR_SFX
from dexengine.core.paths import main_root as _data_root
from dexengine.core.paths import qpos_layout as QL
from dexengine.data.objects import scene_parts as SP
from dexengine.retarget.f0 import phrases as PH
from dexengine.retarget.f0 import repair_root as RT
from dexengine.retarget.f0.repair_cfg import HC
from dexengine.retarget.f0.repair_geom import _aa_to_R, _R_to_quat_wxyz, _slerp, fit_wrist_qpos_map


def _tree_sides(tree) -> list[str]:
    """The hands in the tree's qpos_layout (right, then left). A single-hand emb tree has one —
    the wrist cache of an absent hand is never read (2a)."""
    return list(QL.read(str(tree), nq=None).manip_sides())  # D23: no main object (inactive) = not processed


def _hold(rows, count):
    """Prepend count copies of the initial sample, preserving all original rows."""
    return np.concatenate([np.repeat(rows[:1], count, axis=0), rows], axis=0)


def _pad_steps(delta, wrist_m, dt):
    """Anvil: the slowest move sets the shared duration. Followers have no separate motor."""
    if HC.motor_caps_rad_s:
        steps = np.max(np.abs(delta[HC.indep_idx]) / (np.asarray(HC.motor_caps_rad_s) * dt))
    else:
        steps = float(np.abs(delta).max()) / (HC.f_cap_rad_s * dt)
    return max(int(np.ceil(steps)), int(np.ceil(wrist_m / 0.010)))


def _motor_report(delta, wrist_m, duration):
    """Report each motor against its own cap, in the independent joint order."""
    speeds = np.abs(delta[HC.indep_idx]) / duration
    return {
        "finger_max_rad_s": round(float(speeds.max()), 3),
        "motor_rad_s": speeds.tolist(),
        "motor_caps_rad_s": HC.motor_caps_rad_s,
        "wrist_m_s": round(float(wrist_m / duration), 4),
    }


def _check_timeline(seq, tree, wrist_root, npz, base):
    """Anvil: only a repeated first pose may be replaced. Check before writing any cache."""
    T = len(npz["qpos"])
    if len(npz["qvel"]) != T:
        raise ValueError(f"[f0] {seq}: qvel and qpos have different lengths")
    if not 0 <= base < T:
        raise ValueError(f"[f0] {seq}: invalid hold length {base} for {T} frames")

    def check(key, rows):
        if len(rows) != T:
            raise ValueError(f"[f0] {seq}: {key} has {len(rows)} frames, expected {T}")
        if base and not np.array_equal(rows[:base], np.broadcast_to(rows[base], rows[:base].shape), equal_nan=True):
            raise ValueError(f"[f0] {seq}: {key} is not a hold through frame {base}")

    for key in ("qpos", "contact", "contact_pos", "qpos_rollout"):
        if key in npz:
            check(key, npz[key])
    for key in QL.read(str(tree), nq=None).artic_npz_keys() + _extra_keys(npz):
        check(key, npz[key])
    for side in _tree_sides(tree):
        with np.load(wrist_root / f"wrist_poses_{side}" / f"{seq}.npz") as wr:
            for key in ("positions", "quaternions"):
                check(f"{side} wrist {key}", wr[key])


def _extra_keys(arrays):
    """Anvil: the stage-1 rigid object copies share the qpos timeline."""
    return [k for k in arrays if k.startswith("extra_obj_") and k.endswith("_qpos")] if HC.motor_caps_rad_s else []


def _pad_artic_sidecars(out: dict, tree, P: int, T: int) -> None:
    """The f0 pad (P frames in front) applied to the joint-value sidecars too — held at frame 0, the rule the pad rows
    apply to every object and joint column (`blend` = qpos[0] repeated). Keys = the statement (owner
    qpos_layout.Layout.artic_npz_keys — background articulated objects included). A stated sidecar that is missing or
    not T long dies: a skipped sidecar would stay on the unpadded axis through the bake and the retiming. Marker
    [ARTIC_PAD] (one line per padded tree, the key list empty when the tree states none)."""
    keys = QL.read(str(tree), nq=None).artic_npz_keys()
    for k in keys:
        a = out.get(k)
        if a is None or getattr(a, "ndim", 0) != 2 or a.shape[0] != T:
            got = "not in the npz" if a is None else f"shape {getattr(a, 'shape', None)} != (T={T}, ·)"
            raise ValueError(f"[ARTIC] {tree}: joint sidecar {k!r} is stated but {got} — not padded")
        out[k] = np.concatenate([np.repeat(a[0:1], P, axis=0), a], axis=0)
    print(f"[ARTIC_PAD] {Path(tree).name}: joint sidecars {keys} +{P} frames (owner Layout.artic_npz_keys)", flush=True)


def _fit_wrists(qpos, seq, sides_repaired, wrist_root, tree):
    """The qpos→world wrist map of every repaired side (the root's axes from the scene, the offset and residual check
    from the rows) before anything is written (a side that dies leaves no half-written tree, no one-side cache)."""
    fits = {}
    for side, r in sides_repaired.items():
        wp_f = wrist_root / f"wrist_poses_{side}" / f"{seq}.npz"
        with np.load(wp_f) as wr:
            fits[side] = fit_wrist_qpos_map(
                qpos[:, r["_internal"][6] : r["_internal"][6] + 6],
                wr["positions"].astype(np.float64),
                RT.root_axes(tree, r["_internal"][6]),
                where=f"{seq} [{side}] {wp_f}",
            )

    return fits


def _blend_rows(H, P, P_base, a_grid, mode, qpos, sides_repaired):
    """The repaired frame-0 pose blended back onto the original: rewritten pad rows (rewrite) or new pad rows
    (prepend), plus each side's start pose."""
    new_qpos = _hold(qpos, P - P_base) if mode == "rewrite" and P_base < P else qpos.copy()
    blend = None  # the prepended pad rows (prepend mode only)
    if mode == "prepend":
        blend = np.repeat(qpos[0:1], P, axis=0)
    starts = {}
    for side, r in sides_repaired.items():
        dq, wpos0, wquat0, wR0, indep0, fingers0, off, _ = r["_internal"]
        rp = wpos0 + dq[:3]
        rq = _R_to_quat_wxyz(_aa_to_R(dq[3:6]) @ wR0)
        f_rep = HC.expand(indep0 + dq[6:])
        starts[side] = (rp, rq, f_rep, off)
        tgt = qpos[P_base if mode == "rewrite" else 0, off + 6 : off + H]
        rows = f_rep[None, :] * (1 - a_grid)[:, None] + tgt[None, :] * a_grid[:, None]
        if mode == "rewrite":
            new_qpos[:P, off + 6 : off + H] = rows
        else:
            blend[:, off + 6 : off + H] = rows
    return blend, new_qpos, starts


def write_in_place(seq: str, sides_repaired: dict, data_root: Path, wrist_root: Path, n_blend: int, *, window=None):
    """In-place repair of a gen tree — the sequence name is preserved.

    WHY: in a combo gen tree the `_f0` sequence already has the baseline (legacy) pad
    of length P prepended by the variant generator (a hold on its own frame-0). Making yet another
    suffixed tree here would split every name the bundle, the caches and the env use. So
      * if a pad exists (P>0):  rows 0..P-1 are **rewritten** as a blend 'repaired pose →
        original frame-0 (row P)'. The length is unchanged — timeline, object columns and the
        other hand stay as they were. Anvil: coupled hands can extend a verified hold by the missing frames.
      * if there is no pad (P=0):  P frames are **prepended** per the v6 convention (the name is
        unchanged, the length is +P — only for the tree of the hand concerned, and recorded in
        F0_REPAIR_INPLACE).
    The original is backed up 1× as *.pre_f0r.npz (idempotent: if the marker exists the caller skips).
    """
    d = data_root / seq
    kin = d / "0/trajectory_kinematic.npz"
    npz = np.load(kin, allow_pickle=True)
    qpos = npz["qpos"]
    qvel = npz["qvel"]
    H = HC.H
    freq = float(npz["frequency"]) if "frequency" in npz.files else 50.0
    dt = 1.0 / max(freq, 1.0)
    fj = d / "F0_REPAIR.json"
    P_base = 0
    if fj.exists():  # a marker that exists but cannot be read dies (never a silent prepend)
        P_base = int(json.loads(fj.read_text()).get("n_blend_effective", 0) or 0)
    mode = "rewrite" if P_base > 0 else "prepend"

    pad_vel = {}
    if HC.motor_caps_rad_s:
        _check_timeline(seq, d, wrist_root, npz, P_base)
    if mode == "rewrite" and not HC.motor_caps_rad_s:
        P = P_base
        for side, r in sides_repaired.items():
            dq, wpos0, wquat0, wR0, indep0, fingers0, off, _ = r["_internal"]
            f_rep = HC.expand(indep0 + dq[6:])
            pad_vel[side] = {
                "finger_max_rad_s": round(float(np.abs(f_rep - fingers0).max()) / (P * dt), 3),
                "wrist_m_s": round(float(np.linalg.norm(dq[:3])) / (P * dt), 4),
                "cap_rad_s": round(HC.f_cap_rad_s, 3),
            }
    else:
        P = P_base or int(n_blend)
        moves = {}
        for side, r in sides_repaired.items():
            dq, _, _, _, indep0, fingers0, _, _ = r["_internal"]
            moves[side] = HC.expand(indep0 + dq[6:]) - fingers0, float(np.linalg.norm(dq[:3]))
            P = max(P, _pad_steps(*moves[side], dt))
        if P > PH.PAD_CAP:
            return None, PH.pad_too_big(P)
        if HC.motor_caps_rad_s:
            if P <= 0:
                raise ValueError(f"[f0] {seq}: expected positive pad length, got {P}")
            pad_vel = {side: _motor_report(*move, P * dt) for side, move in moves.items()}
    a_grid = np.arange(P, dtype=np.float64) / max(P, 1)

    fits = _fit_wrists(qpos, seq, sides_repaired, wrist_root, d)
    if window is not None:
        # Anvil: validate the unmodified hold and pad cap before the other side starts moving.
        npz.close()
        window()
        npz = np.load(kin, allow_pickle=True)
        qpos = npz["qpos"]
    # backup (1×)
    bkin = d / f"0/trajectory_kinematic{WRIST_SIDECAR_SFX}"
    if not bkin.exists():
        shutil.copy2(kin, bkin)

    blend, new_qpos, starts = _blend_rows(H, P, P_base, a_grid, mode, qpos, sides_repaired)

    _rewrite_wrist_caches(
        seq, sides_repaired, data_root, wrist_root, mode, P, P_base, a_grid, fits, starts, new_qpos, blend
    )
    _write_trees(d, kin, npz, qpos, qvel, new_qpos, blend, mode, P - P_base)
    _write_markers(d, seq, sides_repaired, mode, P, P_base, dt, pad_vel)
    return mode, None


def _rewrite_wrist_caches(
    seq, sides_repaired, data_root, wrist_root, mode, P, P_base, a_grid, fits, starts, new_qpos, blend
) -> None:
    """write_in_place step: rewrite the wrist caches of the hands in the tree (repaired hands get the blend; in prepend
    mode the other hand gets a hold pad); fills the wrist columns of `new_qpos` (rewrite) or `blend` (prepend)."""
    # wrist cache (canonical for that hand's tree) — only the hands in the tree
    # (2a single-hand emb: owned by qpos_layout) ----
    for side in _tree_sides(data_root / seq):
        wp_f = wrist_root / f"wrist_poses_{side}" / f"{seq}.npz"
        wr = np.load(wp_f)
        pos, quat = wr["positions"].astype(np.float64), wr["quaternions"].astype(np.float64)
        if P_base < P and (mode == "rewrite" or side not in sides_repaired):
            pos, quat = _hold(pos, P - P_base), _hold(quat, P - P_base)
        bwp = wp_f.with_suffix(WRIST_SIDECAR_SFX)
        if not bwp.exists():
            shutil.copy2(wp_f, bwp)
        if side in sides_repaired:
            rp, rq, f_rep, off = starts[side]
            tgt_p = pos[P] if mode == "rewrite" else pos[0]
            tgt_q = quat[P] if mode == "rewrite" else quat[0]
            blend_pos = np.array([rp + (tgt_p - rp) * a for a in a_grid])
            blend_quat = np.array([_slerp(rq, tgt_q, float(a)) for a in a_grid])
            A, b, _res = fits[side]
            if mode == "rewrite":
                npos = pos.copy()
                nquat = quat.copy()
                npos[:P], nquat[:P] = blend_pos, blend_quat
            else:
                npos = np.vstack([blend_pos, pos])
                nquat = np.vstack([blend_quat, quat])
            Ainv = np.linalg.inv(A)
            rows = new_qpos if mode == "rewrite" else blend
            rows[:P, off : off + 3] = np.array([Ainv @ (blend_pos[k] - b) for k in range(P)])
            if RT.turns(sides_repaired[side]["_internal"][0]):
                rows, q_old = (new_qpos[:P], quat[:P]) if mode == "rewrite" else (blend, np.repeat(quat[0:1], P, 0))
                sides_repaired[side][RT.ROOT_ROT] = RT.turn_rows(
                    data_root / seq, off, side, HC.name, rows, q_old, blend_quat, blend_pos
                )
            np.savez(wp_f, positions=npos.astype(np.float32), quaternions=nquat.astype(np.float32))
        elif P_base < P:
            np.savez(wp_f, positions=pos.astype(np.float32), quaternions=quat.astype(np.float32))


def _write_trees(d, kin, npz, qpos, qvel, new_qpos, blend, mode, added) -> None:
    """Anvil: the existing hold is already in every sidecar. Shift only by the missing rows."""
    T = len(qpos)
    out = {k: npz[k] for k in npz.files}
    out["qpos"] = new_qpos if mode == "rewrite" else np.vstack([blend, qpos])
    if added:
        out["qvel"] = np.vstack([np.zeros((added, qvel.shape[1]), qvel.dtype), qvel])
        for k in ("qpos_rollout", "contact", "contact_pos", *_extra_keys(out)):
            if k in out and getattr(out[k], "ndim", 0) >= 1 and out[k].shape[0] == T:
                out[k] = _hold(out[k], added)
        _pad_artic_sidecars(out, d, added, T)
    np.savez(kin, **out)
    if added:
        for f in ("contact_mano_right.npz", "contact_mano_left.npz"):
            sfp = d / "0" / f
            if sfp.exists():
                with np.load(sfp, allow_pickle=True) as z:
                    zz = {
                        k: _hold(a, added) if getattr(a, "ndim", 0) >= 1 and abs(a.shape[0] - T) <= 4 else a
                        for k, a in z.items()
                    }
                np.savez(sfp, **zz)
    if (added or HC.motor_caps_rad_s) and (d / "0/trajectory_ikrollout.npz").exists():
        _write_ikrollout(added, T, d, out["qpos"], out["qvel"], d)


def _rollout_keys(arrays, tree):
    keys = ["qpos", "qpos_rollout", "qvel", "contact", "contact_pos"]
    if HC.motor_caps_rad_s:
        keys += _extra_keys(arrays) + QL.read(str(tree), nq=None).artic_npz_keys()
    return keys


def _write_markers(d, seq, sides_repaired, mode, P, P_base, dt, pad_vel) -> None:
    """Write the repair ledger and keep the overlay offset in sync with the total pad length."""
    meta = {
        "hand": HC.name,
        "mode": mode,
        "P": int(P),
        "P_base": int(P_base),
        "dt": dt,
        "pad_velocities": pad_vel,
        "sides": {sd: {k: v for k, v in r.items() if k != "_internal"} for sd, r in sides_repaired.items()},
        "note": (
            "rewrite: the existing hold pad is rewritten as a repaired → original-frame-0 blend (length "
            "unchanged). prepend: a new v6 pad is attached (length +P). body_positions keep the original — "
            "the overlay reads the frames shifted by the P of F0_REPAIR(_INPLACE)."
        ),
    }
    # Anvil: the overlay reads the total offset. Replace the marker without writing through a hard link.
    if mode == "prepend" or P_base < P:
        marker = d / "F0_REPAIR.json"
        if mode == "rewrite":
            meta["note"] = "Extended hold: P is the total pad, P_base the previous hold. MANO offset = P."
            baseline = json.loads(marker.read_text())
        else:
            baseline = {"source": seq, "design": "inplace_prepend_v6"}
        baseline.update(n_blend_effective=P, pad_new=P - P_base, pad_baseline=P_base, dt=dt)
        tmp = marker.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(baseline, indent=1))
        tmp.replace(marker)
    with open(d / "F0_REPAIR_INPLACE.json", "w") as fout:
        json.dump(meta, fout, indent=1)


def _pad_length(dt, n_blend, qpos, seq, sides_repaired, wrist_root, tree):
    """Pad length P (floor n_blend, raised by the finger and wrist step caps; over 60 frames stops) and each side's
    wrist map (repair_geom.fit_wrist_qpos_map: the root's axes from the scene)."""
    # v6 PAD DESIGN
    #   * P starts at n_blend (20 frames = 0.4 s; 10 is too short) and the step caps raise it.
    #   * New frame 0   = repaired pose.
    #   * New frames 0..P-1 interpolate repaired -> ORIGINAL FRAME 0 (wrist pos lerp,
    #     wrist rot slerp, finger joints lerp — each channel eases in naturally).
    #   * New frame P   = original frame 0, and frames P.. are the ORIGINAL trajectory
    #     UNCHANGED, byte for byte. Nothing is discarded; total length = P + T.
    #   * The UNREPAIRED hand and BOTH objects hold STILL at their original frame-0 pose
    #     for the P pad frames (not slow-motion) — they simply start 0.4 s later.
    #   * MANO is untouched; its sbs video gets a 0.4 s freeze at composition time.
    #   * Anvil: _pad_steps uses motor limits for coupled hands and the legacy scalar otherwise.
    #     Hard cap 60 frames (1.2 s): needing more signals a pathological repair — FAIL loudly.
    P = int(n_blend)
    fits = {}
    for side, r in sides_repaired.items():
        dq, wpos0, wquat0, wR0, indep0, fingers0, off, _ = r["_internal"]
        f_rep = HC.expand(indep0 + dq[6:])
        wr0 = np.load(wrist_root / f"wrist_poses_{side}" / f"{seq}.npz")
        # check the wrist map before writing (same rule as write_in_place: on failure nothing of this clip is written)
        fits[side] = fit_wrist_qpos_map(
            qpos[:, off : off + 6],
            wr0["positions"].astype(np.float64),
            RT.root_axes(tree, off),
            where=f"{seq} [{side}]",
        )
        d_w = float(np.linalg.norm((wpos0 + dq[:3]) - wr0["positions"][0].astype(np.float64)))
        P = max(P, _pad_steps(f_rep - fingers0, d_w, dt))
    if HC.motor_caps_rad_s and P <= 0:
        raise ValueError(f"[f0] {seq}: expected positive pad length, got {P}")
    if P > PH.PAD_CAP:
        raise SystemExit(f"{seq}: {PH.pad_too_big(P)}, stopped")
    return P, fits


def _pad_rows(P, a_grid, dt, qpos, seq, sides_repaired, wrist_root):
    """Pad rows frozen at the original frame 0 except the repaired hands, which ease from the repaired pose; plus start
    poses and pad velocities."""
    # pad rows: EVERYTHING frozen at original frame 0 ...
    blend = np.repeat(qpos[0:1], P, axis=0)
    starts = {}
    pad_vel = {}
    for side, r in sides_repaired.items():
        dq, wpos0, wquat0, wR0, indep0, fingers0, off, _ = r["_internal"]
        rp = wpos0 + dq[:3]
        rq = _R_to_quat_wxyz(_aa_to_R(dq[3:6]) @ wR0)
        f_rep = HC.expand(indep0 + dq[6:])
        starts[side] = (rp, rq, f_rep, off)
        # ... except the repaired hand, which eases from the repaired pose to orig[0]
        blend[:, off + 6 : off + HC.H] = f_rep[None, :] * (1 - a_grid)[:, None] + fingers0[None, :] * a_grid[:, None]
        # pad-segment velocity report (limits are NOT enforced here by design):
        wr0 = np.load(wrist_root / f"wrist_poses_{side}" / f"{seq}.npz")
        d_w = float(np.linalg.norm(rp - wr0["positions"][0].astype(np.float64)))
        if HC.motor_caps_rad_s:
            pad_vel[side] = _motor_report(f_rep - fingers0, d_w, P * dt)
        else:
            pad_vel[side] = {
                "finger_max_rad_s": round(float(np.abs(f_rep - fingers0).max()) / (P * dt), 3),
                "wrist_m_s": round(d_w / (P * dt), 4),
            }
    return blend, pad_vel, starts


def _write_wrist_caches(P, a_grid, data_root, fits, new_qpos, seq, sides_repaired, starts, suffix, wrist_root):
    """Write the suffixed wrist caches (repaired side eases to cache[0], the other holds it) and set the repaired wrist
    qpos rows."""
    # wrist caches: repaired side eases repaired -> cache[0]; other side holds cache[0].
    # Frames P.. are the ORIGINAL cache rows unchanged.  (only the hands in the tree — 2a)
    for side in _tree_sides(data_root / seq):
        wr = np.load(wrist_root / f"wrist_poses_{side}" / f"{seq}.npz")
        pos, quat = wr["positions"].astype(np.float64), wr["quaternions"].astype(np.float64)
        if side in sides_repaired:
            rp, rq, f_rep, off = starts[side]
            blend_pos = np.array([rp + (pos[0] - rp) * a for a in a_grid])
            blend_quat = np.array([_slerp(rq, quat[0], float(a)) for a in a_grid])
            A, b, _res = fits[side]
            Ainv = np.linalg.inv(A)
            for k in range(P):
                new_qpos[k, off : off + 3] = Ainv @ (blend_pos[k] - b)
            if RT.turns(sides_repaired[side]["_internal"][0]):
                sides_repaired[side][RT.ROOT_ROT] = RT.turn_rows(
                    data_root / seq, off, side, HC.name, new_qpos[:P], np.repeat(quat[0:1], P, 0), blend_quat, blend_pos
                )
        else:
            blend_pos = np.repeat(pos[0:1], P, axis=0)
            blend_quat = np.repeat(quat[0:1], P, axis=0)
        np.savez(
            wrist_root / f"wrist_poses_{side}" / f"{seq}{suffix}.npz",
            positions=np.vstack([blend_pos, pos]).astype(np.float32),
            quaternions=np.vstack([blend_quat, quat]).astype(np.float32),
        )


def _copy_side_files(P, T, dst, src):
    """Copy task_info, scene xml files, contact and annotation files into the new tree (frame-indexed arrays get the
    pad)."""
    SP.verify_dir(src)  # scene convex parts = the current decomposition; otherwise the upstream tree is stale
    for f in ("task_info.json", *SP.SCENE_XMLS):
        if (src / f).exists():
            shutil.copy2(src / f, dst / f)
    for f in ("contact_mano_right.npz", "contact_mano_left.npz", "text_annotations.json"):
        s = src / "0" / f
        if not s.exists():
            continue
        if f.endswith(".npz"):
            z = np.load(s, allow_pickle=True)
            zz = {}
            for k in z.files:
                a = z[k]
                zz[k] = (
                    np.concatenate([np.repeat(a[0:1], P, axis=0), a], axis=0)
                    if getattr(a, "ndim", 0) >= 1 and abs(a.shape[0] - T) <= 4
                    else a
                )
            np.savez(dst / "0" / f, **zz)
        else:
            shutil.copy2(s, dst / "0" / f)
    if (src / "0/body_positions.npz").exists():
        shutil.copy2(src / "0/body_positions.npz", dst / "0/body_positions.npz")


def _write_ikrollout(P, T, dst, new_qpos, new_qvel, src):
    """Write trajectory_ikrollout.npz (the loader enumerates sequences by it) with the repaired arrays."""
    # DISCOVERY MARKER. The trajectory loader globs "*/0/trajectory_ikrollout.npz" to ENUMERATE
    # sequences, then reads trajectory_kinematic.npz for the actual motion
    # (rl/tasks/mdp/trajectory/loader.py). Without this file the repaired sequence is
    # invisible and training dies with "No trajectories match filters".
    # We write the SAME repaired arrays, so even the
    # fallback branch (kinematic missing) would be correct; the project rule "object
    # motion comes from kinematic only" is unaffected because kinematic is present and
    # always preferred.
    src_roll = src / "0/trajectory_ikrollout.npz"
    if src_roll.exists():
        with np.load(src_roll, allow_pickle=True) as z:
            zz = dict(z)
        for k in _rollout_keys(zz, src):
            if P and k in zz and getattr(zz[k], "ndim", 0) >= 1 and abs(zz[k].shape[0] - T) <= 4:
                zz[k] = _hold(zz[k], P)
        if "qpos" in zz:
            zz["qpos"] = new_qpos  # repaired frames win
        np.savez(dst / "0/trajectory_ikrollout.npz", **zz)
    else:
        np.savez(dst / "0/trajectory_ikrollout.npz", qpos=new_qpos, qvel=new_qvel)


def _write_sidecars(P, dst, dt, pad_vel, seq, sides_repaired, suffix):
    """Write the suffixed placement sidecar and the F0_REPAIR.json ledger of the new tree."""
    pl = _data_root() / "precompute/taco/placement" / f"{seq}{PLACEMENT_SFX}"
    if pl.exists():
        with open(pl) as fin:
            j = json.load(fin)
        j["sequence"] = f"{seq}{suffix}"
        j["f0_repair"] = True
        with open(pl.parent / f"{seq}{suffix}{PLACEMENT_SFX}", "w") as fout:
            json.dump(j, fout, indent=1)

    meta = {
        "source": seq,
        "design": "v6_pad20_land_on_orig0_freeze_other",
        "n_blend_effective": P,
        "dt": dt,
        "pad_velocities": pad_vel,
        "sides": {},
    }
    for side, r in sides_repaired.items():
        meta["sides"][side] = {k: v for k, v in r.items() if k != "_internal"}
    meta["note"] = (
        "body_positions.npz is a stale copy of the source (frame axis NOT "
        "shifted); wrist caches for this variant were written directly — do "
        "NOT re-run wrist_poses_from_body_positions on this dir."
    )
    with open(dst / "F0_REPAIR.json", "w") as fh:
        json.dump(meta, fh, indent=1)


def write_outputs(seq: str, sides_repaired: dict, data_root: Path, wrist_root: Path, n_blend: int, suffix: str):
    """Assemble <seq><suffix> tree + wrist caches for BOTH sides + placement sidecar."""
    src = data_root / seq
    dst = data_root / f"{seq}{suffix}"
    npz = np.load(src / "0/trajectory_kinematic.npz", allow_pickle=True)
    qpos, qvel = npz["qpos"], npz["qvel"]
    T = qpos.shape[0]
    freq = float(npz["frequency"]) if "frequency" in npz.files else 50.0
    dt = 1.0 / max(freq, 1.0)

    if HC.motor_caps_rad_s:
        _check_timeline(seq, src, wrist_root, npz, 0)
    P, fits = _pad_length(dt, n_blend, qpos, seq, sides_repaired, wrist_root, src)
    (dst / "0").mkdir(parents=True, exist_ok=True)
    a_grid = np.arange(P, dtype=np.float64) / P  # a=0 → repaired, a→1 → orig[0]

    blend, pad_vel, starts = _pad_rows(P, a_grid, dt, qpos, seq, sides_repaired, wrist_root)
    new_qpos = np.vstack([blend, qpos])  # frames P.. = original, unchanged
    new_qvel = np.vstack([np.zeros((P, qvel.shape[1]), qvel.dtype), qvel])
    new_roll = np.vstack([np.repeat(npz["qpos_rollout"][0:1], P, axis=0), npz["qpos_rollout"]])

    _write_wrist_caches(P, a_grid, data_root, fits, new_qpos, seq, sides_repaired, starts, suffix, wrist_root)

    out = {k: npz[k] for k in npz.files}
    out["qpos"], out["qvel"], out["qpos_rollout"] = new_qpos, new_qvel, new_roll
    for k in ("contact", "contact_pos", *_extra_keys(out)):
        arr = npz[k]
        out[k] = np.concatenate([np.repeat(arr[0:1], P, axis=0), arr], axis=0)
    _pad_artic_sidecars(out, src, P, T)
    np.savez(dst / "0/trajectory_kinematic.npz", **out)

    _copy_side_files(P, T, dst, src)

    _write_ikrollout(P, T, dst, new_qpos, new_qvel, src)

    _write_sidecars(P, dst, dt, pad_vel, seq, sides_repaired, suffix)
    return dst
