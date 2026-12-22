"""Anvil: the finger re-solve of hand tilt near the table (step 2e) keeps coupled joints on their ratio."""

from pathlib import Path
from types import SimpleNamespace
from typing import Final

import numpy as np
import pytest

from dexengine.core.hands import HAND_REGISTRY
from dexengine.core.hands.helpers import coupled_finger_columns, fingertip_site_offsets_for
from dexengine.placement.collision import hand_surface as surface
from dexengine.placement.repair import wrist_desk, wrist_desk_kin

F1: Final[str] = "inspire_f1"
URDF: Final[Path] = (
    Path(__file__).resolve().parents[2] / "assets/robots/full_robot_gen/rby1_inspire_f1/rby1_inspire_f1.urdf"
)
DESK: Final = ((-9.0, 9.0), (-9.0, 9.0))
RATIO: Final[float] = 1.1545
MAX_MOTOR: Final[float] = 1.5


def make_kin(monkeypatch: pytest.MonkeyPatch, bend: float = 1.0) -> wrist_desk_kin.HandHullKin:
    """Build a one-finger hand: 33 and 40 mm phalanges along +x, one motor, closing down (bend 1) or up (-1)."""

    def box(length: float) -> np.ndarray:
        return np.array([[x, y, z] for x in (0, length) for y in (-0.004, 0.004) for z in (-0.004, 0.004)])

    axis = np.array([0.0, bend, 0.0])
    second = np.eye(4)
    second[0, 3] = 0.033
    palm = box(0.01) + [0, 0, 1.0]  # far above the desk
    groups = [{"root": n, "verts": v} for n, v in (("palm", palm), ("first", box(0.033)), ("tip", box(0.04)))]
    joints = [
        {"g": 1, "pg": 0, "pT": np.eye(4), "axis": axis, "prism": False, "col": 0},
        {"g": 2, "pg": 1, "pT": second, "axis": axis, "prism": False, "col": 1},
    ]
    data = {
        "ht": {"groups": groups, "joints": joints, "n": 2},
        "shape_gids": np.arange(3),
        "V_all": np.stack([np.vstack([g["verts"], np.repeat(g["verts"][:1], 56, axis=0)]) for g in groups]),
        "hrecs": [],
        "anc_cols": {0: [], 1: [0], 2: [0, 1]},
        "rest": np.zeros(2),
        "bud": np.ones(2),
        "cpl": ((1, 0, RATIO),),
    }
    monkeypatch.setattr(wrist_desk_kin, "_load_hand_hull_data", lambda *a: data)
    arm = SimpleNamespace(ctx={"urdf": "", "combo": ("arm", "hand", "right")})
    hand = SimpleNamespace(lo=np.zeros(2), hi=np.array([MAX_MOTOR, 3.14]), sids=np.zeros(1), fq=np.arange(2))
    tip = np.array([[0.073, 0.0, 0.0]])
    return wrist_desk_kin.HandHullKin(arm, hand, "right", np.eye(4), np.zeros(2), tip, np.ones((1, 2), bool))


def poses(heights: np.ndarray) -> np.ndarray:
    """Hand poses without rotation at the given heights."""
    out = np.repeat(np.eye(4)[None], len(heights), axis=0)
    out[:, 2, 3] = heights
    return out


def test_coupled_columns() -> None:
    """Pair every coupled column with its motor; no pair for the fully actuated hands."""
    pairs = coupled_finger_columns(HAND_REGISTRY[F1])
    assert [(f, m) for f, m, _ in pairs] == [(2, 1), (3, 1), (5, 4), (7, 6), (9, 8), (11, 10)]
    assert [r for *_, r in pairs] == [1.2953, 1.1608479, *[RATIO] * 4]
    for hand in ("dg5f_s", "sharpa_wave", "wuji2", "xhand_pro"):
        assert coupled_finger_columns(HAND_REGISTRY[hand]) == ()


@pytest.mark.parametrize("lift", [0.003, 0.006])
def test_contact_finger_uses_its_motor(monkeypatch: pytest.MonkeyPatch, lift: float) -> None:
    """After a lift, reach the best tip position one motor allows, with the residual measured on that pose."""
    kin = make_kin(monkeypatch)
    start = np.array([[0.5, RATIO * 0.5]])
    target = kin.tips_scene(poses(np.array([0.2])), start)
    moved = poses(np.array([0.2 + lift]))
    fq, resid, _ = kin.solve_fingers_batch(moved, start, target, np.ones((1, 1), bool), 0.0, DESK)

    assert abs(fq[0, 0] - 0.5) > 1e-3  # the finger did move
    np.testing.assert_allclose(fq[:, 1], RATIO * fq[:, 0], atol=1e-12)
    motor = np.linspace(0, MAX_MOTOR, 3001)
    tips = kin.tips_scene(np.repeat(moved, len(motor), axis=0), np.stack([motor, RATIO * motor], axis=1))
    best = np.linalg.norm(tips[:, 0] - target[0, 0], axis=1).min()
    assert best - 1e-6 <= resid[0] <= best + 5e-4  # 1e-6: grid spacing


def test_free_finger_stays_coupled_at_the_motor_limit(monkeypatch: pytest.MonkeyPatch) -> None:
    """A free finger bends up out of the desk; the smoothing pushes its neighbour frames past the motor limit."""
    kin = make_kin(monkeypatch, bend=-1.0)
    fq = np.repeat([[MAX_MOTOR - 0.01, RATIO * (MAX_MOTOR - 0.01)]], 21, axis=0)
    fq[10] = [0.0, 0.0]
    height = np.full(21, 0.5)
    height[10] = 0.012
    T6 = poses(height)
    c, s = np.cos(0.17), np.sin(0.17)
    T6[:, :3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]  # 10° nose down: only the fingertip enters the desk
    polished = []
    polish = kin._noncontact_grad_polish
    monkeypatch.setattr(kin, "_noncontact_grad_polish", lambda *a: polished.append(polish(*a)) or polished[-1])
    out = kin.comply_noncontact(T6, fq, np.zeros((21, 1), bool), np.ones(21), 0.0, 0.02, 0.002)

    assert len(polished) == 1 and polished[0][0, 0] > 1e-3
    np.testing.assert_allclose(polished[0][:, 1], RATIO * polished[0][:, 0], atol=1e-12)
    assert out[9, 0] == MAX_MOTOR  # the clip acted
    np.testing.assert_allclose(out[:, 1], RATIO * out[:, 0], atol=1e-12)


def test_contact_ramp_stays_coupled_at_the_motor_limit(monkeypatch: pytest.MonkeyPatch) -> None:
    """Phase A2 spreads a solved frame's change over its neighbours: a motor cut at its limit keeps the ratio."""
    kin = make_kin(monkeypatch)
    fq = np.repeat([[1.3, RATIO * 1.3]], 11, axis=0)
    fq[5] = [0.5, RATIO * 0.5]
    solved = np.array([[1.0, RATIO * 1.0]])
    depth = np.where(np.arange(11) == 5, 0.01, 0.0)
    monkeypatch.setattr(kin, "comply_noncontact", lambda T6, fq0, *a: fq0.copy())
    monkeypatch.setattr(kin, "exact_pen", lambda T6, *a: depth if len(T6) == 11 else np.zeros(len(T6)))
    monkeypatch.setattr(kin, "solve_fingers_batch", lambda *a, **k: (solved, np.zeros(1), np.zeros(1)))
    monkeypatch.setattr(kin, "tips_scene", lambda T6, fq: np.zeros((len(T6), 1, 3)))
    side = SimpleNamespace(
        q=fq,
        H=SimpleNamespace(fq=np.arange(2), lo=kin.lo, hi=kin.hi, obj_g=[]),
        A=SimpleNamespace(ztop=0.0, thr=0.002, desk_xy=DESK),
        hkin=kin,
        T6=poses(np.zeros(11)),
        cm=np.ones((11, 1), bool),
        Ps=np.zeros((11, 3)),
        tips_s=np.zeros((11, 1, 3)),
        poly_xy=None,
        arm_need=np.zeros(11, bool),
    )
    out, _, _ = wrist_desk.Side._apply_phase_a(side)
    assert out[4, 0] == MAX_MOTOR
    np.testing.assert_allclose(out[:, 1], RATIO * out[:, 0], atol=1e-12)


def test_both_seeds_start_coupled() -> None:
    """The second start changes thumb joints one by one: the coupled ones must go back to the ratio."""
    kin = object.__new__(wrist_desk_kin.HandHullKin)
    kin.n_tips, kin.f_cols, kin.lo, kin.hi = 1, [np.arange(4)], np.zeros(4), np.full(4, 2.0)
    kin.f_shape_pos, kin.f_j_moves_s, kin.tip_gid = [None], [None], [0]
    kin.cpl = ((2, 1, 1.2953), (3, 1, 1.1608479))
    start = np.array([[0.8, 0.3, 1.2953 * 0.3, 1.1608479 * 0.3]])
    seeds, _ = kin._init_dual_seeds(start, np.ones((1, 1), bool))
    assert seeds[1, 0] != start[0, 0]
    np.testing.assert_allclose(seeds[:, 2:], seeds[:, 1:2] * [1.2953, 1.1608479], atol=1e-12)


def test_free_finger_rises_by_what_is_missing(monkeypatch: pytest.MonkeyPatch) -> None:
    """The height gradient is the motor's, coupled joint included: a small rise lands on the target height."""
    kin = make_kin(monkeypatch, bend=-1.0)
    T6, start = poses(np.zeros(1)), np.array([[0.3, RATIO * 0.3]])
    spos = kin.f_shape_pos[0]
    T6[:, :3, :3] = [[np.cos(0.8), 0, np.sin(0.8)], [0, 1, 0], [-np.sin(0.8), 0, np.cos(0.8)]]  # tip lowest
    before = kin.world_verts(T6, start)[0, spos, :, 2].min()
    out = kin._noncontact_grad_polish(0, kin.f_cols[0], spos, kin.f_j_moves_s[0], T6, start, before + 5e-4)
    rise = kin.world_verts(T6, out)[0, spos, :, 2].min() - before
    np.testing.assert_allclose(rise, 5e-4, rtol=0.05)


def test_desk_barrier_step_uses_the_motor(monkeypatch: pytest.MonkeyPatch) -> None:
    """With the tip on its target, the second start's step is the damped solution for the one motor."""
    kin = make_kin(monkeypatch, bend=-1.0)
    T6, start = poses(np.zeros(1)), np.array([[0.3, RATIO * 0.3]])
    T6[:, :3, :3] = [[np.cos(0.8), 0, np.sin(0.8)], [0, 1, 0], [-np.sin(0.8), 0, np.cos(0.8)]]  # tip lowest
    spos, lam, weight, eps, depth = kin.f_shape_pos[0], 2e-4, 3.5, 1e-6, 5e-4

    def tip_and_low(motor: float) -> np.ndarray:
        fq = np.array([[motor, RATIO * motor]])
        return np.append(kin.tips_scene(T6, fq)[0, 0], weight * kin.world_verts(T6, fq)[0, spos, :, 2].min())

    J = (tip_and_low(0.3 + eps) - tip_and_low(0.3 - eps)) / (2 * eps)
    expected = J[3] * weight * depth / (J @ J + 4 * lam)

    seeds, active = kin._init_dual_seeds(start, np.ones((1, 1), bool))
    Tw = np.concatenate([T6, T6])[:, None] @ kin.frames(seeds)
    z_goal = tip_and_low(0.3)[3] / weight + depth
    target = kin.tips_scene(T6, start)
    kin._finger_dual_step(Tw, target, active[0], z_goal, 0.004, lam, np.eye(3)[None], np.eye(4)[None], seeds)
    np.testing.assert_allclose(seeds[1, 0] - 0.3, expected, rtol=1e-4)


@pytest.mark.parametrize("side", ["right", "left"])
def test_f1_thumb_and_index(side: str) -> None:
    """On the real F1 (local assets), both contact fingers move and stay on the declared ratios."""
    if not URDF.is_file():
        pytest.skip(f"Missing generated asset: {URDF}")
    spec = HAND_REGISTRY[F1]
    names = surface.finger_names(F1, side)
    tree = surface.hand_tree(str(URDF), f"link_{side}_arm_6", names)
    roots = [g["root"] for g in tree["groups"]]
    at = [roots.index(n.replace("right_", f"{side}_", 1)) for n in spec.tip_body_names_right]
    frames = surface.finger_frames(tree, np.zeros((1, 12)))[0, at]
    offsets = np.array(fingertip_site_offsets_for(spec, side))
    tips = np.einsum("fij,fj->fi", frames[:, :3, :3], offsets) + frames[:, :3, 3]
    fmap = np.array([[f"_{f}_" in n for n in names] for f in ("thumb", "index", "middle", "ring", "little")])
    upper = np.where(np.isin(names, spec.finger_joint_names_right if side == "right" else spec.left()), 0.47, 3.14)
    kin = wrist_desk_kin.HandHullKin(
        SimpleNamespace(ctx={"urdf": str(URDF), "combo": ("rby1", F1, side)}),
        SimpleNamespace(lo=np.zeros(12), hi=upper, sids=np.arange(5), fq=np.arange(12)),
        side,
        np.eye(4),
        np.zeros(12),
        tips,
        fmap,
    )
    pairs = coupled_finger_columns(spec)
    start = np.full((3, 12), 0.2)
    for f, m, ratio in pairs:
        start[:, f] = ratio * start[:, m]
    contact = np.repeat([[True, True, False, False, False]], 3, axis=0)
    still = poses(np.full(3, 1.0))
    moved = still.copy()
    moved[:, :3, 3] += 0.004 * np.eye(3)
    fq, _, _ = kin.solve_fingers_batch(moved, start, kin.tips_scene(still, start), contact, 0.0, DESK)
    assert (np.abs(fq - start).max(axis=0)[[1, 4]] > 1e-3).all()
    for f, m, ratio in pairs:
        np.testing.assert_allclose(fq[:, f], ratio * fq[:, m], atol=1e-12)
