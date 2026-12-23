"""Anvil: exercise both initial-pose writers on short synthetic clips, without the GPU solver."""

import json
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest


@pytest.fixture
def writer(monkeypatch: pytest.MonkeyPatch) -> ModuleType:
    """Use the F1 and a Cartesian wrist so no robot assets are needed."""
    monkeypatch.setenv("DEXENGINE_ARM", "rby1")
    monkeypatch.setenv("DEXENGINE_HAND", "inspire_f1")
    from dexengine.retarget.f0 import repair_cfg, repair_write

    hand = repair_cfg.HandCfg("inspire_f1", "rby1")
    monkeypatch.setattr(repair_cfg, "HC", hand)
    monkeypatch.setattr(repair_write, "HC", hand)
    monkeypatch.setattr(repair_write.RT, "root_axes", lambda tree, off: np.eye(3))
    return repair_write


def _clip(root: Path, base: int, frequency: int = 50) -> Path:
    """Hold the first of 21 samples. Both hands, objects and contacts change afterwards."""
    tree = root / "clip"
    (tree / "0").mkdir(parents=True)
    layout = [
        {"kind": "hand", "side": "right", "start": 0, "width": 18},
        {"kind": "hand", "side": "left", "start": 18, "width": 18},
        {"kind": "object", "start": 36, "width": 7},
        {"kind": "joint", "start": 43, "width": 1},
        {"kind": "object", "start": 44, "width": 7},
    ]
    main = {
        "role": "main",
        "side": "both",
        "obj_id": "phone",
        "mesh_dir": "objects/phone",
        "qpos_start": 36,
        "articulation": {"qpos_index": 43, "npz_key": "hinge"},
    }
    info = {"hand_qpos_dim": 18, "qpos_layout": layout, "objects": [main, {"role": "extra", "qpos_start": 44}]}
    (tree / "task_info.json").write_text(json.dumps(info))
    if base:
        (tree / "F0_REPAIR.json").write_text(json.dumps({"n_blend_effective": base, "source": "original"}))
    t = np.maximum(0, np.arange(base + 21) - base)
    q = np.zeros((len(t), 51))
    q[:, [0, 18, 36, 43, 44]] = t[:, None] / 1000
    q[:, [39, 47]] = 1
    for side, off in (("right", 0), ("left", 18)):
        folder = root / f"wrist_poses_{side}"
        folder.mkdir()
        np.savez(
            folder / "clip.npz",
            positions=q[:, off : off + 3].astype("f"),
            quaternions=np.tile([1.0, 0, 0, 0], (len(t), 1)),
        )
        np.savez(tree / f"0/contact_mano_{side}.npz", samples=t)
    for name in ("kinematic", "ikrollout"):
        np.savez(
            tree / f"0/trajectory_{name}.npz",
            qpos=q,
            qvel=np.zeros((len(t), 49)),
            qpos_rollout=q,
            contact=t[:, None] > 4,
            contact_pos=q[:, None, :3],
            extra_obj_0_qpos=q[:, 44:],
            hinge=q[:, 43:44],
            frequency=frequency,
        )
    return tree


def _repair(off: int = 0, index: float = 40, wrist: float = 0.01) -> dict:
    """Simulate the solver returning an index correction and a translation."""
    dq = np.zeros(12)
    dq[8] = np.deg2rad(index)
    dq[0] = wrist
    return {"_internal": (dq, np.zeros(3), np.array([1.0, 0, 0, 0]), np.eye(3), np.zeros(6), np.zeros(12), off, None)}


@pytest.mark.parametrize(("base", "expected"), [(0, 27), (20, 27), (30, 30)])
def test_shared_timeline(writer: ModuleType, tmp_path: Path, base: int, expected: int) -> None:
    """Only add missing frames and preserve every sample of the original motion."""
    tree = _clip(tmp_path, base)
    kin = tree / "0/trajectory_kinematic.npz"
    with np.load(kin) as src:
        original = dict(src)
    if base:
        (tmp_path / "source.json").hardlink_to(tree / "F0_REPAIR.json")
    mode = "rewrite" if base else "prepend"
    assert writer.write_in_place("clip", {"right": _repair()}, tmp_path, tmp_path, 20) == (mode, None)
    if base:
        assert json.loads((tmp_path / "source.json").read_text()) == {"n_blend_effective": base, "source": "original"}
    marker = json.loads((tree / "F0_REPAIR.json").read_text())
    assert marker["n_blend_effective"] == expected
    meta = json.loads((tree / "F0_REPAIR_INPLACE.json").read_text())
    assert (meta["P"], meta["P_base"]) == (expected, base)
    speeds = meta["pad_velocities"]["right"]
    assert speeds["motor_rad_s"][2] == pytest.approx(np.deg2rad(40) * 50 / expected)
    assert np.all(np.array(speeds["motor_rad_s"]) <= speeds["motor_caps_rad_s"])
    for name in ("kinematic", "ikrollout"):
        with np.load(tree / f"0/trajectory_{name}.npz") as out:
            for k, rows in original.items():
                if rows.ndim:
                    np.testing.assert_array_equal(out[k][expected:], rows[base:])
            q = out["qpos"]
            np.testing.assert_allclose(np.rad2deg(q[: expected + 1, 10]), np.linspace(40, 0, expected + 1))
            np.testing.assert_allclose(q[:, 11], q[:, 10] * 1.1545)
            assert not q[:expected, 18:39].any()
    for side, off in (("right", 0), ("left", 18)):
        with np.load(tmp_path / f"wrist_poses_{side}/clip.npz") as wr:
            np.testing.assert_allclose(wr["positions"], q[:, off : off + 3], atol=1e-8)
            assert len(wr["quaternions"]) == len(q)
        with np.load(tree / f"0/contact_mano_{side}.npz") as contacts:
            np.testing.assert_array_equal(contacts["samples"], np.maximum(0, np.arange(len(q)) - expected))


def test_suffixed_output(writer: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The separate-output path uses the same motor caps and leaves the input intact."""
    src = _clip(tmp_path, 0)
    monkeypatch.setattr(writer.SP, "verify_dir", lambda path: None)
    monkeypatch.setattr(writer, "_data_root", lambda: tmp_path)
    dst = writer.write_outputs("clip", {"right": _repair()}, tmp_path, tmp_path, 20, "_f0")
    assert json.loads((dst / "F0_REPAIR.json").read_text())["n_blend_effective"] == 27
    with np.load(src / "0/trajectory_kinematic.npz") as old, np.load(dst / "0/trajectory_kinematic.npz") as new:
        assert len(old["qpos"]) == 21
        np.testing.assert_array_equal(new["qpos"][27:], old["qpos"])
        assert len(new["extra_obj_0_qpos"]) == 48


@pytest.mark.parametrize(("hz", "wrist", "expected"), [(25, 0.01, 20), (50, 0.315, 32), (50, 0.60, 60)])
def test_other_wrist_and_frequency(writer: ModuleType, tmp_path: Path, hz: int, wrist: float, expected: int) -> None:
    """The longer of the two hands' movements determines the common duration."""
    tree = _clip(tmp_path, 20, hz)
    repairs = {"right": _repair(), "left": _repair(18, 0, wrist)}
    assert writer.write_in_place("clip", repairs, tmp_path, tmp_path, 20) == ("rewrite", None)
    assert json.loads((tree / "F0_REPAIR_INPLACE.json").read_text())["P"] == expected


@pytest.mark.parametrize("base", [0, 20])
def test_excessive_thumb_refused(writer: ModuleType, tmp_path: Path, base: int) -> None:
    """An excessive thumb delta must not write even a partial repair."""
    tree = _clip(tmp_path, base)
    repair = _repair()
    repair["_internal"][0][7] = np.deg2rad(30)
    before = {p: p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}
    mode, why = writer.write_in_place("clip", {"right": repair}, tmp_path, tmp_path, 20)
    assert mode is None and writer.PH.PAD_TOO_BIG in why
    assert not (tree / "F0_REPAIR_INPLACE.json").exists()
    assert before == {p: p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}


def test_moving_prefix_rejected(writer: ModuleType, tmp_path: Path) -> None:
    """A marker alone cannot turn the first 20 frames of real motion into a hold."""
    tree = _clip(tmp_path, 0)
    (tree / "F0_REPAIR.json").write_text('{"n_blend_effective": 20}')
    with pytest.raises(ValueError, match="qpos is not a hold"):
        writer.write_in_place("clip", {"right": _repair()}, tmp_path, tmp_path, 20)
    assert not list(tmp_path.rglob("*.pre_f0r.npz"))


def test_fingerprint(writer: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Even a faster motor or a follower ratio change invalidates an otherwise identical shadow."""
    from dexengine.placement.coords import core
    from dexengine.retarget.f0 import shadow_key as key

    tree = _clip(tmp_path, 20)
    monkeypatch.setattr(key, "clip_sides", lambda *args: ())
    monkeypatch.setattr(key, "_feed_obj_acted", lambda *args: None)
    monkeypatch.setattr(core, "scene_z_offset_inputs", lambda *args: [])
    monkeypatch.setattr(key._PATHS, "main_root", lambda: tmp_path)

    def digest() -> str:
        return key.f0_input_key("clip", tmp_path, {}, "hot3d", "base")

    hand = writer.HC
    first = digest()
    hand.motor_caps_rad_s = (*hand.motor_caps_rad_s[:-1], 2.0)
    second = digest()
    col, motor, ratio = hand._coupled[0]
    hand._coupled = ((col, motor, ratio + 0.1), *hand._coupled[1:])
    third = digest()
    (tree / "F0_REPAIR.json").write_text('{"n_blend_effective": 19}')
    assert len({first, second, third, digest()}) == 4


@pytest.mark.parametrize("name", ["dg5f_s", "sharpa_wave", "wuji2", "xhand_pro"])
def test_legacy_speed_and_key(writer: ModuleType, name: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep the original scalar and the original fingerprint representation."""
    from dexengine.core.hands import HAND_REGISTRY, finger_velocity_vector
    from dexengine.placement.retime import stretch
    from dexengine.retarget.f0.repair_cfg import HandCfg

    hand = HandCfg(name, "rby1")
    monkeypatch.setattr(writer, "HC", hand)
    cap = float(min(finger_velocity_vector(HAND_REGISTRY[name]))) / stretch.SAFETY
    assert hand.pad_speed_key() == cap
    assert writer._pad_steps(np.ones(hand.n_f), 0, 0.02) == np.ceil(1 / (cap * 0.02))


def test_thumb_controls_both_hands(writer: ModuleType, tmp_path: Path) -> None:
    """Even a smaller excursion can need longer, and both hands must finish together."""
    tree = _clip(tmp_path, 20)
    left = _repair(18, 0)
    left["_internal"][0][7] = np.deg2rad(20)
    assert writer.write_in_place("clip", {"right": _repair(), "left": left}, tmp_path, tmp_path, 20) == (
        "rewrite",
        None,
    )
    with np.load(tree / "0/trajectory_kinematic.npz") as out:
        q = out["qpos"]
        assert len(q) == 43 + 21
        np.testing.assert_allclose(np.degrees(q[:44, [10, 25]]), np.linspace([40, 20], [0, 0], 44))
        np.testing.assert_allclose(q[:, 26], 1.2953 * q[:, 25])


@pytest.mark.parametrize("wrist", [0.01, 0.61])
def test_mixed_repair(writer: ModuleType, tmp_path: Path, wrist: float, monkeypatch: pytest.MonkeyPatch) -> None:
    """Check the hold before object separation, and refuse a too-large blend before either write."""
    from types import SimpleNamespace

    from dexengine.retarget.f0 import repair

    monkeypatch.setattr(repair, "HC", writer.HC)
    tree = _clip(tmp_path, 20)
    moved = {"phone": {"qs": 36, "rows": np.array([[0.005, 0, 0], [0.003, 0, 0]]), "partner": "desk"}}
    args = SimpleNamespace(check_only=False, in_place=True, n_blend=20)
    fails = []
    repair._write_sequence(args, [], tmp_path, fails, {"right": _repair(wrist=wrist)}, "clip", [], tmp_path, moved)
    with np.load(tree / "0/trajectory_kinematic.npz") as out:
        q = out["qpos"]
    if wrist > 0.60:
        assert fails and writer.PH.PAD_TOO_BIG in fails[0][2]
        assert q[0, 36] == 0 and not (tree / "F0_REPAIR_INPLACE.json").exists()
    else:
        assert not fails
        assert len(q) == 48
        np.testing.assert_allclose(q[7:10, 36], [0.005, 0.003, 0])


def test_rejected_hold_status(writer: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """An old hold marker cannot turn an oversized repair into a success."""
    from dexengine.retarget.f0 import shadow_tree

    tree = _clip(tmp_path, 20)
    monkeypatch.setattr(shadow_tree, "_write_marker", lambda *args: None)
    job = {"clip": "clip", "t0": 0, "d": tree, "key_now": "k", "stale": "", "sides": ["right"]}
    out = "[F0_BUDGET] side=right evals=1/10 status=OK\n" + writer.PH.inplace_failed_line(writer.PH.pad_too_big(61))
    result = shadow_tree.finish(job, 0, out, None, tmp_path, {})
    assert (result["status"], result["P"]) == ("REFUSED_BIG", 20)
